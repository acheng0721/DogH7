//用于实现狗的控制器功能，包括初始化控制器、启动总线、处理反馈帧、运行电机控制以及处理过扭矩保护等功能。
#include "dog_controller.h"
#include "dog_telemetry.h"
#include "log.h"
#include "motor_velocity_reference.h"
#include "safety_monitor.h"
#include "soft_timer.h"
#include "telemetry_fmt.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static float clamp_f(float value, float min_val, float max_val)
{
  if (value < min_val) return min_val;
  if (value > max_val) return max_val;
  return value;
}

static uint32_t get_tick(const DogController *ctrl)
{
  return (ctrl->clock.get_tick_ms != NULL) ? ctrl->clock.get_tick_ms(ctrl->clock.ctx) : 0U;
}

static void delay_ms(const DogController *ctrl, uint32_t ms)
{
  if (ctrl->clock.delay_ms != NULL) {
    ctrl->clock.delay_ms(ctrl->clock.ctx, ms);
  }
}

static void wait_irq(const DogController *ctrl)
{
  if (ctrl->clock.wait_irq != NULL) {
    ctrl->clock.wait_irq(ctrl->clock.ctx);
  }
}

static int comm_connected(const DogController *ctrl)
{
  if (ctrl->comm == NULL || ctrl->comm->ops == NULL || ctrl->comm->ops->connected == NULL) {
    return 0;
  }
  return ctrl->comm->ops->connected(ctrl->comm->ctx);
}

static uint32_t comm_session(const DogController *ctrl)
{
  if (ctrl->comm == NULL || ctrl->comm->ops == NULL || ctrl->comm->ops->session == NULL) {
    return 0U;
  }
  return ctrl->comm->ops->session(ctrl->comm->ctx);
}

static void comm_service(const DogController *ctrl)
{
  if (ctrl->comm != NULL && ctrl->comm->ops != NULL && ctrl->comm->ops->service != NULL) {
    ctrl->comm->ops->service(ctrl->comm->ctx);
  }
}

static void comm_discard_input(const DogController *ctrl)
{
  if (ctrl->comm != NULL && ctrl->comm->ops != NULL && ctrl->comm->ops->discard_input != NULL) {
    ctrl->comm->ops->discard_input(ctrl->comm->ctx);
  }
}

static uint32_t comm_read(const DogController *ctrl, uint8_t *data, uint32_t cap, uint32_t *sess)
{
  if (ctrl->comm == NULL || ctrl->comm->ops == NULL || ctrl->comm->ops->read == NULL) {
    if (sess != NULL) *sess = 0U;
    return 0U;
  }
  return ctrl->comm->ops->read(ctrl->comm->ctx, data, cap, sess);
}

void DogController_Init(DogController *ctrl,
                        MotorDriver *motor_drv,
                        ImuDevice *imu_dev,
                        TofDevice *tof_dev,
                        CommTransport *comm,
                        const ClockOps *clock)
{
  memset(ctrl, 0, sizeof(*ctrl));
  ctrl->motor_drv = motor_drv;
  ctrl->imu_dev   = imu_dev;
  ctrl->tof_dev   = tof_dev;
  ctrl->comm      = comm;
  if (clock != NULL) {
    ctrl->clock = *clock;
  }

  uint32_t now = get_tick(ctrl);
  DogFsm_Init(&ctrl->fsm, now);
  ctrl->startup_stage = "INIT";

  const MotorAxisConfig *cfgs = DogConfig_GetAxisConfigs();
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    MotorAxisState *axis = &ctrl->axes[i];
    axis->cfg = cfgs[i];
    axis->position_speed_rad_s = cfgs[i].default_position_speed_deg_s * MOTOR_DEG_TO_RAD;
    axis->target_position_deg  = cfgs[i].drive_zero_angle_deg;
    axis->target_position_rad  = cfgs[i].drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
    axis->command_position_rad = cfgs[i].drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
  }
}

BspStatus DogController_StartBuses(DogController *ctrl)
{
  if (ctrl->motor_drv == NULL || ctrl->motor_drv->ops == NULL ||
      ctrl->motor_drv->ops->init_bus == NULL) {
    return BSP_INVALID_PARAM;
  }
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++) {
    BspStatus st = ctrl->motor_drv->ops->init_bus(ctrl->motor_drv, bus);
    if (st != BSP_OK) {
      return st;
    }
  }
  return BSP_OK;
}

BspStatus DogController_RestartBuses(DogController *ctrl)
{
  if (ctrl->motor_drv == NULL || ctrl->motor_drv->ops == NULL ||
      ctrl->motor_drv->ops->restart_bus == NULL) {
    return BSP_INVALID_PARAM;
  }
  BspStatus result = BSP_OK;
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++) {
    BspStatus st = ctrl->motor_drv->ops->restart_bus(ctrl->motor_drv, bus);
    if (st != BSP_OK) {
      result = st;
    }
  }
  return result;
}

static void on_startup_feedback(void *ctx, const MotorFeedbackFrame *frame)
{
  DogController *ctrl = (DogController *)ctx;
  DogController_ProcessFeedbackFrame(ctrl, frame, get_tick(ctrl));
}

static void on_startup_idle(void *ctx)
{
  DogController *ctrl = (DogController *)ctx;
  DogController_ServiceHost(ctrl, get_tick(ctrl));
}

BspStatus DogController_TryStartup(DogController *ctrl)
{
  const MotorDriverOps *ops = ctrl->motor_drv->ops;
  BspStatus status = BSP_OK;

  /* Confirm MIT mode on every motor before enabling any motor. */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    const MotorAxisState *motor = &ctrl->axes[i];
    ctrl->startup_id = motor->cfg.display_id;
    ctrl->startup_stage = "DISABLE";
    status = ops->disable(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id);
    if (status != BSP_OK) {
      return status;
    }
    delay_ms(ctrl, 20U);

    ctrl->startup_stage = "SET_MIT";
    status = ops->set_mit_mode(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id,
                               MOTOR_PARAMETER_REPLY_TIMEOUT_MS,
                               on_startup_feedback, on_startup_idle, ctrl);
    if (status != BSP_OK) {
      return status;
    }
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    const MotorAxisState *motor = &ctrl->axes[i];
    ctrl->startup_id = motor->cfg.display_id;
    ctrl->startup_stage = "CLEAR_FAULT";
    status = ops->clear_fault(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id);
    if (status != BSP_OK) {
      break;
    }
    delay_ms(ctrl, 20U);

    ctrl->startup_stage = "ENABLE";
    status = ops->enable(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id);
    if (status != BSP_OK) {
      break;
    }
  }

  if (status != BSP_OK) {
    /* Roll back enabled motors so no partial set stays energized. */
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      (void)ops->disable(ctrl->motor_drv, ctrl->axes[i].cfg.bus, ctrl->axes[i].cfg.id);
    }
  }
  return status;
}

void DogController_MarkReady(DogController *ctrl, uint32_t now_ms)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    ctrl->axes[i].next_enable_retry_tick = 0U;
  }
  ctrl->last_position_update_tick = now_ms;
  ctrl->next_control_tick         = now_ms;
  comm_discard_input(ctrl);
  ctrl->comm_session       = comm_session(ctrl);
  ctrl->next_feedback_tick = now_ms;
  DogFsm_Transition(&ctrl->fsm, DOG_STATE_IDLE, now_ms, "STARTUP_OK");
}

void DogController_DelayWithFeedback(DogController *ctrl, uint32_t delay_duration_ms)
{
  uint32_t start = get_tick(ctrl);
  while (SoftTimer_Elapsed(get_tick(ctrl), start) < delay_duration_ms) {
    DogController_DrainFeedback(ctrl);
    DogController_ServiceHost(ctrl, get_tick(ctrl));
    delay_ms(ctrl, 1U);
  }
}

int8_t DogController_FindAxisIndex(const DogController *ctrl, uint8_t bus, uint32_t node_id)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    if (ctrl->axes[i].cfg.bus == bus && ctrl->axes[i].cfg.id == node_id) {
      return (int8_t)i;
    }
  }
  return -1;
}

void DogController_ProcessFeedbackFrame(DogController *ctrl,
                                        const MotorFeedbackFrame *frame,
                                        uint32_t now_ms)
{
  if (frame == NULL || ctrl->motor_drv == NULL || ctrl->motor_drv->ops == NULL ||
      ctrl->motor_drv->ops->parse_feedback == NULL) {
    return;
  }
  if (frame->is_extended != 0U || frame->is_remote != 0U || frame->length != 8U) {
    return;
  }

  int8_t idx = DogController_FindAxisIndex(ctrl, frame->bus, frame->id);
  if (idx < 0) {
    return;
  }

  MotorAxisState *axis = &ctrl->axes[(uint8_t)idx];
  MotorFeedbackParsed parsed;
  if (!ctrl->motor_drv->ops->parse_feedback(&axis->cfg, axis->position_zero_rad, frame, &parsed)) {
    return;
  }

  axis->feedback_position_raw   = parsed.position_raw;
  axis->feedback_velocity_raw   = parsed.velocity_raw;
  axis->feedback_torque_raw     = parsed.torque_raw;
  axis->feedback_temperature    = parsed.temperature_raw;
  axis->feedback_status         = parsed.status;
  axis->feedback_position_rad   = parsed.position_rad;
  axis->feedback_velocity_rad_s = parsed.velocity_rad_s;
  axis->feedback_torque_nm      = parsed.torque_nm;
  axis->feedback_temperature_c  = parsed.temperature_c;

#if DOGH7_MOTOR1_CALIBRATION
  if (DogFsm_IsMotionActive(&ctrl->fsm) &&
      (axis->feedback_status & 1U) != 0U &&
      (axis->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U) {
    ctrl->motor1_torque_peak_nm = fmaxf(ctrl->motor1_torque_peak_nm, fabsf(axis->feedback_torque_nm));
  }
#else
  /* Latch a short excursion until the next successful USB feedback report. */
  float speed = fabsf(parsed.velocity_rad_s) * axis->cfg.gear_ratio;
  int over = ctrl->comm_connected && (parsed.status & 1U) != 0U &&
             (parsed.status & MOTOR_FAULT_STATUS_MASK) == 0U &&
             speed > axis->cfg.motor_speed_warn_rad_s;
  if (over && (!axis->speed_warn_active || axis->speed_warn_pending_rad_s > 0.0f ||
               now_ms - axis->last_feedback_tick > MOTOR_FEEDBACK_FRESH_MS) &&
      speed > axis->speed_warn_pending_rad_s) {
    axis->speed_warn_pending_rad_s = speed;
    axis->speed_warn_tick = now_ms;
  }
  axis->speed_warn_active = (uint8_t)over;
#endif

  axis->feedback_sequence++;
  axis->last_feedback_tick = now_ms;
  axis->feedback_seen = 1U;
}

void DogController_DrainFeedback(DogController *ctrl)
{
  if (ctrl->motor_drv == NULL || ctrl->motor_drv->ops == NULL ||
      ctrl->motor_drv->ops->poll_feedback == NULL) {
    return;
  }
  MotorFeedbackFrame frame;
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++) {
    while (ctrl->motor_drv->ops->poll_feedback(ctrl->motor_drv, bus, &frame)) {
      DogController_ProcessFeedbackFrame(ctrl, &frame, get_tick(ctrl));
    }
  }
}

void DogController_ResetPositionReference(MotorAxisState *axis)
{
  axis->command_velocity_rad_s = 0.0f;
}

void DogController_StepPositionReference(MotorAxisState *axis, float dt)
{
  float speed = clamp_f(axis->position_speed_rad_s, 0.0f,
                        MOTOR_VELOCITY_LIMIT_RAD_S / axis->cfg.gear_ratio);
  axis->command_velocity_rad_s = 0.0f;
  if (!(dt > 0.0f && speed > 0.0f)) {
    return;
  }

  float error = axis->target_position_rad - axis->command_position_rad;
  float max_step = speed * dt;
  if (error > max_step) {
    axis->command_position_rad += max_step;
    axis->command_velocity_rad_s = speed;
  } else if (error < -max_step) {
    axis->command_position_rad -= max_step;
    axis->command_velocity_rad_s = -speed;
  } else {
    axis->command_position_rad = axis->target_position_rad;
  }
}

void DogController_RunMotorControl(const DogController *ctrl,
                                   MotorAxisState *axis,
                                   uint32_t now_ms,
                                   float position_dt,
                                   uint8_t out_slot[8])
{
  float velocity_ref_rad_s = 0.0f;
  float velocity_limit_rad_s = MOTOR_VELOCITY_LIMIT_RAD_S / axis->cfg.gear_ratio;
  float nominal_min_rad = axis->cfg.position_min_deg * MOTOR_DEG_TO_RAD;
  float nominal_max_rad = axis->cfg.position_max_deg * MOTOR_DEG_TO_RAD;
  float min_position_rad = clamp_f(axis->command_position_rad,
                                   nominal_min_rad - MOTOR_POSITION_MARGIN_RAD,
                                   nominal_min_rad);
  float max_position_rad = clamp_f(axis->command_position_rad,
                                   nominal_max_rad,
                                   nominal_max_rad + MOTOR_POSITION_MARGIN_RAD);
  uint8_t velocity_mode = axis->velocity_mode;
  float requested_velocity_rad_s = axis->velocity_command_rad_s;

  if (velocity_mode != 0U && axis->feedback_seen != 0U &&
      SoftTimer_Elapsed(now_ms, axis->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS) {
    float actual_position_rad = axis->feedback_position_rad;
    if (actual_position_rad <= nominal_min_rad && requested_velocity_rad_s < 0.0f) {
      axis->target_position_rad  = min_position_rad;
      axis->command_position_rad = min_position_rad;
      axis->target_position_deg  = min_position_rad * MOTOR_RAD_TO_DEG;
    } else if (actual_position_rad >= nominal_max_rad && requested_velocity_rad_s > 0.0f) {
      axis->target_position_rad  = max_position_rad;
      axis->command_position_rad = max_position_rad;
      axis->target_position_deg  = max_position_rad * MOTOR_RAD_TO_DEG;
    }
  }

  if (velocity_mode != 0U) {
    float next_pos = clamp_f(axis->target_position_rad + requested_velocity_rad_s * position_dt,
                             min_position_rad, max_position_rad);
    axis->target_position_rad = next_pos;
    axis->target_position_deg = next_pos * MOTOR_RAD_TO_DEG;
  }

  axis->target_position_rad  = clamp_f(axis->target_position_rad, min_position_rad, max_position_rad);
  axis->command_position_rad = clamp_f(axis->command_position_rad, min_position_rad, max_position_rad);

  if (velocity_mode == 0U) {
    if (axis->position_speed_mode != 0U) {
      DogController_StepPositionReference(axis, position_dt);
      velocity_ref_rad_s = axis->command_velocity_rad_s;
    } else {
      axis->command_position_rad = axis->target_position_rad;
      velocity_ref_rad_s = 0.0f;
    }
  } else {
    velocity_ref_rad_s = MotorVelocityReference_Step(&axis->command_position_rad,
                                                     axis->target_position_rad,
                                                     velocity_limit_rad_s, position_dt);
  }

  velocity_ref_rad_s = clamp_f(velocity_ref_rad_s, -velocity_limit_rad_s, velocity_limit_rad_s);

  if (axis->feedback_seen != 0U &&
      SoftTimer_Elapsed(now_ms, axis->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS) {
    float actual_position_rad = axis->feedback_position_rad;
    if ((actual_position_rad <= nominal_min_rad && velocity_ref_rad_s < 0.0f) ||
        (actual_position_rad >= nominal_max_rad && velocity_ref_rad_s > 0.0f)) {
      velocity_ref_rad_s = 0.0f;
    }
  }

  float bounded_position = clamp_f(axis->command_position_rad, min_position_rad, max_position_rad);
  if (bounded_position != axis->command_position_rad) {
    axis->command_position_rad = bounded_position;
    velocity_ref_rad_s = 0.0f;
    DogController_ResetPositionReference(axis);
  }
  axis->command_velocity_rad_s = velocity_ref_rad_s;

  float pack_min_deg = axis->cfg.position_min_deg;
  float pack_max_deg = axis->cfg.position_max_deg;
  if (min_position_rad < nominal_min_rad || max_position_rad > nominal_max_rad) {
    pack_min_deg = min_position_rad * MOTOR_RAD_TO_DEG;
    pack_max_deg = max_position_rad * MOTOR_RAD_TO_DEG;
  }

  ctrl->motor_drv->ops->pack_mit(&axis->cfg, axis->position_zero_rad,
                                 pack_min_deg, pack_max_deg,
                                 axis->command_position_rad, velocity_ref_rad_s,
                                 axis->cfg.mit_kp, axis->cfg.mit_kd,
                                 MOTOR_MIT_TORQUE, out_slot);
}

int DogController_PositionOutsideLimits(const MotorAxisState *axis)
{
  return Safety_PositionOutsideLimits(axis->feedback_position_rad,
                                      axis->cfg.position_min_deg,
                                      axis->cfg.position_max_deg,
                                      axis->cfg.range->theta_min,
                                      axis->cfg.range->theta_max,
                                      axis->cfg.gear_ratio,
                                      MOTOR_POSITION_MARGIN_RAD);
}

int DogController_TorqueOutsideLimit(const MotorAxisState *axis)
{
  return Safety_TorqueOutsideLimit(axis->feedback_torque_nm, axis->cfg.torque_limit_nm);
}

#if DOGH7_MOTOR1_CALIBRATION
static MotorHomingSample homing_sample(const DogController *ctrl, uint32_t now_ms)
{
  const MotorAxisState *m = &ctrl->axes[0];
  return (MotorHomingSample){
    m->feedback_position_rad, m->feedback_velocity_rad_s,
    m->feedback_torque_nm, m->feedback_sequence,
    m->last_feedback_tick, (uint8_t)DogController_HasFreshFeedback(ctrl, now_ms)
  };
}

static void stop_homing_output(DogController *ctrl, uint32_t now_ms, const char *reason)
{
  if (DogFsm_IsReady(&ctrl->fsm)) {
    DogFsm_Transition(&ctrl->fsm, DOG_STATE_IDLE, now_ms, reason);
  }
  ctrl->axes[0].velocity_command_rad_s = 0.0f;
  ctrl->axes[0].command_velocity_rad_s = 0.0f;
  ctrl->axes[0].zero_stationary = 0U;
  ctrl->motor1_stationary = 0U;
}

static void run_homing(DogController *ctrl, uint32_t now_ms, float dt, uint8_t out_slot[8])
{
  MotorAxisState *motor = &ctrl->axes[0];
  MotorHomingSample sample = homing_sample(ctrl, now_ms);
  MotorHomingState prev_state = ctrl->motor1_home.state;
  MotorHoming_Update(&ctrl->motor1_home, &sample, now_ms, dt);
  if (ctrl->motor1_home.state != prev_state) {
    DogTelemetry_ReportHomingStatus(ctrl);
  }
  if (ctrl->motor1_home.state == HOME_DONE) {
    motor->command_position_rad = ctrl->motor1_home.reference_rad;
    motor->target_position_rad  = ctrl->motor1_home.reference_rad;
    motor->target_position_deg  = ctrl->motor1_home.reference_rad * MOTOR_RAD_TO_DEG;
    motor->velocity_mode = 0U;
    stop_homing_output(ctrl, now_ms, "HOME_DONE");
    ctrl->motor_drv->ops->fill_neutral_slot(out_slot);
    if (prev_state != HOME_DONE) {
      DogTelemetry_SendText(ctrl, "OK HOME A DONE ZERO_UNCHANGED\r\n");
    }
    return;
  }
  if (ctrl->motor1_home.state == HOME_FAILED) {
    char error[64];
    int n = snprintf(error, sizeof(error), "ERR HOME %s\r\n",
                     MotorHoming_ErrorName(ctrl->motor1_home.error));
    if (n > 0 && (size_t)n < sizeof(error)) {
      DogTelemetry_SendText(ctrl, error);
    }
    stop_homing_output(ctrl, now_ms, "HOME_FAILED");
    ctrl->motor_drv->ops->fill_neutral_slot(out_slot);
    return;
  }
  motor->command_position_rad   = ctrl->motor1_home.reference_rad;
  motor->target_position_rad    = ctrl->motor1_home.reference_rad;
  motor->target_position_deg    = ctrl->motor1_home.reference_rad * MOTOR_RAD_TO_DEG;
  motor->command_velocity_rad_s = ctrl->motor1_home.velocity_rad_s;
  ctrl->motor_drv->ops->pack_mit(&motor->cfg, motor->position_zero_rad,
                                 ctrl->motor1_home.floor_rad * MOTOR_RAD_TO_DEG,
                                 ctrl->motor1_home.start_rad * MOTOR_RAD_TO_DEG,
                                 ctrl->motor1_home.reference_rad,
                                 ctrl->motor1_home.velocity_rad_s,
                                 MOTOR_MIT_KP, MOTOR_MIT_KD, MOTOR_MIT_TORQUE, out_slot);
}
#endif

#if !DOGH7_MOTOR1_CALIBRATION
static void clear_torque_protection(DogController *ctrl)
{
  ctrl->torque_report_pending = 0U;
  ctrl->torque_trip_axis      = '\0';
  ctrl->torque_still_ms       = 0U;
  ctrl->torque_hard_trip      = 0U;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    ctrl->axes[i].torque_over_ms         = 0U;
    ctrl->axes[i].torque_hard_over_ms    = 0U;
    ctrl->axes[i].torque_trip_overloaded = 0U;
  }
}

static void update_torque_protection(DogController *ctrl, uint32_t now_ms, uint32_t elapsed_ms)
{
  const SafetyTorqueConfig *tcfg = DogConfig_GetSafetyTorqueConfig();

  if (!DogFsm_IsTorqueLatched(&ctrl->fsm)) {
    if (DogFsm_IsControlActive(&ctrl->fsm)) {
      for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        MotorAxisState *motor = &ctrl->axes[i];
        int fresh = (motor->feedback_seen != 0U &&
                     SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS);
        if (fresh && DogController_TorqueOutsideLimit(motor)) {
          int over_hard = (fabsf(motor->feedback_torque_nm) >
                           motor->cfg.torque_limit_nm * tcfg->hard_mult);
          motor->torque_over_ms += elapsed_ms;
          if (over_hard) {
            motor->torque_hard_over_ms += elapsed_ms;
          } else {
            motor->torque_hard_over_ms = 0U;
          }
          int hard_trip = (motor->torque_hard_over_ms >= tcfg->hard_debounce_ms);
          if (hard_trip || motor->torque_over_ms >= tcfg->soft_debounce_ms) {
            ctrl->torque_report_pending = 1U;
            ctrl->torque_trip_axis      = motor->cfg.axis_label;
            ctrl->torque_trip_tick      = now_ms;
            ctrl->torque_still_ms       = 0U;
            ctrl->torque_hard_trip      = (uint8_t)(hard_trip ? 1U : 0U);
            MotionLog_Freeze(&ctrl->motion_log);
            DogFsm_Transition(&ctrl->fsm, DOG_STATE_FAULT_DAMPING, now_ms,
                              hard_trip ? "OVER_TORQUE_HARD" : "OVER_TORQUE_SOFT");
            for (uint8_t j = 0U; j < MOTOR_COUNT; j++) {
              MotorAxisState *sm = &ctrl->axes[j];
              int sm_fresh = (sm->feedback_seen != 0U &&
                              SoftTimer_Elapsed(now_ms, sm->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS);
              sm->torque_hold_position_rad = sm_fresh ? sm->feedback_position_rad : sm->command_position_rad;
              sm->torque_hold_start_rad    = (sm->raw_velocity_mode != 0U)
                                                 ? sm->torque_hold_position_rad
                                                 : sm->command_position_rad;
              sm->torque_trip_overloaded   = (uint8_t)((sm_fresh && DogController_TorqueOutsideLimit(sm)) ? 1U : 0U);
              sm->torque_over_ms           = 0U;
              sm->torque_hard_over_ms      = 0U;
              sm->control_output_suspended = 1U;
              sm->velocity_mode            = 0U;
              sm->position_speed_mode      = 0U;
              sm->raw_velocity_mode        = 0U;
              sm->velocity_command_rad_s   = 0.0f;
              sm->raw_motor_velocity_rad_s = 0.0f;
              DogController_ResetPositionReference(sm);
            }
            break;
          }
        } else {
          motor->torque_over_ms      = 0U;
          motor->torque_hard_over_ms = 0U;
        }
      }
    } else {
      for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        ctrl->axes[i].torque_over_ms      = 0U;
        ctrl->axes[i].torque_hard_over_ms = 0U;
      }
    }
  } else if (DogFsm_IsTorqueDamping(&ctrl->fsm)) {
    uint32_t damp_elapsed = SoftTimer_Elapsed(now_ms, ctrl->torque_trip_tick);
    if (damp_elapsed >= tcfg->damp_min_ms) {
      int all_still = 1;
      for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        const MotorAxisState *motor = &ctrl->axes[i];
        if (motor->feedback_seen != 0U &&
            SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
            fabsf(motor->feedback_velocity_rad_s) >= tcfg->still_vel_rad_s) {
          all_still = 0;
          break;
        }
      }
      if (all_still) {
        ctrl->torque_still_ms += elapsed_ms;
      } else {
        ctrl->torque_still_ms = 0U;
      }
    }
    if (ctrl->torque_still_ms >= tcfg->still_hold_ms || damp_elapsed >= tcfg->damp_max_ms) {
      DogFsm_Transition(&ctrl->fsm, DOG_STATE_ESTOP, now_ms,
                        (ctrl->torque_still_ms >= tcfg->still_hold_ms) ? "DAMP_STILL" : "DAMP_TIMEOUT");
    }
  }
}
#endif

void DogController_RunControlCycle(DogController *ctrl, uint32_t now_ms)
{
  const MotorDriverOps *ops = ctrl->motor_drv->ops;
  uint32_t elapsed_ms = now_ms - ctrl->last_position_update_tick;

  if (elapsed_ms == 0U) {
    elapsed_ms = MOTOR_CONTROL_PERIOD_MS;
  } else if (elapsed_ms > MOTOR_CONTROL_DT_MAX_MS) {
    elapsed_ms = MOTOR_CONTROL_DT_MAX_MS;
  }

#if DOGH7_MOTOR1_CALIBRATION
  if (DogFsm_IsMotionActive(&ctrl->fsm)) {
    uint32_t actual_gap = now_ms - ctrl->last_position_update_tick;
    if (actual_gap > ctrl->motor1_control_max_gap_ms) {
      ctrl->motor1_control_max_gap_ms = actual_gap;
    }
  }
#endif
  ctrl->last_position_update_tick = now_ms;
  float position_dt = (float)elapsed_ms * 0.001f;

#if !DOGH7_MOTOR1_CALIBRATION
  update_torque_protection(ctrl, now_ms, elapsed_ms);
#endif

  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++) {
    /* Preserve the zero command's TX result on its bus until the host service reads it. */
    if (ctrl->drive_zero.tx_token != 0U && ctrl->drive_zero.axis_number != 0U &&
        ctrl->axes[ctrl->drive_zero.axis_number - 1U].cfg.bus == bus) {
      continue;
    }

    uint8_t broadcast_data[MOTOR_BROADCAST_FRAME_SIZE];
    for (uint32_t slot = 0U; slot < MOTOR_BROADCAST_SLOTS; slot++) {
      ops->fill_neutral_slot(&broadcast_data[slot * 8U]);
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      MotorAxisState *motor = &ctrl->axes[i];
      if (motor->cfg.bus != bus) continue;
      uint32_t slot_offset = ((uint32_t)motor->cfg.id - 1U) * 8U;

#if !DOGH7_MOTOR1_CALIBRATION
      if (DogFsm_IsTorqueDamping(&ctrl->fsm)) {
        SafetyFadeDampOutput damp;
        Safety_ComputeFadeDamp(DogConfig_GetSafetyTorqueConfig(),
                               SoftTimer_Elapsed(now_ms, ctrl->torque_trip_tick),
                               ctrl->torque_hard_trip,
                               motor->torque_trip_overloaded,
                               motor->cfg.mit_kp, motor->cfg.mit_kd, motor->cfg.damp_kd,
                               motor->torque_hold_start_rad, motor->torque_hold_position_rad,
                               &damp);
        ops->pack_mit(&motor->cfg, motor->position_zero_rad,
                      motor->cfg.position_min_deg, motor->cfg.position_max_deg,
                      damp.hold_pos_rad, 0.0f, damp.kp_eff, damp.kd_eff,
                      MOTOR_MIT_TORQUE, &broadcast_data[slot_offset]);
        continue;
      }
#endif

      if (!DogFsm_IsControlActive(&ctrl->fsm) || motor->control_output_suspended != 0U) {
        continue;
      }

#if DOGH7_MOTOR1_CALIBRATION
      if (MotorHoming_Active(&ctrl->motor1_home)) {
        run_homing(ctrl, now_ms, position_dt, &broadcast_data[slot_offset]);
        continue;
      }
#endif

      if (motor->raw_velocity_mode != 0U) {
        float vel = clamp_f(motor->raw_motor_velocity_rad_s,
                            -MOTOR_VELOCITY_LIMIT_RAD_S, MOTOR_VELOCITY_LIMIT_RAD_S);
        float next_pos = clamp_f(motor->raw_motor_position_rad + vel * position_dt,
                                 motor->cfg.range->theta_min, motor->cfg.range->theta_max);
        float effective_vel = (next_pos != motor->raw_motor_position_rad) ? vel : 0.0f;
        motor->raw_motor_position_rad = next_pos;
        ops->pack_raw_mit(motor->cfg.range, motor->raw_motor_position_rad, effective_vel,
                          motor->cfg.mit_kp, motor->cfg.mit_kd, MOTOR_MIT_TORQUE,
                          &broadcast_data[slot_offset]);
        continue;
      }

      if (motor->feedback_seen != 0U &&
          SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
          DogController_PositionOutsideLimits(motor)) {
        motor->control_output_suspended = 1U;
        motor->command_velocity_rad_s   = 0.0f;
        continue;
      }

      DogController_RunMotorControl(ctrl, motor, now_ms, position_dt, &broadcast_data[slot_offset]);
    }

    BspStatus tx_status = ops->send_mit_broadcast(ctrl->motor_drv, bus, broadcast_data);
    if (tx_status == BSP_OK) {
      for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
        if (ctrl->axes[i].cfg.bus == bus) {
          ctrl->axes[i].control_tx_count++;
        }
      }
      continue;
    }

    if (tx_status == BSP_BUSY) {
      ctrl->tx_busy_count++;
    }

    uint32_t can_error = (ops->get_bus_error != NULL) ? ops->get_bus_error(ctrl->motor_drv, bus) : 0U;
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      if (ctrl->axes[i].cfg.bus == bus) {
        ctrl->axes[i].can_tx_error_count++;
        ctrl->axes[i].last_can_error = can_error;
      }
    }
  }

#if !DOGH7_MOTOR1_CALIBRATION
  {
    uint8_t log_active = (DogFsm_IsMotionActive(&ctrl->fsm)) ? 1U : 0U;
    float log_target_deg[MOTION_LOG_AXIS_COUNT];
    float log_actual_deg[MOTION_LOG_AXIS_COUNT];
    float log_torque_nm[MOTION_LOG_AXIS_COUNT];
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      if (ctrl->axes[i].feedback_seen == 0U) log_active = 0U;
      log_target_deg[i] = ctrl->axes[i].command_position_rad * MOTOR_RAD_TO_DEG;
      log_actual_deg[i] = ctrl->axes[i].feedback_position_rad * MOTOR_RAD_TO_DEG;
      log_torque_nm[i]  = ctrl->axes[i].feedback_torque_nm;
    }
    MotionLog_Step(&ctrl->motion_log, now_ms, log_active,
                   log_target_deg, log_actual_deg, log_torque_nm);
  }
#endif
}

void DogController_ServiceBus(DogController *ctrl, uint32_t now_ms)
{
  const MotorDriverOps *ops = ctrl->motor_drv->ops;
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++) {
    if (!SoftTimer_Due(now_ms, ctrl->next_bus_restart_tick[bus])) {
      continue;
    }
    int is_bus_off = 0;
    if (ops->check_bus_off(ctrl->motor_drv, bus, &is_bus_off) != BSP_OK || !is_bus_off) {
      continue;
    }
    ctrl->next_bus_restart_tick[bus] = now_ms + MOTOR_BUS_OFF_RETRY_MS;
    ctrl->bus_off_count++;
    if (ops->restart_bus(ctrl->motor_drv, bus) != BSP_OK) {
      ctrl->bus_restart_error_count++;
    }
  }
}

void DogController_ServiceFaultRecovery(DogController *ctrl, uint32_t now_ms)
{
  const MotorDriverOps *ops = ctrl->motor_drv->ops;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    MotorAxisState *motor = &ctrl->axes[i];
    if (ctrl->drive_zero.axis_number == i + 1U) continue;
    if (ctrl->drive_zero.tx_token != 0U && ctrl->drive_zero.axis_number != 0U &&
        ctrl->axes[ctrl->drive_zero.axis_number - 1U].cfg.bus == motor->cfg.bus) {
      continue;
    }

    uint8_t fresh = (motor->feedback_seen != 0U &&
                     SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS)
                        ? 1U
                        : 0U;
    uint16_t active_faults = motor->feedback_status & MOTOR_FAULT_STATUS_MASK;
    uint8_t has_nonrecoverable =
        ((active_faults & (uint16_t)~MOTOR_CAN_TIMEOUT_FAULT_MASK) != 0U) ? 1U : 0U;

    if (fresh != 0U && has_nonrecoverable != 0U) {
      motor->recovery_enable_pending = 0U;
      continue;
    }

    if (motor->recovery_enable_pending != 0U) {
      if (SoftTimer_Due(now_ms, motor->recovery_enable_tick)) {
        if (ops->enable(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id) == BSP_OK) {
          motor->recovery_enable_pending = 0U;
          motor->fault_recovery_count++;
        } else {
          motor->recovery_enable_tick = now_ms + MOTOR_CONTROL_PERIOD_MS;
        }
      }
      continue;
    }

    if (fresh == 0U || (active_faults & MOTOR_CAN_TIMEOUT_FAULT_MASK) == 0U) {
      continue;
    }
    if (!SoftTimer_Due(now_ms, motor->next_enable_retry_tick)) {
      continue;
    }

    motor->next_enable_retry_tick = now_ms + MOTOR_ENABLE_RETRY_MS;
    if (ops->clear_fault(ctrl->motor_drv, motor->cfg.bus, motor->cfg.id) == BSP_OK) {
      motor->recovery_enable_pending = 1U;
      motor->recovery_enable_tick = now_ms + MOTOR_RECOVERY_ENABLE_DELAY_MS;
    }
  }
}

int DogController_HasFreshFeedback(const DogController *ctrl, uint32_t now_ms)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    const MotorAxisState *m = &ctrl->axes[i];
    if (m->feedback_seen == 0U ||
        SoftTimer_Elapsed(now_ms, m->last_feedback_tick) > MOTOR_FEEDBACK_FRESH_MS ||
        (m->feedback_status & MOTOR_FAULT_STATUS_MASK) != 0U
#if DOGH7_MOTOR1_CALIBRATION
        || (m->feedback_status & 1U) == 0U
#endif
    ) {
      return 0;
    }
  }
  return 1;
}

#if !DOGH7_MOTOR1_CALIBRATION
/* Match one complete pose, never independently choose an offset per axis.
 * Each row is a pair of front/rear knee angles after removing the drive shift.
 * The 285 mm rows include the loaded and unloaded poses seen in the logs. */
static int matches_boot_stance(const DogController *ctrl, float shift)
{
  static const float knee_deg[][2] = {
    {-8.67f, -13.36f},  /* 285/293 mm */
    {-8.67f, -12.00f},  /* 285/293 mm under load */
    {-8.00f,  -8.00f},  /* 285/285 mm */
    {-15.82f, -15.82f}, /* 297/297 mm */
    {-21.03f, -21.03f}  /* 305/305 mm */
  };
  for (size_t pose = 0; pose < sizeof(knee_deg) / sizeof(knee_deg[0]); ++pose) {
    uint8_t i = 0;
    for (; i < MOTOR_COUNT; i += 3U) {
      float angle = (ctrl->axes[i].feedback_position_rad - shift) * MOTOR_RAD_TO_DEG;
      if (!(fabsf(angle - knee_deg[pose][i / 6U]) <= 1.0f)) break;
    }
    if (i == MOTOR_COUNT) return 1;
  }
  return 0;
}

static void check_boot_pose(DogController *ctrl, uint32_t now_ms)
{
  if (ctrl->boot_pose.closed || ctrl->fsm.state == DOG_STATE_INIT) return;
  if (ctrl->fsm.state != DOG_STATE_IDLE || ctrl->fsm.transition_count != 1U ||
      SoftTimer_Elapsed(now_ms, ctrl->fsm.entered_tick_ms) >= KNEE_BOOT_CHECK_MS ||
      ctrl->drive_zero.axis_number != 0U) {
    ctrl->boot_pose.closed = 1U;
    return;
  }
  if (!DogController_HasFreshFeedback(ctrl, now_ms)) {
    ctrl->boot_pose.tracking = 0U;
    return;
  }
  if (SoftTimer_Elapsed(now_ms, ctrl->boot_pose.last_ms) > MOTOR_FEEDBACK_FRESH_MS) {
    ctrl->boot_pose.tracking = 0U;
  }
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    const MotorAxisState *m = &ctrl->axes[i];
    if (!(m->feedback_status & 1U) || DogController_TorqueOutsideLimit(m) ||
        fabsf(m->feedback_velocity_rad_s) > MOTOR_ZERO_STATIONARY_RAD_S) {
      ctrl->boot_pose.tracking = 0U;
      return;
    }
  }

  const float shift = KNEE_BOOT_SHIFT_DEG * MOTOR_DEG_TO_RAD;
  if (!matches_boot_stance(ctrl, shift)) {
    ctrl->boot_pose.closed = 1U;
    return;
  }
  for (uint8_t i = 0; i < MOTOR_COUNT; i += 3U) {
    const MotorAxisState *knee = &ctrl->axes[i];
    float thigh = ctrl->axes[i + 1U].feedback_position_rad * MOTOR_RAD_TO_DEG;
    float roll = ctrl->axes[i + 2U].feedback_position_rad * MOTOR_RAD_TO_DEG;
    if (knee->position_zero_rad != 0.0f ||
        !(thigh >= -40.0f && thigh <= -28.0f && fabsf(roll) <= 5.0f)) {
      ctrl->boot_pose.closed = 1U;
      return;
    }
    if (fabsf(knee->feedback_position_rad - ctrl->boot_pose.knee_rad[i / 3U]) >
        MOTOR_ZERO_STATIONARY_DRIFT_RAD) {
      ctrl->boot_pose.tracking = 0U;
    }
  }
  ctrl->boot_pose.last_ms = now_ms;
  if (!ctrl->boot_pose.tracking) {
    for (uint8_t i = 0; i < MOTOR_COUNT; i += 3U) {
      ctrl->boot_pose.knee_rad[i / 3U] = ctrl->axes[i].feedback_position_rad;
    }
    ctrl->boot_pose.since_ms = now_ms;
    ctrl->boot_pose.tracking = 1U;
    return;
  }
  if (SoftTimer_Elapsed(now_ms, ctrl->boot_pose.since_ms) < MOTOR_ZERO_STATIONARY_MS) return;

  /* Feedback subtracts this RAM offset, MIT packing adds it back. No drive
   * zero write, no state transition, and no change to the native hold point. */
  ctrl->boot_pose.closed = 1U;
  for (uint8_t i = 0; i < MOTOR_COUNT; i += 3U) {
    MotorAxisState *m = &ctrl->axes[i];
    m->position_zero_rad = shift;
    m->feedback_position_rad -= shift;
    m->command_position_rad = m->target_position_rad = m->feedback_position_rad;
    m->target_position_deg = m->feedback_position_rad * MOTOR_RAD_TO_DEG;
    m->zero_stationary = 0U;
  }
}
#endif

void DogController_HoldPosition(DogController *ctrl, uint32_t now_ms)
{
#if DOGH7_MOTOR1_CALIBRATION
  if (MotorHoming_Active(&ctrl->motor1_home) || ctrl->motor1_home.state == HOME_DONE) {
    if (MotorHoming_Active(&ctrl->motor1_home)) {
      MotorHoming_Cancel(&ctrl->motor1_home, HOME_CANCELLED);
    }
    stop_homing_output(ctrl, now_ms, "HOLD_CANCEL_HOME");
    return;
  }
#endif

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    MotorAxisState *motor = &ctrl->axes[i];
    float hold = motor->command_position_rad;
    if (motor->feedback_seen != 0U &&
        SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS) {
      hold = motor->feedback_position_rad;
      if (DogController_PositionOutsideLimits(motor)) {
        motor->control_output_suspended = 1U;
      }
    }
    if (!motor->control_output_suspended) {
      hold = clamp_f(hold,
                     motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD - MOTOR_POSITION_MARGIN_RAD,
                     motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD + MOTOR_POSITION_MARGIN_RAD);
    }
    motor->velocity_mode            = 0U;
    motor->position_speed_mode      = 0U;
    motor->raw_velocity_mode        = 0U;
    motor->velocity_command_rad_s   = 0.0f;
    motor->raw_motor_velocity_rad_s = 0.0f;
    motor->target_position_rad      = hold;
    motor->command_position_rad     = hold;
    motor->target_position_deg      = hold * MOTOR_RAD_TO_DEG;
    DogController_ResetPositionReference(motor);
    motor->zero_stationary = 0U;
  }

  if (ctrl->fsm.state == DOG_STATE_RUNNING) {
    DogFsm_Transition(&ctrl->fsm, DOG_STATE_STANDING, now_ms, "HOLD_POSITION");
  }

#if !DOGH7_MOTOR1_CALIBRATION
  MotionLog_Freeze(&ctrl->motion_log);
  ctrl->motion_log_tx.mode = MOTION_LOG_TX_NONE;
#else
  ctrl->motor1_stationary = 0U;
#endif
}

static int check_motion_position_limits(DogController *ctrl)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    if (DogController_PositionOutsideLimits(&ctrl->axes[i])) {
      char error[] = "ERR POS_LIMIT A\r\n";
      error[14] = ctrl->axes[i].cfg.axis_label;
      DogTelemetry_SendText(ctrl, error);
      return 0;
    }
  }
  return 1;
}

static int check_active_motion_position_limits(DogController *ctrl)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    if (ctrl->axes[i].control_output_suspended != 0U || ctrl->axes[i].raw_velocity_mode != 0U) {
      continue;
    }
    if (DogController_PositionOutsideLimits(&ctrl->axes[i])) {
      char error[] = "ERR POS_LIMIT A\r\n";
      error[14] = ctrl->axes[i].cfg.axis_label;
      DogTelemetry_SendText(ctrl, error);
      return 0;
    }
  }
  return 1;
}

#if DOGH7_MOTOR1_CALIBRATION
static int commit_software_zero(DogController *ctrl, float relative_zero, uint32_t now_ms)
{
  MotorAxisState *motor = &ctrl->axes[0];
  float new_zero = motor->position_zero_rad + relative_zero;
  float scale = motor->cfg.gear_ratio * motor->cfg.direction;
  float lower_native = (new_zero + motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD) * scale;
  float upper_native = (new_zero + motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD) * scale;
  if (!isfinite(new_zero) || fminf(lower_native, upper_native) < motor->cfg.range->theta_min ||
      fmaxf(lower_native, upper_native) > motor->cfg.range->theta_max) {
    return 0;
  }
  motor->position_zero_rad        = new_zero;
  ctrl->motor1_home               = (MotorHoming){0};
  motor->feedback_position_rad   -= relative_zero;
  motor->command_position_rad     = 0.0f;
  motor->target_position_rad      = 0.0f;
  motor->target_position_deg      = 0.0f;
  motor->velocity_mode            = 0U;
  motor->velocity_command_rad_s   = 0.0f;
  motor->control_output_suspended = 0U;
  DogController_ResetPositionReference(motor);
  DogFsm_Transition(&ctrl->fsm, DOG_STATE_STANDING, now_ms, "SW_ZERO_COMMIT");
  return 1;
}

static void start_homing(DogController *ctrl, const MotorCommand *command, uint32_t now_ms)
{
  MotorAxisState *motor = &ctrl->axes[0];
  MotorHomingSample sample = homing_sample(ctrl, now_ms);
  if (sample.healthy && !check_motion_position_limits(ctrl)) return;
  MotorHomingConfig config = {
    command->home_contact_nm, command->home_abort_nm,
    command->speeds_rad_s[0], command->home_travel_deg * MOTOR_DEG_TO_RAD
  };
  float scale = motor->cfg.gear_ratio * motor->cfg.direction;
  float lower = (sample.position_rad - config.travel_rad + motor->position_zero_rad) * scale;
  float upper = (sample.position_rad + motor->position_zero_rad) * scale;
  if (fminf(lower, upper) < motor->cfg.range->theta_min ||
      fmaxf(lower, upper) > motor->cfg.range->theta_max) {
    stop_homing_output(ctrl, now_ms, "HOME_RANGE_ERR");
    DogTelemetry_SendText(ctrl, "ERR HOME RANGE\r\n");
    return;
  }
  if (!MotorHoming_Start(&ctrl->motor1_home, &config, &sample, now_ms)) {
    stop_homing_output(ctrl, now_ms, "HOME_START_ERR");
    char error[64];
    int n = snprintf(error, sizeof(error), "ERR HOME %s\r\n",
                     MotorHoming_ErrorName(ctrl->motor1_home.error));
    if (n > 0 && (size_t)n < sizeof(error)) DogTelemetry_SendText(ctrl, error);
    DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
    return;
  }
  motor->command_position_rad     = sample.position_rad;
  motor->target_position_rad      = sample.position_rad;
  motor->target_position_deg      = sample.position_rad * MOTOR_RAD_TO_DEG;
  motor->velocity_mode            = 0U;
  motor->velocity_command_rad_s   = 0.0f;
  motor->command_velocity_rad_s   = 0.0f;
  motor->zero_stationary          = 0U;
  ctrl->motor1_stationary         = 0U;
  motor->control_output_suspended = 0U;
  ctrl->motor1_torque_peak_nm     = fabsf(sample.torque_nm);
  ctrl->motor1_control_max_gap_ms = 0U;
  DogFsm_Transition(&ctrl->fsm, DOG_STATE_RUNNING, now_ms, "HOME_START");
  DogTelemetry_SendText(ctrl, "OK HOME A START\r\n");
  DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
}
#endif

static void start_drive_zero(DogController *ctrl, uint8_t axis, uint32_t now_ms)
{
  if (axis >= MOTOR_COUNT) {
    DogTelemetry_SendText(ctrl, "ERR ZERO_AXIS\r\n");
    return;
  }
  MotorAxisState *motor = &ctrl->axes[axis];
  if (!motor->feedback_seen ||
      SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) > MOTOR_FEEDBACK_FRESH_MS ||
      (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) != 0U) {
    DogTelemetry_SendText(ctrl, "ERR FEEDBACK\r\n");
    return;
  }
  if (DogFsm_IsMotionActive(&ctrl->fsm) || !motor->zero_stationary ||
      SoftTimer_Elapsed(now_ms, motor->zero_stationary_since) < MOTOR_ZERO_STATIONARY_MS) {
    DogTelemetry_SendText(ctrl, "ERR ZERO_MOVING\r\n");
    return;
  }

  uint32_t token = 0U;
  if (ctrl->motor_drv->ops->set_zero_start(ctrl->motor_drv, motor->cfg.bus,
                                           motor->cfg.id, &token) != BSP_OK) {
    DogTelemetry_SendText(ctrl, "ERR ZERO_TX\r\n");
    return;
  }

  motor->control_output_suspended = 1U;
  ctrl->drive_zero.axis_number     = (uint8_t)(axis + 1U);
  ctrl->drive_zero.tx_token        = token;
  ctrl->drive_zero.phase_tick      = now_ms;
  ctrl->drive_zero.abort_requested = 0U;
}

static void service_drive_zero(DogController *ctrl, uint32_t now_ms)
{
  if (ctrl->drive_zero.axis_number == 0U) return;

  uint8_t axis = (uint8_t)(ctrl->drive_zero.axis_number - 1U);
  MotorAxisState *motor = &ctrl->axes[axis];
  uint32_t elapsed = SoftTimer_Elapsed(now_ms, ctrl->drive_zero.phase_tick);
  uint32_t token = ctrl->drive_zero.tx_token;

  if (token != 0U) {
    int pending = 0, tx_ok = 0;
    int should_abort = (elapsed >= MOTOR_ZERO_TX_TIMEOUT_MS && !ctrl->drive_zero.abort_requested);
    (void)ctrl->motor_drv->ops->set_zero_poll(ctrl->motor_drv, motor->cfg.bus, token,
                                              should_abort, &pending, &tx_ok);
    if (pending) {
      if (should_abort) {
        ctrl->drive_zero.abort_requested = 1U;
      }
      return;
    }
    ctrl->drive_zero.tx_token = 0U;
    if (!tx_ok) {
      ctrl->drive_zero.axis_number = 0U;
      DogTelemetry_SendText(ctrl, "ERR ZERO_TX\r\n");
      return;
    }

    motor->position_zero_rad        = 0.0f;
    motor->feedback_seen            = 0U;
    motor->zero_stationary          = 0U;
    motor->velocity_mode            = 0U;
    motor->position_speed_mode      = 0U;
    motor->raw_velocity_mode        = 0U;
    motor->velocity_command_rad_s   = 0.0f;
    motor->raw_motor_velocity_rad_s = 0.0f;
    motor->target_position_deg      = motor->cfg.drive_zero_angle_deg;
    motor->target_position_rad      = motor->cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
    motor->command_position_rad     = motor->target_position_rad;
    DogController_ResetPositionReference(motor);
#if DOGH7_MOTOR1_CALIBRATION
    ctrl->motor1_home = (MotorHoming){0};
    ctrl->motor1_stationary = 0U;
#endif
    ctrl->drive_zero.phase_tick = now_ms;
    return;
  }

  if (elapsed >= MOTOR_ZERO_FLASH_MS && motor->feedback_seen != 0U &&
      SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
      (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U &&
      fabsf(motor->feedback_position_rad - motor->cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD) <= MOTOR_ZERO_VERIFY_RAD &&
      fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S) {
    char result[] = "OK ZERO A FLASH\r\n";
    result[8] = motor->cfg.axis_label;
    ctrl->drive_zero.axis_number = 0U;
    DogTelemetry_SendText(ctrl, result);
  } else if (elapsed >= MOTOR_ZERO_VERIFY_TIMEOUT_MS) {
    ctrl->drive_zero.axis_number = 0U;
    DogTelemetry_SendText(ctrl, "ERR ZERO_VERIFY\r\n");
  }
}

void DogController_ApplyCommand(DogController *ctrl, const MotorCommand *command, uint32_t now_ms)
{
  if (command->kind == MOTOR_COMMAND_QUERY) {
#if !DOGH7_MOTOR1_CALIBRATION
    for (uint8_t i = 0; i < MOTOR_COUNT; i += 3U) {
      if (ctrl->axes[i].position_zero_rad == 0.0f) continue;
      char line[64], offset[24];
      Telemetry_FormatFloat(offset, sizeof(offset), ctrl->axes[i].position_zero_rad * MOTOR_RAD_TO_DEG, 2U);
      snprintf(line, sizeof(line), "KNEE_BOOT %c subtract=%s deg RAM\r\n", ctrl->axes[i].cfg.axis_label, offset);
      DogTelemetry_SendText(ctrl, line);
    }
#endif
    DogTelemetry_ReportFeedback(ctrl, now_ms);
#if DOGH7_MOTOR1_CALIBRATION
    DogTelemetry_ReportCalibrationCanStatus(ctrl);
#endif
    return;
  }

#if !DOGH7_MOTOR1_CALIBRATION
  if (command->kind == MOTOR_COMMAND_LOG_SUMMARY) {
    DogTelemetry_StartMotionLogTx(ctrl, MOTION_LOG_TX_SUMMARY, MOTOR_COMMAND_LOG_ALL_AXES);
    DogTelemetry_ServiceMotionLogTx(ctrl);
    return;
  }
  if (command->kind == MOTOR_COMMAND_LOG_DUMP) {
    uint8_t mode = (command->axis == MOTOR_COMMAND_LOG_ALL_AXES)
                       ? MOTION_LOG_TX_DUMP_ALL
                       : MOTION_LOG_TX_DUMP_AXIS;
    DogTelemetry_StartMotionLogTx(ctrl, mode, command->axis);
    DogTelemetry_ServiceMotionLogTx(ctrl);
    return;
  }
  if (command->kind == MOTOR_COMMAND_LOG_CLEAR) {
    ctrl->motion_log_tx.mode = MOTION_LOG_TX_NONE;
    MotionLog_Clear(&ctrl->motion_log);
    DogTelemetry_SendText(ctrl, "OK LOG CLEAR\r\n");
    return;
  }
#else
  if (command->kind == MOTOR_COMMAND_LOG_SUMMARY ||
      command->kind == MOTOR_COMMAND_LOG_DUMP ||
      command->kind == MOTOR_COMMAND_LOG_CLEAR) {
    DogTelemetry_SendText(ctrl, "ERR FORMAT\r\n");
    return;
  }
#endif

  if (command->kind == MOTOR_COMMAND_STOP) {
#if !DOGH7_MOTOR1_CALIBRATION
    int was_torque_latched = DogFsm_IsTorqueLatched(&ctrl->fsm);
    clear_torque_protection(ctrl);
    if (was_torque_latched) {
      DogFsm_Transition(&ctrl->fsm, DOG_STATE_IDLE, now_ms, "SZ_CLEAR_TORQUE");
    }
#endif
    DogController_HoldPosition(ctrl, now_ms);
    DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
    return;
  }

  if (!DogFsm_IsReady(&ctrl->fsm)) {
    DogTelemetry_SendText(ctrl, "ERR NOT_READY\r\n");
    return;
  }
  if (ctrl->drive_zero.axis_number != 0U) {
    DogTelemetry_SendText(ctrl, "ERR ZERO_BUSY\r\n");
    return;
  }
  if (command->kind == MOTOR_COMMAND_SET_DRIVE_ZERO) {
    start_drive_zero(ctrl, command->axis, now_ms);
    return;
  }

#if DOGH7_MOTOR1_CALIBRATION
  if (MotorHoming_Active(&ctrl->motor1_home)) {
    DogTelemetry_SendText(ctrl, "ERR HOME BUSY\r\n");
    return;
  }
  if (command->kind == MOTOR_COMMAND_HOME) {
    start_homing(ctrl, command, now_ms);
    return;
  }
  if (command->kind == MOTOR_COMMAND_SET_ZERO) {
    MotorAxisState *motor = &ctrl->axes[0];
    if (!DogController_HasFreshFeedback(ctrl, now_ms) || (motor->feedback_status & 1U) == 0U) {
      DogTelemetry_SendText(ctrl, "ERR FEEDBACK\r\n");
      return;
    }
    if (DogFsm_IsMotionActive(&ctrl->fsm) || !ctrl->motor1_stationary ||
        SoftTimer_Elapsed(now_ms, ctrl->motor1_stationary_since) < MOTOR_ZERO_STATIONARY_MS ||
        fabsf(motor->feedback_velocity_rad_s) > 0.01f) {
      DogTelemetry_SendText(ctrl, "ERR ZERO_MOVING\r\n");
      return;
    }
    if (!commit_software_zero(ctrl, motor->feedback_position_rad, now_ms)) {
      DogTelemetry_SendText(ctrl, "ERR RANGE\r\n");
      return;
    }
    DogTelemetry_SendText(ctrl, "OK ZERO A RAM_ONLY\r\n");
    DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
    return;
  }
#endif

  if (command->kind == MOTOR_COMMAND_SINGLE_VELOCITY) {
    uint8_t axis = command->axis;
    if (axis >= MOTOR_COUNT) {
      DogTelemetry_SendText(ctrl, "ERR RANGE\r\n");
      return;
    }
    MotorAxisState *target = &ctrl->axes[axis];
    float cmd_motor_vel = command->values[axis];
    if (!(cmd_motor_vel >= -MOTOR_VELOCITY_LIMIT_RAD_S &&
          cmd_motor_vel <= MOTOR_VELOCITY_LIMIT_RAD_S)) {
      DogTelemetry_SendText(ctrl, "ERR RANGE\r\n");
      return;
    }
    if (!DogController_HasFreshFeedback(ctrl, now_ms)) {
      DogTelemetry_SendText(ctrl, "ERR FEEDBACK\r\n");
      return;
    }
#if !DOGH7_MOTOR1_CALIBRATION
    if (DogFsm_IsTorqueLatched(&ctrl->fsm)) {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = (ctrl->torque_trip_axis != '\0') ? ctrl->torque_trip_axis : 'A';
      DogTelemetry_SendText(ctrl, error);
      return;
    }
    if (DogController_TorqueOutsideLimit(target)) {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = target->cfg.axis_label;
      DogTelemetry_SendText(ctrl, error);
      return;
    }
#else
    ctrl->motor1_home = (MotorHoming){0};
#endif

    int control_was_active = DogFsm_IsControlActive(&ctrl->fsm);
    int motion_was_active  = DogFsm_IsMotionActive(&ctrl->fsm);
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      MotorAxisState *motor = &ctrl->axes[i];
      if (i == axis) continue;
      if (!control_was_active || motor->raw_velocity_mode != 0U) {
        motor->control_output_suspended = 1U;
      } else if (motor->control_output_suspended == 0U) {
        float other_lower = motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD;
        float other_upper = motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD;
        float hold = clamp_f(motor->feedback_position_rad,
                             other_lower - MOTOR_POSITION_MARGIN_RAD,
                             other_upper + MOTOR_POSITION_MARGIN_RAD);
        motor->command_position_rad = hold;
        motor->target_position_rad  = hold;
        motor->target_position_deg  = hold * MOTOR_RAD_TO_DEG;
      }
      motor->velocity_mode            = 0U;
      motor->position_speed_mode      = 0U;
      motor->raw_velocity_mode        = 0U;
      motor->velocity_command_rad_s   = 0.0f;
      motor->raw_motor_velocity_rad_s = 0.0f;
      DogController_ResetPositionReference(motor);
      motor->zero_stationary = 0U;
    }

    if (!motion_was_active || target->control_output_suspended != 0U ||
        target->raw_velocity_mode == 0U) {
      float raw_pos = (target->feedback_position_rad + target->position_zero_rad -
                       target->cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD) *
                      target->cfg.gear_ratio * target->cfg.direction;
      target->raw_motor_position_rad = clamp_f(raw_pos,
                                               target->cfg.range->theta_min,
                                               target->cfg.range->theta_max);
    }
    target->control_output_suspended = 0U;
    target->velocity_mode            = 0U;
    target->position_speed_mode      = 0U;
    target->raw_velocity_mode        = 1U;
    target->velocity_command_rad_s   = 0.0f;
    DogController_ResetPositionReference(target);
    target->raw_motor_velocity_rad_s = cmd_motor_vel * MOTOR_NATIVE_CW_SIGN;
#if DOGH7_MOTOR1_CALIBRATION
    ctrl->motor1_torque_peak_nm     = fabsf(ctrl->axes[0].feedback_torque_nm);
    ctrl->motor1_control_max_gap_ms = 0U;
#endif
    DogFsm_Transition(&ctrl->fsm, DOG_STATE_RUNNING, now_ms, "CMD_SINGLE_VEL");
    DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
    return;
  }

  const float *values = command->values;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    float min_value, max_value;
    if (command->kind == MOTOR_COMMAND_POSITION) {
      min_value = ctrl->axes[i].cfg.position_min_deg;
      max_value = ctrl->axes[i].cfg.position_max_deg;
    } else {
      max_value = MOTOR_VELOCITY_LIMIT_RAD_S / ctrl->axes[i].cfg.gear_ratio;
      min_value = -max_value;
    }
    if (!(values[i] >= min_value && values[i] <= max_value) ||
        (command->kind == MOTOR_COMMAND_POSITION && command->has_speed != 0U &&
         !(command->speeds_rad_s[i] > 0.0f &&
           command->speeds_rad_s[i] <= MOTOR_VELOCITY_LIMIT_RAD_S / ctrl->axes[i].cfg.gear_ratio))) {
      DogTelemetry_SendText(ctrl, "ERR RANGE\r\n");
      return;
    }
  }

  if (!DogController_HasFreshFeedback(ctrl, now_ms)) {
    DogTelemetry_SendText(ctrl, "ERR FEEDBACK\r\n");
    return;
  }
  if (!check_motion_position_limits(ctrl)) return;

#if !DOGH7_MOTOR1_CALIBRATION
  if (DogFsm_IsTorqueLatched(&ctrl->fsm)) {
    char error[] = "ERR TORQUE A\r\n";
    error[11] = (ctrl->torque_trip_axis != '\0') ? ctrl->torque_trip_axis : 'A';
    DogTelemetry_SendText(ctrl, error);
    return;
  }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    if (DogController_TorqueOutsideLimit(&ctrl->axes[i])) {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = ctrl->axes[i].cfg.axis_label;
      DogTelemetry_SendText(ctrl, error);
      return;
    }
  }
#else
  ctrl->motor1_home = (MotorHoming){0};
#endif

  int motion_was_active = DogFsm_IsMotionActive(&ctrl->fsm);
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    MotorAxisState *motor = &ctrl->axes[i];
    float lower = motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD;
    float upper = motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD;
    float actual = motor->feedback_position_rad;
    uint8_t next_velocity_mode = (command->kind == MOTOR_COMMAND_VELOCITY) ? 1U : 0U;
    uint8_t next_pos_speed_mode =
        (command->kind == MOTOR_COMMAND_POSITION && command->has_speed != 0U) ? 1U : 0U;
    int entered_margin = (actual < lower && motor->command_position_rad >= lower) ||
                         (actual > upper && motor->command_position_rad <= upper);

    if (!motion_was_active || entered_margin ||
        motor->velocity_mode != next_velocity_mode ||
        (next_velocity_mode == 0U && motor->position_speed_mode != next_pos_speed_mode)) {
      float position = clamp_f(actual,
                               lower - MOTOR_POSITION_MARGIN_RAD,
                               upper + MOTOR_POSITION_MARGIN_RAD);
      motor->command_position_rad = position;
      motor->target_position_rad  = position;
      motor->target_position_deg  = position * MOTOR_RAD_TO_DEG;
      DogController_ResetPositionReference(motor);
    }

    motor->control_output_suspended = 0U;
    motor->raw_velocity_mode        = 0U;
    motor->raw_motor_velocity_rad_s = 0.0f;
    motor->velocity_mode            = next_velocity_mode;
    motor->position_speed_mode      = next_pos_speed_mode;
    motor->velocity_command_rad_s   = motor->velocity_mode ? values[i] : 0.0f;
    if (motor->velocity_mode == 0U) {
      motor->target_position_deg = values[i];
      motor->target_position_rad = values[i] * MOTOR_DEG_TO_RAD;
      if (motor->position_speed_mode != 0U) {
        motor->position_speed_rad_s = command->speeds_rad_s[i];
      } else {
        motor->command_position_rad   = motor->target_position_rad;
        motor->command_velocity_rad_s = 0.0f;
      }
    }
  }

#if DOGH7_MOTOR1_CALIBRATION
  ctrl->motor1_torque_peak_nm     = fabsf(ctrl->axes[0].feedback_torque_nm);
  ctrl->motor1_control_max_gap_ms = 0U;
#else
  ctrl->motion_log_tx.mode = MOTION_LOG_TX_NONE;
#endif
  DogFsm_Transition(&ctrl->fsm, DOG_STATE_RUNNING, now_ms,
                    (command->kind == MOTOR_COMMAND_POSITION) ? "CMD_POSITION" : "CMD_VELOCITY");
  DogTelemetry_ReportCommandFeedback(ctrl, now_ms);
}

void DogController_ServiceHost(DogController *ctrl, uint32_t now_ms)
{
  if (ctrl->imu_dev != NULL && ctrl->imu_dev->ops != NULL && ctrl->imu_dev->ops->process != NULL) {
    ctrl->imu_dev->ops->process(ctrl->imu_dev);
  }
  comm_service(ctrl);
  int connected = comm_connected(ctrl);
  DogTelemetry_TofService(ctrl, now_ms, connected);

  if (ctrl->comm_session != comm_session(ctrl) || (ctrl->comm_connected != 0U && !connected)) {
#if !DOGH7_MOTOR1_CALIBRATION
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
      ctrl->axes[i].speed_warn_active = 0U;
      ctrl->axes[i].speed_warn_pending_rad_s = 0.0f;
    }
    if (!DogFsm_IsTorqueDamping(&ctrl->fsm)) {
      int was_estop = (ctrl->fsm.state == DOG_STATE_ESTOP);
      clear_torque_protection(ctrl);
      if (was_estop) {
        DogFsm_Transition(&ctrl->fsm, DOG_STATE_IDLE, now_ms, "COMM_RESET_CLEAR_ESTOP");
      }
    }
#endif
    DogController_HoldPosition(ctrl, now_ms);
    MotorCommand_Reset(&ctrl->cmd_parser);
    comm_discard_input(ctrl);
    ctrl->comm_session = comm_session(ctrl);
  }
  ctrl->comm_connected = (uint8_t)connected;

#if !DOGH7_MOTOR1_CALIBRATION
  if (ctrl->torque_report_pending != 0U) {
    ctrl->torque_report_pending = 0U;
    if (connected) {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = (ctrl->torque_trip_axis != '\0') ? ctrl->torque_trip_axis : 'A';
      DogTelemetry_SendText(ctrl, error);
    }
  }
#endif

  service_drive_zero(ctrl, now_ms);
#if !DOGH7_MOTOR1_CALIBRATION
  check_boot_pose(ctrl, now_ms);
#endif

  if (DogFsm_IsMotionActive(&ctrl->fsm)) {
    if (!connected || !DogController_HasFreshFeedback(ctrl, now_ms)) {
#if DOGH7_MOTOR1_CALIBRATION
      if (MotorHoming_Active(&ctrl->motor1_home)) {
        MotorHoming_Cancel(&ctrl->motor1_home, HOME_FEEDBACK);
        stop_homing_output(ctrl, now_ms, "HOME_FEEDBACK_LOSS");
        if (connected) DogTelemetry_ReportHomingStatus(ctrl);
      } else
#endif
      {
        DogController_HoldPosition(ctrl, now_ms);
      }
      if (connected) DogTelemetry_SendText(ctrl, "ERR FEEDBACK\r\n");
    }
#if DOGH7_MOTOR1_CALIBRATION
    else if (!MotorHoming_Active(&ctrl->motor1_home) && !check_active_motion_position_limits(ctrl))
#else
    else if (!check_active_motion_position_limits(ctrl))
#endif
    {
      DogController_HoldPosition(ctrl, now_ms);
    }
  }

  if (!connected) return;

#if !DOGH7_MOTOR1_CALIBRATION
  if (ctrl->motion_log_tx.mode != MOTION_LOG_TX_NONE) {
    DogTelemetry_ServiceMotionLogTx(ctrl);
  } else
#endif
  if (SoftTimer_Due(now_ms, ctrl->next_feedback_tick)) {
#if DOGH7_MOTOR1_CALIBRATION
    DogTelemetry_ReportTorque(ctrl, now_ms);
#else
    DogTelemetry_ReportFeedback(ctrl, now_ms);
#endif
    ctrl->next_feedback_tick = now_ms + MOTOR_USB_FEEDBACK_PERIOD_MS;
  }

  if ((ctrl->cmd_parser.length != 0U || ctrl->cmd_parser.discard != 0U) &&
      SoftTimer_Elapsed(now_ms, ctrl->comm_last_byte_tick) >= MOTOR_USB_FRAME_TIMEOUT_MS) {
    if (ctrl->cmd_parser.discard != 0U || ctrl->cmd_parser.length != 1U ||
        ctrl->cmd_parser.data[0] != 'Z') {
      DogTelemetry_SendText(ctrl, "ERR FRAME_TIMEOUT\r\n");
    }
    MotorCommand_Reset(&ctrl->cmd_parser);
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    MotorAxisState *motor = &ctrl->axes[i];
    if (!DogFsm_IsMotionActive(&ctrl->fsm) && motor->feedback_seen != 0U &&
        SoftTimer_Elapsed(now_ms, motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
        (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U &&
        fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S) {
      if (!motor->zero_stationary ||
          SoftTimer_Elapsed(motor->last_feedback_tick, motor->zero_last_feedback_tick) > MOTOR_FEEDBACK_FRESH_MS ||
          fabsf(motor->feedback_position_rad - motor->zero_stationary_position_rad) > MOTOR_ZERO_STATIONARY_DRIFT_RAD) {
        motor->zero_stationary              = 1U;
        motor->zero_stationary_since        = now_ms;
        motor->zero_stationary_position_rad = motor->feedback_position_rad;
      }
      motor->zero_last_feedback_tick = motor->last_feedback_tick;
    } else {
      motor->zero_stationary = 0U;
    }
  }

#if DOGH7_MOTOR1_CALIBRATION
  if (!DogFsm_IsMotionActive(&ctrl->fsm) && DogController_HasFreshFeedback(ctrl, now_ms) &&
      fabsf(ctrl->axes[0].feedback_velocity_rad_s) <= 0.01f) {
    if (!ctrl->motor1_stationary) {
      ctrl->motor1_stationary       = 1U;
      ctrl->motor1_stationary_since = now_ms;
    }
  } else {
    ctrl->motor1_stationary = 0U;
  }
#endif

  uint8_t data[256];
  uint32_t session = 0U;
  uint32_t length = comm_read(ctrl, data, sizeof(data), &session);
  if (session != ctrl->comm_session) return;

  if (length == 0U && ctrl->cmd_parser.length >= sizeof("ZEROA") - 1U &&
      ctrl->cmd_parser.data[0] == 'Z' &&
      SoftTimer_Elapsed(now_ms, ctrl->comm_last_byte_tick) >= MOTOR_USB_ZERO_IDLE_MS) {
    data[0] = '\n';
    length = 1U;
  }

  for (uint32_t i = 0U; i < length; i++) {
    MotorCommand command;
    MotorParseResult result = MotorCommand_Feed(&ctrl->cmd_parser, data[i], &command);
    ctrl->comm_last_byte_tick = now_ms;
    if (session != comm_session(ctrl) || !comm_connected(ctrl)) break;
    if (result == MOTOR_PARSE_READY) {
      DogController_ApplyCommand(ctrl, &command, now_ms);
    } else if (result == MOTOR_PARSE_ERROR) {
      DogTelemetry_SendText(ctrl, "ERR FORMAT\r\n");
    }
  }
}

void DogController_StepMainLoop(DogController *ctrl)
{
  DogController_DrainFeedback(ctrl);
  uint32_t now = get_tick(ctrl);
  DogController_ServiceBus(ctrl, now);
  DogController_ServiceFaultRecovery(ctrl, now);
  now = get_tick(ctrl);
  DogController_ServiceHost(ctrl, now);

  if (SoftTimer_Due(now, ctrl->next_control_tick)) {
    DogController_RunControlCycle(ctrl, now);
    ctrl->next_control_tick += MOTOR_CONTROL_PERIOD_MS;
    if (SoftTimer_Due(now, ctrl->next_control_tick)) {
      ctrl->next_control_tick = now + MOTOR_CONTROL_PERIOD_MS;
      ctrl->deadline_miss_count++;
    }
  }
  wait_irq(ctrl);
}
