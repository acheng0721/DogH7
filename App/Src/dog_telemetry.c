//用于实现狗的遥测功能，包括发送文本消息、报告电机反馈状态、报告IMU数据以及处理运动日志的传输等功能。
#include "dog_telemetry.h"
#include "soft_timer.h"
#include "telemetry_fmt.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static int comm_is_connected(const DogController *ctrl)
{
  if (ctrl == NULL || ctrl->comm == NULL || ctrl->comm->ops == NULL ||
      ctrl->comm->ops->connected == NULL) {
    return 0;
  }
  return ctrl->comm->ops->connected(ctrl->comm->ctx);
}

static int comm_send_bytes(const DogController *ctrl, const char *data, uint32_t length)
{
  if (ctrl == NULL || ctrl->comm == NULL || ctrl->comm->ops == NULL ||
      ctrl->comm->ops->send == NULL) {
    return 0;
  }
  return ctrl->comm->ops->send(ctrl->comm->ctx, data, length);
}

void DogTelemetry_SendText(DogController *ctrl, const char *message)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)ctrl;
  (void)message;
  return;
#else
  if (message == NULL) return;
  (void)comm_send_bytes(ctrl, message, (uint32_t)strlen(message));
#endif
}

#if DOGH7_MOTOR1_CALIBRATION
void DogTelemetry_ReportHomingStatus(DogController *ctrl)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)ctrl;
  return;
#else
  if (!comm_is_connected(ctrl)) return;
  char home_status[256], detail[192] = "";
  if (ctrl->motor1_home.error == HOME_CONFIG) {
    const MotorHomingConfig *config = &ctrl->motor1_home.config;
    if (isfinite(config->contact_nm) && isfinite(config->speed_rad_s) &&
        isfinite(config->travel_rad) && isfinite(config->abort_nm)) {
      char threshold[24], speed[24], travel[24], abort_str[24];
      Telemetry_FormatFloat(threshold, sizeof(threshold), config->contact_nm, 3U);
      Telemetry_FormatFloat(speed, sizeof(speed), config->speed_rad_s, 3U);
      Telemetry_FormatFloat(travel, sizeof(travel), config->travel_rad * MOTOR_RAD_TO_DEG, 2U);
      Telemetry_FormatFloat(abort_str, sizeof(abort_str), config->abort_nm, 3U);
      (void)snprintf(detail, sizeof(detail),
                     " | T=%s V=%s D=%s M=%s | V_allowed=0.005..0.300 rad/s | D_allowed=(5,90] deg",
                     threshold, speed, travel, abort_str);
    }
  } else if (ctrl->motor1_home.error == HOME_TIMEOUT) {
    const MotorAxisState *motor = &ctrl->axes[0];
    char speed[24], torque[24];
    Telemetry_FormatFloat(speed, sizeof(speed), motor->feedback_velocity_rad_s, 3U);
    Telemetry_FormatFloat(torque, sizeof(torque), motor->feedback_torque_nm, 3U);
    (void)snprintf(detail, sizeof(detail), " | phase=%s | speed=%s rad/s | torque_motor=%s Nm",
                   MotorHoming_StateName(ctrl->motor1_home.failed_state), speed, torque);
  } else if (ctrl->motor1_home.error == HOME_OVER_TORQUE) {
    char torque[24];
    Telemetry_FormatFloat(torque, sizeof(torque), ctrl->motor1_home.abort_torque_nm, 3U);
    (void)snprintf(detail, sizeof(detail), " | trip_torque_motor=%s Nm | phase=%s",
                   torque, MotorHoming_StateName(ctrl->motor1_home.failed_state));
  } else if (ctrl->motor1_home.state == HOME_DONE) {
    char contact[24], torque[24];
    Telemetry_FormatFloat(contact, sizeof(contact), ctrl->motor1_home.contact_rad * MOTOR_RAD_TO_DEG, 2U);
    Telemetry_FormatFloat(torque, sizeof(torque), ctrl->motor1_home.contact_torque_nm, 3U);
    (void)snprintf(detail, sizeof(detail), " | contact=%s deg | contact_torque_motor=%s Nm",
                   contact, torque);
  }
  int home_length = snprintf(home_status, sizeof(home_status), "HOME A %s | reason=%s%s\r\n",
                             MotorHoming_StateName(ctrl->motor1_home.state),
                             MotorHoming_ErrorName(ctrl->motor1_home.error), detail);
  if (home_length > 0 && (size_t)home_length < sizeof(home_status)) {
    (void)comm_send_bytes(ctrl, home_status, (uint32_t)home_length);
  }
#endif
}

void DogTelemetry_ReportTorque(DogController *ctrl, uint32_t now_ms)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)ctrl;
  (void)now_ms;
  return;
#else
  const MotorAxisState *motor = &ctrl->axes[0];
  if (!DogFsm_IsMotionActive(&ctrl->fsm) || !DogController_HasFreshFeedback(ctrl, now_ms) ||
      motor->feedback_sequence == ctrl->motor1_torque_log_sequence ||
      (motor->command_velocity_rad_s == 0.0f &&
       fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S)) {
    return;
  }

  char angle[24], speed[24], torque[24], peak[24], cmd_v[24], ref[24], message[320];
  Telemetry_FormatFloat(angle, sizeof(angle), motor->feedback_position_rad * MOTOR_RAD_TO_DEG, 2U);
  Telemetry_FormatFloat(speed, sizeof(speed), motor->feedback_velocity_rad_s, 3U);
  Telemetry_FormatFloat(torque, sizeof(torque), motor->feedback_torque_nm, 3U);
  Telemetry_FormatFloat(peak, sizeof(peak), ctrl->motor1_torque_peak_nm, 3U);
  Telemetry_FormatFloat(cmd_v, sizeof(cmd_v), motor->command_velocity_rad_s, 3U);
  Telemetry_FormatFloat(ref, sizeof(ref), motor->command_position_rad * MOTOR_RAD_TO_DEG, 2U);

  int n = snprintf(message, sizeof(message),
                   "[%lu ms] TORQUE A angle=%s deg | speed=%s rad/s | torque_motor=%s Nm | peak_abs=%s Nm"
                   " | cmd_v=%s rad/s | ref=%s deg | gap_max=%lu ms | late=%lu | tx_busy=%lu\r\n",
                   (unsigned long)now_ms, angle, speed, torque, peak, cmd_v, ref,
                   (unsigned long)ctrl->motor1_control_max_gap_ms,
                   (unsigned long)ctrl->deadline_miss_count,
                   (unsigned long)ctrl->tx_busy_count);
  if (n > 0 && (size_t)n < sizeof(message) && comm_send_bytes(ctrl, message, (uint32_t)n)) {
    ctrl->motor1_torque_log_sequence = motor->feedback_sequence;
  }
#endif
}

void DogTelemetry_ReportCalibrationCanStatus(DogController *ctrl)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)ctrl;
  return;
#else
  MotorBusDiag diag = {0};
  char message[160];
  int n;

  if (!DogFsm_IsReady(&ctrl->fsm) && ctrl->startup_failure_stage != NULL) {
    static const char *const status_names[] = {"OK", "ERROR", "BUSY", "TIMEOUT", "INVALID"};
    diag = ctrl->startup_diag;
    unsigned st_idx = (unsigned)ctrl->startup_failure_status;
    if (st_idx >= (sizeof(status_names) / sizeof(status_names[0]))) st_idx = 1U;
    n = snprintf(message, sizeof(message),
                 "CAN A STARTUP stage=%s last_failure=%s result=%s",
                 ctrl->startup_stage, ctrl->startup_failure_stage, status_names[st_idx]);
  } else {
    if (ctrl->motor_drv != NULL && ctrl->motor_drv->ops != NULL &&
        ctrl->motor_drv->ops->get_bus_diag != NULL) {
      (void)ctrl->motor_drv->ops->get_bus_diag(ctrl->motor_drv, MOTOR_CAN_BUS_1, &diag);
    }
    n = DogFsm_IsReady(&ctrl->fsm)
            ? snprintf(message, sizeof(message), "CAN A READY")
            : snprintf(message, sizeof(message), "CAN A STARTUP stage=%s", ctrl->startup_stage);
  }
  if (n < 0 || (size_t)n >= sizeof(message)) return;
  int tail = snprintf(message + n, sizeof(message) - (size_t)n,
                      " | TEC=%lu REC=%lu BO=%lu LEC=%lu DLEC=%lu\r\n",
                      (unsigned long)diag.tx_error_cnt, (unsigned long)diag.rx_error_cnt,
                      (unsigned long)diag.bus_off, (unsigned long)diag.last_error_code,
                      (unsigned long)diag.data_last_error_code);
  if (tail > 0 && (size_t)tail < sizeof(message) - (size_t)n) {
    (void)comm_send_bytes(ctrl, message, (uint32_t)(n + tail));
  }
#endif
}
#endif

void DogTelemetry_ReportFeedback(DogController *ctrl, uint32_t now_ms)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)ctrl;
  (void)now_ms;
  return;
#else
  if (!comm_is_connected(ctrl)) return;
#if DOGH7_MOTOR1_CALIBRATION
  (void)comm_send_bytes(ctrl, "MODE MOTOR1_CALIBRATION\r\n", 25U);
  char gear[24], calibration[160];
  Telemetry_FormatFloat(gear, sizeof(gear), ctrl->axes[0].cfg.gear_ratio, 3U);
  int cal_len = snprintf(calibration, sizeof(calibration),
                         "CAL A gear=%s | auto_zero=OFF | home_v_max=0.300 rad/s"
                         " | logic=STOP_ON_CONTACT | home_arm_deg=5.00 | done=NEUTRAL\r\n",
                         gear);
  if (cal_len > 0 && (size_t)cal_len < sizeof(calibration)) {
    (void)comm_send_bytes(ctrl, calibration, (uint32_t)cal_len);
  }
  DogTelemetry_ReportHomingStatus(ctrl);
#endif

  /* Keep full 12-axis + IMU message buffer static to protect the 4 KiB main stack. */
  static char message[384U * (MOTOR_COUNT + 1U) + 96U * MOTOR_COUNT];
  size_t used = 0U;

#if !DOGH7_IMU_ONLY_LOG
#if !DOGH7_MOTOR1_CALIBRATION
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    const MotorAxisState *motor = &ctrl->axes[i];
    if (motor->speed_warn_pending_rad_s == 0.0f) continue;
    char speed[24], limit[24];
    Telemetry_FormatFloat(speed, sizeof(speed), motor->speed_warn_pending_rad_s, 3U);
    Telemetry_FormatFloat(limit, sizeof(limit), motor->cfg.motor_speed_warn_rad_s, 3U);
    int n = snprintf(message + used, sizeof(message) - used,
                     "WARN SPEED %c motor_abs=%s rad/s limit=%s rad/s tick=%lu\r\n",
                     motor->cfg.axis_label, speed, limit, (unsigned long)motor->speed_warn_tick);
    if (n < 0 || (size_t)n >= sizeof(message) - used) return;
    used += (size_t)n;
  }
#endif
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    const MotorAxisState *motor = &ctrl->axes[i];
    uint32_t age = now_ms - motor->last_feedback_tick;
    int n;
    if (motor->feedback_seen == 0U) {
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] %c(id=%u) NO_DATA\r\n",
                   (unsigned long)now_ms, motor->cfg.axis_label, (unsigned)motor->cfg.display_id);
    } else if (age > MOTOR_FEEDBACK_FRESH_MS) {
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] %c(id=%u) STALE | age=%lu ms\r\n",
                   (unsigned long)now_ms, motor->cfg.axis_label, (unsigned)motor->cfg.display_id,
                   (unsigned long)age);
    } else {
      char angle[24], speed[24], torque[24], faults[160];
      uint16_t status = motor->feedback_status;
      Telemetry_FormatFloat(angle, sizeof(angle), motor->feedback_position_rad * MOTOR_RAD_TO_DEG, 2U);
      Telemetry_FormatFloat(speed, sizeof(speed), motor->feedback_velocity_rad_s, 3U);
      Telemetry_FormatFloat(torque, sizeof(torque), motor->feedback_torque_nm, 3U);
      Telemetry_FormatFaults(status, faults, sizeof(faults));
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] %c(id=%u) angle=%s deg | speed=%s rad/s | torque_motor=%s Nm"
                   " | temp=%d C | enabled=%s | status=0x%04X | faults=%s | age=%lu ms\r\n",
                   (unsigned long)now_ms, motor->cfg.axis_label, (unsigned)motor->cfg.display_id,
                   angle, speed, torque, (int)motor->feedback_temperature_c,
                   (status & 1U) != 0U ? "ON" : "OFF",
                   (unsigned)status, faults, (unsigned long)age);
    }
    if (n < 0 || (size_t)n >= sizeof(message) - used) return;
    used += (size_t)n;
  }
#endif

#if (DOGH7_IMU_ENABLE_LOG || DOGH7_IMU_ONLY_LOG) && !DOGH7_MOTOR1_CALIBRATION
  if (ctrl->imu_dev != NULL && ctrl->imu_dev->ops != NULL &&
      ctrl->imu_dev->ops->get_data != NULL) {
    const WtImuData *imu = ctrl->imu_dev->ops->get_data(ctrl->imu_dev);
    if (imu != NULL) {
      int imu_seen_angle = (imu->valid_mask & WT_IMU_VALID_ANGLE) != 0U;
      int imu_seen_gyro  = (imu->valid_mask & WT_IMU_VALID_GYRO) != 0U;
      int imu_seen_accel = (imu->valid_mask & WT_IMU_VALID_ACCEL) != 0U;
      uint32_t age_angle = imu_seen_angle ? (uint32_t)(now_ms - imu->received_at[2]) : UINT32_MAX;
      uint32_t age_gyro  = imu_seen_gyro  ? (uint32_t)(now_ms - imu->received_at[1]) : UINT32_MAX;
      uint32_t age_accel = imu_seen_accel ? (uint32_t)(now_ms - imu->received_at[0]) : UINT32_MAX;
      int fresh_angle = imu_seen_angle && (age_angle <= WT_IMU_FRESH_MS);
      int fresh_gyro  = imu_seen_gyro  && (age_gyro  <= WT_IMU_FRESH_MS);
      int fresh_accel = imu_seen_accel && (age_accel <= WT_IMU_FRESH_MS);
      int n;

      if (!imu_seen_angle && !imu_seen_gyro && !imu_seen_accel) {
        ImuDiagnostics diag = ctrl->imu_dev->ops->get_diagnostics != NULL
                                  ? ctrl->imu_dev->ops->get_diagnostics(ctrl->imu_dev)
                                  : (ImuDiagnostics){0};
        n = snprintf(message + used, sizeof(message) - used,
                     "[%lu ms] IMU NO_DATA | rx=%lu | err=%lu | csum=%lu\r\n",
                     (unsigned long)now_ms, (unsigned long)diag.rx_bytes,
                     (unsigned long)diag.uart_errors, (unsigned long)diag.checksum_errors);
      } else if (!fresh_angle && !fresh_gyro && !fresh_accel) {
        ImuDiagnostics diag = ctrl->imu_dev->ops->get_diagnostics != NULL
                                  ? ctrl->imu_dev->ops->get_diagnostics(ctrl->imu_dev)
                                  : (ImuDiagnostics){0};
        uint32_t stale_age = age_angle < age_gyro ? age_angle : age_gyro;
        if (age_accel < stale_age) stale_age = age_accel;
        n = snprintf(message + used, sizeof(message) - used,
                     "[%lu ms] IMU STALE | age=%lu ms | rx=%lu | err=%lu | csum=%lu\r\n",
                     (unsigned long)now_ms, (unsigned long)stale_age,
                     (unsigned long)diag.rx_bytes, (unsigned long)diag.uart_errors,
                     (unsigned long)diag.checksum_errors);
      } else {
        char roll[24] = "---", pitch[24] = "---", yaw[24] = "---";
        char gx[24] = "---", gy[24] = "---", gz[24] = "---";
        char ax[24] = "---", ay[24] = "---", az[24] = "---";
        uint32_t imu_age = 0U;
        if (fresh_angle) {
          Telemetry_FormatFloat(roll, sizeof(roll), imu->angle_deg[0], 2U);
          Telemetry_FormatFloat(pitch, sizeof(pitch), imu->angle_deg[1], 2U);
          Telemetry_FormatFloat(yaw, sizeof(yaw), imu->angle_deg[2], 2U);
          if (age_angle > imu_age) imu_age = age_angle;
        }
        if (fresh_gyro) {
          Telemetry_FormatFloat(gx, sizeof(gx), imu->gyro_rad_s[0], 3U);
          Telemetry_FormatFloat(gy, sizeof(gy), imu->gyro_rad_s[1], 3U);
          Telemetry_FormatFloat(gz, sizeof(gz), imu->gyro_rad_s[2], 3U);
          if (age_gyro > imu_age) imu_age = age_gyro;
        }
        if (fresh_accel) {
          Telemetry_FormatFloat(ax, sizeof(ax), imu->accel_g[0], 3U);
          Telemetry_FormatFloat(ay, sizeof(ay), imu->accel_g[1], 3U);
          Telemetry_FormatFloat(az, sizeof(az), imu->accel_g[2], 3U);
          if (age_accel > imu_age) imu_age = age_accel;
        }
        n = snprintf(message + used, sizeof(message) - used,
                     "[%lu ms] IMU roll=%s deg | pitch=%s deg | yaw=%s deg"
                     " | gyro_x=%s rad/s | gyro_y=%s rad/s | gyro_z=%s rad/s | age=%lu ms"
                     " | accel_x=%s g | accel_y=%s g | accel_z=%s g\r\n",
                     (unsigned long)now_ms, roll, pitch, yaw, gx, gy, gz,
                     (unsigned long)imu_age, ax, ay, az);
      }
      if (n < 0 || (size_t)n >= sizeof(message) - used) return;
      used += (size_t)n;
    }
  }
#endif

  if (!comm_send_bytes(ctrl, message, (uint32_t)used)) return;
#if !DOGH7_IMU_ONLY_LOG && !DOGH7_MOTOR1_CALIBRATION
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    ctrl->axes[i].speed_warn_pending_rad_s = 0.0f;
  }
#endif
#endif
}

void DogTelemetry_ReportCommandFeedback(DogController *ctrl, uint32_t now_ms)
{
#if DOGH7_MOTOR1_CALIBRATION && MOTOR1_CALIBRATION_DEBUG_ONLY
  (void)now_ms;
  DogTelemetry_ReportHomingStatus(ctrl);
#else
  DogTelemetry_ReportFeedback(ctrl, now_ms);
#endif
}

#if !DOGH7_MOTOR1_CALIBRATION
void DogTelemetry_StartMotionLogTx(DogController *ctrl, uint8_t mode, uint8_t axis)
{
  MotionLogSample_t first;
  ctrl->motion_log_tx.mode = mode;
  ctrl->motion_log_tx.axis = axis;
  ctrl->motion_log_tx.step = 0U;
  ctrl->motion_log_tx.first_tick_ms =
      MotionLog_GetSample(&ctrl->motion_log, 0U, &first)
          ? first.tick_ms
          : ctrl->motion_log.start_tick_ms;
}

void DogTelemetry_ServiceMotionLogTx(DogController *ctrl)
{
  while (ctrl->motion_log_tx.mode != MOTION_LOG_TX_NONE) {
    char line[320];
    int len = 0;
    uint8_t done = 0U;

    if (ctrl->motion_log_tx.mode == MOTION_LOG_TX_SUMMARY) {
      if (ctrl->motion_log.count == 0U) {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG END\r\n");
        done = 1U;
      } else if (ctrl->motion_log_tx.step == 0U) {
        char kp_k[16], kd_k[16], kp_h[16], kd_h[16];
        Telemetry_FormatFloat(kp_k, sizeof(kp_k), ctrl->axes[0].cfg.mit_kp, 2U);
        Telemetry_FormatFloat(kd_k, sizeof(kd_k), ctrl->axes[0].cfg.mit_kd, 2U);
        Telemetry_FormatFloat(kp_h, sizeof(kp_h), ctrl->axes[1].cfg.mit_kp, 2U);
        Telemetry_FormatFloat(kd_h, sizeof(kd_h), ctrl->axes[1].cfg.mit_kd, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG SUMMARY id=%lu samples=%u total=%lu duration=%lu ms state=%s"
                       " | kp_knee=%s kd_knee=%s kp_hip=%s kd_hip=%s\r\n",
                       (unsigned long)ctrl->motion_log.session_id,
                       (unsigned)ctrl->motion_log.count,
                       (unsigned long)ctrl->motion_log.total_samples,
                       (unsigned long)MotionLog_DurationMs(&ctrl->motion_log),
                       ctrl->motion_log.recording ? "RECORDING" : "FROZEN",
                       kp_k, kd_k, kp_h, kd_h);
      } else if (ctrl->motion_log_tx.step <= MOTOR_COUNT) {
        uint8_t idx = (uint8_t)(ctrl->motion_log_tx.step - 1U);
        const MotorAxisState *m = &ctrl->axes[idx];
        const MotionLogAxisStats_t *st = &ctrl->motion_log.stats[idx];
        float denom = ctrl->motion_log.total_samples > 0U
                          ? (float)ctrl->motion_log.total_samples
                          : 1.0f;
        float mae = st->sum_abs_err_deg / denom;
        float rmse = sqrtf(st->sum_sq_err_deg2 / denom);
        char s_mae[16], s_rmse[16], s_pos[16], s_neg[16];
        char s_wt[16], s_wa[16], s_wtq[16], s_mtq[16];
        Telemetry_FormatFloat(s_mae, sizeof(s_mae), mae, 2U);
        Telemetry_FormatFloat(s_rmse, sizeof(s_rmse), rmse, 2U);
        Telemetry_FormatFloat(s_pos, sizeof(s_pos), st->max_pos_err_deg, 2U);
        Telemetry_FormatFloat(s_neg, sizeof(s_neg), st->min_neg_err_deg, 2U);
        Telemetry_FormatFloat(s_wt, sizeof(s_wt), st->worst_target_deg, 2U);
        Telemetry_FormatFloat(s_wa, sizeof(s_wa), st->worst_actual_deg, 2U);
        Telemetry_FormatFloat(s_wtq, sizeof(s_wtq), st->worst_torque_nm, 2U);
        Telemetry_FormatFloat(s_mtq, sizeof(s_mtq), st->max_abs_torque_nm, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG %c(id=%u) mae=%s deg | rmse=%s deg | err=%s/%s deg"
                       " (worst@%lums: tgt=%s act=%s tq=%sNm) | max_tq=%s Nm\r\n",
                       m->cfg.axis_label, (unsigned)m->cfg.display_id,
                       s_mae, s_rmse, s_pos, s_neg,
                       (unsigned long)st->worst_rel_ms, s_wt, s_wa, s_wtq, s_mtq);
      } else {
        len = snprintf(line, sizeof(line), "LOG END\r\n");
        done = 1U;
      }
    } else if (ctrl->motion_log_tx.mode == MOTION_LOG_TX_DUMP_AXIS) {
      uint8_t ax = ctrl->motion_log_tx.axis;
      if (ctrl->motion_log.count == 0U || ax >= MOTOR_COUNT) {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG DUMP END\r\n");
        done = 1U;
      } else if (ctrl->motion_log_tx.step == 0U) {
        char s_kp[16], s_kd[16];
        Telemetry_FormatFloat(s_kp, sizeof(s_kp), ctrl->axes[ax].cfg.mit_kp, 2U);
        Telemetry_FormatFloat(s_kd, sizeof(s_kd), ctrl->axes[ax].cfg.mit_kd, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG DUMP id=%lu axis=%c(id=%u) samples=%u kp=%s kd=%s\r\n"
                       "t_ms,target_deg,actual_deg,error_deg,torque_nm\r\n",
                       (unsigned long)ctrl->motion_log.session_id,
                       ctrl->axes[ax].cfg.axis_label, (unsigned)ctrl->axes[ax].cfg.display_id,
                       (unsigned)ctrl->motion_log.count, s_kp, s_kd);
      } else if (ctrl->motion_log_tx.step <= ctrl->motion_log.count) {
        MotionLogSample_t sample;
        if (!MotionLog_GetSample(&ctrl->motion_log, (uint16_t)(ctrl->motion_log_tx.step - 1U), &sample)) {
          len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
          done = 1U;
        } else {
          int32_t err_cdeg = (int32_t)sample.target_cdeg[ax] - (int32_t)sample.actual_cdeg[ax];
          char s_tgt[16], s_act[16], s_err[16], s_tq[16];
          Telemetry_FormatCenti(s_tgt, sizeof(s_tgt), sample.target_cdeg[ax]);
          Telemetry_FormatCenti(s_act, sizeof(s_act), sample.actual_cdeg[ax]);
          Telemetry_FormatCenti(s_err, sizeof(s_err), err_cdeg);
          Telemetry_FormatCenti(s_tq, sizeof(s_tq), sample.torque_mnm[ax]);
          len = snprintf(line, sizeof(line), "%lu,%s,%s,%s,%s\r\n",
                         (unsigned long)(sample.tick_ms - ctrl->motion_log_tx.first_tick_ms),
                         s_tgt, s_act, s_err, s_tq);
        }
      } else {
        len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
        done = 1U;
      }
    } else {
      if (ctrl->motion_log.count == 0U) {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG DUMP END\r\n");
        done = 1U;
      } else if (ctrl->motion_log_tx.step == 0U) {
        len = snprintf(line, sizeof(line),
                       "LOG DUMP id=%lu axis=ALL samples=%u\r\n"
                       "t_ms,tgt_A,act_A,tgt_B,act_B,tgt_C,act_C,tgt_D,act_D,tgt_E,act_E,tgt_F,act_F,"
                       "tgt_a,act_a,tgt_b,act_b,tgt_c,act_c,tgt_d,act_d,tgt_e,act_e,tgt_f,act_f\r\n",
                       (unsigned long)ctrl->motion_log.session_id,
                       (unsigned)ctrl->motion_log.count);
      } else if (ctrl->motion_log_tx.step <= ctrl->motion_log.count) {
        MotionLogSample_t sample;
        if (!MotionLog_GetSample(&ctrl->motion_log, (uint16_t)(ctrl->motion_log_tx.step - 1U), &sample)) {
          len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
          done = 1U;
        } else {
          size_t used = 0U;
          int n = snprintf(line, sizeof(line), "%lu",
                           (unsigned long)(sample.tick_ms - ctrl->motion_log_tx.first_tick_ms));
          if (n > 0 && (size_t)n < sizeof(line)) used = (size_t)n;
          for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
            char s_tgt[16], s_act[16];
            Telemetry_FormatCenti(s_tgt, sizeof(s_tgt), sample.target_cdeg[i]);
            Telemetry_FormatCenti(s_act, sizeof(s_act), sample.actual_cdeg[i]);
            n = snprintf(line + used, sizeof(line) - used, ",%s,%s", s_tgt, s_act);
            if (n > 0 && (size_t)n < sizeof(line) - used) used += (size_t)n;
          }
          n = snprintf(line + used, sizeof(line) - used, "\r\n");
          if (n > 0 && (size_t)n < sizeof(line) - used) used += (size_t)n;
          len = (int)used;
        }
      } else {
        len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
        done = 1U;
      }
    }

    if (len <= 0 || (size_t)len >= sizeof(line)) {
      ctrl->motion_log_tx.mode = MOTION_LOG_TX_NONE;
      return;
    }
    if (!comm_send_bytes(ctrl, line, (uint32_t)len)) {
      return;
    }
    if (done != 0U) {
      ctrl->motion_log_tx.mode = MOTION_LOG_TX_NONE;
      return;
    }
    ctrl->motion_log_tx.step++;
  }
}
#endif

void DogTelemetry_TofInit(DogController *ctrl, uint32_t now_ms)
{
  if (ctrl == NULL || ctrl->tof_dev == NULL || ctrl->tof_dev->ops == NULL ||
      ctrl->tof_dev->ops->init == NULL) {
    return;
  }
  ctrl->tof_consecutive_errors = 0U;
  if (ctrl->tof_dev->ops->init(ctrl->tof_dev) == BSP_OK) {
    ctrl->tof_next_poll_tick = now_ms + VL53L0X_POLL_PERIOD_MS;
  } else {
    ctrl->tof_next_retry_tick = now_ms + VL53L0X_RETRY_PERIOD_MS;
  }
  ctrl->tof_next_report_tick = now_ms;
}

#if DOGH7_VL53L0X_ENABLE_LOG || DOGH7_VL53L0X_ONLY_LOG
static void report_tof_line(DogController *ctrl, uint32_t now_ms)
{
  TofSnapshot snap;
  ctrl->tof_dev->ops->get_snapshot(ctrl->tof_dev, &snap);

  char line[128];
  int n;
  if (snap.initialized == 0U) {
    if (snap.last_error == VL53L0X_ERR_MODEL_ID) {
      n = snprintf(line, sizeof(line),
                   "[%lu ms] VL53L0X MODEL_ERR | id=0x%02X (expected 0x%02X)\r\n",
                   (unsigned long)now_ms, (unsigned)snap.model_id,
                   (unsigned)VL53L0X_MODEL_ID_EXPECTED);
    } else {
      n = snprintf(line, sizeof(line),
                   "[%lu ms] VL53L0X NOT_FOUND | check I2C1 PB6=SCL PB7=SDA 3.3V/GND\r\n",
                   (unsigned long)now_ms);
    }
  } else if (snap.sample_count == 0U) {
    n = snprintf(line, sizeof(line), "[%lu ms] VL53L0X WAIT_FIRST_SAMPLE\r\n",
                 (unsigned long)now_ms);
  } else if (snap.sample_valid != 0U) {
    unsigned mm = (unsigned)snap.distance_mm;
    n = snprintf(line, sizeof(line), "[%lu ms] VL53L0X dist=%u.%03u m | status=OK\r\n",
                 (unsigned long)now_ms, mm / 1000U, mm % 1000U);
  } else {
    unsigned raw_mm = (unsigned)snap.raw_distance_mm;
    n = snprintf(line, sizeof(line),
                 "[%lu ms] VL53L0X dist=--- | raw=%u.%03u m | status=%s(%u)\r\n",
                 (unsigned long)now_ms, raw_mm / 1000U, raw_mm % 1000U,
                 Vl53l0x_RangeStatusName(snap.range_status), (unsigned)snap.range_status);
  }
  if (n > 0 && (size_t)n < sizeof(line)) {
    (void)comm_send_bytes(ctrl, line, (uint32_t)n);
  }
}
#endif

void DogTelemetry_TofService(DogController *ctrl, uint32_t now_ms, int comm_connected)
{
  if (ctrl == NULL || ctrl->tof_dev == NULL || ctrl->tof_dev->ops == NULL) {
    return;
  }
  TofSnapshot snap;
  ctrl->tof_dev->ops->get_snapshot(ctrl->tof_dev, &snap);

  if (snap.initialized == 0U) {
    if (SoftTimer_Due(now_ms, ctrl->tof_next_retry_tick)) {
      DogTelemetry_TofInit(ctrl, now_ms);
    }
  } else if (SoftTimer_Due(now_ms, ctrl->tof_next_poll_tick)) {
    Vl53l0xStatus status = ctrl->tof_dev->ops->poll(ctrl->tof_dev);
    if (status == VL53L0X_ERR_IO) {
      if (++ctrl->tof_consecutive_errors >= 5U) {
        ctrl->tof_dev->ops->mark_uninitialized(ctrl->tof_dev);
        ctrl->tof_next_retry_tick = now_ms + VL53L0X_RETRY_PERIOD_MS;
      }
    } else {
      ctrl->tof_consecutive_errors = 0U;
    }
    ctrl->tof_next_poll_tick = now_ms + VL53L0X_POLL_PERIOD_MS;
  }

#if DOGH7_VL53L0X_ENABLE_LOG || DOGH7_VL53L0X_ONLY_LOG
  if (comm_connected != 0 && SoftTimer_Due(now_ms, ctrl->tof_next_report_tick)) {
    report_tof_line(ctrl, now_ms);
    ctrl->tof_next_report_tick = now_ms + VL53L0X_REPORT_PERIOD_MS;
  }
#else
  (void)comm_connected;
#endif
}
