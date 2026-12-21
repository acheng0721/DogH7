/* Exercise 12-motor conversions, dual-bus broadcast, startup rollback, fault recovery & torque fade. */
#include "dog_controller.h"
#include "motor_mock.h"
#include "motor_motorevo.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t s_tick;
static uint32_t mock_tick(void *ctx) { (void)ctx; return s_tick; }
static void mock_delay(void *ctx, uint32_t ms) { (void)ctx; s_tick += ms; }

static DogController s_ctrl;
static MotorDriver s_drv;
static MotorMockCtx s_mock;

static uint8_t display_id_of(uint8_t bus, uint8_t id)
{
  assert(bus < MOTOR_CAN_BUS_COUNT && id >= 1U && id <= 6U);
  return (uint8_t)(bus * 6U + id);
}

static void pack_axis_mit(const MotorAxisState *m, float pos_rad, float vel_rad_s,
                          float kp, float kd, float tq, uint8_t out[8])
{
  Motorevo_PackMitSlot(&m->cfg, m->position_zero_rad,
                       m->cfg.position_min_deg, m->cfg.position_max_deg,
                       pos_rad, vel_rad_s, kp, kd, tq, out);
}

static void test_twelve_motor_dual_can(void)
{
  assert(MOTOR_COUNT == 12U && MOTOR_CAN_BUS_COUNT == 2U);
  MotorMock_ClearOps(&s_mock);
  assert(DogController_TryStartup(&s_ctrl) == BSP_OK);
  assert(s_mock.op_count == 4U * MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_mock.ops[2U * i].op == MOTOR_MOCK_OP_DISABLE &&
           display_id_of(s_mock.ops[2U * i].bus, s_mock.ops[2U * i].node_id) == i + 1U);
    assert(s_mock.ops[2U * i + 1U].op == MOTOR_MOCK_OP_SET_MIT &&
           display_id_of(s_mock.ops[2U * i + 1U].bus, s_mock.ops[2U * i + 1U].node_id) == i + 1U);
    assert(s_mock.ops[2U * MOTOR_COUNT + 2U * i].op == MOTOR_MOCK_OP_CLEAR_FAULT &&
           display_id_of(s_mock.ops[2U * MOTOR_COUNT + 2U * i].bus,
                         s_mock.ops[2U * MOTOR_COUNT + 2U * i].node_id) == i + 1U);
    assert(s_mock.ops[2U * MOTOR_COUNT + 2U * i + 1U].op == MOTOR_MOCK_OP_ENABLE &&
           display_id_of(s_mock.ops[2U * MOTOR_COUNT + 2U * i + 1U].bus,
                         s_mock.ops[2U * MOTOR_COUNT + 2U * i + 1U].node_id) == i + 1U);
  }

  for (unsigned id = 1U; id <= MOTOR_COUNT; id++) {
    MotorMock_ClearOps(&s_mock);
    s_mock.fail_mode_bus = (uint8_t)((id - 1U) / 6U);
    s_mock.fail_mode_node_id = (uint8_t)(((id - 1U) % 6U) + 1U);
    assert(DogController_TryStartup(&s_ctrl) == BSP_TIMEOUT);
    assert(s_mock.op_count == 2U * id);
  }
  s_mock.fail_mode_node_id = 0U;

  for (unsigned id = 1U; id <= MOTOR_COUNT; id++) {
    MotorMock_ClearOps(&s_mock);
    s_mock.fail_enable_bus = (uint8_t)((id - 1U) / 6U);
    s_mock.fail_enable_node_id = (uint8_t)(((id - 1U) % 6U) + 1U);
    assert(DogController_TryStartup(&s_ctrl) == BSP_ERROR);
    assert(s_mock.op_count == 3U * MOTOR_COUNT + 2U * id);
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
      assert(s_mock.ops[2U * MOTOR_COUNT + 2U * id + i].op == MOTOR_MOCK_OP_DISABLE &&
             display_id_of(s_mock.ops[2U * MOTOR_COUNT + 2U * id + i].bus,
                           s_mock.ops[2U * MOTOR_COUNT + 2U * id + i].node_id) == i + 1U);
    }
  }
  MotorMock_ClearOps(&s_mock);
  s_mock.fail_enable_node_id = 0U;

  /* In IDLE state, all 8 slots on both buses must be neutral. */
  DogController_MarkReady(&s_ctrl, s_tick);
  assert(s_ctrl.fsm.state == DOG_STATE_IDLE);
  DogController_RunControlCycle(&s_ctrl, s_tick);
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
    for (unsigned slot = 0; slot < 8U; slot++)
      assert(!memcmp(s_mock.last_broadcast[bus] + slot * 8U, neutral, 8U));

  /* In RUNNING state, all 12 axes pack into their dual-bus slots and slots 6..7 stay neutral. */
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_RUNNING, s_tick, "TEST");
  const float target[12] = {10, -20, -30, 40, -50, 25, 15, -25, -20, 35, -45, 15};
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    s_ctrl.axes[i].target_position_rad  = target[i] * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[i].command_position_rad = target[i] * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[i].velocity_mode        = 0U;
    s_ctrl.axes[i].position_speed_mode  = 0U;
    s_ctrl.axes[i].control_output_suspended = 0U;
  }
  uint32_t before0 = s_mock.broadcast_tx_count[0], before1 = s_mock.broadcast_tx_count[1];
  DogController_RunControlCycle(&s_ctrl, s_tick + 5U);
  assert(s_mock.broadcast_tx_count[0] == before0 + 1U && s_mock.broadcast_tx_count[1] == before1 + 1U);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    uint8_t expected[8];
    pack_axis_mit(&s_ctrl.axes[i], target[i] * MOTOR_DEG_TO_RAD, 0.0f,
                  s_ctrl.axes[i].cfg.mit_kp, s_ctrl.axes[i].cfg.mit_kd, 0.0f, expected);
    assert(!memcmp(s_mock.last_broadcast[s_ctrl.axes[i].cfg.bus] + (s_ctrl.axes[i].cfg.id - 1U) * 8U,
                   expected, 8U));
  }
  for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
    for (unsigned slot = 6U; slot < 8U; slot++)
      assert(!memcmp(s_mock.last_broadcast[bus] + slot * 8U, neutral, 8U));

  s_mock.tx_result[0] = BSP_BUSY;
  s_mock.tx_result[1] = BSP_BUSY;
  s_mock.bus_error[0] = 42U;
  s_mock.bus_error[1] = 84U;
  DogController_RunControlCycle(&s_ctrl, s_tick + 10U);
  assert(s_ctrl.tx_busy_count == 2U);
  for (unsigned i = 0; i < 6U; i++) assert(s_ctrl.axes[i].last_can_error == 42U);
  for (unsigned i = 6U; i < 12U; i++) assert(s_ctrl.axes[i].last_can_error == 84U);
  s_mock.tx_result[0] = s_mock.tx_result[1] = BSP_OK;

  /* CAN timeout recovery works across all 12 motors on both buses. */
  MotorMock_ClearOps(&s_mock);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    s_ctrl.axes[i].feedback_seen = 1U;
    s_ctrl.axes[i].last_feedback_tick = s_tick;
    s_ctrl.axes[i].feedback_status = MOTOR_CAN_TIMEOUT_FAULT_MASK;
    s_ctrl.axes[i].next_enable_retry_tick = 0U;
  }
  DogController_ServiceFaultRecovery(&s_ctrl, s_tick);
  assert(s_mock.op_count == MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_mock.ops[i].op == MOTOR_MOCK_OP_CLEAR_FAULT &&
           display_id_of(s_mock.ops[i].bus, s_mock.ops[i].node_id) == i + 1U);
  }
  DogController_ServiceFaultRecovery(&s_ctrl, s_tick + MOTOR_RECOVERY_ENABLE_DELAY_MS);
  assert(s_mock.op_count == 2U * MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_mock.ops[MOTOR_COUNT + i].op == MOTOR_MOCK_OP_ENABLE &&
           display_id_of(s_mock.ops[MOTOR_COUNT + i].bus,
                         s_mock.ops[MOTOR_COUNT + i].node_id) == i + 1U);
    assert(s_ctrl.axes[i].fault_recovery_count == 1U);
  }

  /* Over-torque smooth soft-landing protection: 60 ms debounce, zero-bang S-curve Kp fade -> strong Kd_damp -> ESTOP neutral. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    float expected_limit = (i % 3U == 0U) ? 11.5f : ((i % 3U == 1U) ? 28.0f : 18.0f);
    assert(s_ctrl.axes[i].cfg.torque_limit_nm == expected_limit);
    if (i % 3U == 0U) {
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kp - 19.5f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kd - 0.55f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.damp_kd - 1.60f) < 1e-4f);
    } else if (i % 3U == 1U) {
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kp - 90.0f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kd - 4.00f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.damp_kd - 9.00f) < 1e-4f);
    } else {
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kp - 90.0f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.mit_kd - 4.00f) < 1e-4f);
      assert(fabsf(s_ctrl.axes[i].cfg.damp_kd - 7.00f) < 1e-4f);
    }

    uint32_t t = s_tick;
    DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_RUNNING, t, "TEST_TORQUE");
    s_ctrl.torque_report_pending = 0U;
    s_ctrl.torque_trip_axis = '\0';
    s_ctrl.torque_still_ms = 0U;
    s_ctrl.torque_hard_trip = 0U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) {
      s_ctrl.axes[j].feedback_seen = 1U;
      s_ctrl.axes[j].last_feedback_tick = t;
      s_ctrl.axes[j].feedback_position_rad = -20.0f * MOTOR_DEG_TO_RAD;
      s_ctrl.axes[j].feedback_velocity_rad_s = 0.5f;
      s_ctrl.axes[j].feedback_torque_nm = 0.5f;
      s_ctrl.axes[j].torque_over_ms = 0U;
      s_ctrl.axes[j].torque_hard_over_ms = 0U;
      s_ctrl.axes[j].torque_trip_overloaded = 0U;
      s_ctrl.axes[j].control_output_suspended = 0U;
      s_ctrl.axes[j].command_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
      s_ctrl.axes[j].target_position_rad  = -15.0f * MOTOR_DEG_TO_RAD;
      s_ctrl.axes[j].velocity_mode = 0U;
      s_ctrl.axes[j].position_speed_mode = 0U;
    }
    s_ctrl.last_position_update_tick = t;

    t += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    s_ctrl.axes[i].feedback_torque_nm = -(expected_limit - 0.05f);
    DogController_RunControlCycle(&s_ctrl, t);
    assert(s_ctrl.fsm.state == DOG_STATE_RUNNING && s_ctrl.axes[i].torque_over_ms == 0U);

    s_ctrl.axes[i].feedback_torque_nm = (i % 2U == 0U ? 1.0f : -1.0f) * (expected_limit + 0.05f);
    for (unsigned step = 0; step < 11U; step++) {
      t += 5U;
      for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
      DogController_RunControlCycle(&s_ctrl, t);
      assert(s_ctrl.fsm.state == DOG_STATE_RUNNING);
    }

    /* 12th consecutive tick (60 ms) enters FAULT_DAMPING with ZERO t=0 torque cliff. */
    t += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    DogController_RunControlCycle(&s_ctrl, t);
    assert(s_ctrl.fsm.state == DOG_STATE_FAULT_DAMPING);
    assert(s_ctrl.torque_report_pending == 1U && s_ctrl.torque_trip_axis == s_ctrl.axes[i].cfg.axis_label);
    assert(s_ctrl.torque_hard_trip == 0U);
    assert(s_ctrl.axes[i].torque_trip_overloaded == 1U);
    unsigned other = (i + 1U) % MOTOR_COUNT;
    assert(s_ctrl.axes[other].torque_trip_overloaded == 0U);
    uint8_t t0_frame[8];
    pack_axis_mit(&s_ctrl.axes[other], -15.0f * MOTOR_DEG_TO_RAD, 0.0f,
                  s_ctrl.axes[other].cfg.mit_kp, s_ctrl.axes[other].cfg.mit_kd,
                  MOTOR_MIT_TORQUE, t0_frame);
    assert(!memcmp(s_mock.last_broadcast[s_ctrl.axes[other].cfg.bus] +
                       (s_ctrl.axes[other].cfg.id - 1U) * 8U,
                   t0_frame, 8U));

    /* Midpoint of 180 ms tripped-axis S-curve (+90 ms). */
    t += 90U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    DogController_RunControlCycle(&s_ctrl, t);
    uint8_t mid_frame[8];
    pack_axis_mit(&s_ctrl.axes[i], -17.5f * MOTOR_DEG_TO_RAD, 0.0f,
                  s_ctrl.axes[i].cfg.mit_kp * 0.5f,
                  s_ctrl.axes[i].cfg.mit_kd * 0.5f + s_ctrl.axes[i].cfg.damp_kd * 0.5f,
                  MOTOR_MIT_TORQUE, mid_frame);
    assert(!memcmp(s_mock.last_broadcast[s_ctrl.axes[i].cfg.bus] +
                       (s_ctrl.axes[i].cfg.id - 1U) * 8U,
                   mid_frame, 8U));

    /* Midpoint of 800 ms healthy-axis S-curve (+400 ms). */
    t += 310U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    DogController_RunControlCycle(&s_ctrl, t);
    uint8_t healthy_mid[8];
    pack_axis_mit(&s_ctrl.axes[other], -17.5f * MOTOR_DEG_TO_RAD, 0.0f,
                  s_ctrl.axes[other].cfg.mit_kp * 0.5f,
                  s_ctrl.axes[other].cfg.mit_kd * 0.5f + s_ctrl.axes[other].cfg.damp_kd * 0.5f,
                  MOTOR_MIT_TORQUE, healthy_mid);
    assert(!memcmp(s_mock.last_broadcast[s_ctrl.axes[other].cfg.bus] +
                       (s_ctrl.axes[other].cfg.id - 1U) * 8U,
                   healthy_mid, 8U));

    /* Full fade complete (+800 ms): pure strong passive damping on all 12 axes. */
    t += 400U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    DogController_RunControlCycle(&s_ctrl, t);
    assert(s_ctrl.fsm.state == DOG_STATE_FAULT_DAMPING);
    for (unsigned j = 0; j < MOTOR_COUNT; j++) {
      uint8_t damp_frame[8];
      pack_axis_mit(&s_ctrl.axes[j], s_ctrl.axes[j].torque_hold_position_rad, 0.0f,
                    0.0f, s_ctrl.axes[j].cfg.damp_kd, MOTOR_MIT_TORQUE, damp_frame);
      assert(!memcmp(s_mock.last_broadcast[s_ctrl.axes[j].cfg.bus] +
                         (s_ctrl.axes[j].cfg.id - 1U) * 8U,
                     damp_frame, 8U));
    }

    /* Stillness hold after 1000 ms for 350 ms -> transitions to ESTOP neutral. */
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].feedback_velocity_rad_s = 0.01f;
    t += 200U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
    DogController_RunControlCycle(&s_ctrl, t);
    assert(s_ctrl.fsm.state == DOG_STATE_FAULT_DAMPING);
    for (unsigned step = 0; step < 70U; step++) {
      t += 5U;
      for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = t;
      DogController_RunControlCycle(&s_ctrl, t);
    }
    assert(s_ctrl.fsm.state == DOG_STATE_ESTOP);
    for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
      for (unsigned slot = 0; slot < 8U; slot++)
        assert(!memcmp(s_mock.last_broadcast[bus] + slot * 8U, neutral, 8U));
    s_tick = t + 10U;
  }

  /* Hard 1.6x threshold: 15 ms debounce, fast fade (100 ms tripped / 300 ms healthy). */
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_RUNNING, s_tick, "TEST_HARD");
  s_ctrl.torque_report_pending = 0U;
  s_ctrl.torque_trip_axis = '\0';
  s_ctrl.torque_still_ms = 0U;
  s_ctrl.torque_hard_trip = 0U;
  s_ctrl.last_position_update_tick = s_tick;
  for (unsigned j = 0; j < MOTOR_COUNT; j++) {
    s_ctrl.axes[j].feedback_seen = 1U;
    s_ctrl.axes[j].last_feedback_tick = s_tick;
    s_ctrl.axes[j].feedback_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[j].command_position_rad  = -12.0f * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[j].target_position_rad   = -12.0f * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[j].feedback_velocity_rad_s = 0.5f;
    s_ctrl.axes[j].feedback_torque_nm = 0.2f;
    s_ctrl.axes[j].torque_over_ms = 0U;
    s_ctrl.axes[j].torque_hard_over_ms = 0U;
    s_ctrl.axes[j].torque_trip_overloaded = 0U;
    s_ctrl.axes[j].control_output_suspended = 0U;
  }
  s_ctrl.axes[0].feedback_torque_nm = 18.6f;
  uint32_t ht = s_tick;
  for (unsigned step = 0; step < 2U; step++) {
    ht += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = ht;
    DogController_RunControlCycle(&s_ctrl, ht);
    assert(s_ctrl.fsm.state == DOG_STATE_RUNNING);
  }
  ht += 5U;
  for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = ht;
  DogController_RunControlCycle(&s_ctrl, ht);
  assert(s_ctrl.fsm.state == DOG_STATE_FAULT_DAMPING && s_ctrl.torque_hard_trip == 1U);
  ht += 100U;
  for (unsigned j = 0; j < MOTOR_COUNT; j++) s_ctrl.axes[j].last_feedback_tick = ht;
  DogController_RunControlCycle(&s_ctrl, ht);
  uint8_t hard_damp[8];
  pack_axis_mit(&s_ctrl.axes[0], s_ctrl.axes[0].torque_hold_position_rad, 0.0f,
                0.0f, s_ctrl.axes[0].cfg.damp_kd, MOTOR_MIT_TORQUE, hard_damp);
  assert(!memcmp(s_mock.last_broadcast[0], hard_damp, 8U));
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_IDLE, ht, "TEST_DONE");
}

static float native_position(const uint8_t frame[8])
{
  return Motorevo_UnmapU16((uint16_t)(((uint16_t)frame[0] << 8) | frame[1]), -12.5f, 12.5f);
}

static float native_velocity(const uint8_t frame[8])
{
  return Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2] << 4) | (frame[3] >> 4)), -10.0f, 10.0f);
}

static void inject_feedback(unsigned index, float degrees, float velocity)
{
  uint16_t p = Motorevo_MapU16(degrees * MOTOR_DEG_TO_RAD, -12.5f, 12.5f);
  uint16_t v = Motorevo_MapU12(velocity, -10.0f, 10.0f);
  MotorFeedbackFrame fb = {0};
  fb.bus    = s_ctrl.axes[index].cfg.bus;
  fb.id     = s_ctrl.axes[index].cfg.id;
  fb.length = 8U;
  fb.data[0] = (uint8_t)(p >> 8);
  fb.data[1] = (uint8_t)p;
  fb.data[2] = (uint8_t)(v >> 4);
  fb.data[3] = (uint8_t)(v << 4);
  fb.data[5] = 65U;
  fb.data[7] = 1U;
  DogController_ProcessFeedbackFrame(&s_ctrl, &fb, s_tick);
}

static void test_axis_limit_control(void)
{
  const float lower[12] = {-30, -90, -90, -30, -90, -90, -30, -90, -90, -30, -90, -90};
  const float upper[12] = {60, 0, 90, 60, 0, 90, 60, 0, 90, 60, 0, 90};
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_ctrl.axes[i].cfg.position_min_deg == lower[i]);
    assert(s_ctrl.axes[i].cfg.position_max_deg == upper[i]);
    for (unsigned mode = 0; mode < 3U; mode++) {
      for (unsigned reverse = 0; reverse < 2U; reverse++) {
        MotorAxisState motor = s_ctrl.axes[i];
        float start = (reverse ? upper[i] : lower[i]) * MOTOR_DEG_TO_RAD;
        float endpoint = (reverse ? lower[i] : upper[i]) * MOTOR_DEG_TO_RAD;
        motor.command_position_rad = start;
        motor.target_position_rad = (mode == 2U) ? start : endpoint;
        motor.position_speed_rad_s = 0.3f;
        motor.velocity_mode = (mode == 2U) ? 1U : 0U;
        motor.position_speed_mode = (mode == 1U) ? 1U : 0U;
        motor.velocity_command_rad_s = reverse ? -0.3f : 0.3f;
        motor.feedback_seen = 1U;
        uint8_t frame[8];
        for (unsigned n = 0; n < 2200U; n++) {
          s_tick += 5U;
          motor.last_feedback_tick = s_tick;
          motor.feedback_position_rad = motor.command_position_rad;
          float previous = motor.command_position_rad;
          DogController_RunMotorControl(&s_ctrl, &motor, s_tick, 0.005f, frame);
          assert(motor.command_position_rad >= lower[i] * MOTOR_DEG_TO_RAD);
          assert(motor.command_position_rad <= upper[i] * MOTOR_DEG_TO_RAD);
          if (mode != 0U) {
            assert(fabsf(motor.command_position_rad - previous) <= 0.001501f);
          } else {
            assert(fabsf(motor.command_position_rad - endpoint) < 0.00001f);
            assert(fabsf(motor.command_velocity_rad_s) < 0.00001f);
            assert(fabsf(native_velocity(frame)) < 0.003f);
          }
          float output = native_position(frame) / motor.cfg.gear_ratio * motor.cfg.direction * MOTOR_RAD_TO_DEG +
                         motor.cfg.drive_zero_angle_deg;
          assert(output >= lower[i] && output <= upper[i]);
        }
        assert(fabsf(motor.command_position_rad - endpoint) < 0.00001f);
        assert(fabsf(motor.command_velocity_rad_s) < 0.00001f);
        assert(fabsf(native_velocity(frame)) < 0.003f);
        if (mode == 2U) {
          motor.velocity_command_rad_s = -motor.velocity_command_rad_s;
          motor.feedback_position_rad = endpoint;
          motor.last_feedback_tick = s_tick += 5U;
          DogController_RunMotorControl(&s_ctrl, &motor, s_tick, 0.005f, frame);
          assert(reverse ? motor.command_position_rad > endpoint : motor.command_position_rad < endpoint);
        }
      }
    }
  }
  puts("PASS: 12 axes (A..F, a..f) limits, MIT PD / pos+speed / velocity modes and endpoint holds.");
}

int main(void)
{
  MotorMock_Init(&s_drv, &s_mock);
  const ClockOps clk = { .get_tick_ms = mock_tick, .delay_ms = mock_delay };
  DogController_Init(&s_ctrl, &s_drv, NULL, NULL, NULL, &clk);

  uint8_t frames[MOTOR_COUNT][8];
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    s_ctrl.axes[i].target_position_rad  = -15.0f * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[i].command_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[i].velocity_mode = 1U;
    s_ctrl.axes[i].velocity_command_rad_s = 0.3f;
    DogController_RunMotorControl(&s_ctrl, &s_ctrl.axes[i], s_tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_velocity(frames[0]) + 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[1]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[2]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[3]) - 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[4]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[5]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[6]) + 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[7]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[8]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[9]) - 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[10]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[11]) + 0.3f) < 0.005f);

  const float sample_deg[12] = {30, -30, 20, 30, -30, 20, 30, -30, 20, 30, -30, 20};
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    s_ctrl.axes[i].velocity_mode = 0U;
    s_ctrl.axes[i].position_speed_mode = 0U;
    DogController_ResetPositionReference(&s_ctrl.axes[i]);
    s_ctrl.axes[i].target_position_rad = sample_deg[i] * MOTOR_DEG_TO_RAD;
  }
  for (unsigned step = 0; step < 10U; step++) {
    s_tick += 5U;
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
      DogController_RunMotorControl(&s_ctrl, &s_ctrl.axes[i], s_tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_position(frames[0]) * MOTOR_RAD_TO_DEG - 90.0f) < 0.03f);
  assert(fabsf(native_position(frames[1]) * MOTOR_RAD_TO_DEG + 30.0f) < 0.03f);
  assert(fabsf(native_position(frames[2]) * MOTOR_RAD_TO_DEG + 20.0f) < 0.03f);
  assert(fabsf(native_position(frames[3]) * MOTOR_RAD_TO_DEG + 90.0f) < 0.03f);
  assert(fabsf(native_position(frames[4]) * MOTOR_RAD_TO_DEG - 30.0f) < 0.03f);
  assert(fabsf(native_position(frames[5]) * MOTOR_RAD_TO_DEG - 20.0f) < 0.03f);
  assert(fabsf(native_position(frames[6]) * MOTOR_RAD_TO_DEG - 90.0f) < 0.03f);
  assert(fabsf(native_position(frames[7]) * MOTOR_RAD_TO_DEG + 30.0f) < 0.03f);
  assert(fabsf(native_position(frames[8]) * MOTOR_RAD_TO_DEG - 20.0f) < 0.03f);
  assert(fabsf(native_position(frames[9]) * MOTOR_RAD_TO_DEG + 90.0f) < 0.03f);
  assert(fabsf(native_position(frames[10]) * MOTOR_RAD_TO_DEG - 30.0f) < 0.03f);
  assert(fabsf(native_position(frames[11]) * MOTOR_RAD_TO_DEG + 20.0f) < 0.03f);

  const char *expected_labels = MOTOR_COMMAND_AXIS_LABELS;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    const MotorAxisState *m = &s_ctrl.axes[i];
    assert(m->cfg.axis_label == expected_labels[i]);
    assert(m->cfg.display_id == i + 1U);
    assert(m->cfg.bus == (i < 6U ? MOTOR_CAN_BUS_1 : MOTOR_CAN_BUS_2));
    assert(m->cfg.id == (i % 6U) + 1U);
    inject_feedback(i, (sample_deg[i] - m->cfg.drive_zero_angle_deg) * m->cfg.gear_ratio * m->cfg.direction,
                    0.3f * m->cfg.gear_ratio * m->cfg.direction);
    assert(DogController_FindAxisIndex(&s_ctrl, m->cfg.bus, m->cfg.id) == (int)i);
    if (i >= 6U) {
      const MotorAxisState *front = &s_ctrl.axes[i - 6U];
      assert(m->cfg.gear_ratio == front->cfg.gear_ratio);
      assert(m->cfg.direction == (i % 3U == 2U ? -front->cfg.direction : front->cfg.direction));
      assert(m->cfg.drive_zero_angle_deg == front->cfg.drive_zero_angle_deg);
      assert(m->cfg.position_min_deg == front->cfg.position_min_deg);
      assert(m->cfg.position_max_deg == front->cfg.position_max_deg);
      assert(m->cfg.mit_kp == front->cfg.mit_kp && m->cfg.mit_kd == front->cfg.mit_kd);
      assert(!memcmp(m->cfg.range, front->cfg.range, sizeof(*m->cfg.range)));
    }
  }
  assert(DogController_FindAxisIndex(&s_ctrl, 0, 0) == -1 && DogController_FindAxisIndex(&s_ctrl, 0, 7) == -1);
  assert(DogController_FindAxisIndex(&s_ctrl, 1, 0) == -1 && DogController_FindAxisIndex(&s_ctrl, 1, 7) == -1);

  float position_lsb_deg = (MOTOR_THETA_MAX - MOTOR_THETA_MIN) / 65535.0f * MOTOR_RAD_TO_DEG;
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
    assert(fabsf(s_ctrl.axes[i].feedback_position_rad * MOTOR_RAD_TO_DEG - sample_deg[i]) <
           position_lsb_deg / s_ctrl.axes[i].cfg.gear_ratio + 0.0001f);

  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    inject_feedback(i, 0.0f, 0.0f);
    assert(fabsf(s_ctrl.axes[i].feedback_position_rad * MOTOR_RAD_TO_DEG -
                 s_ctrl.axes[i].cfg.drive_zero_angle_deg) <
           position_lsb_deg / s_ctrl.axes[i].cfg.gear_ratio + 0.0001f);
  }

  for (unsigned index = 0; index < MOTOR_COUNT; index++) {
    for (int angle = -110; angle <= 80; angle += 5) {
      for (int velocity = -1; velocity <= 1; velocity++) {
        const MotorAxisState *m = &s_ctrl.axes[index];
        pack_axis_mit(m, (float)angle * MOTOR_DEG_TO_RAD, (float)velocity * 0.5f, 30.0f, 2.0f, 0.0f, frames[index]);
        float output = native_position(frames[index]) / m->cfg.gear_ratio * m->cfg.direction * MOTOR_RAD_TO_DEG +
                       m->cfg.drive_zero_angle_deg;
        assert(output >= m->cfg.position_min_deg && output <= m->cfg.position_max_deg);
        assert(fabsf(native_velocity(frames[index]) - (float)velocity * 0.5f * m->cfg.gear_ratio * m->cfg.direction) < 0.005f);
      }
    }
  }

  test_twelve_motor_dual_can();
  puts("PASS: twelve motor conversions, dual-FDCAN broadcast slots, startup rollback and timeout recovery.");
  test_axis_limit_control();
  return 0;
}
