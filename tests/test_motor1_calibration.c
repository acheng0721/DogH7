/* Actual calibration command handlers, CDC callbacks, startup and broadcast via real App/. */
#include "usb_motor_fixture.h"

static void near(float a, float b) { assert(fabsf(a - b) < 0.0002f); }
static void service(void) { DogController_ServiceHost(&s_ctrl, tick); drain_tx(); }

static void command(const char *text)
{
  output_length = 0;
  output[0] = 0;
  size_t n = strlen(text);
  while (n) {
    uint32_t part = n > 64U ? 64U : (uint32_t)n;
    send_bytes(text, part);
    service();
    text += part;
    n -= part;
  }
}

static void feedback(float output_angle, float speed)
{
  MotorAxisState *m = &s_ctrl.axes[0];
  m->feedback_seen = 1U;
  m->last_feedback_tick = tick;
  m->feedback_status = 1U;
  m->feedback_sequence++;
  m->feedback_position_rad = output_angle * MOTOR_DEG_TO_RAD;
  m->feedback_velocity_rad_s = speed;
}

static void assert_only_slot1(void)
{
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  for (unsigned slot = 1U; slot < 8U; slot++) {
    assert(!memcmp(s_mock.last_broadcast[0] + slot * 8U, neutral, 8U));
  }
}

static float native_degrees(void)
{
  const uint8_t *t = s_mock.last_broadcast[0];
  return Motorevo_UnmapU16((uint16_t)(((uint16_t)t[0] << 8) | t[1]), -12.5f, 12.5f) * MOTOR_RAD_TO_DEG;
}

static void settle(float angle)
{
  for (unsigned n = 0; n < 60U; n++) {
    tick += 5U;
    feedback(angle, 0.0f);
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    assert_only_slot1();
  }
}

static void can_feedback(float angle, float speed, float torque)
{
  const MotorAxisState *m = &s_ctrl.axes[0];
  uint16_t p = Motorevo_MapU16(angle * MOTOR_DEG_TO_RAD * m->cfg.gear_ratio,
                               m->cfg.range->theta_min, m->cfg.range->theta_max);
  uint16_t v = Motorevo_MapU12(speed * m->cfg.gear_ratio,
                               m->cfg.range->velocity_min, m->cfg.range->velocity_max);
  uint16_t t = Motorevo_MapU12(torque, m->cfg.range->torque_min, m->cfg.range->torque_max);
  MotorFeedbackFrame fb = {0};
  fb.bus = 0U;
  fb.id = 1U;
  fb.length = 8U;
  fb.data[0] = (uint8_t)(p >> 8);
  fb.data[1] = (uint8_t)p;
  fb.data[2] = (uint8_t)(v >> 4);
  fb.data[3] = (uint8_t)(((v & 15U) << 4) | (t >> 8));
  fb.data[4] = (uint8_t)t;
  fb.data[5] = 65U;
  fb.data[7] = 1U;
  DogController_ProcessFeedbackFrame(&s_ctrl, &fb, tick);
}

static void test_motion_torque_log(void)
{
  can_feedback(5.0f, 0.0f, 0.1f);
  command("VA-0.1Z");
  can_feedback(5.0f, -0.1f, -0.9f);
  float peak = fabsf(s_ctrl.axes[0].feedback_torque_nm);
  tick += 5U;
  can_feedback(4.97f, -0.1f, 0.2f);
  near(s_ctrl.motor1_torque_peak_nm, peak);
  s_ctrl.next_feedback_tick = tick;
  output_length = 0;
  output[0] = 0;
  service();
  assert(strstr(output, "TORQUE A angle=") && strstr(output, "torque_motor="));
  char value[24], expected[48];
  Telemetry_FormatFloat(value, sizeof(value), peak, 3U);
  snprintf(expected, sizeof(expected), "peak_abs=%s Nm", value);
  assert(strstr(output, expected));
  assert(!strstr(output, "MODE ") && !strstr(output, "CAL A "));
  output_length = 0;
  output[0] = 0;
  tick += 20U;
  service();
  assert(output_length == 0U);
  tick += 20U;
  can_feedback(0.0f, 0.0f, 0.2f);
  DogController_RunControlCycle(&s_ctrl, tick);
  service();
  assert(DogFsm_IsMotionActive(&s_ctrl.fsm) && output_length == 0U);
  can_feedback(5.0f, 0.0f, 0.1f);
  command("VA0.1Z");
  assert(s_ctrl.motor1_torque_peak_nm < 0.2f);
  s_ctrl.last_position_update_tick = tick;
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  near(s_ctrl.axes[0].command_velocity_rad_s, 0.1f);
  tick += 15U;
  can_feedback(5.0f, 0.0f, 0.2f);
  service();
  assert(strstr(output, "TORQUE A angle=") && strstr(output, "cmd_v=+0.100 rad/s"));
  command("SZ");
  assert(!DogFsm_IsMotionActive(&s_ctrl.fsm));
  tick += 20U;
  feedback(5.0f, 0.0f);
  s_ctrl.axes[0].feedback_torque_nm = -0.25f;
  output_length = 0;
  output[0] = 0;
  service();
  assert(output_length == 0U);
  command("QZ");
  assert(strstr(output, "A(id=1) angle=+5.00 deg") && strstr(output, "torque_motor=-0.250 Nm"));
  assert(!strstr(output, "TORQUE A"));
}

static void test_sticky_feedback_keeps_velocity_reference(void)
{
  can_feedback(5.0f, 0.0f, 0.1f);
  s_ctrl.last_position_update_tick = tick;
  command("VA0.1Z");
  float previous = s_ctrl.axes[0].command_position_rad;
  for (unsigned n = 0; n < 120U; n++) {
    tick += 5U;
    can_feedback(n < 60U ? 5.0f : 6.5f, n < 60U ? 0.002f : 0.3f, n < 60U ? 0.9f : 0.2f);
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    drain_tx();
    near(s_ctrl.axes[0].command_velocity_rad_s, 0.1f);
    near(s_ctrl.axes[0].command_position_rad - previous, 0.0005f);
    previous = s_ctrl.axes[0].command_position_rad;
    assert(s_ctrl.motor1_home.state == HOME_IDLE);
    assert_only_slot1();
    const uint8_t *t = s_mock.last_broadcast[0];
    uint16_t raw = (uint16_t)(((uint16_t)t[2] << 4) | (t[3] >> 4));
    assert(fabsf(Motorevo_UnmapU12(raw, MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX) -
                 0.1f * MOTOR1_GEAR_RATIO) < 0.005f);
  }
  assert(strstr(output, "cmd_v=+0.100 rad/s | ref="));
  assert(strstr(output, "gap_max=5 ms | late=0 | tx_busy=0"));
  assert(s_ctrl.motor1_control_max_gap_ms == 5U);
  command("SZ");
  settle(6.5f);
}

static void assert_stopped_at_contact(float angle, float zero)
{
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  MotorAxisState *motor = &s_ctrl.axes[0];
  assert(s_ctrl.motor1_home.state == HOME_DONE && !MotorHoming_Active(&s_ctrl.motor1_home));
  assert(s_ctrl.fsm.state == DOG_STATE_IDLE);
  near(s_ctrl.motor1_home.contact_rad, angle * MOTOR_DEG_TO_RAD);
  near(motor->command_position_rad, s_ctrl.motor1_home.contact_rad);
  near(motor->command_velocity_rad_s, 0.0f);
  near(motor->position_zero_rad, zero);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, sizeof(neutral)));
  assert_only_slot1();
  assert(strstr(output, "OK HOME A DONE ZERO_UNCHANGED"));
}

static void reach_home_seek(float angle)
{
  const float speed = s_ctrl.motor1_home.config.speed_rad_s;
  tick = s_ctrl.motor1_home.start_tick + 250U;
  feedback(s_ctrl.motor1_home.start_rad * MOTOR_RAD_TO_DEG - 0.30f, -speed);
  s_ctrl.axes[0].feedback_torque_nm = 0.1f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert(s_ctrl.motor1_home.state == HOME_APPROACH);
  tick += (uint32_t)(5.0f * MOTOR_DEG_TO_RAD / speed * 1000.0f);
  feedback(angle, -speed);
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert(s_ctrl.motor1_home.state == HOME_SEEK);
}

static void test_reported_homing_command(void)
{
  MotorAxisState *motor = &s_ctrl.axes[0];
  feedback(5.0f, 0.0f);
  motor->feedback_torque_nm = 0.10f;
  command("HAT0.80V0.31D7M1.20Z");
  assert(strstr(output, "ERR HOME CONFIG"));
  assert(strstr(output, "T=+0.800 V=+0.310 D=+7.00 M=+1.200"));
  assert(strstr(output, "V_allowed=0.005..0.300 rad/s"));
  assert(s_ctrl.fsm.state == DOG_STATE_IDLE);
  feedback(10.0f, 0.0f);
  motor->feedback_torque_nm = 0.95f;
  s_ctrl.last_position_update_tick = tick;
  command("HAT0.90V0.30D7M1.20Z");
  assert(strstr(output, "OK HOME A START") && !strstr(output, "ERR "));
  assert(strstr(output, "HOME A STARTUP | reason=NONE"));
  assert(!strstr(output, "MODE ") && !strstr(output, "CAL A "));
  assert(s_ctrl.motor1_home.state == HOME_STARTUP);
  near(s_ctrl.motor1_home.config.speed_rad_s, 0.30f);
  near(s_ctrl.motor1_home.config.contact_nm, 0.90f);
  near(s_ctrl.motor1_home.config.abort_nm, 1.20f);
  near(s_ctrl.motor1_home.floor_rad, 3.0f * MOTOR_DEG_TO_RAD);
  tick += 5U;
  feedback(10.0f, 0.0f);
  motor->feedback_torque_nm = 1.1f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(s_ctrl.motor1_home.state == HOME_STARTUP);
  near(motor->command_velocity_rad_s, -0.006f);
  reach_home_seek(4.7f);
  assert(strstr(output, "HOME A APPROACH | reason=NONE"));
  assert(strstr(output, "HOME A SEEK | reason=NONE"));
  const uint8_t *t = s_mock.last_broadcast[0];
  uint16_t v = (uint16_t)(((uint16_t)t[2] << 4) | (t[3] >> 4));
  assert(Motorevo_UnmapU12(v, MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX) < -0.29f * motor->cfg.gear_ratio);
  tick += 5U;
  feedback(4.0f, -0.30f);
  motor->feedback_torque_nm = -0.91f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert_stopped_at_contact(4.0f, 0.0f);
  assert(strstr(output, "HOME A DONE | reason=NONE | contact=+4.00 deg | contact_torque_motor=-0.910 Nm"));
}

static void test_low_torque_homing(void)
{
  MotorAxisState *motor = &s_ctrl.axes[0];
  feedback(35.5f, 0.0f);
  motor->feedback_torque_nm = 0.11f;
  s_ctrl.last_position_update_tick = tick;
  command("HAT0.30V0.03D8M0.60Z");
  assert(s_ctrl.motor1_home.state == HOME_STARTUP);
  reach_home_seek(30.1f);
  MotorAxisState velocity_motor = *motor;
  velocity_motor.velocity_mode = 1U;
  velocity_motor.velocity_command_rad_s = -0.03f;
  for (unsigned i = 0; i < 30U; i++) {
    tick += 5U;
    float angle = 30.1f - (float)i * 0.03f * 0.005f * MOTOR_RAD_TO_DEG;
    feedback(angle, -0.03f);
    motor->feedback_torque_nm = (i == 6U) ? -0.29f : -0.11f;
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    velocity_motor.last_feedback_tick = tick;
    velocity_motor.feedback_position_rad = motor->feedback_position_rad;
    uint8_t original[8];
    DogController_RunMotorControl(&s_ctrl, &velocity_motor, tick, 0.005f, original);
    assert(!memcmp(s_mock.last_broadcast[0], original, 8U) && s_ctrl.motor1_home.state == HOME_SEEK);
    assert_only_slot1();
  }
  tick += 5U;
  feedback(29.6f, -0.03f);
  motor->feedback_torque_nm = -0.31f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert_stopped_at_contact(29.6f, 0.0f);
  tick += 6000U;
  output_length = 0;
  output[0] = 0;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(s_ctrl.motor1_home.state == HOME_DONE && output_length == 0U);
  feedback(29.875f, 0.0f);
  motor->feedback_torque_nm = 0.11f;
  command("HAT0.30V0.03D8M0.60Z");
  tick += 5U;
  feedback(29.7f, -0.03f);
  motor->feedback_torque_nm = -0.625f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert(s_ctrl.motor1_home.error == HOME_OVER_TORQUE && s_ctrl.fsm.state == DOG_STATE_IDLE);
  command("QZ");
  assert(strstr(output, "reason=OVER_TORQUE | trip_torque_motor=-0.625 Nm | phase=STARTUP"));
}

static void test_seek_abort_and_limits(void)
{
  MotorAxisState *motor = &s_ctrl.axes[0];
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  for (unsigned mode = 0; mode < 3U; mode++) {
    feedback(10.0f, 0.0f);
    motor->feedback_torque_nm = 0.05f;
    command("HAT0.80V0.30D7M1.20Z");
    reach_home_seek(4.7f);
    if (mode == 0U) {
      tick += 5U;
      feedback(4.0f, -0.3f);
      motor->feedback_torque_nm = -1.2f;
      service();
      DogController_RunControlCycle(&s_ctrl, tick);
      drain_tx();
      assert(s_ctrl.motor1_home.error == HOME_OVER_TORQUE);
      assert(strstr(output, "trip_torque_motor=-1.200 Nm | phase=SEEK"));
    } else if (mode == 1U) {
      tick += 5U;
      feedback(2.8f, -0.3f);
      service();
      DogController_RunControlCycle(&s_ctrl, tick);
      drain_tx();
      assert(s_ctrl.motor1_home.error == HOME_TRAVEL);
    } else {
      tick = s_ctrl.motor1_home.start_tick + 120000U;
      feedback(4.0f, 0.0f);
      motor->feedback_torque_nm = 0.1f;
      service();
      DogController_RunControlCycle(&s_ctrl, tick);
      drain_tx();
      assert(s_ctrl.motor1_home.error == HOME_TIMEOUT);
      assert(strstr(output, "reason=TIMEOUT | phase=SEEK"));
    }
    assert(s_ctrl.motor1_home.failed_state == HOME_SEEK && s_ctrl.fsm.state == DOG_STATE_IDLE);
    assert(!strstr(output, "OK HOME A DONE"));
    assert(!memcmp(s_mock.last_broadcast[0], neutral, sizeof(neutral)));
    assert_only_slot1();
  }

  output_length = 0;
  output[0] = 0;
  feedback(89.0f, 0.0f);
  motor->feedback_torque_nm = 0.05f;
  command("HAT0.80V0.30D7M1.20Z");
  reach_home_seek(83.7f);
  tick += 5U;
  feedback(83.0f, -0.3f);
  motor->feedback_torque_nm = 0.9f;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  drain_tx();
  assert_stopped_at_contact(83.0f, 0.0f);
}

static void test_automatic_home(void)
{
  MotorAxisState *m = &s_ctrl.axes[0];
  m->position_zero_rad = 1.25f * MOTOR_DEG_TO_RAD;
  float original_zero = m->position_zero_rad;
  feedback(5.0f, 0.0f);
  m->feedback_torque_nm = 0.05f;
  command("HAT0.4V0.03D10M1.2Z");
  assert(strstr(output, "OK HOME A START") && s_ctrl.motor1_home.state == HOME_STARTUP);
  command("AL40V.03Z");
  assert(strstr(output, "ERR HOME BUSY"));
  command("HAT0.4V0.03D10M1.2Z");
  assert(strstr(output, "ERR HOME BUSY"));
  float position = 5.0f * MOTOR_DEG_TO_RAD, stop = -2.0f * MOTOR_DEG_TO_RAD;
  for (unsigned n = 0; n < 3000U && MotorHoming_Active(&s_ctrl.motor1_home); n++) {
    float actual = fmaxf(stop, s_ctrl.motor1_home.reference_rad);
    float velocity = (actual - position) / 0.005f;
    float torque = 0.05f + fmaxf(0.0f, stop - s_ctrl.motor1_home.reference_rad) * 90.0f;
    position = actual;
    tick += 5U;
    feedback(actual * MOTOR_RAD_TO_DEG, velocity);
    m->feedback_torque_nm = torque;
    output_length = 0;
    output[0] = 0;
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    drain_tx();
    assert_only_slot1();
    assert(s_ctrl.motor1_home.velocity_rad_s <= 0.0f);
    assert(!strstr(output, "MODE ") && !strstr(output, "CAL A "));
  }
  assert_stopped_at_contact(-2.0f, original_zero);
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  float stopped = m->feedback_position_rad;
  near(stopped, stop);
  output_length = 0;
  output[0] = 0;
  for (unsigned n = 0; n < 60U; n++) {
    tick += 5U;
    feedback(stopped * MOTOR_RAD_TO_DEG, 0.012f);
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
    assert_only_slot1();
  }
  assert(output_length == 0U);
  tick += 6000U;
  output_length = 0;
  output[0] = 0;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(s_ctrl.motor1_home.state == HOME_DONE && output_length == 0U);
  command("QZ");
  assert(strstr(output, "HOME A DONE | reason=NONE | contact=-2.00 deg | contact_torque_motor="));
  command("SZ");
  assert(s_ctrl.motor1_home.state == HOME_DONE);
  settle(stopped * MOTOR_RAD_TO_DEG);
  command("OAZ");
  assert(strstr(output, "OK ZERO A RAM_ONLY"));
  near(m->position_zero_rad, original_zero + stopped);
  assert(s_ctrl.motor1_home.state == HOME_IDLE);
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(fabsf(native_degrees() - (stopped + original_zero) * m->cfg.gear_ratio * MOTOR_RAD_TO_DEG) < 0.03f);
  m->position_zero_rad = 0.0f;
  feedback(5.0f, 0.0f);
  m->feedback_torque_nm = 0.05f;
  command("HAT0.4V0.03D10M1.2Z");
  tick += 5U;
  feedback(-1.0f, 0.0f);
  service();
  command("SZ");
  assert(s_ctrl.motor1_home.error == HOME_CANCELLED);
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
  near(m->position_zero_rad, 0.0f);
  feedback(5.0f, 0.0f);
  command("HAT0.4V0.03D10M1.2Z");
  tick += 51U;
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(s_ctrl.motor1_home.error == HOME_FEEDBACK && s_ctrl.fsm.state == DOG_STATE_IDLE);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
}

static void test_outside_limits(void)
{
  const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  const char *motion[] = {"VA0.3Z", "VA-0.3Z", "AL10V0.30Z", "HAT0.90V0.30D30M1.20Z"};
  MotorAxisState *motor = &s_ctrl.axes[0];
  feedback(20.0f, 0.0f);
  command("SZ");
  feedback(-10.0f, 0.0f);
  for (unsigned i = 0; i < sizeof(motion) / sizeof(motion[0]); i++) {
    command(motion[i]);
    assert(strstr(output, "ERR POS_LIMIT A\r\n"));
    assert(!DogFsm_IsMotionActive(&s_ctrl.fsm) && !MotorHoming_Active(&s_ctrl.motor1_home));
    near(motor->target_position_deg, 20.0f);
    DogController_RunControlCycle(&s_ctrl, tick);
    assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
  }

  command("SZ");
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
  near(motor->target_position_deg, -10.0f);

  can_feedback(0.0f, 0.0f, 0.1f);
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
  command("VA0.3Z");
  assert(DogFsm_IsMotionActive(&s_ctrl.fsm) && !strstr(output, "ERR "));
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  near(motor->command_velocity_rad_s, 0.3f);

  feedback(95.1f, 0.0f);
  output_length = 0;
  output[0] = 0;
  service();
  assert(!DogFsm_IsMotionActive(&s_ctrl.fsm) && strstr(output, "ERR POS_LIMIT A"));
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
}

static void test_limit_margin_recovery(void)
{
  MotorAxisState *motor = &s_ctrl.axes[0];
  const float positions[] = {-5.0f, 95.0f};
  const char *inward[] = {"VA0.3Z", "VA-0.3Z"};
  const char *outward[] = {"VA-0.3Z", "VA0.3Z"};
  for (unsigned i = 0; i < 2U; i++) {
    float angle = positions[i];
    float speed = (i == 0U) ? 0.3f : -0.3f;
    feedback(angle, 0.0f);
    command("SZ");
    command(inward[i]);
    assert(!strstr(output, "ERR ") && DogFsm_IsMotionActive(&s_ctrl.fsm));
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD);
    s_ctrl.last_position_update_tick = tick;
    tick += 5U;
    DogController_RunControlCycle(&s_ctrl, tick);
    near(motor->command_velocity_rad_s, speed);
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD + speed * 0.005f);
    assert(fabsf(native_degrees() / motor->cfg.gear_ratio -
                 (angle + speed * 0.005f * MOTOR_RAD_TO_DEG)) < 0.03f);

    feedback(angle, 0.0f);
    command("SZ");
    tick += 5U;
    DogController_RunControlCycle(&s_ctrl, tick);
    assert(fabsf(native_degrees() / motor->cfg.gear_ratio - angle) < 0.03f);
    command(outward[i]);
    assert(!strstr(output, "ERR "));
    tick += 5U;
    DogController_RunControlCycle(&s_ctrl, tick);
    near(motor->command_velocity_rad_s, 0.0f);
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD);
  }

  feedback(-4.0f, 0.0f);
  command("SZ");
  command("AL10V0.15Z");
  assert(!strstr(output, "ERR "));
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  near(motor->command_velocity_rad_s, 0.15f);
  assert(fabsf(native_degrees() / motor->cfg.gear_ratio -
               (-4.0f + 0.15f * 0.005f * MOTOR_RAD_TO_DEG)) < 0.03f);

  feedback(10.0f, 0.0f);
  command("VA0.3Z");
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  feedback(-4.0f, 0.0f);
  command("VA0.3Z");
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  near(motor->command_position_rad, -4.0f * MOTOR_DEG_TO_RAD + 0.3f * 0.005f);
  command("SZ");
}

static void test_drive_zero(void)
{
  MotorAxisState *motor = &s_ctrl.axes[0];
  feedback(-10.0f, 0.0f);
  command("SZ");
  settle(-10.0f);
  command("ZEROB\n");
  assert(strstr(output, "ERR ZERO_AXIS") && s_mock.zero_start_count == 0U);

  command("ZEROA\n");
  assert(s_mock.zero_start_count == 1U && s_mock.last_zero_node_id == 1U);
  assert(!strstr(output, "OK ZERO"));
  s_mock.zero_tx_pending = 0U;
  s_mock.zero_tx_ok = 1U;
  service();
  tick += MOTOR_ZERO_FLASH_MS;
  feedback(0.0f, 0.0f);
  service();
  assert(strstr(output, "OK ZERO A FLASH"));
  DogController_RunControlCycle(&s_ctrl, tick);
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  assert(!memcmp(s_mock.last_broadcast[0], neutral, 8U));
  assert_only_slot1();
  assert(motor->control_output_suspended);

  command("AL1V.03Z");
  assert(!motor->control_output_suspended && !strstr(output, "ERR "));
  tick += 5U;
  DogController_RunControlCycle(&s_ctrl, tick);
  assert(memcmp(s_mock.last_broadcast[0], neutral, 8U));
}

int main(void)
{
  init_fixture_controller();
  assert(MOTOR_COUNT == 1U);
  assert(DogController_TryStartup(&s_ctrl) == BSP_OK);
  assert(s_mock.op_count == 4U);
  assert(s_mock.ops[0].op == MOTOR_MOCK_OP_DISABLE && s_mock.ops[1].op == MOTOR_MOCK_OP_SET_MIT &&
         s_mock.ops[2].op == MOTOR_MOCK_OP_CLEAR_FAULT && s_mock.ops[3].op == MOTOR_MOCK_OP_ENABLE);
  configure();
  service();
  output_length = 0;
  output[0] = 0;
  for (unsigned n = 0; n < 40U; n++) { tick += 5U; service(); }
  assert(output_length == 0U);
  s_ctrl.startup_stage = "DISABLE";
  s_ctrl.startup_failure_stage = "SET_MIT";
  s_ctrl.startup_failure_status = BSP_TIMEOUT;
  s_ctrl.startup_diag.tx_error_cnt = 128U;
  s_ctrl.startup_diag.last_error_code = 3U;
  command("QZ");
  assert(strstr(output, "CAN A STARTUP stage=DISABLE last_failure=SET_MIT result=TIMEOUT"));
  assert(strstr(output, "TEC=128 REC=0 BO=0 LEC=3 DLEC=0"));
  assert(!DogFsm_IsControlActive(&s_ctrl.fsm));
  DogController_MarkReady(&s_ctrl, tick);
  DogController_RunControlCycle(&s_ctrl, tick);
  assert_only_slot1();
  assert(DogController_FindAxisIndex(&s_ctrl, 0, 1) == 0);
  for (unsigned id = 2U; id <= 6U; id++) assert(DogController_FindAxisIndex(&s_ctrl, 0, id) == -1);
  command("QZ");
  assert(strstr(output, "MODE MOTOR1_CALIBRATION\r\n"));
  assert(strstr(output, MOTOR1_GEAR_RATIO == 1.0f ? "CAL A gear=+1.000" : "CAL A gear=+3.000"));
  assert(strstr(output, "auto_zero=OFF | home_v_max=0.300 rad/s | logic=STOP_ON_CONTACT"));
  assert(strstr(output, "home_arm_deg=5.00"));
  assert(strstr(output, "CAN A READY | TEC=0 REC=0 BO=0 LEC=0 DLEC=0"));
  assert(strstr(output, "A(id=1) NO_DATA") && !strstr(output, "B(id=2)"));
  command("AL20V0.03Z");
  assert(strstr(output, "ERR FEEDBACK"));
  test_reported_homing_command();
  test_low_torque_homing();
  test_seek_abort_and_limits();
  test_motion_torque_log();
  test_sticky_feedback_keeps_velocity_reference();
  feedback(30.0f, 0.0f);
  s_ctrl.axes[0].feedback_status = 0U;
  command("AL20V0.03Z");
  assert(strstr(output, "ERR FEEDBACK"));
  feedback(30.0f, 0.0f);
  command("AL20V0.03Z");
  assert(!strstr(output, "ERR "));
  near(s_ctrl.axes[0].target_position_deg, 20.0f);
  tick += 5U;
  feedback(30.0f, 0.0f);
  service();
  DogController_RunControlCycle(&s_ctrl, tick);
  assert_only_slot1();
  assert(native_degrees() < 30.0f * MOTOR1_GEAR_RATIO && native_degrees() > 30.0f * MOTOR1_GEAR_RATIO - 0.1f);
  command("AL20V0.03BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3Z");
  assert(strstr(output, "ERR FORMAT"));
  near(s_ctrl.axes[0].target_position_deg, 20.0f);
  command("AL-1V.03Z");
  assert(strstr(output, "ERR RANGE"));
  command("AL90V.03Z");
  assert(!strstr(output, "ERR "));
  command("AL90.1V.03Z");
  assert(strstr(output, "ERR RANGE"));
  near(s_ctrl.axes[0].target_position_deg, 90.0f);
  command("VA-0.03Z");
  assert(!strstr(output, "ERR "));
  near(s_ctrl.axes[0].velocity_command_rad_s, -0.03f);
  command("OAZ");
  assert(strstr(output, "ERR ZERO_MOVING"));
  near(s_ctrl.axes[0].position_zero_rad, 0.0f);
  command("SZ");
  command("OAZ");
  assert(strstr(output, "ERR ZERO_MOVING"));
  settle(30.0f);
  command("OAZ");
  assert(strstr(output, "OK ZERO A RAM_ONLY"));
  near(s_ctrl.axes[0].position_zero_rad, 30.0f * MOTOR_DEG_TO_RAD);
  near(s_ctrl.axes[0].feedback_position_rad, 0.0f);
  DogController_RunControlCycle(&s_ctrl, tick);
  assert_only_slot1();
  assert(fabsf(native_degrees() - 30.0f * MOTOR1_GEAR_RATIO) < 0.03f);

  uint16_t raw = Motorevo_MapU16(30.0f * MOTOR1_GEAR_RATIO * MOTOR_DEG_TO_RAD, -12.5f, 12.5f);
  MotorFeedbackFrame fb = {0};
  fb.bus = 0U;
  fb.id = 1U;
  fb.length = 8U;
  fb.data[0] = (uint8_t)(raw >> 8);
  fb.data[1] = (uint8_t)raw;
  fb.data[2] = 0x7FU;
  fb.data[3] = 0xF7U;
  fb.data[4] = 0xFFU;
  fb.data[5] = 65U;
  fb.data[7] = 1U;
  DogController_ProcessFeedbackFrame(&s_ctrl, &fb, tick);
  assert(fabsf(s_ctrl.axes[0].feedback_position_rad) < 0.0002f);
  command("AL1V.03Z");
  assert(!strstr(output, "ERR "));
  for (unsigned n = 0; n < 150U; n++) {
    tick += 5U;
    feedback(s_ctrl.axes[0].command_position_rad * MOTOR_RAD_TO_DEG, 0.0f);
    service();
    DogController_RunControlCycle(&s_ctrl, tick);
    assert_only_slot1();
  }
  assert(fabsf(native_degrees() - 31.0f * MOTOR1_GEAR_RATIO) < 0.03f);
  command("SZ");
  settle(1.0f);
  s_ctrl.axes[0].feedback_status = 3U;
  command("OAZ");
  assert(strstr(output, "ERR FEEDBACK"));
  near(s_ctrl.axes[0].position_zero_rad, 30.0f * MOTOR_DEG_TO_RAD);
  feedback(1.0f, 0.1f);
  command("OAZ");
  assert(strstr(output, "ERR ZERO_MOVING"));
  feedback(1.0f, 0.0f);
  s_ctrl.axes[0].last_feedback_tick = tick - 51U;
  command("OAZ");
  assert(strstr(output, "ERR FEEDBACK"));
  feedback(1.0f, 0.0f);
  command("SZ");
  settle(1.0f);
  command("OAZ");
  near(s_ctrl.axes[0].position_zero_rad, 31.0f * MOTOR_DEG_TO_RAD);
  settle(0.0f);
  command("OAZ");
  near(s_ctrl.axes[0].position_zero_rad, 31.0f * MOTOR_DEG_TO_RAD);
  settle(1000.0f);
  command("OAZ");
  assert(strstr(output, "ERR RANGE"));
  near(s_ctrl.axes[0].position_zero_rad, 31.0f * MOTOR_DEG_TO_RAD);
  test_automatic_home();
  test_outside_limits();
  test_limit_margin_recovery();
  test_drive_zero();
  puts("PASS: motor-1-only startup, CDC commands, seven neutral slots, stationary zero,");
  puts("      neutral output on contact, seek aborts and manual zero.");
  return 0;
}
