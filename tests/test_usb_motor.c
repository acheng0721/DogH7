#include "usb_motor_fixture.h"

static void feedback(void)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    s_ctrl.axes[i].feedback_seen = 1U;
    s_ctrl.axes[i].last_feedback_tick = tick;
    s_ctrl.axes[i].feedback_status = 1U;
    s_ctrl.axes[i].feedback_position_rad =
        (i % 3U == 1U ? -15.0f : (i == 0 ? 30.0f : 15.0f)) * MOTOR_DEG_TO_RAD;
    s_ctrl.axes[i].feedback_velocity_rad_s = 0.3f;
    s_ctrl.axes[i].feedback_torque_nm = (i == 0) ? 1.25f : -0.5f;
    s_ctrl.axes[i].feedback_temperature_c = (int16_t)(25 + i);
  }
}

static void service(void) { DogController_ServiceHost(&s_ctrl, tick); drain_tx(); }

static void command(const char *text)
{
  size_t n = strlen(text);
  while (n) {
    uint32_t part = n > 64U ? 64U : (uint32_t)n;
    send_bytes(text, part);
    service();
    text += part;
    n -= part;
  }
}

static void near_at(float a, float b, int line)
{
  if (fabsf(a - b) >= 0.0001f) {
    fprintf(stderr, "line %d: actual %.6f expected %.6f\n", line, (double)a, (double)b);
  }
  assert(fabsf(a - b) < 0.0001f);
}
#define near(a, b) near_at((a), (b), __LINE__)

static void advance_control(uint32_t milliseconds)
{
  for (uint32_t elapsed = 0; elapsed < milliseconds; elapsed += 5U) {
    tick += 5U;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
      s_ctrl.axes[i].last_feedback_tick = tick;
      s_ctrl.axes[i].feedback_position_rad = s_ctrl.axes[i].command_position_rad;
    }
    output_length = 0;
    output[0] = 0;
    service();
    assert(!strstr(output, "ERR "));
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
      uint8_t frame[8];
      DogController_RunMotorControl(&s_ctrl, &s_ctrl.axes[i], tick, 0.005f, frame);
      float motor_position = Motorevo_UnmapU16((uint16_t)(((uint16_t)frame[0] << 8) | frame[1]), -12.5f, 12.5f);
      float output_position = motor_position / s_ctrl.axes[i].cfg.gear_ratio * s_ctrl.axes[i].cfg.direction +
                              s_ctrl.axes[i].cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
      assert(output_position >= s_ctrl.axes[i].cfg.position_min_deg * MOTOR_DEG_TO_RAD &&
             output_position <= s_ctrl.axes[i].cfg.position_max_deg * MOTOR_DEG_TO_RAD);
      if ((s_ctrl.axes[i].feedback_position_rad <= (s_ctrl.axes[i].cfg.position_min_deg * MOTOR_DEG_TO_RAD) &&
           s_ctrl.axes[i].velocity_command_rad_s < 0.0f) ||
          (s_ctrl.axes[i].feedback_position_rad >= (s_ctrl.axes[i].cfg.position_max_deg * MOTOR_DEG_TO_RAD) &&
           s_ctrl.axes[i].velocity_command_rad_s > 0.0f)) {
        float velocity = Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2] << 4) | (frame[3] >> 4)), -10.0f, 10.0f);
        assert(fabsf(velocity) < 0.003f);
      }
    }
  }
}

#define TWELVE_PD "AL-20BL-20CL-20DL-20EL-20FL-20aL-20bL-20cL-20dL-20eL-20fL-20Z"
#define TWELVE_POS_SPEED "AL-20V0.3BL-20V0.3CL-20V0.3DL-20V0.3EL-20V0.3FL-20V0.3aL-20V0.3bL-20V0.3cL-20V0.3dL-20V0.3eL-20V0.3fL-20V0.3Z"
static const char AXIS_LABELS[] = MOTOR_COMMAND_AXIS_LABELS;
static void clear_output(void) { output_length = 0; output[0] = 0; }

static void inject_joint_speeds(float sign, float delta)
{
  const float joint_limit = 3.0f; /* Knee 9 / 3, thigh and hip 3 / 1. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    MotorAxisState *axis = &s_ctrl.axes[i];
    assert(MotorMock_PushAxisFeedback(&s_mock, &axis->cfg, axis->position_zero_rad,
                                     0.0f, sign * (joint_limit + delta), 0.0f, 25, 1U));
  }
  DogController_DrainFeedback(&s_ctrl);
}

static void check_speed_warnings(int expected)
{
  clear_output();
  DogTelemetry_ReportFeedback(&s_ctrl, tick);
  drain_tx();
  assert(!strstr(output, "ERR ") && strstr(output, "f(id=12)"));
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    char label[] = "WARN SPEED A ";
    label[11] = AXIS_LABELS[i];
    assert((strstr(output, label) != NULL) == expected);
  }
}

static void test_speed_warnings(void)
{
  service();
  assert(s_ctrl.comm_connected);
  int state = s_ctrl.fsm.state;
  inject_joint_speeds(1.0f, -0.01f);
  check_speed_warnings(0);
  inject_joint_speeds(1.0f, 0.01f);
  check_speed_warnings(1);
  inject_joint_speeds(1.0f, 0.02f);
  check_speed_warnings(0);
  inject_joint_speeds(0.0f, 0.0f);
  inject_joint_speeds(-1.0f, 0.01f);
  inject_joint_speeds(0.0f, 0.0f); /* Spike between two USB reports. */
  check_speed_warnings(1);
  check_speed_warnings(0);
  assert((int)s_ctrl.fsm.state == state);
}

static void make_position(char text[MOTOR_COMMAND_FRAME_CAPACITY], const float angles[])
{
  size_t used = 0;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    int n = snprintf(text + used, MOTOR_COMMAND_FRAME_CAPACITY - used, "%cL%.3f",
                     AXIS_LABELS[i], (double)angles[i]);
    assert(n > 0 && (size_t)n < MOTOR_COMMAND_FRAME_CAPACITY - used);
    used += (size_t)n;
  }
  assert(used + 2U <= MOTOR_COMMAND_FRAME_CAPACITY);
  text[used++] = 'Z';
  text[used] = 0;
}

static void make_position_speed(char text[MOTOR_COMMAND_FRAME_CAPACITY], const float angles[], const float speeds[])
{
  size_t used = 0;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    int n = snprintf(text + used, MOTOR_COMMAND_FRAME_CAPACITY - used, "%cL%.3fV%.3f",
                     AXIS_LABELS[i], (double)angles[i], (double)speeds[i]);
    assert(n > 0 && (size_t)n < MOTOR_COMMAND_FRAME_CAPACITY - used);
    used += (size_t)n;
  }
  assert(used + 2U <= MOTOR_COMMAND_FRAME_CAPACITY);
  text[used++] = 'Z';
  text[used] = 0;
}

static void fresh_zero(void)
{
  feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].feedback_position_rad = 0.0f;
  command("SZ");
  clear_output();
}

static void assert_targets(const float angles[])
{
  for (unsigned i = 0; i < MOTOR_COUNT; i++) near(s_ctrl.axes[i].target_position_deg, angles[i]);
}

static void stationary_feedback(void)
{
  feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].feedback_velocity_rad_s = 0.0f;
}

static void settle_for_zero(void)
{
  command("SZ");
  for (unsigned elapsed = 0; elapsed <= MOTOR_ZERO_STATIONARY_MS; elapsed += 5U) {
    tick += 5U;
    stationary_feedback();
    service();
  }
  clear_output();
}

static void test_drive_zero(void)
{
  s_ctrl.axes[0].feedback_seen = 0U;
  clear_output();
  command("ZEROA\n");
  assert(strstr(output, "ERR FEEDBACK") && s_mock.zero_start_count == 0U);
  clear_output();
  feedback();
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && s_mock.zero_start_count == 0U);
  settle_for_zero();

  s_ctrl.axes[0].feedback_position_rad += 0.25f * MOTOR_DEG_TO_RAD;
  s_ctrl.axes[0].feedback_velocity_rad_s = 0.02f;
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && s_mock.zero_start_count == 0U);
  settle_for_zero();

  tick += MOTOR_FEEDBACK_FRESH_MS + 1U;
  stationary_feedback();
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && s_mock.zero_start_count == 0U);
  settle_for_zero();

  command("ZEROAB\nZEROX\nZEROg\n");
  assert(strstr(output, "ERR FORMAT") && s_mock.zero_start_count == 0U);
  clear_output();
  command("ZE");
  command("ROA");
  assert(s_mock.zero_start_count == 0U);
  tick += MOTOR_USB_ZERO_IDLE_MS;
  stationary_feedback();
  service();
  assert(s_mock.zero_start_count == 1U && s_mock.last_zero_bus == 0U && s_mock.last_zero_node_id == 1U);

  for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) {
    if (axis != 0U) {
      char request[] = "ZEROA\r\n";
      request[4] = AXIS_LABELS[axis];
      command(request);
    }
    uint8_t expected_bus = (axis < 6U) ? 0U : 1U;
    uint8_t expected_node = (uint8_t)((axis % 6U) + 1U);
    assert(s_mock.zero_start_count == axis + 1U &&
           s_mock.last_zero_bus == expected_bus &&
           s_mock.last_zero_node_id == expected_node);
    assert(s_ctrl.axes[axis].control_output_suspended);

    clear_output();
    command("ZEROA\n" TWELVE_PD);
    assert(strstr(output, "ERR ZERO_BUSY") && s_mock.zero_start_count == axis + 1U);
    assert(!strstr(output, "OK ZERO"));
    s_ctrl.axes[axis].position_zero_rad = 0.1f;
    s_mock.zero_tx_pending = 0U;
    s_mock.zero_tx_ok = 1U;
    service();
    assert(!s_ctrl.axes[axis].feedback_seen);
    near(s_ctrl.axes[axis].position_zero_rad, 0.0f);
    const float zero_deg = (axis % 3U == 0U) ? 65.0f : 0.0f;
    near(s_ctrl.axes[axis].command_position_rad, zero_deg * MOTOR_DEG_TO_RAD);

    tick += MOTOR_ZERO_FLASH_MS - 1U;
    stationary_feedback();
    /* Feed the CAN midpoint (motor zero), independent of the configured joint offset. */
    MotorFeedbackFrame zero = {
      .bus = expected_bus, .id = expected_node, .length = 8U,
      .data = {0x80, 0x00, 0x80, 0x08, 0x00, 65, 0, 1}
    };
    DogController_ProcessFeedbackFrame(&s_ctrl, &zero, tick);
    assert(fabsf(s_ctrl.axes[axis].feedback_position_rad * MOTOR_RAD_TO_DEG - zero_deg) < 0.012f);
    service();
    assert(!strstr(output, "OK ZERO"));
    ++tick;
    service();
    char reply[] = "OK ZERO A FLASH\r\n";
    reply[8] = AXIS_LABELS[axis];
    assert(strstr(output, reply));
    if (axis % 3U == 0U) {
      char label[48];
      snprintf(label, sizeof(label), "%c(id=%u) angle=+65.00 deg", AXIS_LABELS[axis], axis + 1U);
      clear_output();
      command("QZ");
      assert(strstr(output, label));
    }
    settle_for_zero();
  }

  s_mock.zero_start_status = BSP_BUSY;
  command("ZEROa\n");
  assert(strstr(output, "ERR ZERO_TX") && s_mock.zero_start_count == MOTOR_COUNT);
  s_mock.zero_start_status = BSP_OK;
  clear_output();
  command("ZEROa\n");
  tick += MOTOR_ZERO_TX_TIMEOUT_MS;
  service();
  service();
  assert(s_mock.zero_abort_count == 1U && strstr(output, "ERR ZERO_TX"));
  assert(!strstr(output, "OK ZERO") && s_ctrl.drive_zero.axis_number == 0U);

  settle_for_zero();
  command("ZEROa\n");
  s_mock.zero_tx_pending = 0U;
  s_mock.zero_tx_ok = 1U;
  service();
  tick += MOTOR_ZERO_VERIFY_TIMEOUT_MS;
  stationary_feedback();
  service();
  assert(strstr(output, "ERR ZERO_VERIFY") && !strstr(output, "OK ZERO"));
  assert(s_ctrl.axes[6].control_output_suspended);
  command(TWELVE_PD);
  assert(!s_ctrl.axes[6].control_output_suspended);
  command("SZ");
  clear_output();
}

static void test_parser(void)
{
  MotorCommandParser parser = {0};
  MotorCommand value;
  const char *valid[] = {
    TWELVE_PD,
    TWELVE_POS_SPEED,
    "VA+.3B-.3C+.3D-.3E+.3F-.3a+.3b-.3c+.3d-.3e+.3f-.3Z",
    "SZ",
    "QZ"
  };
  const MotorCommandKind expected_kinds[] = {
    MOTOR_COMMAND_POSITION, MOTOR_COMMAND_POSITION, MOTOR_COMMAND_VELOCITY,
    MOTOR_COMMAND_STOP, MOTOR_COMMAND_QUERY
  };
  for (unsigned i = 0; i < 5U; i++) {
    for (size_t j = 0; j < strlen(valid[i]); j++) {
      assert(MotorCommand_Feed(&parser, (uint8_t)valid[i][j], &value) ==
             (j + 1U == strlen(valid[i]) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
    }
    assert(value.kind == expected_kinds[i]);
    if (i == 0U) {
      assert(value.has_speed == 0U);
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) near(value.values[axis], -20.0f);
    }
    if (i == 1U) {
      assert(value.has_speed == 1U);
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) {
        near(value.values[axis], -20.0f);
        near(value.speeds_rad_s[axis], 0.3f);
      }
    }
    if (i == 2U) {
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) {
        near(value.values[axis], (axis % 2U) ? -0.3f : 0.3f);
      }
    }
  }

  const char *bad[] = {
    "AL1BL2CL3Z",
    "AL1BL2CL3DL4EL5FL6Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3Z",
    "AL1V.3BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "AL1BL2V.3CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10fL11eL12Z",
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12xZ",
    "ALnanBL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "VA0B0C0D0E0F0Z",
    "AL1e-2BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "SEZ", "QEZ",
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12\n"
  };
  for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
    MotorCommand_Reset(&parser);
    MotorParseResult result = MOTOR_PARSE_NONE;
    for (size_t j = 0; j < strlen(bad[i]); j++) {
      result = MotorCommand_Feed(&parser, (uint8_t)bad[i][j], &value);
    }
    assert(result == MOTOR_PARSE_ERROR);
  }
  for (unsigned i = 0; i < MOTOR_COMMAND_FRAME_CAPACITY + 10U; i++) MotorCommand_Feed(&parser, '1', &value);
  assert(MotorCommand_Feed(&parser, 'Z', &value) == MOTOR_PARSE_ERROR);
  assert(MotorCommand_Feed(&parser, 'Q', &value) == MOTOR_PARSE_NONE);
  assert(MotorCommand_Feed(&parser, 'Z', &value) == MOTOR_PARSE_READY);

  const char *suffix = "0V.3BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3aL0V.3bL0V.3cL0V.3dL0V.3eL0V.3fL0V.3";
  char longest[MOTOR_COMMAND_FRAME_CAPACITY + 1U];
  size_t padding = MOTOR_COMMAND_FRAME_CAPACITY - 1U - 2U - strlen(suffix);
  longest[0] = 'A';
  longest[1] = 'L';
  memset(longest + 2, '0', padding);
  strcpy(longest + 2 + padding, suffix);
  longest[MOTOR_COMMAND_FRAME_CAPACITY - 1U] = 'Z';
  longest[MOTOR_COMMAND_FRAME_CAPACITY] = 0;
  for (size_t i = 0; i < strlen(longest); i++) {
    assert(MotorCommand_Feed(&parser, (uint8_t)longest[i], &value) ==
           (i + 1U == strlen(longest) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
  }
}

static void test_report(void)
{
  command("QZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    char label[32];
    snprintf(label, sizeof(label), "%c(id=%u) NO_DATA", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  feedback();
  clear_output();
  command("QZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    char label[32];
    snprintf(label, sizeof(label), "%c(id=%u) angle=", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  assert(strstr(output, "torque_motor=+1.250 Nm | temp=25 C | enabled=ON"));
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    uint16_t raw = Motorevo_MapU16(-0.5f, -12.5f, 12.5f);
    MotorFeedbackFrame fb = {0};
    fb.bus = (i < 6U) ? 0U : 1U;
    fb.id = (i % 6U) + 1U;
    fb.length = 8U;
    fb.data[0] = (uint8_t)(raw >> 8);
    fb.data[1] = (uint8_t)raw;
    fb.data[2] = 0x90U;
    fb.data[3] = 0x0AU;
    fb.data[4] = 0x00U;
    fb.data[5] = 0x50U;
    fb.data[7] = 1U;
    DogController_ProcessFeedbackFrame(&s_ctrl, &fb, tick);
    assert(s_ctrl.axes[i].feedback_position_raw == raw);
    assert(s_ctrl.axes[i].feedback_torque_raw == 0xA00U);
    assert(s_ctrl.axes[i].feedback_temperature_c == 40);
  }
  MotorFeedbackFrame extreme = {0};
  extreme.bus = 1U;
  extreme.id = 6U;
  extreme.length = 8U;
  memset(extreme.data, 0xFF, sizeof(extreme.data));
  DogController_ProcessFeedbackFrame(&s_ctrl, &extreme, tick);
  clear_output();
  command("QZ");
  assert(strstr(output, "f(id=12) angle=+716.20 deg"));
  tick += MOTOR_FEEDBACK_FRESH_MS + 1U;
  clear_output();
  command("QZ");
  assert(strstr(output, "f(id=12) STALE"));
  assert(!strstr(output, "angle="));
  clear_output();
  feedback();
}

static void test_framing_and_movement(void)
{
  fresh_zero();
  DogFsm_Init(&s_ctrl.fsm, tick);
  command(TWELVE_PD);
  assert(strstr(output, "ERR NOT_READY"));
  assert(!DogFsm_IsControlActive(&s_ctrl.fsm));
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_IDLE, tick, "READY");
  clear_output();

  command("AL-20BL-20CL-20DL-20EL-20FL-20");
  assert(!DogFsm_IsControlActive(&s_ctrl.fsm));
  command("aL-20bL-20cL-20dL-20eL-20fL-20");
  assert(!DogFsm_IsControlActive(&s_ctrl.fsm));
  command("Z");
  assert(s_ctrl.fsm.state == DOG_STATE_RUNNING && !strstr(output, "ERR "));
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_ctrl.axes[i].position_speed_mode == 0U);
    near(s_ctrl.axes[i].target_position_deg, -20.0f);
    near(s_ctrl.axes[i].command_position_rad, -20.0f * MOTOR_DEG_TO_RAD);
    near(s_ctrl.axes[i].command_velocity_rad_s, 0.0f);
  }
  advance_control(20);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    near(s_ctrl.axes[i].command_position_rad, -20.0f * MOTOR_DEG_TO_RAD);
    near(s_ctrl.axes[i].command_velocity_rad_s, 0.0f);
  }

  fresh_zero();
  command(TWELVE_POS_SPEED);
  assert(s_ctrl.fsm.state == DOG_STATE_RUNNING && !strstr(output, "ERR "));
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    assert(s_ctrl.axes[i].position_speed_mode == 1U);
    near(s_ctrl.axes[i].target_position_deg, -20.0f);
    near(s_ctrl.axes[i].command_position_rad, 0.0f);
  }
  advance_control(500);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    near(s_ctrl.axes[i].command_position_rad, -0.15f);
    near(s_ctrl.axes[i].command_velocity_rad_s, -0.3f);
  }
  command(TWELVE_POS_SPEED);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) near(s_ctrl.axes[i].command_position_rad, -0.15f);

  float angles[MOTOR_COUNT] = {0}, speeds[MOTOR_COUNT];
  for (unsigned i = 0; i < MOTOR_COUNT; i++) speeds[i] = (i % 3U == 0U) ? 1.0f : 2.0f;
  char text[MOTOR_COMMAND_FRAME_CAPACITY];
  make_position_speed(text, angles, speeds);
  assert(strlen(text) > 128U);
  command(text);
  advance_control(5);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    near(s_ctrl.axes[i].command_velocity_rad_s, speeds[i]);
    near(s_ctrl.axes[i].command_position_rad, -0.15f + 0.005f * speeds[i]);
  }

  for (unsigned selected = 0; selected < MOTOR_COUNT; selected++) {
    fresh_zero();
    for (unsigned i = 0; i < MOTOR_COUNT; i++) angles[i] = 0.0f;
    angles[selected] = (selected % 3U == 1U) ? -10.0f : 10.0f;
    make_position(text, angles);
    command(text);
    advance_control(5);
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
      near(s_ctrl.axes[i].command_position_rad, angles[i] * MOTOR_DEG_TO_RAD);
      near(s_ctrl.axes[i].command_velocity_rad_s, 0.0f);
    }
  }
}

static void test_ranges_and_feedback_guards(void)
{
  const float lower[12] = {-25, -90, -90, -25, -90, -90, -25, -90, -90, -25, -90, -90};
  const float upper[12] = {65, 0, 90, 65, 0, 90, 65, 0, 90, 65, 0, 90};
  float angles[MOTOR_COUNT] = {0};
  float speeds[MOTOR_COUNT];
  for (unsigned i = 0; i < MOTOR_COUNT; i++) speeds[i] = 0.3f;
  char text[MOTOR_COMMAND_FRAME_CAPACITY];
  for (unsigned selected = 0; selected < MOTOR_COUNT; selected++) {
    fresh_zero();
    for (unsigned high = 0; high < 2U; high++) {
      memset(angles, 0, sizeof(angles));
      angles[selected] = high ? upper[selected] : lower[selected];
      make_position(text, angles);
      clear_output();
      command(text);
      assert(!strstr(output, "ERR "));
      assert_targets(angles);
      float endpoint = angles[selected];
      angles[selected] += high ? 0.1f : -0.1f;
      make_position(text, angles);
      clear_output();
      command(text);
      assert(strstr(output, "ERR RANGE"));
      angles[selected] = endpoint;
      assert_targets(angles);
    }
    for (unsigned j = 0; j < 3U; j++) {
      float previous = speeds[selected];
      speeds[selected] = (j == 0U) ? 0.0f : ((j == 1U) ? -0.3f : (selected % 3U == 0U ? 1.01f : 3.01f));
      make_position_speed(text, angles, speeds);
      clear_output();
      command(text);
      assert(strstr(output, "ERR RANGE"));
      assert_targets(angles);
      speeds[selected] = previous;
    }
    for (unsigned state = 0; state < 3U; state++) {
      fresh_zero();
      if (state == 0U) s_ctrl.axes[selected].feedback_seen = 0U;
      if (state == 1U) s_ctrl.axes[selected].last_feedback_tick = tick - MOTOR_FEEDBACK_FRESH_MS - 1U;
      if (state == 2U) s_ctrl.axes[selected].feedback_status = 1U << 2;
      command(TWELVE_PD);
      assert(strstr(output, "ERR FEEDBACK"));
      assert(!DogFsm_IsMotionActive(&s_ctrl.fsm));
      for (unsigned i = 0; i < MOTOR_COUNT; i++) near(s_ctrl.axes[i].target_position_deg, 0.0f);
    }
    fresh_zero();
    command(TWELVE_PD);
    advance_control(100);
    s_ctrl.axes[selected].last_feedback_tick = tick - MOTOR_FEEDBACK_FRESH_MS - 1U;
    clear_output();
    service();
    assert(strstr(output, "ERR FEEDBACK") && !DogFsm_IsMotionActive(&s_ctrl.fsm));
    for (unsigned i = 0; i < MOTOR_COUNT; i++) near(s_ctrl.axes[i].command_velocity_rad_s, 0.0f);
  }
}

static void test_velocity_and_sessions(void)
{
  fresh_zero();
  command("VA1B1C1D1E1F1a1b1c1d1e1f1Z");
  advance_control(3500);
  const float upper[12] = {65, 0, 90, 65, 0, 90, 65, 0, 90, 65, 0, 90};
  assert_targets(upper);
  command("VA-1B-1C-1D-1E-1F-1a-1b-1c-1d-1e-1f-1Z");
  advance_control(3500);
  const float lower[12] = {-25, -90, -90, -25, -90, -90, -25, -90, -90, -25, -90, -90};
  assert_targets(lower);
  fresh_zero();
  command(TWELVE_PD);
  command("AL20BL20");
  assert(USBD_Interface_fops_FS.DeInit() == USBD_OK);
  configure();
  service();
  clear_output();
  command("CL20DL20EL20FL20Z");
  assert(strstr(output, "ERR FORMAT") && !DogFsm_IsMotionActive(&s_ctrl.fsm));
  fresh_zero();
  command("AL20");
  tick += 100U;
  feedback();
  clear_output();
  service();
  assert(strstr(output, "ERR FRAME_TIMEOUT"));
  command("QZ");
  assert(!DogFsm_IsMotionActive(&s_ctrl.fsm));
  fresh_zero();
  command(TWELVE_PD);
  send_bytes((const uint8_t *)TWELVE_PD, 12U);
  hUsbDeviceFS.dev_state = 0U;
  service();
  assert(!DogFsm_IsMotionActive(&s_ctrl.fsm));
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  service();
  fresh_zero();
  tick = UINT32_MAX - 250U;
  feedback();
  command("VA.2B.2C.2D.2E.2F.2a.2b.2c.2d.2e.2f.2Z");
  tick += 500U;
  feedback();
  service();
  assert(DogFsm_IsMotionActive(&s_ctrl.fsm));
  command("SZ");
  clear_output();
}

static void test_outside_limits_reject_all_axes(void)
{
  const float original_targets[MOTOR_COUNT] = {0};
  for (unsigned axis = 0; axis < MOTOR_COUNT; ++axis) {
    for (unsigned upper = 0; upper < 2U; ++upper) {
      fresh_zero();
      MotorAxisState *motor = &s_ctrl.axes[axis];
      float outside_deg = upper ? motor->cfg.position_max_deg + 5.1f : motor->cfg.position_min_deg - 5.1f;
      motor->feedback_position_rad = outside_deg * MOTOR_DEG_TO_RAD;
      char expected[] = "ERR POS_LIMIT A\r\n";
      expected[14] = AXIS_LABELS[axis];
      command(TWELVE_PD);
      assert(strstr(output, expected));
      assert_targets(original_targets);
      clear_output();
      command(upper ? "VA-.3B-.3C-.3D-.3E-.3F-.3a-.3b-.3c-.3d-.3e-.3f-.3Z"
                    : "VA.3B.3C.3D.3E.3F.3a.3b.3c.3d.3e.3f.3Z");
      assert(strstr(output, expected) && !DogFsm_IsMotionActive(&s_ctrl.fsm));
      assert_targets(original_targets);
      command("SZ");
      assert(motor->control_output_suspended);
      near(motor->target_position_deg, outside_deg);

      float margin_deg = upper ? motor->cfg.position_max_deg + 5.0f : motor->cfg.position_min_deg - 5.0f;
      motor->feedback_position_rad = margin_deg * MOTOR_DEG_TO_RAD;
      clear_output();
      command(TWELVE_PD);
      assert(!strstr(output, "ERR ") && DogFsm_IsMotionActive(&s_ctrl.fsm));
      near(motor->command_position_rad, -20.0f * MOTOR_DEG_TO_RAD);
    }
  }
}

static void test_torque_limits_and_latch(void)
{
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    float limit = (i % 3U == 0U) ? 11.5f : ((i % 3U == 1U) ? 28.0f : 18.0f);
    assert(s_ctrl.axes[i].cfg.torque_limit_nm == limit);
    fresh_zero();
    s_ctrl.axes[i].feedback_torque_nm = limit - 0.1f;
    command(TWELVE_PD);
    assert(!strstr(output, "ERR "));

    fresh_zero();
    s_ctrl.axes[i].feedback_torque_nm = (i % 2U == 0U ? 1.0f : -1.0f) * (limit + 0.1f);
    command(TWELVE_PD);
    char expected[24];
    snprintf(expected, sizeof(expected), "ERR TORQUE %c\r\n", AXIS_LABELS[i]);
    assert(strstr(output, expected));
  }

  fresh_zero();
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_ESTOP, tick, "TEST_ESTOP");
  s_ctrl.torque_report_pending = 1U;
  s_ctrl.torque_trip_axis = 'd';
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].control_output_suspended = 1U;
  service();
  assert(strstr(output, "ERR TORQUE d\r\n"));
  assert(s_ctrl.torque_report_pending == 0U);

  clear_output();
  command(TWELVE_PD);
  assert(strstr(output, "ERR TORQUE d\r\n"));
  assert(s_ctrl.fsm.state == DOG_STATE_ESTOP);

  clear_output();
  command("SZ");
  assert(s_ctrl.fsm.state == DOG_STATE_IDLE);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) assert(s_ctrl.axes[i].control_output_suspended == 1U);

  clear_output();
  command(TWELVE_PD);
  assert(!strstr(output, "ERR ") && s_ctrl.fsm.state == DOG_STATE_RUNNING);
}

static void test_single_motor_velocity(void)
{
  fresh_zero();
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_IDLE, tick, "TEST_IDLE");
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].control_output_suspended = 0U;

  command("AV0,3Z");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("gV0.3Z");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("AVZ");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("AV3.5Z");
  assert(strstr(output, "ERR RANGE\r\n"));
  assert(s_ctrl.fsm.state == DOG_STATE_IDLE);

  fresh_zero();
  s_ctrl.axes[0].feedback_position_rad = -40.0f * MOTOR_DEG_TO_RAD;
  s_ctrl.axes[4].feedback_position_rad = 110.0f * MOTOR_DEG_TO_RAD;
  DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_IDLE, tick, "TEST_IDLE");
  command("AV0.3Z");
  assert(!strstr(output, "ERR "));
  assert(s_ctrl.fsm.state == DOG_STATE_RUNNING);
  assert(s_ctrl.axes[0].control_output_suspended == 0U && s_ctrl.axes[0].raw_velocity_mode == 1U);
  assert(fabsf(s_ctrl.axes[0].raw_motor_velocity_rad_s - 0.3f) < 1e-4f);
  for (unsigned i = 1U; i < MOTOR_COUNT; i++) {
    assert(s_ctrl.axes[i].control_output_suspended == 1U);
    assert(s_ctrl.axes[i].raw_velocity_mode == 0U);
  }
  tick += 5U;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].last_feedback_tick = tick;
  service();
  assert(!strstr(output, "ERR POS_LIMIT"));
  assert(s_ctrl.fsm.state == DOG_STATE_RUNNING && s_ctrl.axes[0].raw_velocity_mode == 1U);

  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    char cmd_pos[16], cmd_neg[16];
    snprintf(cmd_pos, sizeof(cmd_pos), "%cV0.3Z", AXIS_LABELS[i]);
    snprintf(cmd_neg, sizeof(cmd_neg), "%cV-0.3Z", AXIS_LABELS[i]);

    fresh_zero();
    s_ctrl.axes[i].feedback_position_rad = (i % 2U == 0U ? -50.0f : 120.0f) * MOTOR_DEG_TO_RAD;
    DogFsm_Transition(&s_ctrl.fsm, DOG_STATE_IDLE, tick, "TEST_IDLE");

    command(cmd_pos);
    assert(!strstr(output, "ERR "));
    assert(s_ctrl.axes[i].raw_velocity_mode == 1U);
    assert(fabsf(s_ctrl.axes[i].raw_motor_velocity_rad_s - 0.3f) < 1e-4f);
    float pos0 = s_ctrl.axes[i].raw_motor_position_rad;
    const MotorAxisState *axis = &s_ctrl.axes[i];
    float native = (axis->feedback_position_rad + axis->position_zero_rad -
                    axis->cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD) *
                   axis->cfg.gear_ratio * axis->cfg.direction;
    near(pos0, native);
    uint8_t frame[8];
    Motorevo_PackRawMitSlot(s_ctrl.axes[i].cfg.range, pos0 + 0.3f * 0.005f, 0.3f,
                            s_ctrl.axes[i].cfg.mit_kp, s_ctrl.axes[i].cfg.mit_kd,
                            MOTOR_MIT_TORQUE, frame);
    uint16_t raw_vel = (uint16_t)(((uint16_t)frame[2] << 4) | ((frame[3] >> 4) & 0x0FU));
    float packed_vel = Motorevo_UnmapU12(raw_vel, s_ctrl.axes[i].cfg.range->velocity_min,
                                         s_ctrl.axes[i].cfg.range->velocity_max);
    assert(fabsf(packed_vel - 0.3f) < 0.02f);

    command(cmd_neg);
    assert(!strstr(output, "ERR "));
    assert(fabsf(s_ctrl.axes[i].raw_motor_velocity_rad_s + 0.3f) < 1e-4f);
    Motorevo_PackRawMitSlot(s_ctrl.axes[i].cfg.range, pos0 - 0.3f * 0.005f, -0.3f,
                            s_ctrl.axes[i].cfg.mit_kp, s_ctrl.axes[i].cfg.mit_kd,
                            MOTOR_MIT_TORQUE, frame);
    raw_vel = (uint16_t)(((uint16_t)frame[2] << 4) | ((frame[3] >> 4) & 0x0FU));
    packed_vel = Motorevo_UnmapU12(raw_vel, s_ctrl.axes[i].cfg.range->velocity_min,
                                   s_ctrl.axes[i].cfg.range->velocity_max);
    assert(fabsf(packed_vel + 0.3f) < 0.02f);
  }

  fresh_zero();
  command("SZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++) assert(s_ctrl.axes[i].raw_velocity_mode == 0U);
}

static void test_motion_log_usb_commands(void)
{
  fresh_zero();
  MotionLog_Clear(&s_ctrl.motion_log);
  clear_output();
  command("LZ");
  assert(strstr(output, "LOG EMPTY") && strstr(output, "LOG END"));

  float tgt[MOTION_LOG_AXIS_COUNT] = {15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f,
                                      15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f};
  float act[MOTION_LOG_AXIS_COUNT] = {15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f,
                                      15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f};
  float tq[MOTION_LOG_AXIS_COUNT] = {0};
  for (unsigned k = 0U; k < 15U; k++) {
    tick += 10U;
    tgt[0] = 15.0f + (float)k;
    act[0] = tgt[0] - 5.0f;
    tq[0] = 3.20f;
    MotionLog_Step(&s_ctrl.motion_log, tick, 1U, tgt, act, tq);
  }
  MotionLog_Freeze(&s_ctrl.motion_log);

  clear_output();
  command("LZ");
  for (unsigned s = 0U; s < 10U && s_ctrl.motion_log_tx.mode != MOTION_LOG_TX_NONE; s++) {
    drain_tx();
    service();
  }
  drain_tx();
  assert(s_ctrl.motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "LOG SUMMARY") && strstr(output, "samples=15"));
  assert(strstr(output, "LOG A(id=1) mae=+5.00 deg | rmse=+5.00 deg"));
  assert(strstr(output, "LOG f(id=12)") && strstr(output, "LOG END"));

  clear_output();
  command("LDAZ");
  for (unsigned s = 0U; s < 20U && s_ctrl.motion_log_tx.mode != MOTION_LOG_TX_NONE; s++) {
    drain_tx();
    service();
  }
  drain_tx();
  assert(s_ctrl.motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "LOG DUMP") && strstr(output, "axis=A(id=1) samples=15"));
  assert(strstr(output, "t_ms,target_deg,actual_deg,error_deg,torque_nm"));
  assert(strstr(output, "0,+15.00,+10.00,+5.00,+3.20"));
  assert(strstr(output, "LOG DUMP END"));

  clear_output();
  command("LDZ");
  for (unsigned s = 0U; s < 20U && s_ctrl.motion_log_tx.mode != MOTION_LOG_TX_NONE; s++) {
    drain_tx();
    service();
  }
  drain_tx();
  assert(s_ctrl.motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "axis=ALL samples=15") && strstr(output, "LOG DUMP END"));

  clear_output();
  command("LCZ");
  assert(strstr(output, "OK LOG CLEAR") && s_ctrl.motion_log.count == 0U);
}

int main(void)
{
  init_fixture_controller();
  test_parser();
  configure();
  s_ctrl.comm_session = UsbMotor_Session();
  test_report();
  test_framing_and_movement();
  test_ranges_and_feedback_guards();
  test_velocity_and_sessions();
  test_outside_limits_reject_all_axes();
  test_torque_limits_and_latch();
  test_single_motor_velocity();
  test_motion_log_usb_commands();
  test_drive_zero();
  test_speed_warnings();

  uint8_t block[64], readback[256];
  memset(block, 'x', 64U);
  for (unsigned i = 0; i < 16U; i++) send_bytes(block, 64U);
  assert(!armed && usb_motor_diagnostics.rx_backpressure_count);
  uint32_t session, total = 0U;
  for (unsigned i = 0; i < 4U; i++) {
    uint32_t n = UsbMotor_Read(readback, sizeof(readback), &session);
    total += n;
    assert(n == 256U && armed);
    for (unsigned j = 0; j < n; j++) assert(readback[j] == 'x');
  }
  assert(total == 1024U);
  for (unsigned i = 0; i < 100U; i++) {
    memset(block, (int)i, 64U);
    send_bytes(block, 64U);
    assert(UsbMotor_Read(readback, 64U, &session) == 64U && !memcmp(block, readback, 64U));
  }
  drain_tx();
  output_length = 0U;

  char message[64];
  memset(message, 'a', 64U);
  for (unsigned i = 0; i < 128U; i++) assert(UsbMotor_Send(message, 64U));
  assert(!UsbMotor_Send(message, 64U));
  memset(message, 'z', 64U);
  drain_tx();
  assert(output_length == 8192U);
  for (unsigned i = 0; i < 8192U; i++) assert(output[i] == 'a');
  output_length = 0U;

  fail_next_send = 1;
  assert(UsbMotor_Send("hello", 5U));
  assert(!cdc.TxState);
  irq_enabled = 0U;
  UsbMotor_Service();
  assert(!irq_enabled && cdc.TxState);
  irq_enabled = 1U;
  drain_tx();
  assert(!strcmp(output, "hello"));
  for (unsigned i = 0; i < 100U; i++) {
    assert(UsbMotor_Send("wrap\r\n", 6U));
    drain_tx();
  }

  output_length = 0U;
  output[0] = 0;
  feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) s_ctrl.axes[i].feedback_status = 0xFFFFU;
  DogTelemetry_ReportFeedback(&s_ctrl, tick);
  drain_tx();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    char label[24];
    snprintf(label, sizeof(label), "%c(id=%u)", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  unsigned newlines = 0U;
  for (unsigned i = 0; i < output_length; i++) if (output[i] == '\n') newlines++;
  assert(newlines == MOTOR_COUNT);

  output_length = 0U;
  output[0] = 0;
  for (unsigned i = 0; i < 128U; i++) assert(UsbMotor_Send(message, 64U));
  uint32_t dropped = usb_motor_diagnostics.tx_dropped_messages;
  DogTelemetry_ReportFeedback(&s_ctrl, tick);
  assert(usb_motor_diagnostics.tx_dropped_messages == dropped + 1U);
  drain_tx();
  assert(output_length == 8192U && !strstr(output, "(id="));
  assert(!usb_motor_diagnostics.rx_error_count);
  puts("PASS: real CDC callbacks, 12-axis MIT PD + pos+speed + velocity commands, dual-bus zeroing,");
  puts("      full 12-motor feedback (id=1..12), atomic limits, RX NAK/wrap and 8 KiB TX ring.");
  return 0;
}
