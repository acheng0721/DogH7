#include "usb_motor_fixture.h"

static void feedback(void)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].feedback_seen = 1U;
    motor_states[i].last_feedback_tick = tick;
    motor_states[i].feedback_status = 1U;
    motor_states[i].feedback_position_rad = (i % 3U == 1U ? -15.0f : (i == 0 ? 30.0f : 15.0f)) * MOTOR_DEG_TO_RAD;
    motor_states[i].feedback_velocity_rad_s = 0.3f;
    motor_states[i].feedback_torque_nm = i == 0 ? 1.25f : -0.5f;
    motor_states[i].feedback_temperature_c = (int16_t)(25 + i);
  }
}
static void service(void) { Motorevo_ServiceUsb(tick); drain_tx(); }
static void command(const char *text)
{
  size_t n = strlen(text);
  while (n)
  {
    uint32_t part = n > 64 ? 64 : (uint32_t)n;
    send_bytes(text, part); service();
    text += part; n -= part;
  }
}
static void near_at(float a, float b, int line)
{
  if (fabsf(a - b) >= 0.0001f) fprintf(stderr, "line %d: actual %.6f expected %.6f\n", line, (double)a, (double)b);
  assert(fabsf(a - b) < 0.0001f);
}
#define near(a,b) near_at((a),(b),__LINE__)

static void advance_control(uint32_t milliseconds)
{
  for (uint32_t elapsed = 0; elapsed < milliseconds; elapsed += 5U)
  {
    tick += 5U;
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
      motor_states[i].last_feedback_tick = tick;
      motor_states[i].feedback_position_rad = motor_states[i].command_position_rad;
    }
    output_length = 0; output[0] = 0;
    service(); assert(!strstr(output, "ERR "));
    for (uint8_t i = 0; i < MOTOR_COUNT; i++)
    {
      uint8_t frame[8];
      Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frame);
      float motor_position = Motorevo_UnmapU16((uint16_t)((frame[0] << 8) | frame[1]), -12.5f, 12.5f);
      float output_position = motor_position / motor_states[i].gear_ratio * motor_states[i].direction +
                              motor_states[i].drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
      assert(output_position >= motor_states[i].position_min_deg * MOTOR_DEG_TO_RAD &&
             output_position <= motor_states[i].position_max_deg * MOTOR_DEG_TO_RAD);
      if ((motor_states[i].feedback_position_rad <= (motor_states[i].position_min_deg * MOTOR_DEG_TO_RAD) &&
           motor_states[i].velocity_command_rad_s < 0) ||
          (motor_states[i].feedback_position_rad >= (motor_states[i].position_max_deg * MOTOR_DEG_TO_RAD) &&
           motor_states[i].velocity_command_rad_s > 0))
      {
        float velocity = Motorevo_UnmapU12((uint16_t)((frame[2] << 4) | (frame[3] >> 4)), -10, 10);
        assert(fabsf(velocity) < 0.003f);
      }
    }
  }
}

#define TWELVE_PD "AL-20BL-20CL-20DL-20EL-20FL-20aL-20bL-20cL-20dL-20eL-20fL-20Z"
#define TWELVE_POS_SPEED "AL-20V0.3BL-20V0.3CL-20V0.3DL-20V0.3EL-20V0.3FL-20V0.3aL-20V0.3bL-20V0.3cL-20V0.3dL-20V0.3eL-20V0.3fL-20V0.3Z"
static const char AXIS_LABELS[] = MOTOR_COMMAND_AXIS_LABELS;
static void clear_output(void) { output_length = 0; output[0] = 0; }

static void make_position(char text[MOTOR_COMMAND_FRAME_CAPACITY], const float angles[])
{
  size_t used = 0;
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    int n = snprintf(text + used, MOTOR_COMMAND_FRAME_CAPACITY - used, "%cL%.3f",
                     AXIS_LABELS[i], (double)angles[i]);
    assert(n > 0 && (size_t)n < MOTOR_COMMAND_FRAME_CAPACITY - used);
    used += (size_t)n;
  }
  assert(used + 2 <= MOTOR_COMMAND_FRAME_CAPACITY);
  text[used++] = 'Z'; text[used] = 0;
}
static void make_position_speed(char text[MOTOR_COMMAND_FRAME_CAPACITY], const float angles[], const float speeds[])
{
  size_t used = 0;
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    int n = snprintf(text + used, MOTOR_COMMAND_FRAME_CAPACITY - used, "%cL%.3fV%.3f",
                     AXIS_LABELS[i], (double)angles[i], (double)speeds[i]);
    assert(n > 0 && (size_t)n < MOTOR_COMMAND_FRAME_CAPACITY - used);
    used += (size_t)n;
  }
  assert(used + 2 <= MOTOR_COMMAND_FRAME_CAPACITY);
  text[used++] = 'Z'; text[used] = 0;
}
static void fresh_zero(void)
{
  feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].feedback_position_rad = 0;
  command("SZ"); clear_output();
}
static void assert_targets(const float angles[])
{
  for (unsigned i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].target_position_deg, angles[i]);
}
static void stationary_feedback(void)
{
  feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].feedback_velocity_rad_s = 0.0f;
}
static void settle_for_zero(void)
{
  command("SZ");
  for (unsigned elapsed = 0; elapsed <= MOTOR_ZERO_STATIONARY_MS; elapsed += 5U)
  {
    tick += 5U;
    stationary_feedback();
    service();
  }
  clear_output();
}

static void test_drive_zero(void)
{
  const uint8_t expected[] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
  motor_states[0].feedback_seen = 0U;
  clear_output();
  command("ZEROA\n");
  assert(strstr(output, "ERR FEEDBACK") && zero_frame_count == 0);
  clear_output();
  feedback();
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && zero_frame_count == 0);
  settle_for_zero();

  motor_states[0].feedback_position_rad += .25f * MOTOR_DEG_TO_RAD;
  motor_states[0].feedback_velocity_rad_s = .02f;
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && zero_frame_count == 0);
  settle_for_zero();

  tick += MOTOR_FEEDBACK_FRESH_MS + 1U;
  stationary_feedback();
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_MOVING") && zero_frame_count == 0);
  settle_for_zero();

  command("ZEROAB\nZEROX\nZEROg\n");
  assert(strstr(output, "ERR FORMAT") && zero_frame_count == 0);
  clear_output();
  command("ZE");
  command("ROA");
  assert(zero_frame_count == 0);
  tick += MOTOR_USB_ZERO_IDLE_MS;
  stationary_feedback();
  service();
  assert(zero_frame_count == 1 && zero_frame_bus == 0 && zero_frame_id == 0x101);

  for (unsigned axis = 0; axis < MOTOR_COUNT; axis++)
  {
    if (axis != 0U)
    {
      char request[] = "ZEROA\r\n";
      request[4] = AXIS_LABELS[axis];
      command(request);
    }
    uint8_t expected_bus = axis < 6U ? 0U : 1U;
    uint16_t expected_can_id = (uint16_t)(0x101U + (axis % 6U));
    assert(zero_frame_count == axis + 1U && zero_frame_bus == expected_bus && zero_frame_id == expected_can_id);
    assert(!memcmp(zero_frame_data, expected, sizeof(expected)));
    assert(motor_states[axis].control_output_suspended);

    clear_output();
    command("ZEROA\n" TWELVE_PD);
    assert(strstr(output, "ERR ZERO_BUSY") && zero_frame_count == axis + 1U);
    assert(!strstr(output, "OK ZERO"));
    motor_states[axis].position_zero_rad = .1f;
    zero_tx_pending = 0U;
    if (expected_bus == 1U) fdcan2_registers.TXBTO = 1U;
    else fdcan_registers.TXBTO = 1U;
    service();
    assert(!motor_states[axis].feedback_seen);
    near(motor_states[axis].position_zero_rad, 0);
    near(motor_states[axis].command_position_rad,
         motor_states[axis].drive_zero_angle_deg * MOTOR_DEG_TO_RAD);

    tick += MOTOR_ZERO_FLASH_MS - 1U;
    stationary_feedback();
    motor_states[axis].feedback_position_rad =
        motor_states[axis].drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
    service();
    assert(!strstr(output, "OK ZERO"));
    ++tick;
    service();
    char reply[] = "OK ZERO A FLASH\r\n";
    reply[8] = AXIS_LABELS[axis];
    assert(strstr(output, reply));
    settle_for_zero();
  }

  zero_queue_status = HAL_BUSY;
  command("ZEROa\n");
  assert(strstr(output, "ERR ZERO_TX") && zero_frame_count == MOTOR_COUNT);
  zero_queue_status = HAL_OK;
  clear_output();
  command("ZEROa\n");
  tick += MOTOR_ZERO_TX_TIMEOUT_MS;
  service();
  service();
  assert(zero_abort_count == 1U && strstr(output, "ERR ZERO_TX"));
  assert(!strstr(output, "OK ZERO") && motor_usb_zero.axis_number == 0U);

  settle_for_zero();
  command("ZEROa\n");
  zero_tx_pending = 0U;
  fdcan2_registers.TXBTO = 1U;
  service();
  tick += MOTOR_ZERO_VERIFY_TIMEOUT_MS;
  stationary_feedback();
  service();
  assert(strstr(output, "ERR ZERO_VERIFY") && !strstr(output, "OK ZERO"));
  assert(motor_states[6].control_output_suspended);
  command(TWELVE_PD);
  assert(!motor_states[6].control_output_suspended);
  command("SZ");
  clear_output();
}

static void test_parser(void)
{
  MotorCommandParser parser = {0}; MotorCommand value;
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
  for (unsigned i = 0; i < 5; i++)
  {
    for (size_t j = 0; j < strlen(valid[i]); j++)
      assert(MotorCommand_Feed(&parser, valid[i][j], &value) ==
             (j + 1 == strlen(valid[i]) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
    assert(value.kind == expected_kinds[i]);
    if (i == 0)
    {
      assert(value.has_speed == 0U);
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) near(value.values[axis], -20);
    }
    if (i == 1)
    {
      assert(value.has_speed == 1U);
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++)
      { near(value.values[axis], -20); near(value.speeds_rad_s[axis], .3f); }
    }
    if (i == 2)
      for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) near(value.values[axis], axis % 2 ? -.3f : .3f);
  }

  const char *bad[] = {
    "AL1BL2CL3Z",
    "AL1BL2CL3DL4EL5FL6Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3Z",
    "AL1V.3BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z", /* Mixed V and non-V */
    "AL1BL2V.3CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z", /* Mixed non-V and V */
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10fL11eL12Z",   /* Out of order */
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12xZ",
    "ALnanBL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "VA0B0C0D0E0F0Z",
    "AL1e-2BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12Z",
    "SEZ", "QEZ",
    "AL1BL2CL3DL4EL5FL6aL7bL8cL9dL10eL11fL12\n"
  };
  for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
  {
    MotorCommand_Reset(&parser);
    MotorParseResult result = MOTOR_PARSE_NONE;
    for (size_t j = 0; j < strlen(bad[i]); j++) result = MotorCommand_Feed(&parser, bad[i][j], &value);
    assert(result == MOTOR_PARSE_ERROR);
  }
  for (unsigned i = 0; i < MOTOR_COMMAND_FRAME_CAPACITY + 10; i++) MotorCommand_Feed(&parser, '1', &value);
  assert(MotorCommand_Feed(&parser, 'Z', &value) == MOTOR_PARSE_ERROR);
  assert(MotorCommand_Feed(&parser, 'Q', &value) == MOTOR_PARSE_NONE);
  assert(MotorCommand_Feed(&parser, 'Z', &value) == MOTOR_PARSE_READY);

  /* The maximum legal frame (511 bytes before Z) still fits the parser. */
  const char *suffix = "0V.3BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3aL0V.3bL0V.3cL0V.3dL0V.3eL0V.3fL0V.3";
  char longest[MOTOR_COMMAND_FRAME_CAPACITY + 1];
  size_t padding = MOTOR_COMMAND_FRAME_CAPACITY - 1 - 2 - strlen(suffix);
  longest[0] = 'A'; longest[1] = 'L'; memset(longest + 2, '0', padding);
  strcpy(longest + 2 + padding, suffix);
  longest[MOTOR_COMMAND_FRAME_CAPACITY - 1] = 'Z'; longest[MOTOR_COMMAND_FRAME_CAPACITY] = 0;
  for (size_t i = 0; i < strlen(longest); i++)
    assert(MotorCommand_Feed(&parser, longest[i], &value) ==
           (i + 1 == strlen(longest) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
}

static void test_report(void)
{
  command("QZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    char label[32]; snprintf(label, sizeof(label), "%c(id=%u) NO_DATA", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  feedback(); clear_output(); command("QZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    char label[32]; snprintf(label, sizeof(label), "%c(id=%u) angle=", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  assert(strstr(output, "torque_motor=+1.250 Nm | temp=25 C | enabled=ON"));
  /* Real feedback decoding routes FDCAN1 (ID 1..6 -> A..F) and FDCAN2 (ID 1..6 -> a..f, id=7..12). */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    uint16_t raw = Motorevo_MapU16(-.5f, -12.5f, 12.5f);
    uint8_t bytes[8] = {(uint8_t)(raw >> 8), (uint8_t)raw, 0x90, 0x0A, 0x00, 0x50, 0, 1};
    FDCAN_RxHeaderTypeDef header = {FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, (i % 6U) + 1U};
    Motorevo_ProcessFeedbackFrame(i < 6U ? 0U : 1U, &header, bytes);
    assert(motor_states[i].feedback_position_raw == raw);
    assert(motor_states[i].feedback_torque_raw == 0xA00);
    assert(motor_states[i].feedback_temperature_c == 40);
  }
  uint8_t extreme[8]; memset(extreme, 0xff, sizeof(extreme));
  FDCAN_RxHeaderTypeDef header = {FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, 6};
  Motorevo_ProcessFeedbackFrame(1U, &header, extreme);
  clear_output(); command("QZ"); assert(strstr(output, "f(id=12) angle=+716.20 deg"));
  tick += MOTOR_FEEDBACK_FRESH_MS + 1;
  clear_output(); command("QZ"); assert(strstr(output, "f(id=12) STALE"));
  assert(!strstr(output, "angle="));
  clear_output(); feedback();
}

static void test_framing_and_movement(void)
{
  fresh_zero(); motor_usb_ready = 0;
  command(TWELVE_PD); assert(strstr(output, "ERR NOT_READY"));
  assert(!motor_usb_control_started); motor_usb_ready = 1;
  clear_output();

  /* MIT pure PD mode: immediate target, zero velocity feedforward. */
  command("AL-20BL-20CL-20DL-20EL-20FL-20");
  assert(!motor_usb_control_started);
  command("aL-20bL-20cL-20dL-20eL-20fL-20");
  assert(!motor_usb_control_started);
  command("Z"); assert(motor_usb_control_started && !strstr(output, "ERR "));
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    assert(motor_states[i].position_speed_mode == 0U);
    near(motor_states[i].target_position_deg, -20);
    near(motor_states[i].command_position_rad, -20 * MOTOR_DEG_TO_RAD);
    near(motor_states[i].command_velocity_rad_s, 0);
  }
  advance_control(20);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  { near(motor_states[i].command_position_rad, -20 * MOTOR_DEG_TO_RAD); near(motor_states[i].command_velocity_rad_s, 0); }

  /* Position + speed ramp mode: advances steadily at commanded speed. */
  fresh_zero();
  command(TWELVE_POS_SPEED); assert(motor_usb_control_started && !strstr(output, "ERR "));
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    assert(motor_states[i].position_speed_mode == 1U);
    near(motor_states[i].target_position_deg, -20);
    near(motor_states[i].command_position_rad, 0);
  }
  advance_control(500);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  { near(motor_states[i].command_position_rad, -.15f); near(motor_states[i].command_velocity_rad_s, -.3f); }
  /* Repeating identical speed-position command continues existing ramp. */
  command(TWELVE_POS_SPEED);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].command_position_rad, -.15f);

  float angles[MOTOR_COUNT] = {0}, speeds[MOTOR_COUNT];
  for (unsigned i = 0; i < MOTOR_COUNT; i++) speeds[i] = i % 3 == 0 ? 1.0f : 2.0f;
  char text[MOTOR_COMMAND_FRAME_CAPACITY];
  make_position_speed(text, angles, speeds);
  assert(strlen(text) > 128);
  command(text); advance_control(5);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  { near(motor_states[i].command_velocity_rad_s, speeds[i]); near(motor_states[i].command_position_rad, -.15f + .005f * speeds[i]); }

  /* Command every axis independently in MIT PD mode while all others remain at zero. */
  for (unsigned selected = 0; selected < MOTOR_COUNT; selected++)
  {
    fresh_zero();
    for (unsigned i = 0; i < MOTOR_COUNT; i++) angles[i] = 0;
    angles[selected] = selected % 3 == 1 ? -10 : 10;
    make_position(text, angles); command(text); advance_control(5);
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
    { near(motor_states[i].command_position_rad, angles[i] * MOTOR_DEG_TO_RAD); near(motor_states[i].command_velocity_rad_s, 0); }
  }
}

static void test_ranges_and_feedback_guards(void)
{
  const float lower[12] = {-30,-90,-90,-30,-90,-90, -30,-90,-90,-30,-90,-90};
  const float upper[12] = {60,0,90,60,0,90, 60,0,90,60,0,90};
  float angles[MOTOR_COUNT] = {0};
  float speeds[MOTOR_COUNT];
  for (unsigned i = 0; i < MOTOR_COUNT; i++) speeds[i] = .3f;
  char text[MOTOR_COMMAND_FRAME_CAPACITY];
  for (unsigned selected = 0; selected < MOTOR_COUNT; selected++)
  {
    fresh_zero();
    for (unsigned high = 0; high < 2; high++)
    {
      memset(angles, 0, sizeof(angles)); angles[selected] = high ? upper[selected] : lower[selected];
      make_position(text, angles); clear_output(); command(text);
      assert(!strstr(output, "ERR ")); assert_targets(angles);
      float endpoint = angles[selected]; angles[selected] += high ? .1f : -.1f;
      make_position(text, angles); clear_output(); command(text);
      assert(strstr(output, "ERR RANGE")); angles[selected] = endpoint; assert_targets(angles);
    }
    for (unsigned j = 0; j < 3; j++)
    {
      float previous = speeds[selected];
      speeds[selected] = j == 0 ? 0 : j == 1 ? -.3f : (selected % 3 == 0 ? 1.01f : 3.01f);
      make_position_speed(text, angles, speeds); clear_output(); command(text);
      assert(strstr(output, "ERR RANGE")); assert_targets(angles); speeds[selected] = previous;
    }
    for (unsigned state = 0; state < 3; state++)
    {
      fresh_zero();
      if (state == 0) motor_states[selected].feedback_seen = 0;
      if (state == 1) motor_states[selected].last_feedback_tick = tick - MOTOR_FEEDBACK_FRESH_MS - 1;
      if (state == 2) motor_states[selected].feedback_status = 1U << 2;
      command(TWELVE_PD); assert(strstr(output, "ERR FEEDBACK")); assert(!motor_usb_motion_active);
      for (unsigned i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].target_position_deg, 0);
    }
    fresh_zero(); command(TWELVE_PD); advance_control(100);
    motor_states[selected].last_feedback_tick = tick - MOTOR_FEEDBACK_FRESH_MS - 1;
    clear_output(); service(); assert(strstr(output, "ERR FEEDBACK") && !motor_usb_motion_active);
    for (unsigned i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].command_velocity_rad_s, 0);
  }
}

static void test_velocity_and_sessions(void)
{
  fresh_zero(); command("VA1B1C1D1E1F1a1b1c1d1e1f1Z"); advance_control(3500);
  const float upper[12] = {60,0,90,60,0,90, 60,0,90,60,0,90};
  assert_targets(upper);
  command("VA-1B-1C-1D-1E-1F-1a-1b-1c-1d-1e-1f-1Z"); advance_control(3500);
  const float lower[12] = {-30,-90,-90,-30,-90,-90, -30,-90,-90,-30,-90,-90};
  assert_targets(lower);
  fresh_zero(); command(TWELVE_PD); command("AL20BL20");
  assert(USBD_Interface_fops_FS.DeInit() == USBD_OK);
  configure(); service(); clear_output(); command("CL20DL20EL20FL20Z");
  assert(strstr(output, "ERR FORMAT") && !motor_usb_motion_active);
  fresh_zero(); command("AL20"); tick += 100; feedback(); clear_output(); service();
  assert(strstr(output, "ERR FRAME_TIMEOUT"));
  command("QZ"); assert(!motor_usb_motion_active);
  fresh_zero(); command(TWELVE_PD);
  send_bytes((const uint8_t *)TWELVE_PD, 12);
  hUsbDeviceFS.dev_state = 0; service(); assert(!motor_usb_motion_active);
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED; service();
  fresh_zero(); tick = UINT32_MAX - 250; feedback(); command("VA.2B.2C.2D.2E.2F.2a.2b.2c.2d.2e.2f.2Z");
  tick += 500; feedback(); service(); assert(motor_usb_motion_active); command("SZ");
  clear_output();
}

static void test_outside_limits_reject_all_axes(void)
{
  const float original_targets[MOTOR_COUNT] = {0};
  for (unsigned axis = 0; axis < MOTOR_COUNT; ++axis)
  {
    for (unsigned upper = 0; upper < 2U; ++upper)
    {
      fresh_zero();
      MotorState_t *motor = &motor_states[axis];
      float outside_deg = upper ? motor->position_max_deg + 5.1f : motor->position_min_deg - 5.1f;
      motor->feedback_position_rad = outside_deg * MOTOR_DEG_TO_RAD;
      char expected[] = "ERR POS_LIMIT A\r\n";
      expected[14] = AXIS_LABELS[axis];
      command(TWELVE_PD);
      assert(strstr(output, expected));
      assert_targets(original_targets);
      clear_output();
      command(upper ? "VA-.3B-.3C-.3D-.3E-.3F-.3a-.3b-.3c-.3d-.3e-.3f-.3Z"
                    : "VA.3B.3C.3D.3E.3F.3a.3b.3c.3d.3e.3f.3Z");
      assert(strstr(output, expected) && !motor_usb_motion_active);
      assert_targets(original_targets);
      command("SZ");
      assert(motor->control_output_suspended);
      near(motor->target_position_deg, outside_deg);

      float margin_deg = upper ? motor->position_max_deg + 5.0f : motor->position_min_deg - 5.0f;
      motor->feedback_position_rad = margin_deg * MOTOR_DEG_TO_RAD;
      clear_output();
      command(TWELVE_PD);
      assert(!strstr(output, "ERR ") && motor_usb_motion_active);
      near(motor->command_position_rad, -20.0f * MOTOR_DEG_TO_RAD);
    }
  }
}

static void test_torque_limits_and_latch(void)
{
  /* A/D/a/d limit = 8 Nm, thigh B/E/b/e = 28 Nm, hip roll C/F/c/f = 18 Nm; latch blocks motion until SZ. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    float limit = (i % 3U == 0U) ? 8.0f : ((i % 3U == 1U) ? 28.0f : 18.0f);
    assert(motor_states[i].torque_limit_nm == limit);
    fresh_zero();
    motor_states[i].feedback_torque_nm = limit - 0.1f;
    command(TWELVE_PD);
    assert(!strstr(output, "ERR "));

    fresh_zero();
    motor_states[i].feedback_torque_nm = (i % 2U == 0U ? 1.0f : -1.0f) * (limit + 0.1f);
    command(TWELVE_PD);
    char expected[24];
    snprintf(expected, sizeof(expected), "ERR TORQUE %c\r\n", AXIS_LABELS[i]);
    assert(strstr(output, expected));
  }

  /* Latched MCU trip reports ERR TORQUE once via service(), rejects new commands even after torque drops, and clears on SZ. */
  fresh_zero();
  motor_usb_control_started = 0U;
  motor_usb_motion_active = 0U;
  motor_usb_torque_latched = 1U;
  motor_usb_torque_report_pending = 1U;
  motor_usb_torque_trip_axis = 'd';
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].control_output_suspended = 1U;
  service();
  assert(strstr(output, "ERR TORQUE d\r\n"));
  assert(motor_usb_torque_report_pending == 0U);

  clear_output();
  command(TWELVE_PD);
  assert(strstr(output, "ERR TORQUE d\r\n"));
  assert(motor_usb_control_started == 0U);

  clear_output();
  command("SZ");
  assert(motor_usb_torque_latched == 0U && motor_usb_control_started == 0U);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) assert(motor_states[i].control_output_suspended == 1U);

  clear_output();
  command(TWELVE_PD);
  assert(!strstr(output, "ERR ") && motor_usb_control_started == 1U);
}

static void test_single_motor_velocity(void)
{
  /* 1. Reject bad formats (comma decimal, unknown axis, empty speed) and >3.0 rad/s speed. */
  fresh_zero();
  motor_usb_control_started = 0U;
  motor_usb_motion_active = 0U;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].control_output_suspended = 0U;

  command("AV0,3Z");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("gV0.3Z");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("AVZ");
  assert(strstr(output, "ERR FORMAT\r\n"));
  command("AV3.5Z"); /* exceeds 3.0 rad/s motor limit */
  assert(strstr(output, "ERR RANGE\r\n"));
  assert(motor_usb_control_started == 0U);

  /* 2. Bypasses software angle limits: works even when A is at -40 deg or E is at +110 deg,
   *    drives ONLY the target axis and keeps the other 11 suspended when started from idle. */
  fresh_zero();
  motor_states[0].feedback_position_rad = -40.0f * MOTOR_DEG_TO_RAD;
  motor_states[4].feedback_position_rad = 110.0f * MOTOR_DEG_TO_RAD;
  motor_usb_control_started = 0U;
  motor_usb_motion_active = 0U;
  command("AV0.3Z");
  assert(!strstr(output, "ERR "));
  assert(motor_usb_control_started == 1U && motor_usb_motion_active == 1U);
  assert(motor_states[0].control_output_suspended == 0U && motor_states[0].raw_velocity_mode == 1U);
  assert(fabsf(motor_states[0].raw_motor_velocity_rad_s - 0.3f) < 1e-4f);
  for (unsigned i = 1; i < MOTOR_COUNT; i++)
  {
    assert(motor_states[i].control_output_suspended == 1U);
    assert(motor_states[i].raw_velocity_mode == 0U);
  }
  /* Active service tick must NOT cancel raw_velocity_mode due to -40 deg outside 0..90 limit. */
  tick += 5U;
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].last_feedback_tick = tick;
  service();
  assert(!strstr(output, "ERR POS_LIMIT"));
  assert(motor_usb_motion_active == 1U && motor_states[0].raw_velocity_mode == 1U);

  /* 3. Verify every axis A..F, a..f maps +0.3 directly to +0.3 rad/s raw motor forward
   *    and -0.3 to -0.3 rad/s raw motor reverse, completely unaffected by direction or gear_ratio,
   *    even when positioned far outside normal 0..90 / -35..35 limits. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    char cmd_pos[16], cmd_neg[16];
    snprintf(cmd_pos, sizeof(cmd_pos), "%cV0.3Z", AXIS_LABELS[i]);
    snprintf(cmd_neg, sizeof(cmd_neg), "%cV-0.3Z", AXIS_LABELS[i]);

    fresh_zero();
    motor_states[i].feedback_position_rad = (i % 2U == 0U ? -50.0f : 120.0f) * MOTOR_DEG_TO_RAD;
    motor_usb_control_started = 0U;
    motor_usb_motion_active = 0U;

    command(cmd_pos);
    assert(!strstr(output, "ERR "));
    assert(motor_states[i].raw_velocity_mode == 1U);
    assert(fabsf(motor_states[i].raw_motor_velocity_rad_s - 0.3f) < 1e-4f);
    float pos0 = motor_states[i].raw_motor_position_rad;
    uint8_t frame[8];
    Motorevo_PackRawMit(pos0 + 0.3f * 0.005f, 0.3f, motor_states[i].mit_kp,
                        motor_states[i].mit_kd, MOTOR_MIT_TORQUE, motor_states[i].range, frame);
    uint16_t raw_vel = (uint16_t)(((uint16_t)frame[2] << 4) | ((frame[3] >> 4) & 0x0FU));
    float packed_vel = Motorevo_UnmapU12(raw_vel, motor_states[i].range->velocity_min,
                                         motor_states[i].range->velocity_max);
    assert(fabsf(packed_vel - 0.3f) < 0.02f);

    command(cmd_neg);
    assert(!strstr(output, "ERR "));
    assert(fabsf(motor_states[i].raw_motor_velocity_rad_s + 0.3f) < 1e-4f);
    Motorevo_PackRawMit(pos0 - 0.3f * 0.005f, -0.3f, motor_states[i].mit_kp,
                        motor_states[i].mit_kd, MOTOR_MIT_TORQUE, motor_states[i].range, frame);
    raw_vel = (uint16_t)(((uint16_t)frame[2] << 4) | ((frame[3] >> 4) & 0x0FU));
    packed_vel = Motorevo_UnmapU12(raw_vel, motor_states[i].range->velocity_min,
                                   motor_states[i].range->velocity_max);
    assert(fabsf(packed_vel + 0.3f) < 0.02f);
  }

  /* Restore clean stopped state for subsequent tests. */
  fresh_zero();
  command("SZ");
  for (unsigned i = 0; i < MOTOR_COUNT; i++) assert(motor_states[i].raw_velocity_mode == 0U);
}

static void test_motion_log_usb_commands(void)
{
  fresh_zero();
  MotionLog_Clear(&motor_motion_log);
  clear_output();
  command("LZ");
  assert(strstr(output, "LOG EMPTY") && strstr(output, "LOG END"));

  /* Populate 15 frames of motion log with known knee A lag (+5.0 deg, +3.2 Nm). */
  float tgt[MOTION_LOG_AXIS_COUNT] = {15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f,
                                      15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f};
  float act[MOTION_LOG_AXIS_COUNT] = {15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f,
                                      15.0f, -49.0f, 1.0f, 15.0f, -49.0f, 1.0f};
  float tq[MOTION_LOG_AXIS_COUNT] = {0};
  for (unsigned k = 0U; k < 15U; k++)
  {
    tick += 10U;
    tgt[0] = 15.0f + (float)k;
    act[0] = tgt[0] - 5.0f;
    tq[0] = 3.20f;
    MotionLog_Step(&motor_motion_log, tick, 1U, tgt, act, tq);
  }
  MotionLog_Freeze(&motor_motion_log);

  /* LZ prints summary for all 12 axes with exact MAE/RMSE/peak error. */
  clear_output();
  command("LZ");
  for (unsigned s = 0U; s < 10U && motor_motion_log_tx.mode != MOTION_LOG_TX_NONE; s++)
  {
    drain_tx();
    service();
  }
  drain_tx();
  assert(motor_motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "LOG SUMMARY") && strstr(output, "samples=15"));
  assert(strstr(output, "LOG A(id=1) mae=+5.00 deg | rmse=+5.00 deg"));
  assert(strstr(output, "LOG f(id=12)") && strstr(output, "LOG END"));

  /* LDAZ dumps single-axis CSV with header + 15 rows + footer. */
  clear_output();
  command("LDAZ");
  for (unsigned s = 0U; s < 20U && motor_motion_log_tx.mode != MOTION_LOG_TX_NONE; s++)
  {
    drain_tx();
    service();
  }
  drain_tx();
  assert(motor_motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "LOG DUMP") && strstr(output, "axis=A(id=1) samples=15"));
  assert(strstr(output, "t_ms,target_deg,actual_deg,error_deg,torque_nm"));
  assert(strstr(output, "0,+15.00,+10.00,+5.00,+3.20"));
  assert(strstr(output, "LOG DUMP END"));

  /* LDZ dumps all 12 axes CSV; LCZ clears the buffer cleanly. */
  clear_output();
  command("LDZ");
  for (unsigned s = 0U; s < 20U && motor_motion_log_tx.mode != MOTION_LOG_TX_NONE; s++)
  {
    drain_tx();
    service();
  }
  drain_tx();
  assert(motor_motion_log_tx.mode == MOTION_LOG_TX_NONE);
  assert(strstr(output, "axis=ALL samples=15") && strstr(output, "LOG DUMP END"));

  clear_output();
  command("LCZ");
  assert(strstr(output, "OK LOG CLEAR") && motor_motion_log.count == 0U);
}

int main(void)
{
  test_parser(); configure(); motor_usb_session = UsbMotor_Session();
  test_report(); test_framing_and_movement(); test_ranges_and_feedback_guards(); test_velocity_and_sessions();
  test_outside_limits_reject_all_axes();
  test_torque_limits_and_latch();
  test_single_motor_velocity();
  test_motion_log_usb_commands();
  test_drive_zero();
  /* Fill RX while main is busy. OUT NAKs; draining resumes without lost bytes. */
  uint8_t block[64], readback[256]; memset(block, 'x', 64);
  for (unsigned i = 0; i < 16; i++) send_bytes(block, 64);
  assert(!armed && usb_motor_diagnostics.rx_backpressure_count);
  uint32_t session, total = 0;
  for (unsigned i = 0; i < 4; i++)
  {
    uint32_t n = UsbMotor_Read(readback, sizeof(readback), &session); total += n;
    assert(n == 256 && armed);
    for (unsigned j = 0; j < n; j++) assert(readback[j] == 'x');
  }
  assert(total == 1024);
  for (unsigned i = 0; i < 100; i++)
  {
    memset(block, (int)i, 64); send_bytes(block, 64);
    assert(UsbMotor_Read(readback, 64, &session) == 64 && !memcmp(block, readback, 64));
  }
  drain_tx(); output_length = 0;
  /* TX data must survive caller changes until IN completion; 8192-byte ring. */
  char message[64]; memset(message, 'a', 64);
  for (unsigned i = 0; i < 128; i++) assert(UsbMotor_Send(message, 64));
  assert(!UsbMotor_Send(message, 64));
  memset(message, 'z', 64);
  drain_tx(); assert(output_length == 8192);
  for (unsigned i = 0; i < 8192; i++) assert(output[i] == 'a');
  output_length = 0;
  fail_next_send = 1;
  assert(UsbMotor_Send("hello", 5)); assert(!cdc.TxState);
  irq_enabled = 0; UsbMotor_Service(); assert(!irq_enabled && cdc.TxState);
  irq_enabled = 1; drain_tx(); assert(!strcmp(output, "hello"));
  for (unsigned i = 0; i < 100; i++) { assert(UsbMotor_Send("wrap\r\n", 6)); drain_tx(); }
  /* Worst-case twelve-line report must fit and enqueue as one complete message. */
  output_length = 0; output[0] = 0; feedback();
  for (unsigned i = 0; i < MOTOR_COUNT; i++) motor_states[i].feedback_status = 0xffff;
  Motorevo_ReportFeedback(tick); drain_tx();
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    char label[24]; snprintf(label, sizeof(label), "%c(id=%u)", AXIS_LABELS[i], i + 1U);
    assert(strstr(output, label));
  }
  unsigned newlines = 0;
  for (unsigned i = 0; i < output_length; i++) if (output[i] == '\n') newlines++;
  assert(newlines == MOTOR_COUNT);
  /* Backpressure drops the whole report rather than exposing a partial group. */
  output_length = 0; output[0] = 0;
  for (unsigned i = 0; i < 128; i++) assert(UsbMotor_Send(message, 64));
  uint32_t dropped = usb_motor_diagnostics.tx_dropped_messages;
  Motorevo_ReportFeedback(tick);
  assert(usb_motor_diagnostics.tx_dropped_messages == dropped + 1);
  drain_tx(); assert(output_length == 8192 && !strstr(output, "(id="));
  assert(!usb_motor_diagnostics.rx_error_count);
  puts("PASS: real CDC callbacks, 12-axis MIT PD + pos+speed + velocity commands, dual-bus zeroing,");
  puts("      full 12-motor feedback (id=1..12), atomic limits, RX NAK/wrap and 8 KiB TX ring.");
  return 0;
}
