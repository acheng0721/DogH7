/* Actual calibration command handlers, CDC callbacks, startup and broadcast. */
#include "main.h"
static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus, uint16_t id, uint32_t length, const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t id);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t id);
#include "usb_motor_fixture.h"
#include "motor_can_under_test.inc"

static unsigned enables, disables, modes, clears;
static uint8_t transmitted[64];
uint32_t HAL_FDCAN_GetError(void *h) { (void)h; return 0; }
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const void *h, FDCAN_ProtocolStatusTypeDef *status)
{ assert(h == &hfdcan1); *status = (FDCAN_ProtocolStatusTypeDef){0}; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const void *h, FDCAN_ErrorCountersTypeDef *counters)
{ assert(h == &hfdcan1); *counters = (FDCAN_ErrorCountersTypeDef){0}; return HAL_OK; }
void HAL_Delay(uint32_t ms) { tick += ms; }
static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t id)
{ assert(bus==0 && id==1); enables++; return HAL_OK; }
HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t id)
{ assert(bus==0 && id==1); disables++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t id)
{ assert(bus==0 && id==1); modes++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t id)
{ assert(bus==0 && id==1); clears++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus, uint16_t id, uint32_t length, const uint8_t *data)
{ assert(bus==0 && id==0x20 && length==64); memcpy(transmitted,data,64); return HAL_OK; }

static void near(float a,float b) { assert(fabsf(a-b)<.0002f); }
static void service(void) { Motorevo_ServiceUsb(tick); drain_tx(); }
static void command(const char *text)
{
  output_length=0; output[0]=0;
  size_t n=strlen(text);
  while(n)
  {
    uint32_t part=n>64 ? 64 : (uint32_t)n;
    send_bytes(text,part);service();text+=part;n-=part;
  }
}
static void feedback(float output_angle,float speed)
{
  MotorState_t *m=&motor_states[0];
  m->feedback_seen=1;m->last_feedback_tick=tick;m->feedback_status=1;
  m->feedback_sequence++;
  m->feedback_position_rad=output_angle*MOTOR_DEG_TO_RAD;
  m->feedback_velocity_rad_s=speed;
}
static void assert_only_slot1(void)
{
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  for(unsigned slot=1;slot<8;slot++) assert(!memcmp(transmitted+slot*8,neutral,8));
}
static float native_degrees(void)
{
  return Motorevo_UnmapU16((transmitted[0]<<8)|transmitted[1],-12.5f,12.5f)*MOTOR_RAD_TO_DEG;
}
static void settle(float angle)
{
  for(unsigned n=0;n<60;n++)
  { tick+=5;feedback(angle,0);service();Motorevo_RunControlCycle(tick);assert_only_slot1(); }
}

static void can_feedback(float angle,float speed,float torque)
{
  const MotorState_t *m=&motor_states[0];
  uint16_t p=Motorevo_MapU16(angle*MOTOR_DEG_TO_RAD*m->gear_ratio,
                            m->range->theta_min,m->range->theta_max);
  uint16_t v=Motorevo_MapU12(speed*m->gear_ratio,m->range->velocity_min,m->range->velocity_max);
  uint16_t t=Motorevo_MapU12(torque,m->range->torque_min,m->range->torque_max);
  uint8_t data[8]={p>>8,p,v>>4,((v&15)<<4)|(t>>8),t,65,0,1};
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,1};
  Motorevo_ProcessFeedbackFrame(0, &header, data);
}
static void test_motion_torque_log(void)
{
  can_feedback(5,0,.1f);command("VA-0.1Z");
  can_feedback(5,-.1f,-.9f);float peak=fabsf(motor_states[0].feedback_torque_nm);
  tick+=5;can_feedback(4.97f,-.1f,.2f);
  near(motor1_torque_peak_nm,peak);
  motor_usb_next_feedback_tick=tick;
  output_length=0;output[0]=0;service();
  assert(strstr(output,"TORQUE A angle=") && strstr(output,"torque_motor="));
  char value[24],expected[48];Motorevo_FormatFeedbackValue(value,sizeof(value),peak,3U);
  snprintf(expected,sizeof(expected),"peak_abs=%s Nm",value);assert(strstr(output,expected));
  assert(!strstr(output,"MODE ") && !strstr(output,"CAL A "));
  output_length=0;output[0]=0;tick+=20;service();
  assert(output_length==0); /* Do not print the same CAN sample repeatedly. */
  tick+=20;can_feedback(0,0,.2f);Motorevo_RunControlCycle(tick);service();
  assert(motor_usb_motion_active && output_length==0); /* At the software limit. */
  can_feedback(5,0,.1f);command("VA0.1Z");assert(motor1_torque_peak_nm<.2f);
  motor_last_position_update_tick=tick;
  tick+=5;Motorevo_RunControlCycle(tick);
  near(motor_states[0].command_velocity_rad_s,.1f);
  tick+=15;can_feedback(5,0,.2f);service();
  assert(strstr(output,"TORQUE A angle=") && strstr(output,"cmd_v=+0.100 rad/s"));
  command("SZ");
  assert(!motor_usb_motion_active);
  tick+=20;feedback(5,0);motor_states[0].feedback_torque_nm=-.25f;
  output_length=0;output[0]=0;service();
  assert(output_length==0);
  command("QZ");
  assert(strstr(output,"A(id=1) angle=+5.00 deg") && strstr(output,"torque_motor=-0.250 Nm"));
  assert(!strstr(output,"TORQUE A"));
}
static void test_sticky_feedback_keeps_velocity_reference(void)
{
  can_feedback(5,0,.1f);motor_last_position_update_tick=tick;
  command("VA0.1Z");float previous=motor_states[0].command_position_rad;
  for(unsigned n=0;n<120;n++)
  {
    /* Match the observed stop/burst pattern without allowing feedback to
     * restart the reference or gate ordinary VA behind the homing state. */
    tick+=5;can_feedback(n<60 ? 5 : 6.5f,n<60 ? .002f : .3f,n<60 ? .9f : .2f);
    service();Motorevo_RunControlCycle(tick);drain_tx();
    near(motor_states[0].command_velocity_rad_s,.1f);
    near(motor_states[0].command_position_rad-previous,.0005f);
    previous=motor_states[0].command_position_rad;
    assert(motor1_home.state==HOME_IDLE);assert_only_slot1();
    uint16_t raw=((uint16_t)transmitted[2]<<4)|(transmitted[3]>>4);
    assert(fabsf(Motorevo_UnmapU12(raw,MOTOR_VELOCITY_MIN,MOTOR_VELOCITY_MAX)
                 -.1f*MOTOR1_GEAR_RATIO)<.005f);
  }
  assert(strstr(output,"cmd_v=+0.100 rad/s | ref="));
  assert(strstr(output,"gap_max=5 ms | late=0 | tx_busy=0"));
  assert(motor1_control_max_gap_ms==5);
  command("SZ");settle(6.5f);
}

static void assert_stopped_at_contact(float angle, float zero)
{
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  MotorState_t *motor = &motor_states[0];
  assert(motor1_home.state == HOME_DONE && !MotorHoming_Active(&motor1_home));
  assert(!motor_usb_control_started && !motor_usb_motion_active);
  near(motor1_home.contact_rad, angle * MOTOR_DEG_TO_RAD);
  near(motor->command_position_rad, motor1_home.contact_rad);
  near(motor->command_velocity_rad_s, 0.0f);
  near(motor->position_zero_rad, zero);
  assert(!memcmp(transmitted, neutral, sizeof(neutral)));
  assert_only_slot1();
  assert(strstr(output, "OK HOME A DONE ZERO_UNCHANGED"));
}

static void reach_home_seek(float angle)
{
  const float speed = motor1_home.config.speed_rad_s;
  tick = motor1_home.start_tick + 250U;
  feedback(motor1_home.start_rad * MOTOR_RAD_TO_DEG - .30f, -speed);
  motor_states[0].feedback_torque_nm = 0.1f;
  service(); Motorevo_RunControlCycle(tick); drain_tx();
  assert(motor1_home.state == HOME_APPROACH);
  tick += (uint32_t)(5.0f * MOTOR_DEG_TO_RAD / speed * 1000.0f);
  feedback(angle, -speed);
  service(); Motorevo_RunControlCycle(tick); drain_tx();
  assert(motor1_home.state == HOME_SEEK);
}

static void test_reported_homing_command(void)
{
  MotorState_t *motor=&motor_states[0];
  feedback(5,0);motor->feedback_torque_nm=.10f;
  command("HAT0.80V0.31D7M1.20Z");
  assert(strstr(output,"ERR HOME CONFIG"));
  assert(strstr(output,"T=+0.800 V=+0.310 D=+7.00 M=+1.200"));
  assert(strstr(output,"V_allowed=0.005..0.300 rad/s"));
  assert(!motor_usb_control_started && !motor_usb_motion_active);
  feedback(10,0);motor->feedback_torque_nm=.95f;motor_last_position_update_tick=tick;
  command("HAT0.90V0.30D7M1.20Z");
  assert(strstr(output,"OK HOME A START") && !strstr(output,"ERR "));
  assert(strstr(output,"HOME A STARTUP | reason=NONE"));
  assert(!strstr(output,"MODE ") && !strstr(output,"CAL A "));
  assert(motor1_home.state==HOME_STARTUP);
  near(motor1_home.config.speed_rad_s,.30f);near(motor1_home.config.contact_nm,.90f);
  near(motor1_home.config.abort_nm,1.20f);near(motor1_home.floor_rad,3*MOTOR_DEG_TO_RAD);
  tick+=5;feedback(10,0);motor->feedback_torque_nm=1.1f;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_STARTUP);
  near(motor->command_velocity_rad_s,-.006f);
  reach_home_seek(4.7f);
  assert(strstr(output,"HOME A APPROACH | reason=NONE"));
  assert(strstr(output,"HOME A SEEK | reason=NONE"));
  uint16_t v=((uint16_t)transmitted[2]<<4)|(transmitted[3]>>4);
  assert(Motorevo_UnmapU12(v,MOTOR_VELOCITY_MIN,MOTOR_VELOCITY_MAX)<-.29f*motor->gear_ratio);
  tick+=5;feedback(4,-.30f);motor->feedback_torque_nm=-.91f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert_stopped_at_contact(4, 0);
  assert(strstr(output,"HOME A DONE | reason=NONE | contact=+4.00 deg | contact_torque_motor=-0.910 Nm"));
}

static void test_low_torque_homing(void)
{
  MotorState_t *motor=&motor_states[0];
  feedback(35.5f,0);motor->feedback_torque_nm=.11f;
  motor_last_position_update_tick=tick;
  command("HAT0.30V0.03D8M0.60Z");assert(motor1_home.state==HOME_STARTUP);
  reach_home_seek(30.1f);
  MotorState_t velocity_motor=*motor;
  velocity_motor.velocity_mode=1;velocity_motor.velocity_command_rad_s=-.03f;
  for(unsigned i=0;i<30;i++)
  {
    tick+=5;float angle=30.1f-i*.03f*.005f*MOTOR_RAD_TO_DEG;
    feedback(angle,-.03f);motor->feedback_torque_nm=i==6 ? -.29f : -.11f;
    service();Motorevo_RunControlCycle(tick);
    velocity_motor.last_feedback_tick=tick;
    velocity_motor.feedback_position_rad=motor->feedback_position_rad;
    uint8_t original[8];Motorevo_RunMotorControl(&velocity_motor,tick,.005f,original);
    assert(!memcmp(transmitted,original,8) && motor1_home.state==HOME_SEEK);
    assert_only_slot1();
  }
  tick+=5;feedback(29.6f,-.03f);motor->feedback_torque_nm=-.31f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert_stopped_at_contact(29.6f, 0);
  tick+=6000;output_length=0;output[0]=0;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_DONE && output_length==0);
  feedback(29.875f,0);motor->feedback_torque_nm=.11f;
  command("HAT0.30V0.03D8M0.60Z");
  tick+=5;feedback(29.7f,-.03f);motor->feedback_torque_nm=-.625f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.error==HOME_OVER_TORQUE && !motor_usb_control_started);
  command("QZ");assert(strstr(output,"reason=OVER_TORQUE | trip_torque_motor=-0.625 Nm | phase=STARTUP"));
}

static void test_seek_abort_and_limits(void)
{
  MotorState_t *motor = &motor_states[0];
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  for (unsigned mode = 0; mode < 3; mode++)
  {
    feedback(10, 0); motor->feedback_torque_nm = .05f;
    command("HAT0.80V0.30D7M1.20Z");
    reach_home_seek(4.7f);
    if (mode == 0U)
    {
      tick += 5U; feedback(4, -.3f); motor->feedback_torque_nm = -1.2f;
      service(); Motorevo_RunControlCycle(tick); drain_tx();
      assert(motor1_home.error == HOME_OVER_TORQUE);
      assert(strstr(output, "trip_torque_motor=-1.200 Nm | phase=SEEK"));
    }
    else if (mode == 1U)
    {
      tick += 5U; feedback(2.8f, -.3f);
      service(); Motorevo_RunControlCycle(tick); drain_tx();
      assert(motor1_home.error == HOME_TRAVEL);
    }
    else
    {
      tick = motor1_home.start_tick + 120000U;
      feedback(4, 0); motor->feedback_torque_nm = .1f;
      service(); Motorevo_RunControlCycle(tick); drain_tx();
      assert(motor1_home.error == HOME_TIMEOUT);
      assert(strstr(output, "reason=TIMEOUT | phase=SEEK"));
    }
    assert(motor1_home.failed_state == HOME_SEEK && !motor_usb_control_started);
    assert(!strstr(output, "OK HOME A DONE"));
    assert(!memcmp(transmitted, neutral, sizeof(neutral)));
    assert_only_slot1();
  }

  /* A search starting in the positive software margin still stops on contact. */
  output_length = 0; output[0] = 0;
  feedback(89, 0); motor->feedback_torque_nm = .05f;
  command("HAT0.80V0.30D7M1.20Z");
  reach_home_seek(83.7f);
  tick += 5U; feedback(83, -.3f); motor->feedback_torque_nm = .9f;
  service(); Motorevo_RunControlCycle(tick); drain_tx();
  assert_stopped_at_contact(83, 0);
}

static void test_automatic_home(void)
{
  MotorState_t *m=&motor_states[0];m->position_zero_rad=1.25f*MOTOR_DEG_TO_RAD;
  float original_zero=m->position_zero_rad;
  feedback(5,0);m->feedback_torque_nm=.05f;command("HAT0.4V0.03D10M1.2Z");
  assert(strstr(output,"OK HOME A START") && motor1_home.state==HOME_STARTUP);
  command("AL40V.03Z");assert(strstr(output,"ERR HOME BUSY"));
  command("HAT0.4V0.03D10M1.2Z");assert(strstr(output,"ERR HOME BUSY"));
  float position=5*MOTOR_DEG_TO_RAD,stop=-2*MOTOR_DEG_TO_RAD;
  for(unsigned n=0;n<3000 && MotorHoming_Active(&motor1_home);n++)
  {
    float actual=fmaxf(stop,motor1_home.reference_rad),velocity=(actual-position)/.005f;
    float torque=.05f+fmaxf(0,stop-motor1_home.reference_rad)*90;
    position=actual;tick+=5;feedback(actual*MOTOR_RAD_TO_DEG,velocity);m->feedback_torque_nm=torque;
    output_length=0;output[0]=0;service();Motorevo_RunControlCycle(tick);drain_tx();assert_only_slot1();
    assert(motor1_home.velocity_rad_s<=0);
    assert(!strstr(output,"MODE ") && !strstr(output,"CAL A "));
  }
  assert_stopped_at_contact(-2, original_zero);
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  float stopped=m->feedback_position_rad;
  near(stopped,stop);
  output_length=0;output[0]=0;
  for(unsigned n=0;n<60;n++)
  {
    tick+=5;feedback(stopped*MOTOR_RAD_TO_DEG,.012f);service();Motorevo_RunControlCycle(tick);
    assert(!memcmp(transmitted,neutral,8));assert_only_slot1();
  }
  assert(output_length==0);
  tick+=6000;output_length=0;output[0]=0;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_DONE && output_length==0);
  command("QZ");assert(strstr(output,"HOME A DONE | reason=NONE | contact=-2.00 deg | contact_torque_motor="));
  command("SZ");assert(motor1_home.state==HOME_DONE);
  settle(stopped*MOTOR_RAD_TO_DEG);command("OAZ");
  assert(strstr(output,"OK ZERO A RAM_ONLY"));near(m->position_zero_rad,original_zero+stopped);
  assert(motor1_home.state==HOME_IDLE);Motorevo_RunControlCycle(tick);
  assert(fabsf(native_degrees()-(stopped+original_zero)*m->gear_ratio*MOTOR_RAD_TO_DEG)<.03f);
  m->position_zero_rad=0;feedback(5,0);m->feedback_torque_nm=.05f;
  command("HAT0.4V0.03D10M1.2Z");tick+=5;feedback(-1,0);service();command("SZ");
  assert(motor1_home.error==HOME_CANCELLED);Motorevo_RunControlCycle(tick);
  assert(!memcmp(transmitted,neutral,8));near(m->position_zero_rad,0);
  feedback(5,0);command("HAT0.4V0.03D10M1.2Z");tick+=51;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.error==HOME_FEEDBACK && !motor_usb_control_started);
  assert(!memcmp(transmitted,neutral,8));
}

static void test_outside_limits(void)
{
  const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  const char *motion[] = {"VA0.3Z", "VA-0.3Z", "AL10V0.30Z", "HAT0.90V0.30D30M1.20Z"};
  MotorState_t *motor = &motor_states[0];
  feedback(20, 0);
  command("SZ");
  feedback(-10, 0);
  for (unsigned i = 0; i < sizeof(motion) / sizeof(motion[0]); i++)
  {
    command(motion[i]);
    assert(strstr(output, "ERR POS_LIMIT A\r\n"));
    assert(!motor_usb_motion_active && !MotorHoming_Active(&motor1_home));
    near(motor->target_position_deg, 20.0f);
    Motorevo_RunControlCycle(tick);
    assert(!memcmp(transmitted, neutral, 8));
  }

  command("SZ");
  Motorevo_RunControlCycle(tick);
  assert(!memcmp(transmitted, neutral, 8));
  near(motor->target_position_deg, -10.0f);

  /* Feedback at physical zero can decode slightly below zero. */
  can_feedback(0, 0, .1f);
  Motorevo_RunControlCycle(tick);
  assert(!memcmp(transmitted, neutral, 8)); /* Old motion must not resume. */
  command("VA0.3Z");
  assert(motor_usb_motion_active && !strstr(output, "ERR "));
  tick += 5U;
  Motorevo_RunControlCycle(tick);
  near(motor->command_velocity_rad_s, .3f);

  feedback(95.1f, 0);
  output_length = 0; output[0] = 0;
  service();
  assert(!motor_usb_motion_active && strstr(output, "ERR POS_LIMIT A"));
  Motorevo_RunControlCycle(tick);
  assert(!memcmp(transmitted, neutral, 8));
}

static void test_limit_margin_recovery(void)
{
  MotorState_t *motor = &motor_states[0];
  const float positions[] = {-5.0f, 95.0f};
  const char *inward[] = {"VA0.3Z", "VA-0.3Z"};
  const char *outward[] = {"VA-0.3Z", "VA0.3Z"};
  for (unsigned i = 0; i < 2U; i++)
  {
    float angle = positions[i];
    float speed = i == 0U ? .3f : -.3f;
    feedback(angle, 0);
    command("SZ");
    command(inward[i]);
    assert(!strstr(output, "ERR ") && motor_usb_motion_active);
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD);
    motor_last_position_update_tick = tick;
    tick += 5U;
    Motorevo_RunControlCycle(tick);
    near(motor->command_velocity_rad_s, speed);
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD + speed * .005f);
    assert(fabsf(native_degrees() / motor->gear_ratio -
                 (angle + speed * .005f * MOTOR_RAD_TO_DEG)) < .03f);

    feedback(angle, 0);
    command("SZ");
    tick += 5U;
    Motorevo_RunControlCycle(tick);
    assert(fabsf(native_degrees() / motor->gear_ratio - angle) < .03f);
    command(outward[i]);
    assert(!strstr(output, "ERR "));
    tick += 5U;
    Motorevo_RunControlCycle(tick);
    near(motor->command_velocity_rad_s, 0);
    near(motor->command_position_rad, angle * MOTOR_DEG_TO_RAD);
  }

  feedback(-4.0f, 0);
  command("SZ");
  command("AL10V0.15Z");
  assert(!strstr(output, "ERR "));
  tick += 5U;
  Motorevo_RunControlCycle(tick);
  near(motor->command_velocity_rad_s, .15f);
  assert(fabsf(native_degrees() / motor->gear_ratio -
               (-4.0f + .15f * .005f * MOTOR_RAD_TO_DEG)) < .03f);

  feedback(10, 0);
  command("VA0.3Z");
  tick += 5U;
  Motorevo_RunControlCycle(tick);
  feedback(-4, 0);
  command("VA0.3Z"); /* The prior in-range speed trajectory was still active. */
  tick += 5U;
  Motorevo_RunControlCycle(tick);
  near(motor->command_position_rad, -4.0f * MOTOR_DEG_TO_RAD + .3f * .005f);
  command("SZ");
}

static void test_drive_zero(void)
{
  MotorState_t *motor = &motor_states[0];
  feedback(-10, 0);
  command("SZ");
  settle(-10);
  command("ZEROB\n");
  assert(strstr(output, "ERR ZERO_AXIS") && zero_frame_count == 0);

  command("ZEROA\n");
  assert(zero_frame_count == 1 && zero_frame_id == 0x101);
  assert(!strstr(output, "OK ZERO"));
  zero_tx_pending = 0U;
  fdcan_registers.TXBTO = 1U;
  service();
  tick += MOTOR_ZERO_FLASH_MS;
  feedback(0, 0);
  service();
  assert(strstr(output, "OK ZERO A FLASH"));
  Motorevo_RunControlCycle(tick);
  static const uint8_t neutral[8] = {0x7f, 0xff, 0x7f, 0xf0, 0, 0, 7, 0xff};
  assert(!memcmp(transmitted, neutral, 8));
  assert_only_slot1();
  assert(motor->control_output_suspended);

  command("AL1V.03Z");
  assert(!motor->control_output_suspended && !strstr(output, "ERR "));
  tick += 5U;
  Motorevo_RunControlCycle(tick);
  assert(memcmp(transmitted, neutral, 8));
}

int main(void)
{
  assert(MOTOR_COUNT==1);
  assert(Motorevo_TryStartup()==HAL_OK);
  assert(enables==1 && disables==1 && modes==1 && clears==1);
  configure();service();
  output_length=0;output[0]=0;
  for(unsigned n=0;n<40;n++) { tick+=5;service(); }
  assert(output_length==0); /* No valid measurement before CAN feedback arrives. */
  motor_startup_stage = "DISABLE";
  motor1_startup_failure_stage = "SET_MIT";
  motor1_startup_failure_status = HAL_TIMEOUT;
  motor1_startup_errors.TxErrorCnt = 128;
  motor1_startup_protocol.LastErrorCode = 3;
  command("QZ");
  assert(strstr(output, "CAN A STARTUP stage=DISABLE last_failure=SET_MIT result=TIMEOUT"));
  assert(strstr(output, "TEC=128 REC=0 BO=0 LEC=3 DLEC=0"));
  assert(!motor_usb_control_started && enables == 1);
  motor_usb_ready=1;
  Motorevo_RunControlCycle(tick);assert_only_slot1();
  assert(Motorevo_FindMotorIndex(0, 1)==0);
  for(unsigned id=2;id<=6;id++) assert(Motorevo_FindMotorIndex(0, id)==-1);
  command("QZ");assert(strstr(output,"MODE MOTOR1_CALIBRATION\r\n"));
  assert(strstr(output,MOTOR1_GEAR_RATIO==1.0f ? "CAL A gear=+1.000" : "CAL A gear=+3.000"));
  assert(strstr(output,"auto_zero=OFF | home_v_max=0.300 rad/s | logic=STOP_ON_CONTACT"));
  assert(strstr(output,"home_arm_deg=5.00"));
  assert(strstr(output,"CAN A READY | TEC=0 REC=0 BO=0 LEC=0 DLEC=0"));
  assert(strstr(output,"A(id=1) NO_DATA") && !strstr(output,"B(id=2)"));
  command("AL20V0.03Z");assert(strstr(output,"ERR FEEDBACK"));
  test_reported_homing_command();
  test_low_torque_homing();
  test_seek_abort_and_limits();
  test_motion_torque_log();
  test_sticky_feedback_keeps_velocity_reference();
  feedback(30,0);motor_states[0].feedback_status=0;
  command("AL20V0.03Z");assert(strstr(output,"ERR FEEDBACK"));
  feedback(30,0);command("AL20V0.03Z");assert(!strstr(output,"ERR "));
  near(motor_states[0].target_position_deg,20);
  tick+=5;feedback(30,0);service();Motorevo_RunControlCycle(tick);assert_only_slot1();
  assert(native_degrees()<30*MOTOR1_GEAR_RATIO && native_degrees()>30*MOTOR1_GEAR_RATIO-.1f);
  command("AL20V0.03BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3Z");
  assert(strstr(output,"ERR FORMAT"));near(motor_states[0].target_position_deg,20);
  command("AL-1V.03Z");assert(strstr(output,"ERR RANGE"));
  command("AL90V.03Z");assert(!strstr(output,"ERR "));
  command("AL90.1V.03Z");assert(strstr(output,"ERR RANGE"));
  near(motor_states[0].target_position_deg,90);
  command("VA-0.03Z");assert(!strstr(output,"ERR "));
  near(motor_states[0].velocity_command_rad_s,-.03f);
  command("OAZ");assert(strstr(output,"ERR ZERO_MOVING"));
  near(motor_states[0].position_zero_rad,0);
  command("SZ");command("OAZ");assert(strstr(output,"ERR ZERO_MOVING"));
  settle(30);command("OAZ");assert(strstr(output,"OK ZERO A RAM_ONLY"));
  near(motor_states[0].position_zero_rad,30*MOTOR_DEG_TO_RAD);
  near(motor_states[0].feedback_position_rad,0);
  Motorevo_RunControlCycle(tick);assert_only_slot1();
  assert(fabsf(native_degrees()-30*MOTOR1_GEAR_RATIO)<.03f); // No physical target jump when setting zero.

  /* Check both direct drive and an optional external reducer against wire bytes. */
  uint16_t raw=Motorevo_MapU16(30*MOTOR1_GEAR_RATIO*MOTOR_DEG_TO_RAD,-12.5f,12.5f);
  uint8_t bytes[8]={(uint8_t)(raw>>8),(uint8_t)raw,0x7f,0xf7,0xff,65,0,1};
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,1};
  Motorevo_ProcessFeedbackFrame(0, &header, bytes);
  assert(fabsf(motor_states[0].feedback_position_rad)<.0002f);
  command("AL1V.03Z");assert(!strstr(output,"ERR "));
  for(unsigned n=0;n<150;n++)
  {
    tick+=5;feedback(motor_states[0].command_position_rad*MOTOR_RAD_TO_DEG,0);
    service();Motorevo_RunControlCycle(tick);assert_only_slot1();
  }
  assert(fabsf(native_degrees()-31*MOTOR1_GEAR_RATIO)<.03f);
  command("SZ");settle(1);
  motor_states[0].feedback_status=3;command("OAZ");assert(strstr(output,"ERR FEEDBACK"));
  near(motor_states[0].position_zero_rad,30*MOTOR_DEG_TO_RAD);
  feedback(1,.1f);command("OAZ");assert(strstr(output,"ERR ZERO_MOVING"));
  feedback(1,0);motor_states[0].last_feedback_tick=tick-51;
  command("OAZ");assert(strstr(output,"ERR FEEDBACK"));
  feedback(1,0);command("SZ");settle(1);
  command("OAZ");near(motor_states[0].position_zero_rad,31*MOTOR_DEG_TO_RAD);
  settle(0);command("OAZ");near(motor_states[0].position_zero_rad,31*MOTOR_DEG_TO_RAD);
  /* Failed zero never modifies the offset or selects unrepresentable native limits. */
  settle(1000);command("OAZ");assert(strstr(output,"ERR RANGE"));
  near(motor_states[0].position_zero_rad,31*MOTOR_DEG_TO_RAD);
  test_automatic_home();
  test_outside_limits();
  test_limit_margin_recovery();
  test_drive_zero();
  puts("PASS: motor-1-only startup, CDC commands, seven neutral slots, stationary zero,");
  puts("      neutral output on contact, seek aborts and manual zero.");
  return 0;
}
