/* Actual calibration command handlers, CDC callbacks, startup and broadcast. */
#include "main.h"
static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id, uint32_t length, const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t id);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t id);
static int hfdcan1;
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
static HAL_StatusTypeDef Motorevo_Enable(uint8_t id)
{ assert(id==1); enables++; return HAL_OK; }
HAL_StatusTypeDef Motorevo_Disable(uint8_t id)
{ assert(id==1); disables++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t id)
{ assert(id==1); modes++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t id)
{ assert(id==1); clears++; return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id, uint32_t length, const uint8_t *data)
{ assert(id==0x20 && length==64); memcpy(transmitted,data,64); return HAL_OK; }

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
  Motorevo_ProcessFeedbackFrame(&header,data);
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
  can_feedback(5,0,.1f);command("VA0.1Z");assert(motor1_torque_peak_nm<.2f);
  command("SZ");output_length=0;output[0]=0;settle(5);
  assert(output_length==0); /* Idle and stopped motion do not flood the console. */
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

static void finish_backoff(float torque,int must_pass_start)
{
  MotorState_t *motor=&motor_states[0];
  assert(motor1_home.state==HOME_BACKOFF && MotorHoming_Active(&motor1_home));
  float goal=motor1_home.backoff_target_rad,zero=motor->position_zero_rad;
  int passed_start=0;
  for(unsigned n=0;n<5000 && MotorHoming_Active(&motor1_home);n++)
  {
    float actual=fmaxf(motor->feedback_position_rad,motor1_home.reference_rad);
    tick+=5;feedback(actual*MOTOR_RAD_TO_DEG,motor1_home.config.speed_rad_s);
    motor->feedback_torque_nm=torque;
    service();Motorevo_RunControlCycle(tick);drain_tx();assert_only_slot1();
    near(motor1_home.backoff_target_rad,goal);
    if(motor1_home.state==HOME_BACKOFF)
    {
      if(motor1_home.reference_rad>motor1_home.start_rad+.2f*MOTOR_DEG_TO_RAD)
      {
        passed_start=1;
        assert(native_degrees()>(motor1_home.start_rad+zero)*MOTOR_RAD_TO_DEG*motor->gear_ratio);
      }
      assert(fabsf(native_degrees()-(motor1_home.reference_rad+zero)*MOTOR_RAD_TO_DEG
                    *motor->gear_ratio)<.03f);
    }
  }
  assert(motor1_home.state==HOME_DONE && !motor_usb_control_started && !motor_usb_motion_active);
  assert(!must_pass_start || passed_start);
  assert(motor->feedback_position_rad>=goal-.05f*MOTOR_DEG_TO_RAD);
  assert(motor->feedback_position_rad<goal+.1f*MOTOR_DEG_TO_RAD);
  near(motor->position_zero_rad,zero);
  assert(strstr(output,"OK HOME A DONE ZERO_UNCHANGED"));
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  assert(!memcmp(transmitted,neutral,8));assert_only_slot1();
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
  feedback(5,-.30f);motor_last_position_update_tick=tick;
  command("HAT0.90V0.30D7M1.20Z");
  assert(strstr(output,"OK HOME A START") && !strstr(output,"ERR "));
  assert(strstr(output,"HOME A SEEK | reason=NONE"));
  assert(!strstr(output,"MODE ") && !strstr(output,"CAL A "));
  assert(motor1_home.state==HOME_SEEK);
  near(motor1_home.config.speed_rad_s,.30f);near(motor1_home.config.contact_nm,.90f);
  near(motor1_home.config.abort_nm,1.20f);near(motor1_home.floor_rad,-2*MOTOR_DEG_TO_RAD);
  tick+=5;feedback(5,.012f);service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_SEEK && motor->command_velocity_rad_s<-.299f);
  uint16_t v=((uint16_t)transmitted[2]<<4)|(transmitted[3]>>4);
  assert(Motorevo_UnmapU12(v,MOTOR_VELOCITY_MIN,MOTOR_VELOCITY_MAX)<-.29f*motor->gear_ratio);
  tick+=5;feedback(4,-.30f);motor->feedback_torque_nm=-.91f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.state==HOME_BACKOFF && motor->command_velocity_rad_s>.299f);
  assert(strstr(output,"HOME A BACKOFF | reason=NONE | contact=+4.00 deg | target=+9.00 deg"
                       " | contact_torque_motor=-0.910 Nm"));
  v=((uint16_t)transmitted[2]<<4)|(transmitted[3]>>4);
  assert(Motorevo_UnmapU12(v,MOTOR_VELOCITY_MIN,MOTOR_VELOCITY_MAX)>.29f*motor->gear_ratio);
  assert_only_slot1();
  tick+=5;feedback(4.01f,.30f);motor->feedback_torque_nm=-.89f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.state==HOME_BACKOFF && motor_usb_control_started);
  near(motor1_home.contact_rad,4*MOTOR_DEG_TO_RAD);
  near(motor1_home.backoff_target_rad,9*MOTOR_DEG_TO_RAD);
  finish_backoff(-.95f,1); /* T rebound cannot move the frozen 5 deg goal. */
}

static void test_low_torque_homing(void)
{
  MotorState_t *motor=&motor_states[0];
  feedback(29.875f,0);motor->feedback_torque_nm=.11f;
  motor_last_position_update_tick=tick;
  command("HAT0.30V0.03D3M0.60Z");assert(motor1_home.state==HOME_SEEK);
  MotorState_t velocity_motor=*motor;
  velocity_motor.velocity_mode=1;velocity_motor.velocity_command_rad_s=-.03f;
  for(unsigned i=0;i<30;i++)
  {
    tick+=5;float angle=29.875f-i*.03f*.005f*MOTOR_RAD_TO_DEG;
    feedback(angle,-.03f);motor->feedback_torque_nm=i==6 ? -.29f : -.11f;
    service();Motorevo_RunControlCycle(tick);
    velocity_motor.last_feedback_tick=tick;
    velocity_motor.feedback_position_rad=motor->feedback_position_rad;
    uint8_t original[8];Motorevo_RunMotorControl(&velocity_motor,tick,.005f,original);
    assert(!memcmp(transmitted,original,8) && motor1_home.state==HOME_SEEK);
    assert_only_slot1();
  }
  /* Reverse uses exactly the same VA frame and MIT gains as ordinary motion. */
  tick+=5;feedback(29.6f,-.03f);motor->feedback_torque_nm=-.31f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.state==HOME_BACKOFF && motor1_home.velocity_rad_s>0);
  velocity_motor=*motor;velocity_motor.velocity_mode=1;velocity_motor.velocity_command_rad_s=.03f;
  velocity_motor.command_position_rad=velocity_motor.target_position_rad=motor->feedback_position_rad;
  uint8_t original[8];Motorevo_RunMotorControl(&velocity_motor,tick,.005f,original);
  assert(!memcmp(transmitted,original,8));assert_only_slot1();
  tick+=5;feedback(29.61f,.03f);motor->feedback_torque_nm=-.29f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.state==HOME_BACKOFF && motor_usb_control_started);
  near(motor1_home.backoff_target_rad,34.6f*MOTOR_DEG_TO_RAD);
  /* Continue with precisely the ordinary positive-VA algorithm across the
   * original start, including the packed native coordinate for gear 1/3. */
  velocity_motor=*motor;velocity_motor.velocity_mode=1;velocity_motor.velocity_command_rad_s=.03f;
  tick+=5;feedback(29.62f,.03f);motor->feedback_torque_nm=-.29f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  velocity_motor.last_feedback_tick=tick;velocity_motor.feedback_position_rad=motor->feedback_position_rad;
  Motorevo_RunMotorControl(&velocity_motor,tick,.005f,original);
  assert(!memcmp(transmitted,original,8));assert_only_slot1();
  finish_backoff(-.29f,1);
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  assert(!memcmp(transmitted,neutral,8));assert_only_slot1();
  tick+=6000;output_length=0;output[0]=0;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_DONE && output_length==0);
  feedback(29.875f,0);motor->feedback_torque_nm=.11f;
  command("HAT0.30V0.03D3M0.60Z");
  tick+=5;feedback(29.7f,-.03f);motor->feedback_torque_nm=-.625f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.error==HOME_OVER_TORQUE && !motor_usb_control_started);
  command("QZ");assert(strstr(output,"reason=OVER_TORQUE | trip_torque_motor=-0.625 Nm"));
}

static void test_backoff_tracking_lag_near_zero(void)
{
  MotorState_t *motor = &motor_states[0];
  feedback(.36f, 0);
  motor->feedback_torque_nm = .1f;
  motor_last_position_update_tick = tick;
  command("HAT0.90V0.30D30M1.20Z");
  assert(motor1_home.state == HOME_SEEK);
  near(motor1_home.floor_rad, -29.64f * MOTOR_DEG_TO_RAD);
  near(motor1_home.ceiling_rad, 5.36f * MOTOR_DEG_TO_RAD);

  tick += 5;
  feedback(.36f, 0);
  service(); Motorevo_RunControlCycle(tick);
  near(motor->command_velocity_rad_s, -.3f);
  assert(native_degrees() / motor->gear_ratio < .36f);

  tick += 5;
  feedback(.27f, -.056f);
  motor->feedback_torque_nm = -.916f;
  service(); Motorevo_RunControlCycle(tick);
  assert(motor1_home.state == HOME_BACKOFF);
  near(motor->command_velocity_rad_s, .3f);

  tick += 5;
  feedback(.23f, 0);
  motor->feedback_torque_nm = .159f;
  service(); Motorevo_RunControlCycle(tick); drain_tx();
  assert(motor1_home.state == HOME_BACKOFF);
  near(motor1_home.backoff_target_rad, 5.27f * MOTOR_DEG_TO_RAD);

  float actual_deg = .23f;
  for (unsigned n = 0; n < 500 && MotorHoming_Active(&motor1_home); n++)
  {
    /* The recorded plant lagged its transmitted position by about 0.37 deg
     * when the old reference stopped at 5.36 deg. */
    float next_deg = fmaxf(actual_deg, native_degrees() / motor->gear_ratio - .37f);
    tick += 5;
    feedback(next_deg, (next_deg - actual_deg) * MOTOR_DEG_TO_RAD / .005f);
    actual_deg = next_deg;
    service(); Motorevo_RunControlCycle(tick); drain_tx();
    assert_only_slot1();
  }
  assert(motor1_home.state == HOME_DONE);
  assert(actual_deg >= 5.22f && actual_deg <= 5.41f);
  assert(strstr(output, "OK HOME A DONE ZERO_UNCHANGED"));
  static const uint8_t neutral[8] = {0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  assert(!memcmp(transmitted, neutral, 8));
}

static void test_backoff_timeout_report(void)
{
  MotorState_t *m=&motor_states[0];
  feedback(5,0);m->feedback_torque_nm=.05f;command("HAT0.80V0.30D7M1.20Z");
  tick+=5;feedback(2,-.3f);m->feedback_torque_nm=.90f;
  service();Motorevo_RunControlCycle(tick);drain_tx();assert(motor1_home.state==HOME_BACKOFF);
  for(unsigned n=0;n<1000 && MotorHoming_Active(&motor1_home);n++)
  { tick+=5;feedback(2,0);service();Motorevo_RunControlCycle(tick);drain_tx();assert_only_slot1(); }
  assert(motor1_home.error==HOME_TIMEOUT && motor1_home.failed_state==HOME_BACKOFF);
  assert(strstr(output,"HOME A FAILED | reason=TIMEOUT | phase=BACKOFF"));
  assert(strstr(output,"speed=+0.000 rad/s | torque_motor=+0.900 Nm"));
  assert(strstr(output,"ERR HOME TIMEOUT") && !motor_usb_control_started);
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  assert(!memcmp(transmitted,neutral,8));
}

static void test_backoff_abort_and_limits(void)
{
  MotorState_t *m=&motor_states[0];
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  for(unsigned mode=0;mode<4;mode++)
  {
    feedback(5,0);m->feedback_torque_nm=.05f;command("HAT0.80V0.30D7M1.20Z");
    tick+=5;feedback(4,-.3f);m->feedback_torque_nm=.9f;
    service();Motorevo_RunControlCycle(tick);
    tick+=5;feedback(4.01f,-.2f);m->feedback_torque_nm=.7f;
    service();Motorevo_RunControlCycle(tick);drain_tx();
    assert(motor1_home.state==HOME_BACKOFF);
    if(mode==0)
    { command("SZ");Motorevo_RunControlCycle(tick);assert(motor1_home.error==HOME_CANCELLED); }
    else if(mode==1)
    { tick+=51;service();Motorevo_RunControlCycle(tick);assert(motor1_home.error==HOME_FEEDBACK); }
    else if(mode==2)
    {
      tick+=5;feedback(motor1_home.backoff_target_rad*MOTOR_RAD_TO_DEG,.3f);
      m->feedback_torque_nm=1.2f;service();Motorevo_RunControlCycle(tick);
      assert(motor1_home.error==HOME_OVER_TORQUE);
    }
    else
    {
      tick+=2500;feedback(4.01f,0);service();Motorevo_RunControlCycle(tick);drain_tx();
      assert(motor1_home.error==HOME_TIMEOUT);
      assert(strstr(output,"reason=TIMEOUT | phase=BACKOFF"));
    }
    assert(motor1_home.failed_state==HOME_BACKOFF && !motor_usb_control_started);
    assert(!memcmp(transmitted,neutral,8));assert_only_slot1();near(m->position_zero_rad,0);
  }
  /* Near the ordinary 90 deg upper bound, a partial 5 deg cannot report DONE. */
  feedback(89,0);m->feedback_torque_nm=.05f;command("HAT0.80V0.30D7M1.20Z");
  near(motor1_home.ceiling_rad,90*MOTOR_DEG_TO_RAD);
  near(motor1_home.reference_ceiling_rad,90*MOTOR_DEG_TO_RAD);
  tick+=5;feedback(88,-.3f);m->feedback_torque_nm=.9f;
  service();Motorevo_RunControlCycle(tick);drain_tx();
  assert(motor1_home.error==HOME_TRAVEL && !motor_usb_control_started);
  assert(motor1_home.failed_state==HOME_BACKOFF);
  assert(strstr(output,"reason=TRAVEL | contact=+88.00 deg | target=+93.00 deg"));
  assert(!strstr(output,"OK HOME A DONE") && !memcmp(transmitted,neutral,8));

  /* Software offset may make the native range tighter than 90 deg. */
  m->position_zero_rad=m->range->theta_max/m->gear_ratio-8*MOTOR_DEG_TO_RAD;
  feedback(5,0);m->feedback_torque_nm=.05f;command("HAT0.80V0.30D7M1.20Z");
  assert(motor1_home.state==HOME_SEEK);near(motor1_home.ceiling_rad,8*MOTOR_DEG_TO_RAD);
  near(motor1_home.reference_ceiling_rad,8*MOTOR_DEG_TO_RAD);
  tick+=5;feedback(4,-.3f);m->feedback_torque_nm=.9f;
  service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.error==HOME_TRAVEL && !memcmp(transmitted,neutral,8));
  m->position_zero_rad=0;
}

static void test_automatic_home(void)
{
  MotorState_t *m=&motor_states[0];m->position_zero_rad=1.25f*MOTOR_DEG_TO_RAD;
  float original_zero=m->position_zero_rad;
  feedback(5,0);m->feedback_torque_nm=.05f;command("HAT0.4V0.03D10M1.2Z");
  assert(strstr(output,"OK HOME A START") && motor1_home.state==HOME_SEEK);
  command("AL40V.03Z");assert(strstr(output,"ERR HOME BUSY"));
  command("HAT0.4V0.03D10M1.2Z");assert(strstr(output,"ERR HOME BUSY"));
  float position=5*MOTOR_DEG_TO_RAD,stop=-2*MOTOR_DEG_TO_RAD;int saw_backoff=0;
  for(unsigned n=0;n<3000 && MotorHoming_Active(&motor1_home);n++)
  {
    float actual=fmaxf(stop,motor1_home.reference_rad),velocity=(actual-position)/.005f;
    float torque=.05f+fmaxf(0,stop-motor1_home.reference_rad)*90;
    position=actual;tick+=5;feedback(actual*MOTOR_RAD_TO_DEG,velocity);m->feedback_torque_nm=torque;
    output_length=0;output[0]=0;service();Motorevo_RunControlCycle(tick);drain_tx();assert_only_slot1();
    if(strstr(output,"HOME A BACKOFF")) saw_backoff=1;
    assert(!strstr(output,"MODE ") && !strstr(output,"CAL A "));
  }
  assert(saw_backoff && motor1_home.state==HOME_DONE);
  assert(strstr(output,"OK HOME A DONE ZERO_UNCHANGED"));near(m->position_zero_rad,original_zero);
  assert(!motor_usb_motion_active && !motor_usb_control_started);
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  assert(!memcmp(transmitted,neutral,8));float stopped=m->feedback_position_rad;
  assert(stopped>=motor1_home.backoff_target_rad-.05f*MOTOR_DEG_TO_RAD);
  near(motor1_home.contact_rad,stop);
  near(motor1_home.backoff_target_rad,stop+5*MOTOR_DEG_TO_RAD);
  output_length=0;output[0]=0;
  for(unsigned n=0;n<60;n++)
  {
    tick+=5;feedback(stopped*MOTOR_RAD_TO_DEG,.012f);service();Motorevo_RunControlCycle(tick);
    assert(!memcmp(transmitted,neutral,8));assert_only_slot1();
  }
  assert(output_length==0);
  tick+=6000;service();Motorevo_RunControlCycle(tick);
  assert(motor1_home.state==HOME_DONE && output_length==0);
  command("QZ");assert(strstr(output,"HOME A DONE | reason=NONE | contact=-2.00 deg | target=+3.00 deg"));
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

int main(void)
{
  assert(MOTOR_COUNT==1);
  assert(Motorevo_TryStartup()==HAL_OK);
  assert(enables==1 && disables==1 && modes==1 && clears==1);
  configure();service();
  output_length=0;output[0]=0;
  for(unsigned n=0;n<40;n++) { tick+=5;service(); }
  assert(output_length==0); /* Only explicit queries/commands and events print. */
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
  assert(Motorevo_FindMotorIndex(1)==0);
  for(unsigned id=2;id<=6;id++) assert(Motorevo_FindMotorIndex(id)==-1);
  command("QZ");assert(strstr(output,"MODE MOTOR1_CALIBRATION\r\n"));
  assert(strstr(output,MOTOR1_GEAR_RATIO==1.0f ? "CAL A gear=+1.000" : "CAL A gear=+3.000"));
  assert(strstr(output,"auto_zero=OFF | home_v_max=0.300 rad/s | logic=CONTACT_PLUS_5DEG"));
  assert(strstr(output,"CAN A READY | TEC=0 REC=0 BO=0 LEC=0 DLEC=0"));
  assert(strstr(output,"A(id=1) NO_DATA") && !strstr(output,"B(id=2)"));
  command("AL20V0.03Z");assert(strstr(output,"ERR FEEDBACK"));
  test_reported_homing_command();
  test_low_torque_homing();
  test_backoff_tracking_lag_near_zero();
  test_backoff_timeout_report();
  test_backoff_abort_and_limits();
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
  Motorevo_ProcessFeedbackFrame(&header,bytes);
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
  puts("PASS: motor-1-only startup, CDC commands, seven neutral slots, stationary zero,");
  puts("      5-degree backoff from contact, neutral completion and manual zero.");
  return 0;
}
