/* Drive actual CDC callbacks, queues, stream parser and main.c command handlers. */
#include "main.h"
#include "usb_motor.h"
#include "motor_command.h"
#include "usbd_cdc_if.h"
#include "stm32h7xx.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "usb_motor_under_test.inc"

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint32_t tick = 1000U, irq_enabled = 1U;
static int armed, fail_next_send;
static char output[262144];
static uint32_t output_length;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t NVIC_GetEnableIRQ(int irq) { assert(irq == OTG_FS_IRQn); return irq_enabled; }
void NVIC_DisableIRQ(int irq) { assert(irq == OTG_FS_IRQn); irq_enabled = 0U; }
void NVIC_EnableIRQ(int irq) { assert(irq == OTG_FS_IRQn); irq_enabled = 1U; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *d, uint8_t *p, uint32_t n)
{ (void)d; cdc.TxBuffer = p; cdc.TxLength = n; return USBD_OK; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *p)
{ (void)d; cdc.RxBuffer = p; return USBD_OK; }
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d)
{ (void)d; assert(!armed); armed = 1; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *d)
{
  (void)d;
  if (fail_next_send) { fail_next_send = 0; return USBD_BUSY; }
  assert(!cdc.TxState && cdc.TxLength && cdc.TxLength <= 256U);
  cdc.TxState = 1U;
  return USBD_OK;
}
static void configure(void)
{
  memset(&cdc, 0, sizeof(cdc));
  hUsbDeviceFS.pClassData = &cdc;
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  armed = 0;
  assert(USBD_Interface_fops_FS.Init() == USBD_OK);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}
static void drain_tx(void)
{
  while (cdc.TxState)
  {
    assert(output_length + cdc.TxLength < sizeof(output));
    memcpy(output + output_length, cdc.TxBuffer, cdc.TxLength);
    output_length += cdc.TxLength;
    output[output_length] = 0;
    cdc.TxState = 0U;
    USBD_Interface_fops_FS.TransmitCplt(cdc.TxBuffer, &cdc.TxLength, 1U);
  }
}
static void send_bytes(const void *data, uint32_t n)
{
  assert(armed && n <= 64U);
  memcpy(cdc.RxBuffer, data, n);
  armed = 0;
  assert(USBD_Interface_fops_FS.Receive(cdc.RxBuffer, &n) == USBD_OK);
}
static void feedback(void)
{
  for (uint8_t i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].feedback_seen = 1U;
    motor_states[i].last_feedback_tick = tick;
    motor_states[i].feedback_status = 1U;
    motor_states[i].feedback_position_rad = (i == 0 ? 30.0f : 15.0f) * MOTOR_DEG_TO_RAD;
    motor_states[i].feedback_velocity_rad_s = 0.3f;
    motor_states[i].feedback_torque_nm = i == 0 ? 1.25f : -0.5f;
    motor_states[i].feedback_temperature_c = (int16_t)(25 + i);
  }
}
static void service(void) { Motorevo_ServiceUsb(tick); drain_tx(); }
static void command(const char *text) { send_bytes(text, (uint32_t)strlen(text)); service(); }
static void near_at(float a, float b, int line)
{
  if (fabsf(a-b) >= 0.0001f) fprintf(stderr,"line %d: actual %.6f expected %.6f\n",line,(double)a,(double)b);
  assert(fabsf(a-b) < 0.0001f);
}
#define near(a,b) near_at((a),(b),__LINE__)

/* Ideal plant follows the previous generated reference, with fresh CAN feedback.
 * No further USB command is sent while the real control function advances. */
static void advance_control(uint32_t milliseconds)
{
  for (uint32_t elapsed=0; elapsed<milliseconds; elapsed+=5U)
  {
    tick+=5U;
    for (uint8_t i=0; i<MOTOR_COUNT; i++)
    {
      motor_states[i].last_feedback_tick=tick;
      motor_states[i].feedback_position_rad=motor_states[i].command_position_rad;
    }
    service();
    for (uint8_t i=0; i<MOTOR_COUNT; i++)
    {
      uint8_t frame[8];
      Motorevo_RunMotorControl(&motor_states[i],tick,0.005f,frame);
      float motor_position=Motorevo_UnmapU16((uint16_t)((frame[0]<<8)|frame[1]),-12.5f,12.5f);
      float output_position=motor_position/motor_states[i].gear_ratio*motor_states[i].direction;
      assert(output_position >= motor_states[i].position_min_deg * MOTOR_DEG_TO_RAD &&
             output_position <= motor_states[i].position_max_deg * MOTOR_DEG_TO_RAD);
      if ((motor_states[i].feedback_position_rad<=(motor_states[i].position_min_deg * MOTOR_DEG_TO_RAD) &&
           motor_states[i].velocity_command_rad_s<0) ||
          (motor_states[i].feedback_position_rad>=(motor_states[i].position_max_deg * MOTOR_DEG_TO_RAD) &&
           motor_states[i].velocity_command_rad_s>0))
      {
        float velocity=Motorevo_UnmapU12((uint16_t)((frame[2]<<4)|(frame[3]>>4)),-10,10);
        assert(fabsf(velocity)<0.003f); /* No outward velocity feedforward at either limit. */
      }
    }
  }
}

static void test_parser(void)
{
  MotorCommandParser parser = {0}; MotorCommand value;
  const char *valid[] = {"LA30B20C20E", "VA+.3B-.3C-.3E", "SE", "QE"};
  for (unsigned i = 0; i < 4; i++)
  {
    for (size_t j = 0; j < strlen(valid[i]); j++)
      assert(MotorCommand_Feed(&parser, (uint8_t)valid[i][j], &value) ==
             (j+1 == strlen(valid[i]) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
    assert((unsigned)value.kind == i);
    assert(!value.has_position_speeds);
    if (i == 0) { near(value.a,30); near(value.b,20); near(value.c,20); }
    if (i == 1) { near(value.a,.3f); near(value.b,-.3f); near(value.c,-.3f); }
  }
  const char *position[] = {"AL30V0.3BL30V0.3CL30V0.3E",
                            "LA30VA0.3LB30VB0.3LC30VC0.3E"};
  for (unsigned i = 0; i < sizeof(position)/sizeof(position[0]); i++)
  {
    for (size_t j = 0; j < strlen(position[i]); j++)
      assert(MotorCommand_Feed(&parser, (uint8_t)position[i][j], &value) ==
             (j+1 == strlen(position[i]) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
    assert(value.kind == MOTOR_COMMAND_POSITION && value.has_position_speeds);
    near(value.a,30); near(value.b,30); near(value.c,30);
    for (unsigned axis = 0; axis < MOTOR_COUNT; axis++) near(value.speeds_rad_s[axis],.3f);
  }
  const char *invalid[] = {"LA1E", "LA1B2junkE", "VAinfB0E", "VAnanB0E", "LA.B1E",
                           "LA1B2\n", "LA1\0B2E", "XXE", "LA1B2e\n", "LA1B2E", "VA1B2E", "LA1B2CE",
                           "LA1C2B3E", "LA1B2C3C4E", "LA1B2C3xE",
                           "AL1V.3BL2V.3E", "AL1V.3CL2V.3BL3V.3E",
                           "AL1V.3BL2V.3CL3E", "AL1VA.3BL2V.3CL3V.3E",
                           "AL1V.3LB2VB.3CL3V.3E", "AL1V.3BL2V.3CL3V.3xE"};
  for (unsigned i = 0; i < sizeof(invalid)/sizeof(invalid[0]); i++)
  {
    MotorCommand_Reset(&parser);
    MotorParseResult last = MOTOR_PARSE_NONE;
    size_t n = i == 6 ? 7 : strlen(invalid[i]);
    for (size_t j = 0; j < n; j++) last = MotorCommand_Feed(&parser, (uint8_t)invalid[i][j], &value);
    assert(last == MOTOR_PARSE_ERROR);
  }
  for (unsigned i=0; i<100; i++) MotorCommand_Feed(&parser, '1', &value);
  assert(MotorCommand_Feed(&parser, 'E', &value) == MOTOR_PARSE_ERROR);
  assert(MotorCommand_Feed(&parser, 'Q', &value) == MOTOR_PARSE_NONE);
  assert(MotorCommand_Feed(&parser, 'E', &value) == MOTOR_PARSE_READY);
}

static void test_feedback_report(void)
{
  Motorevo_ReportFeedback(tick); drain_tx();
  assert(strstr(output,"A(id=1) NO_DATA\r\n"));
  assert(strstr(output,"B(id=2) NO_DATA\r\n"));
  assert(strstr(output,"C(id=3) NO_DATA\r\n"));
  output_length=0; output[0]=0;

  /* Known 8-byte feedback: exercise the shared velocity/torque nibble,
   * big-endian position/status, temperature offset and A's 3:1 gearing. */
  uint8_t frame[8]={0x90,0x00,0x90,0x0A,0x00,0x50,0x20,0x03};
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,1};
  Motorevo_ProcessFeedbackFrame(&header,frame);
  assert(motor_states[0].feedback_position_raw==0x9000);
  assert(motor_states[0].feedback_velocity_raw==0x900);
  assert(motor_states[0].feedback_torque_raw==0xA00);
  assert(motor_states[0].feedback_temperature_c==40);
  assert(motor_states[0].feedback_status==0x2003);
  Motorevo_ReportFeedback(tick); drain_tx();
  assert(strstr(output,"A(id=1) angle=+29.85 deg | speed=+0.418 rad/s | torque_motor=+12.515 Nm"));
  assert(strstr(output,"temp=40 C | enabled=ON | status=0x2003 | faults=BUS_OVERVOLT|CAN_TIMEOUT | age=0 ms"));

  /* Extreme raw encodings must remain visible without control-limit clamping.
   * B's position/speed reverse; its native motor torque keeps the native sign. */
  memset(frame,0,sizeof(frame)); header.Identifier=2;
  Motorevo_ProcessFeedbackFrame(&header,frame);
  memset(frame,0xff,sizeof(frame)); header.Identifier=3;
  Motorevo_ProcessFeedbackFrame(&header,frame);
  assert(motor_states[2].feedback_position_raw == 0xffff);
  assert(motor_states[2].feedback_status == 0xffff);
  memset(frame,0xff,sizeof(frame)); header.Identifier=1;
  Motorevo_ProcessFeedbackFrame(&header,frame);
  output_length=0; output[0]=0;
  Motorevo_ReportFeedback(tick); drain_tx();
  assert(strstr(output,"A(id=1) angle=+238.73 deg | speed=+3.333 rad/s | torque_motor=+50.000 Nm"));
  assert(strstr(output,"temp=215 C | enabled=ON | status=0xFFFF"));
  assert(strstr(output,"faults=BUS_OVERVOLT|PHASE_OVERCURRENT|WINDING_OVERTEMP|OVERSPEED|STALL|DRIVER_OVERTEMP|BUS_UNDERVOLT|POS_LIMIT|CAN_TIMEOUT"));
  assert(strstr(output,"B(id=2) angle=+716.20 deg | speed=+10.000 rad/s | torque_motor=-50.000 Nm"));
  assert(strstr(output,"C(id=3) angle=-716.20 deg | speed=-10.000 rad/s | torque_motor=+50.000 Nm"));
  assert(strstr(output,"temp=-40 C | enabled=OFF | status=0x0000 | faults=NONE"));

  tick+=MOTOR_FEEDBACK_FRESH_MS+1;
  output_length=0; output[0]=0;
  Motorevo_ReportFeedback(tick); drain_tx();
  assert(strstr(output,"A(id=1) STALE | age=51 ms\r\n"));
  assert(strstr(output,"B(id=2) STALE | age=51 ms\r\n"));
  assert(strstr(output,"C(id=3) STALE | age=51 ms\r\n"));
  assert(!strstr(output,"angle=")); /* Never present stale values as current measurements. */
  output_length=0; output[0]=0;
}


static void test_position_speeds(void)
{
  output_length = 0; output[0] = 0;
  feedback(); command("SE");
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) motor_states[i].feedback_position_rad = 0;
  command("AL0V0.3BL0V0.3CL0V0.3E"); /* All-axis return to zero in the current protocol. */
  for (uint8_t i=0; i<MOTOR_COUNT; i++) near(motor_states[i].target_position_deg,0);
  command("AL40V0.3BL40V0.6CL35V1E");
  for (uint8_t i = 0; i < MOTOR_COUNT; i++)
  {
    near(motor_states[i].target_position_deg, i == 2 ? 35 : 40);
    near(motor_states[i].command_position_rad, 0);
    assert(!motor_states[i].velocity_mode);
  }
  advance_control(500);
  near(motor_states[0].command_position_rad, .15f);
  near(motor_states[1].command_position_rad, .30f);
  near(motor_states[2].command_position_rad, .50f);
  near(motor_states[0].command_velocity_rad_s, .3f);
  near(motor_states[1].command_velocity_rad_s, .6f);
  near(motor_states[2].command_velocity_rad_s, 1);
  command("AL40V0.3BL40V0.6CL35V1E");
  near(motor_states[0].command_position_rad, .15f); /* Repeats do not restart. */

  /* No motor may update before E, even after all three values have arrived. */
  const char *partial = "AL20V0.2BL25V0.5CL30V0.8";
  send_bytes(partial, (uint32_t)strlen(partial)); service();
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].target_position_deg, i == 2 ? 35 : 40);
  command("E");
  near(motor_states[0].target_position_deg, 20);
  near(motor_states[1].target_position_deg, 25);
  near(motor_states[2].target_position_deg, 30);
  near(motor_states[0].position_speed_rad_s, .2f);
  near(motor_states[1].position_speed_rad_s, .5f);
  near(motor_states[2].position_speed_rad_s, .8f);
  const char *bad[] = {
    "AL1V0.3BL2V0.3CL46V0.3E", "AL1V0.3BL2V0.3CL3V3.1E",
    "AL1V0BL2V0.3CL3V0.3E", "AL1V-0.3BL2V0.3CL3V0.3E",
    "AL1V1.1BL2V0.3CL3V0.3E", "AL1V0.3BL2V0.3CL3V0E",
    "AL1V0.3BL2V0.3E", "LA40B40V0.3E", "VA0.3B0.3C3.1E"
  };
  for (unsigned j = 0; j < sizeof(bad)/sizeof(bad[0]); j++)
  {
    command(bad[j]);
    near(motor_states[0].target_position_deg, 20);
    near(motor_states[1].target_position_deg, 25);
    near(motor_states[2].target_position_deg, 30);
    near(motor_states[0].position_speed_rad_s, .2f);
    near(motor_states[1].position_speed_rad_s, .5f);
    near(motor_states[2].position_speed_rad_s, .8f);
  }
  command("AL0V1BL0V2CL0V3E");
  advance_control(5); /* Immediate reverse at the new speed; no braking ramp. */
  near(motor_states[0].command_position_rad, .145f);
  near(motor_states[1].command_position_rad, .290f);
  near(motor_states[2].command_position_rad, .485f);
  near(motor_states[0].command_velocity_rad_s, -1);
  advance_control(500);
  for (uint8_t i = 0; i < MOTOR_COUNT; i++)
  {
    near(motor_states[i].command_position_rad, 0);
    near(motor_states[i].command_velocity_rad_s, 0);
  }
  command("SE");
  motor_states[2].last_feedback_tick = tick - MOTOR_FEEDBACK_FRESH_MS - 1U;
  command("AL30V0.3BL30V0.3CL30V0.3E");
  assert(!motor_usb_motion_active && strstr(output, "ERR FEEDBACK"));
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].target_position_deg, 0);
  feedback();
  command("AL30V0.3BL30V0.3CL30V0.3E");
  advance_control(100);
  command("SE");
  float held[MOTOR_COUNT];
  for (uint8_t i = 0; i < MOTOR_COUNT; i++)
  {
    held[i] = motor_states[i].command_position_rad;
    near(motor_states[i].command_velocity_rad_s, 0);
  }
  advance_control(100);
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) near(motor_states[i].command_position_rad, held[i]);
  assert(strstr(output, "C(id=3) angle="));
  output_length = 0; output[0] = 0;
}


static void test_axis_command_ranges(void)
{
  const float lower[]={0,0,-35}, upper[]={90,90,35};
  char text[64];
  feedback(); command("SE");
  for (unsigned selected=0;selected<MOTOR_COUNT;selected++)
    for (unsigned high=0;high<2;high++)
    {
      float angles[]={10,20,0};
      angles[selected]=high ? upper[selected] : lower[selected];
      (void)snprintf(text,sizeof(text),"AL%.1fV0.3BL%.1fV0.3CL%.1fV0.3E",
                     (double)angles[0],(double)angles[1],(double)angles[2]);
      output_length=0; output[0]=0;
      command(text);
      assert(!strstr(output,"ERR "));
      for (unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,angles[i]);
      angles[selected]+=high ? 0.1f : -0.1f;
      (void)snprintf(text,sizeof(text),"AL%.1fV0.3BL%.1fV0.3CL%.1fV0.3E",
                     (double)angles[0],(double)angles[1],(double)angles[2]);
      output_length=0; output[0]=0;
      command(text);
      assert(strstr(output,"ERR RANGE"));
      for (unsigned i=0;i<MOTOR_COUNT;i++)
        near(motor_states[i].target_position_deg,
             i==selected ? (high ? upper[i] : lower[i]) : angles[i]);
    }
  /* Stop/hold preserves a valid negative C angle, and clamps out-of-range feedback. */
  motor_states[2].feedback_position_rad=-20*MOTOR_DEG_TO_RAD;
  command("SE"); near(motor_states[2].command_position_rad,-20*MOTOR_DEG_TO_RAD);
  motor_states[0].feedback_position_rad=95*MOTOR_DEG_TO_RAD;
  motor_states[1].feedback_position_rad=-5*MOTOR_DEG_TO_RAD;
  motor_states[2].feedback_position_rad=-40*MOTOR_DEG_TO_RAD;
  command("SE");
  near(motor_states[0].command_position_rad,90*MOTOR_DEG_TO_RAD);
  near(motor_states[1].command_position_rad,0);
  near(motor_states[2].command_position_rad,-35*MOTOR_DEG_TO_RAD);
  feedback(); command("SE");
  output_length=0; output[0]=0;
}

int main(void)
{
  for (unsigned i=0;i<MOTOR_COUNT;i++)
    motor_states[i].position_speed_rad_s=12*MOTOR_DEG_TO_RAD;
  test_parser();
  configure();
  motor_usb_session = UsbMotor_Session();
  test_feedback_report();
  feedback();
  command("LA10B20C20E");
  assert(!motor_usb_control_started && strstr(output,"ERR NOT_READY"));
  motor_usb_ready = 1U;

  /* A command can span multiple USB OUTs; no motor changes until E. */
  send_bytes("LA10",4); service();
  assert(!motor_usb_control_started);
  command("B20C25E");
  assert(motor_usb_control_started);
  near(motor_states[0].target_position_deg,10); near(motor_states[1].target_position_deg,20); near(motor_states[2].target_position_deg,25);
  near(motor_states[0].command_position_rad,30*MOTOR_DEG_TO_RAD);
  assert(strstr(output,"A(id=1) angle=+30.00 deg"));
  assert(strstr(output,"B(id=2) angle=+15.00 deg"));
  assert(strstr(output,"C(id=3) angle=+15.00 deg"));
  assert(strstr(output,"torque_motor=+1.250 Nm | temp=25 C | enabled=ON | status=0x0001 | faults=NONE"));
  command("LA0B90C35E");
  near(motor_states[0].target_position_deg,0);
  near(motor_states[1].target_position_deg,90);
  near(motor_states[2].target_position_deg,35);
  command("LA10B20C25E");
  command("LA91B5C5E"); command("VA0.3B3.1C3.1E"); command("VA1.1B0.2C0.2E"); command("LA1B2xxE");
  near(motor_states[0].target_position_deg,10); near(motor_states[1].target_position_deg,20); near(motor_states[2].target_position_deg,25);
  assert(strstr(output,"ERR RANGE") && strstr(output,"ERR FORMAT"));

  /* C must be present, in range and fresh before any axis may update. */
  command("LA1B2C35.1E"); command("LA1B2C-35.1E");
  command("VA0B0C3.1E"); command("VA0B0C-3.1E");
  command("LA1B2E"); command("VA0B0E");
  command("LA1B2C"); near(motor_states[2].target_position_deg,25);
  command("3xE");
  near(motor_states[0].target_position_deg,10);
  near(motor_states[1].target_position_deg,20);
  near(motor_states[2].target_position_deg,25);
  command("SE");
  motor_states[2].feedback_seen=0;
  command("LA1B2C3E");
  near(motor_states[0].target_position_deg,30);
  feedback(); motor_states[2].feedback_status=1U<<2;
  command("VA0.2B0.2C0.2E");
  near(motor_states[2].target_position_deg,15);
  feedback();
  command("VA0.3B-0.3C-0.3E\r\nQE");
  assert(motor_states[0].velocity_mode && motor_states[1].velocity_mode);
  near(motor_states[0].velocity_command_rad_s,.3f);
  near(motor_states[1].velocity_command_rad_s,-.3f);
  near(motor_states[2].velocity_command_rad_s,-.3f);
  tick += 499U; feedback(); command("QE"); assert(motor_states[0].velocity_mode);
  tick += 1U; feedback(); command("QE");
  assert(motor_states[0].velocity_mode && motor_usb_motion_active);

  /* Regression: one VA1.0B1.0C1.0E must pass 28.65 degrees, reach each upper limit and stay there,
   * and one negative command must return all the way to each lower limit. */
  command("SE");
  for(uint8_t i=0;i<MOTOR_COUNT;i++) motor_states[i].feedback_position_rad=0;
  command("VA1.0B1.0C1.0E");
  advance_control(500);
  assert(motor_states[0].velocity_mode && motor_states[1].velocity_mode);
  near(motor_states[0].target_position_deg,28.64789f);
  advance_control(2500);
  near(motor_states[0].target_position_deg,90); near(motor_states[1].target_position_deg,90); near(motor_states[2].target_position_deg,35);
  assert(motor_usb_motion_active && motor_states[0].velocity_mode);
  command("VA-1.0B-1.0C-1.0E");
  advance_control(3000);
  near(motor_states[0].target_position_deg,0); near(motor_states[1].target_position_deg,0); near(motor_states[2].target_position_deg,-35);
  assert(motor_usb_motion_active && motor_states[0].velocity_mode);
  assert(!strstr(output,"ERR VELOCITY_TIMEOUT"));
  feedback();

  command("LA5B5C5ESE");
  near(motor_states[0].target_position_deg,30); near(motor_states[1].target_position_deg,15); near(motor_states[2].target_position_deg,15);
  assert(!motor_usb_motion_active);
  command("LA5B5C5E"); tick += 1000U; feedback(); service();
  near(motor_states[0].target_position_deg,5); /* Position has no 500 ms timeout. */
  tick += MOTOR_FEEDBACK_FRESH_MS+1;
  motor_states[0].last_feedback_tick=motor_states[1].last_feedback_tick=tick;
  service(); /* C alone goes stale: stop all three axes. */
  assert(!motor_usb_motion_active && strstr(output,"ERR FEEDBACK"));
  output_length=0; output[0]=0;
  command("QE"); assert(strstr(output,"A(id=1) angle="));
  assert(strstr(output,"C(id=3) STALE"));
  feedback();

  /* Reset invalidates a partial command and any queued bytes from the old session. */
  command("LA8B9C9E"); command("LA");
  assert(USBD_Interface_fops_FS.DeInit() == USBD_OK);
  configure(); service();
  command("1B2E");
  near(motor_states[0].target_position_deg,30); near(motor_states[1].target_position_deg,15); near(motor_states[2].target_position_deg,15);
  command("LA8B9C9E");
  near(motor_states[0].target_position_deg,8);
  command("LA"); tick += 100U; feedback(); service(); command("1B2E");
  near(motor_states[0].target_position_deg,8);
  assert(strstr(output,"ERR FRAME_TIMEOUT"));

  /* Suspend cancels motion and queued commands; resume requires a new command. */
  send_bytes("LA1B2C2E",sizeof("LA1B2C2E")-1);
  hUsbDeviceFS.dev_state = 0U;
  service();
  assert(!motor_usb_motion_active);
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  service();
  near(motor_states[0].target_position_deg,30);
  command("LA8B9C9E"); near(motor_states[0].target_position_deg,8);
  /* A timer wrap must not cancel a latched speed command either. */
  tick=UINT32_MAX-250U; feedback(); command("VA0.2B0.2C0.2E");
  tick+=500U; feedback(); service(); assert(motor_states[0].velocity_mode);
  command("SE");

  /* Real L command -> fixed low speed, in output-axis units for all motors. */
  output_length=0; output[0]=0;
  feedback();
  for (unsigned i=0;i<MOTOR_COUNT;i++) motor_states[i].feedback_position_rad=0;
  command("SE"); command("LA10B10C10E");
  advance_control(250);
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    near(motor_states[i].command_position_rad,3.0f*MOTOR_DEG_TO_RAD);
    near(motor_states[i].command_velocity_rad_s,12.0f*MOTOR_DEG_TO_RAD);
  }
  command("LA10B10C10E"); /* Identical retries preserve the current reference. */
  advance_control(1250);
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    near(motor_states[i].command_position_rad,10*MOTOR_DEG_TO_RAD);
    near(motor_states[i].command_velocity_rad_s,0);
  }
  output_length=0; output[0]=0;
  command("LA20B20C20E"); advance_control(250);
  float before_retarget=motor_states[0].command_position_rad;
  command("LA0B0C0E");
  near(motor_states[0].command_position_rad,before_retarget);
  near(motor_states[0].command_velocity_rad_s,12*MOTOR_DEG_TO_RAD);
  advance_control(5);
  near(motor_states[0].command_velocity_rad_s,-12*MOTOR_DEG_TO_RAD);
  near(motor_states[0].command_position_rad,before_retarget-0.06f*MOTOR_DEG_TO_RAD);
  advance_control(245);
  near(motor_states[0].command_position_rad,10*MOTOR_DEG_TO_RAD);
  output_length=0; output[0]=0;
  advance_control(2000);
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    near(motor_states[i].command_position_rad,0);
    near(motor_states[i].command_velocity_rad_s,0);
  }
  command("LA10B10C10E"); advance_control(250); command("SE");
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    near(motor_states[i].command_velocity_rad_s,0);
    near(motor_states[i].target_position_rad,motor_states[i].command_position_rad);
  }
  command("LA20B20C20E"); advance_control(250);
  tick+=MOTOR_FEEDBACK_FRESH_MS+1;
  service(); /* Stale feedback cancels the trajectory; it cannot resume itself. */
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    near(motor_states[i].command_velocity_rad_s,0);
    near(motor_states[i].target_position_rad,motor_states[i].command_position_rad);
  }

  test_position_speeds();
  test_axis_command_ranges();

  /* Fill RX while main is busy. OUT NAKs; draining resumes without lost bytes. */
  uint8_t block[64], readback[256]; memset(block,'x',64);
  for (unsigned i=0; i<16; i++) send_bytes(block,64);
  assert(!armed && usb_motor_diagnostics.rx_backpressure_count);
  uint32_t session, total=0;
  for (unsigned i=0; i<4; i++)
  {
    uint32_t n=UsbMotor_Read(readback,sizeof(readback),&session); total+=n;
    assert(n==256 && armed);
    for(unsigned j=0;j<n;j++) assert(readback[j]=='x');
  }
  assert(total==1024);
  /* RX ring wraps after repeated packets. */
  for(unsigned i=0;i<100;i++)
  {
    memset(block,(int)i,64); send_bytes(block,64);
    assert(UsbMotor_Read(readback,64,&session)==64 && !memcmp(block,readback,64));
  }
  drain_tx(); output_length=0;
  /* TX data must survive caller changes until IN completion; no blocking on a full queue. */
  char message[64]; memset(message,'a',64);
  for(unsigned i=0;i<32;i++) assert(UsbMotor_Send(message,64));
  assert(!UsbMotor_Send(message,64));
  memset(message,'z',64);
  drain_tx(); assert(output_length==2048);
  for(unsigned i=0;i<2048;i++) assert(output[i]=='a');
  output_length=0;
  fail_next_send=1;
  assert(UsbMotor_Send("hello",5)); assert(!cdc.TxState);
  irq_enabled=0; UsbMotor_Service(); assert(!irq_enabled && cdc.TxState);
  irq_enabled=1; drain_tx(); assert(!strcmp(output,"hello"));
  for(unsigned i=0;i<100;i++) { assert(UsbMotor_Send("wrap\r\n",6)); drain_tx(); }
  /* Worst-case three-line report must fit and enqueue as one complete message. */
  output_length=0; output[0]=0; feedback();
  for (unsigned i=0;i<MOTOR_COUNT;i++) motor_states[i].feedback_status=0xffff;
  Motorevo_ReportFeedback(tick); drain_tx();
  assert(strstr(output,"A(id=1)") && strstr(output,"B(id=2)") && strstr(output,"C(id=3)"));
  unsigned newlines=0;
  for (unsigned i=0;i<output_length;i++) if (output[i]=='\n') newlines++;
  assert(newlines==3);
  /* Backpressure drops the whole report rather than exposing a partial group. */
  output_length=0; output[0]=0;
  for (unsigned i=0;i<32;i++) assert(UsbMotor_Send(message,64));
  uint32_t dropped=usb_motor_diagnostics.tx_dropped_messages;
  Motorevo_ReportFeedback(tick);
  assert(usb_motor_diagnostics.tx_dropped_messages==dropped+1);
  drain_tx(); assert(output_length==2048 && !strstr(output,"(id="));
  assert(!usb_motor_diagnostics.rx_error_count);
  puts("PASS: real CDC callbacks, new/legacy ABC position commands, atomic limits, full three-motor feedback,");
  puts("      fresh-feedback gating, stop, latched speed to both limits, partial-frame timeout, reset,");
  puts("      RX NAK / wrap, TX lifetime / wrap / full queue and busy retry.");
  return 0;
}
