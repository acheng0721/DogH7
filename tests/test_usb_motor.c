#include "usb_motor_fixture.h"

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
static void command(const char *text)
{
  size_t n=strlen(text);
  while(n)
  {
    uint32_t part=n>64 ? 64 : (uint32_t)n;
    send_bytes(text,part); service();
    text+=part; n-=part;
  }
}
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
    output_length=0; output[0]=0;
    service(); assert(!strstr(output,"ERR "));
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


#define SIX_POSITION "AL30V0.3BL30V0.3CL30V0.3DL30V0.3EL30V0.3FL30V0.3Z"
static void clear_output(void) { output_length=0; output[0]=0; }

static void make_position(char text[MOTOR_COMMAND_FRAME_CAPACITY],const float angles[],const float speeds[])
{
  size_t used=0;
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  {
    int n=snprintf(text+used,MOTOR_COMMAND_FRAME_CAPACITY-used,"%cL%.3fV%.3f",'A'+i,
                   (double)angles[i],(double)speeds[i]);
    assert(n>0 && (size_t)n<MOTOR_COMMAND_FRAME_CAPACITY-used);
    used+=(size_t)n;
  }
  assert(used+2<=MOTOR_COMMAND_FRAME_CAPACITY);
  text[used++]='Z'; text[used]=0;
}
static void fresh_zero(void)
{
  feedback();
  for(unsigned i=0;i<MOTOR_COUNT;i++) motor_states[i].feedback_position_rad=0;
  command("SZ"); clear_output();
}
static void assert_targets(const float angles[])
{
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,angles[i]);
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

  command("ZEROAB\nZEROX\n");
  assert(strstr(output, "ERR FORMAT") && zero_frame_count == 0);
  clear_output();
  command("ZE");
  command("ROA");
  assert(zero_frame_count == 0);
  tick += MOTOR_USB_ZERO_IDLE_MS;
  stationary_feedback();
  service();
  assert(zero_frame_count == 1 && zero_frame_id == 0x101);

  for (unsigned axis = 0; axis < MOTOR_COUNT; axis++)
  {
    if (axis != 0U)
    {
      char request[] = "ZEROA\r\n";
      request[4] = (char)('A' + axis);
      command(request);
    }
    assert(zero_frame_count == axis + 1U && zero_frame_id == 0x101U + axis);
    assert(!memcmp(zero_frame_data, expected, sizeof(expected)));
    assert(motor_states[axis].control_output_suspended);

    clear_output();
    command("ZEROA\n" SIX_POSITION);
    assert(strstr(output, "ERR ZERO_BUSY") && zero_frame_count == axis + 1U);
    assert(!strstr(output, "OK ZERO"));
    motor_states[axis].position_zero_rad = .1f;
    zero_tx_pending = 0U;
    fdcan_registers.TXBTO = 1U;
    service();
    assert(!motor_states[axis].feedback_seen);
    near(motor_states[axis].position_zero_rad, 0);
    near(motor_states[axis].command_position_rad, 0);

    tick += MOTOR_ZERO_FLASH_MS - 1U;
    stationary_feedback();
    motor_states[axis].feedback_position_rad = 0.0f;
    service();
    assert(!strstr(output, "OK ZERO"));
    ++tick;
    service();
    char reply[] = "OK ZERO A FLASH\r\n";
    reply[8] = (char)('A' + axis);
    assert(strstr(output, reply));
    settle_for_zero();
  }

  zero_queue_status = HAL_BUSY;
  command("ZEROA\n");
  assert(strstr(output, "ERR ZERO_TX") && zero_frame_count == MOTOR_COUNT);
  zero_queue_status = HAL_OK;
  clear_output();
  command("ZEROA\n");
  tick += MOTOR_ZERO_TX_TIMEOUT_MS;
  service();
  service();
  assert(zero_abort_count == 1U && strstr(output, "ERR ZERO_TX"));
  assert(!strstr(output, "OK ZERO") && motor_usb_zero.axis_number == 0U);

  settle_for_zero();
  command("ZEROA\n");
  zero_tx_pending = 0U;
  fdcan_registers.TXBTO = 1U;
  service();
  tick += MOTOR_ZERO_VERIFY_TIMEOUT_MS;
  stationary_feedback();
  service();
  assert(strstr(output, "ERR ZERO_VERIFY") && !strstr(output, "OK ZERO"));
  assert(motor_states[0].control_output_suspended);
  command(SIX_POSITION);
  assert(!motor_states[0].control_output_suspended);
  command("SZ");
  clear_output();
}

static void test_parser(void)
{
  MotorCommandParser parser={0}; MotorCommand value;
  const char *valid[]={SIX_POSITION,"VA+.3B-.3C+.3D-.3E+.3F-.3Z","SZ","QZ"};
  for(unsigned i=0;i<4;i++)
  {
    for(size_t j=0;j<strlen(valid[i]);j++)
      assert(MotorCommand_Feed(&parser,valid[i][j],&value)==
             (j+1==strlen(valid[i]) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
    assert((unsigned)value.kind==i);
    if(i==0) for(unsigned axis=0;axis<MOTOR_COUNT;axis++)
    { near(value.values[axis],30); near(value.speeds_rad_s[axis],.3f); }
    if(i==1) for(unsigned axis=0;axis<MOTOR_COUNT;axis++) near(value.values[axis],axis%2 ? -.3f : .3f);
  }
  const char *bad[]={
    "AL1V.3BL2V.3CL3V.3Z", "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3FL5V.3EL6V.3Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3xZ",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3EL6V.3Z",
    "ALnanV.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3Z", "VA0B0C0D0E0Z",
    "AL1VA.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3Z",
    "AL1e-2V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3Z",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3EZ", "SEZ", "QEZ",
    "AL1V.3BL2V.3CL3V.3DL4V.3EL5V.3FL6V.3\n"
  };
  for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++)
  {
    MotorCommand_Reset(&parser);
    MotorParseResult result=MOTOR_PARSE_NONE;
    for(size_t j=0;j<strlen(bad[i]);j++) result=MotorCommand_Feed(&parser,bad[i][j],&value);
    assert(result==MOTOR_PARSE_ERROR);
  }
  for(unsigned i=0;i<MOTOR_COMMAND_FRAME_CAPACITY+10;i++) MotorCommand_Feed(&parser,'1',&value);
  assert(MotorCommand_Feed(&parser,'Z',&value)==MOTOR_PARSE_ERROR);
  assert(MotorCommand_Feed(&parser,'Q',&value)==MOTOR_PARSE_NONE);
  assert(MotorCommand_Feed(&parser,'Z',&value)==MOTOR_PARSE_READY);

  /* The maximum legal frame (255 bytes before Z) still fits the parser. */
  const char *suffix="0V.3BL0V.3CL0V.3DL0V.3EL0V.3FL0V.3";
  char longest[MOTOR_COMMAND_FRAME_CAPACITY+1];
  size_t padding=MOTOR_COMMAND_FRAME_CAPACITY-1-2-strlen(suffix);
  longest[0]='A';longest[1]='L';memset(longest+2,'0',padding);
  strcpy(longest+2+padding,suffix);
  longest[MOTOR_COMMAND_FRAME_CAPACITY-1]='Z'; longest[MOTOR_COMMAND_FRAME_CAPACITY]=0;
  for(size_t i=0;i<strlen(longest);i++)
    assert(MotorCommand_Feed(&parser,longest[i],&value)==
           (i+1==strlen(longest) ? MOTOR_PARSE_READY : MOTOR_PARSE_NONE));
}

static void test_report(void)
{
  command("QZ");
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  {
    char label[32]; snprintf(label,sizeof(label),"%c(id=%u) NO_DATA",'A'+i,i+1);
    assert(strstr(output,label));
  }
  feedback(); clear_output(); command("QZ");
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  {
    char label[32];snprintf(label,sizeof(label),"%c(id=%u) angle=",'A'+i,i+1);
    assert(strstr(output,label));
  }
  assert(strstr(output,"torque_motor=+1.250 Nm | temp=25 C | enabled=ON"));
  /* Real feedback decoding routes IDs 4, 5, 6 through the mirrored conversion. */
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  {
    uint16_t raw=Motorevo_MapU16(-.5f,-12.5f,12.5f);
    uint8_t bytes[8]={(uint8_t)(raw>>8),(uint8_t)raw,0x90,0x0A,0x00,0x50,0,1};
    FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,i+1};
    Motorevo_ProcessFeedbackFrame(&header,bytes);
    assert(motor_states[i].feedback_position_raw==raw);
    assert(motor_states[i].feedback_torque_raw==0xA00);
    assert(motor_states[i].feedback_temperature_c==40);
  }
  /* Report actual out-of-range values; never clip measurements to the software limits. */
  uint8_t extreme[8];memset(extreme,0xff,sizeof(extreme));
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,6};
  Motorevo_ProcessFeedbackFrame(&header,extreme);
  clear_output();command("QZ");assert(strstr(output,"F(id=6) angle=-716.20 deg"));
  tick+=MOTOR_FEEDBACK_FRESH_MS+1;
  clear_output();command("QZ");assert(strstr(output,"F(id=6) STALE"));
  assert(!strstr(output,"angle="));
  clear_output();feedback();
}

static void test_framing_and_movement(void)
{
  fresh_zero(); motor_usb_ready=0;
  command(SIX_POSITION);assert(strstr(output,"ERR NOT_READY"));
  assert(!motor_usb_control_started); motor_usb_ready=1;
  clear_output();
  const char *first="AL30V0.3BL30V0.3CL30V0.3DL30V0.3";
  command(first);
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,0);
  command("EL30V0.3FL30V0.3"); /* E is axis 5, never a stream terminator. */
  assert(!motor_usb_control_started);
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,0);
  command("Z");assert(motor_usb_control_started && !strstr(output,"ERR "));
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,30);
  advance_control(500);
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  { near(motor_states[i].command_position_rad,.15f);near(motor_states[i].command_velocity_rad_s,.3f); }
  command(SIX_POSITION);
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].command_position_rad,.15f);

  float angles[]={0,0,0,0,0,0},speeds[]={1,2,3,1,2,3};char text[MOTOR_COMMAND_FRAME_CAPACITY];
  make_position(text,angles,speeds); assert(strlen(text)>64);
  command(text); advance_control(5);
  for(unsigned i=0;i<MOTOR_COUNT;i++)
  { near(motor_states[i].command_velocity_rad_s,-speeds[i]);near(motor_states[i].command_position_rad,.15f-.005f*speeds[i]); }
  advance_control(500);
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].command_position_rad,0);

  /* Command every axis independently while all other axes remain at zero. */
  for(unsigned selected=0;selected<MOTOR_COUNT;selected++)
  {
    fresh_zero();
    for(unsigned i=0;i<MOTOR_COUNT;i++) { angles[i]=0;speeds[i]=.3f; }
    angles[selected]=selected%3==2 ? -10 : 10;
    make_position(text,angles,speeds); command(text); advance_control(1000);
    for(unsigned i=0;i<MOTOR_COUNT;i++)
    { near(motor_states[i].command_position_rad,angles[i]*MOTOR_DEG_TO_RAD);near(motor_states[i].command_velocity_rad_s,0); }
  }
}

static void test_ranges_and_feedback_guards(void)
{
  const float lower[]={0,0,-35,0,0,-35},upper[]={90,90,35,90,90,35};
  float angles[MOTOR_COUNT]={0},speeds[MOTOR_COUNT]={.3f,.3f,.3f,.3f,.3f,.3f};
  char text[MOTOR_COMMAND_FRAME_CAPACITY];
  for(unsigned selected=0;selected<MOTOR_COUNT;selected++)
  {
    fresh_zero();
    for(unsigned high=0;high<2;high++)
    {
      memset(angles,0,sizeof(angles)); angles[selected]=high ? upper[selected] : lower[selected];
      make_position(text,angles,speeds);clear_output();command(text);
      assert(!strstr(output,"ERR "));assert_targets(angles);
      float endpoint=angles[selected]; angles[selected]+=high ? .1f : -.1f;
      make_position(text,angles,speeds);clear_output();command(text);
      assert(strstr(output,"ERR RANGE"));angles[selected]=endpoint;assert_targets(angles);
    }
    for(unsigned j=0;j<3;j++)
    {
      float previous=speeds[selected];
      speeds[selected]=j==0 ? 0 : j==1 ? -.3f : (selected%3==0 ? 1.01f : 3.01f);
      make_position(text,angles,speeds);clear_output();command(text);
      assert(strstr(output,"ERR RANGE"));assert_targets(angles);speeds[selected]=previous;
    }
    /* A fault, missing feedback or stale feedback on ANY one of D/E/F rejects the entire command. */
    for(unsigned state=0;state<3;state++)
    {
      fresh_zero();
      if(state==0) motor_states[selected].feedback_seen=0;
      if(state==1) motor_states[selected].last_feedback_tick=tick-MOTOR_FEEDBACK_FRESH_MS-1;
      if(state==2) motor_states[selected].feedback_status=1U<<2;
      command(SIX_POSITION);assert(strstr(output,"ERR FEEDBACK"));assert(!motor_usb_motion_active);
      for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,0);
    }
    fresh_zero();command(SIX_POSITION);advance_control(100);
    motor_states[selected].last_feedback_tick=tick-MOTOR_FEEDBACK_FRESH_MS-1;
    clear_output();service();assert(strstr(output,"ERR FEEDBACK") && !motor_usb_motion_active);
    for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].command_velocity_rad_s,0);
  }
  fresh_zero(); motor_states[2].feedback_position_rad=-20*MOTOR_DEG_TO_RAD;
  motor_states[5].feedback_position_rad=-25*MOTOR_DEG_TO_RAD;command("SZ");
  near(motor_states[2].command_position_rad,-20*MOTOR_DEG_TO_RAD);
  near(motor_states[5].command_position_rad,-25*MOTOR_DEG_TO_RAD);
}

static void test_velocity_and_sessions(void)
{
  fresh_zero();command("VA1B1C1D1E1F1Z");advance_control(3000);
  const float upper[]={90,90,35,90,90,35};
  assert_targets(upper);
  command("VA-1B-1C-1D-1E-1F-1Z");advance_control(3000);
  for(unsigned i=0;i<MOTOR_COUNT;i++) near(motor_states[i].target_position_deg,i%3==2 ? -35 : 0);
  fresh_zero();command(SIX_POSITION);command("AL20V.3BL20V.3");
  assert(USBD_Interface_fops_FS.DeInit()==USBD_OK);
  configure();service();clear_output();command("CL20V.3DL20V.3EL20V.3FL20V.3Z");
  assert(strstr(output,"ERR FORMAT") && !motor_usb_motion_active);
  fresh_zero();command("AL20V.3"); tick+=100;feedback();clear_output();service();
  assert(strstr(output,"ERR FRAME_TIMEOUT"));
  command("QZ");assert(!motor_usb_motion_active);
  fresh_zero();command(SIX_POSITION);
  send_bytes((const uint8_t*)SIX_POSITION,12);
  hUsbDeviceFS.dev_state=0;service();assert(!motor_usb_motion_active);
  hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;service();
  fresh_zero();tick=UINT32_MAX-250;feedback();command("VA.2B.2C.2D.2E.2F.2Z");
  tick+=500;feedback();service();assert(motor_usb_motion_active);command("SZ");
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
      expected[14] = (char)('A' + axis);
      command(SIX_POSITION);
      assert(strstr(output, expected));
      assert_targets(original_targets);
      clear_output();
      command(upper ? "VA-.3B-.3C-.3D-.3E-.3F-.3Z" : "VA.3B.3C.3D.3E.3F.3Z");
      assert(strstr(output, expected) && !motor_usb_motion_active);
      assert_targets(original_targets);
      command("SZ");
      assert(motor->control_output_suspended);
      near(motor->target_position_deg, outside_deg);

      float margin_deg = upper ? motor->position_max_deg + 5.0f : motor->position_min_deg - 5.0f;
      motor->feedback_position_rad = margin_deg * MOTOR_DEG_TO_RAD;
      clear_output();
      command(SIX_POSITION);
      assert(!strstr(output, "ERR ") && motor_usb_motion_active);
      near(motor->command_position_rad, margin_deg * MOTOR_DEG_TO_RAD);
    }
  }
}

int main(void)
{
  test_parser();configure();motor_usb_session=UsbMotor_Session();
  test_report();test_framing_and_movement();test_ranges_and_feedback_guards();test_velocity_and_sessions();
  test_outside_limits_reject_all_axes();
  test_drive_zero();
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
  for(unsigned i=0;i<64;i++) assert(UsbMotor_Send(message,64));
  assert(!UsbMotor_Send(message,64));
  memset(message,'z',64);
  drain_tx(); assert(output_length==4096);
  for(unsigned i=0;i<4096;i++) assert(output[i]=='a');
  output_length=0;
  fail_next_send=1;
  assert(UsbMotor_Send("hello",5)); assert(!cdc.TxState);
  irq_enabled=0; UsbMotor_Service(); assert(!irq_enabled && cdc.TxState);
  irq_enabled=1; drain_tx(); assert(!strcmp(output,"hello"));
  for(unsigned i=0;i<100;i++) { assert(UsbMotor_Send("wrap\r\n",6)); drain_tx(); }
  /* Worst-case six-line report must fit and enqueue as one complete message. */
  output_length=0; output[0]=0; feedback();
  for (unsigned i=0;i<MOTOR_COUNT;i++) motor_states[i].feedback_status=0xffff;
  Motorevo_ReportFeedback(tick); drain_tx();
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    char label[24]; snprintf(label,sizeof(label),"%c(id=%u)",'A'+i,i+1);
    assert(strstr(output,label));
  }
  unsigned newlines=0;
  for (unsigned i=0;i<output_length;i++) if (output[i]=='\n') newlines++;
  assert(newlines==MOTOR_COUNT);
  /* Backpressure drops the whole report rather than exposing a partial group. */
  output_length=0; output[0]=0;
  for (unsigned i=0;i<64;i++) assert(UsbMotor_Send(message,64));
  uint32_t dropped=usb_motor_diagnostics.tx_dropped_messages;
  Motorevo_ReportFeedback(tick);
  assert(usb_motor_diagnostics.tx_dropped_messages==dropped+1);
  drain_tx(); assert(output_length==4096 && !strstr(output,"(id="));
  assert(!usb_motor_diagnostics.rx_error_count);
  puts("PASS: real CDC callbacks, A..F Z-terminated commands, atomic limits, full six-motor feedback,");
  puts("      single-drive Flash zero, fresh-feedback gating, stop, speed limits, frame timeout, reset,");
  puts("      RX NAK / wrap, TX lifetime / wrap / full queue and busy retry.");
  return 0;
}
