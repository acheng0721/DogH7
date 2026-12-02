#include "main.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "motor_command.h"

static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id, uint32_t length, const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t id);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t id);
static int hfdcan1;
#include "motor_control_under_test.inc"
#include "motor_can_under_test.inc"

static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t milliseconds) { tick += milliseconds; }
uint32_t HAL_FDCAN_GetError(void *handle) { assert(handle == &hfdcan1); return 42U; }
static uint8_t transmitted[64], operations[64], operation_count;
static uint32_t transmissions;
static HAL_StatusTypeDef tx_result;
static uint8_t fail_mode_id, fail_enable_id;
static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id, uint32_t length, const uint8_t *data)
{
  assert(id == 0x20 && length == FDCAN_DLC_BYTES_64);
  memcpy(transmitted, data, sizeof(transmitted));
  transmissions++;
  return tx_result;
}
static void record(uint8_t operation, uint8_t id)
{
  assert(id >= 1 && id <= MOTOR_COUNT && operation_count < sizeof(operations));
  operations[operation_count++] = operation + id;
}
static HAL_StatusTypeDef Motorevo_Enable(uint8_t id)
{ record(0x40,id); return id == fail_enable_id ? HAL_ERROR : HAL_OK; }
HAL_StatusTypeDef Motorevo_Disable(uint8_t id)
{ record(0x10,id); return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t id)
{ record(0x20,id); return id == fail_mode_id ? HAL_TIMEOUT : HAL_OK; }
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t id)
{ record(0x30,id); return HAL_OK; }

static void test_six_motor_can(void)
{
  static const uint8_t expected_startup[] = {
    0x11,0x21,0x12,0x22,0x13,0x23,0x14,0x24,0x15,0x25,0x16,0x26,
    0x31,0x41,0x32,0x42,0x33,0x43,0x34,0x44,0x35,0x45,0x36,0x46
  };
  assert(Motorevo_TryStartup() == HAL_OK);
  assert(operation_count == sizeof(expected_startup));
  assert(!memcmp(operations,expected_startup,sizeof(expected_startup)));
  for (unsigned id=1;id<=MOTOR_COUNT;id++)
  {
    operation_count=0; fail_mode_id=id;
    assert(Motorevo_TryStartup()==HAL_TIMEOUT);
    assert(operation_count==2*id); /* No motor enabled until all six mode replies succeed. */
  }
  fail_mode_id=0;
  for (unsigned id=1;id<=MOTOR_COUNT;id++)
  {
    operation_count=0; fail_enable_id=id;
    assert(Motorevo_TryStartup()==HAL_ERROR);
    assert(operation_count==3*MOTOR_COUNT+2*id);
    for (unsigned i=0;i<MOTOR_COUNT;i++)
      assert(operations[2*MOTOR_COUNT+2*id+i]==0x11+i); /* Roll back all six enables. */
  }
  operation_count=0; fail_enable_id=0;

  motor_usb_control_started=0;
  Motorevo_RunControlCycle(tick);
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  for (unsigned slot=0;slot<8;slot++) assert(!memcmp(transmitted+slot*8,neutral,8));
  motor_usb_control_started=1;
  const float target[]={10,20,-30,40,50,25};
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    motor_states[i].target_position_rad=motor_states[i].command_position_rad=target[i]*MOTOR_DEG_TO_RAD;
    motor_states[i].velocity_mode=0;
  }
  uint32_t before=transmissions;
  Motorevo_RunControlCycle(tick+5);
  assert(transmissions==before+1); /* Six axes still use exactly one frame. */
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    uint8_t expected[8];
    Motorevo_PackMit(target[i]*MOTOR_DEG_TO_RAD,0,motor_states[i].mit_kp,motor_states[i].mit_kd,0,&motor_states[i],expected);
    assert(!memcmp(transmitted+(motor_states[i].id-1)*8,expected,8));
  }
  for (unsigned slot=MOTOR_COUNT;slot<8;slot++) assert(!memcmp(transmitted+slot*8,neutral,8));
  tx_result=HAL_BUSY;
  Motorevo_RunControlCycle(tick+10);
  assert(motor_control_tx_busy_count==1);
  for (unsigned i=0;i<MOTOR_COUNT;i++) assert(motor_states[i].last_can_error==42);
  tx_result=HAL_OK;

  /* C's CAN timeout uses the same nonblocking clear/enable recovery. */
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    motor_states[i].feedback_seen=1;
    motor_states[i].last_feedback_tick=tick;
    motor_states[i].feedback_status=1;
  }
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    motor_states[i].feedback_status=MOTOR_CAN_TIMEOUT_FAULT_MASK;
    motor_states[i].next_enable_retry_tick=0;
  }
  Motorevo_ServiceFaultRecovery(tick);
  assert(operation_count==MOTOR_COUNT);
  for (unsigned i=0;i<MOTOR_COUNT;i++) assert(operations[i]==0x31+i);
  Motorevo_ServiceFaultRecovery(tick+MOTOR_RECOVERY_ENABLE_DELAY_MS);
  assert(operation_count==2*MOTOR_COUNT);
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    assert(operations[MOTOR_COUNT+i]==0x41+i);
    assert(motor_states[i].fault_recovery_count==1);
  }
}

static float native_position(const uint8_t frame[8])
{
  return Motorevo_UnmapU16((uint16_t)(((uint16_t)frame[0]<<8)|frame[1]),-12.5f,12.5f);
}
static float native_velocity(const uint8_t frame[8])
{
  return Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2]<<4)|(frame[3]>>4)),-10,10);
}
static void feedback(unsigned index, float degrees, float velocity)
{
  uint16_t p=Motorevo_MapU16(degrees*MOTOR_DEG_TO_RAD,-12.5f,12.5f);
  uint16_t v=Motorevo_MapU12(velocity,-10,10);
  uint8_t bytes[8]={(uint8_t)(p>>8),(uint8_t)p,(uint8_t)(v>>4),(uint8_t)(v<<4),0,65,0,1};
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,index+1};
  Motorevo_ProcessFeedbackFrame(&header,bytes);
}


/* Exercise each physical axis across its entire interval, in both modes and directions.
 * The ideal plant follows the previous reference and supplies fresh feedback. */
static void test_axis_limit_control(void)
{
  const float lower[] = {0,0,-35,0,0,-35}, upper[] = {90,90,35,90,90,35};
  for (unsigned i=0; i<MOTOR_COUNT; i++)
  {
    assert(motor_states[i].position_min_deg == lower[i]);
    assert(motor_states[i].position_max_deg == upper[i]);
    for (unsigned mode=0; mode<2; mode++)
      for (unsigned reverse=0; reverse<2; reverse++)
      {
        MotorState_t motor=motor_states[i];
        float start=(reverse ? upper[i] : lower[i])*MOTOR_DEG_TO_RAD;
        float endpoint=(reverse ? lower[i] : upper[i])*MOTOR_DEG_TO_RAD;
        motor.command_position_rad=start;
        motor.target_position_rad=mode ? start : endpoint;
        motor.position_speed_rad_s=0.3f;
        motor.velocity_mode=mode;
        motor.velocity_command_rad_s=reverse ? -0.3f : 0.3f;
        motor.feedback_seen=1;
        uint8_t frame[8];
        for (unsigned n=0;n<1600;n++)
        {
          tick+=5;
          motor.last_feedback_tick=tick;
          motor.feedback_position_rad=motor.command_position_rad;
          float previous=motor.command_position_rad;
          Motorevo_RunMotorControl(&motor,tick,0.005f,frame);
          assert(motor.command_position_rad>=lower[i]*MOTOR_DEG_TO_RAD);
          assert(motor.command_position_rad<=upper[i]*MOTOR_DEG_TO_RAD);
          if (mode)
            assert(fabsf(motor.command_position_rad-previous)<=0.001501f);
          else
          {
            assert(fabsf(motor.command_position_rad-endpoint)<0.00001f);
            assert(fabsf(motor.command_velocity_rad_s)<0.00001f);
            assert(fabsf(native_velocity(frame))<0.003f);
          }
          float output=native_position(frame)/motor.gear_ratio*motor.direction*MOTOR_RAD_TO_DEG;
          assert(output>=lower[i] && output<=upper[i]);
        }
        assert(fabsf(motor.command_position_rad-endpoint)<0.00001f);
        assert(fabsf(motor.command_velocity_rad_s)<0.00001f);
        assert(fabsf(native_velocity(frame))<0.003f);
        if (mode)
        {
          /* Reverse away from either boundary on the very next cycle. */
          motor.velocity_command_rad_s=-motor.velocity_command_rad_s;
          motor.feedback_position_rad=endpoint;
          motor.last_feedback_tick=tick+=5;
          Motorevo_RunMotorControl(&motor,tick,0.005f,frame);
          assert(reverse ? motor.command_position_rad>endpoint : motor.command_position_rad<endpoint);
        }
      }
  }
  puts("PASS: A/B/D/E 0..90, C/F -35..35, full-span position/velocity and endpoint holds.");
}

int main(void)
{
  uint8_t frames[MOTOR_COUNT][8];
  for (unsigned i=0; i<MOTOR_COUNT; i++)
  {
    motor_states[i].velocity_mode = 1;
    motor_states[i].velocity_command_rad_s = 0.3f;
    Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_velocity(frames[0])-0.9f)<0.005f);
  assert(fabsf(native_velocity(frames[1])+0.3f)<0.005f);
  assert(fabsf(native_velocity(frames[2])+0.3f)<0.005f);

  for (unsigned i=0; i<MOTOR_COUNT; i++)
  {
    motor_states[i].velocity_mode = 0;
    Motorevo_ResetPositionReference(&motor_states[i]);
    motor_states[i].target_position_rad = 30.0f * MOTOR_DEG_TO_RAD;
  }
  for (unsigned step=0; step<800; step++)
  {
    tick+=5;
    for (unsigned i=0; i<MOTOR_COUNT; i++)
      Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_position(frames[0])*MOTOR_RAD_TO_DEG-90)<0.03f);
  assert(fabsf(native_position(frames[1])*MOTOR_RAD_TO_DEG+30)<0.03f);
  assert(fabsf(native_position(frames[2])*MOTOR_RAD_TO_DEG+30)<0.03f);
  for (unsigned i=0;i<MOTOR_COUNT;i++)
  {
    MotorState_t *m=&motor_states[i];
    feedback(i,30*m->gear_ratio*m->direction,0.3f*m->gear_ratio*m->direction);
    assert(Motorevo_FindMotorIndex(i+1)==(int)i);
    if (i>=3)
    {
      MotorState_t *base=&motor_states[i-3];
      assert(m->gear_ratio==base->gear_ratio);
      assert(m->direction==(i==3 || i==4 ? -base->direction : base->direction));
      assert(m->position_min_deg==base->position_min_deg);
      if (i!=3) assert(m->position_max_deg==base->position_max_deg);
      assert(!memcmp(m->range,base->range,sizeof(*m->range)));
    }
  }
  assert(Motorevo_FindMotorIndex(0)==-1 && Motorevo_FindMotorIndex(7)==-1);
  /* Decoding a floor-quantized encoder value can differ by up to one raw LSB. */
  float position_lsb_deg=(MOTOR_THETA_MAX-MOTOR_THETA_MIN)/65535.0f*MOTOR_RAD_TO_DEG;
  for (unsigned i=0;i<MOTOR_COUNT;i++)
    assert(fabsf(motor_states[i].feedback_position_rad*MOTOR_RAD_TO_DEG-30)<
           position_lsb_deg/motor_states[i].gear_ratio+0.0001f);
  assert(fabsf(motor_states[0].feedback_velocity_rad_s-0.3f)<0.005f);
  assert(fabsf(motor_states[1].feedback_velocity_rad_s-0.3f)<0.005f);
  assert(fabsf(motor_states[2].feedback_velocity_rad_s-0.3f)<0.005f);
  /* Both signed conversions remain within the output limits, including quantization. */
  for (unsigned index=0;index<MOTOR_COUNT;index++)
    for (int angle=-50;angle<=110;angle++)
      for (int velocity=-1;velocity<=1;velocity++)
      {
        MotorState_t *m=&motor_states[index];
        Motorevo_PackMit(angle*MOTOR_DEG_TO_RAD,velocity*0.5f,30,2,0,m,frames[index]);
        float output=native_position(frames[index])/m->gear_ratio*m->direction*MOTOR_RAD_TO_DEG;
        assert(output>=m->position_min_deg && output<=m->position_max_deg);
        assert(fabsf(native_velocity(frames[index])-velocity*0.5f*m->gear_ratio*m->direction)<0.005f);
      }

  /* Motor 4 reverses its target and feedback while retaining 3:1 gearing. */
  assert(motor_states[3].direction==-1.0f);
  Motorevo_PackMit(50*MOTOR_DEG_TO_RAD,.3f,30,2,0,&motor_states[3],frames[3]);
  assert(fabsf(native_position(frames[3])*MOTOR_RAD_TO_DEG+150)<0.03f);
  assert(fabsf(native_velocity(frames[3])+.9f)<0.005f);
  feedback(3,150,.9f);
  assert(fabsf(motor_states[3].feedback_position_rad*MOTOR_RAD_TO_DEG+50)<position_lsb_deg/3+0.0001f);
  assert(fabsf(motor_states[3].feedback_velocity_rad_s+.3f)<0.005f);

  /* Motor 5 reverses its previous motor-side target and feedback sign. */
  assert(motor_states[4].direction==1.0f);
  Motorevo_PackMit(50*MOTOR_DEG_TO_RAD,.3f,30,2,0,&motor_states[4],frames[4]);
  assert(fabsf(native_position(frames[4])*MOTOR_RAD_TO_DEG-50)<0.03f);
  assert(fabsf(native_velocity(frames[4])-.3f)<0.005f);
  feedback(4,-50,-.3f);
  assert(fabsf(motor_states[4].feedback_position_rad*MOTOR_RAD_TO_DEG+50)<position_lsb_deg+0.0001f);
  assert(fabsf(motor_states[4].feedback_velocity_rad_s+.3f)<0.005f);

  test_six_motor_can();
  puts("PASS: six motor conversions, mirrored settings, CAN slots, startup failures and timeout recovery.");
  test_axis_limit_control();
  return 0;
}
