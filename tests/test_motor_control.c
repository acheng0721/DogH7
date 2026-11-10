#include "main.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "motor_command.h"

#include "motor_control_under_test.inc"

static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }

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

int main(void)
{
  uint8_t frames[2][8];
  for (unsigned i=0; i<2; i++)
  {
    motor_states[i].velocity_mode = 1;
    motor_states[i].velocity_command_rad_s = 0.3f;
    Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_velocity(frames[0])-0.9f)<0.005f);
  assert(fabsf(native_velocity(frames[1])+0.3f)<0.005f);

  for (unsigned i=0; i<2; i++)
  {
    motor_states[i].velocity_mode = 0;
    motor_states[i].target_position_rad = 30.0f * MOTOR_DEG_TO_RAD;
  }
  for (unsigned step=0; step<220; step++)
  {
    tick+=5;
    for (unsigned i=0; i<2; i++)
      Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  assert(fabsf(native_position(frames[0])*MOTOR_RAD_TO_DEG-90)<0.03f);
  assert(fabsf(native_position(frames[1])*MOTOR_RAD_TO_DEG+30)<0.03f);
  feedback(0,90,0.9f); feedback(1,-30,-0.3f);
  /* Decoding a floor-quantized encoder value can differ by up to one raw LSB. */
  float position_lsb_deg=(MOTOR_THETA_MAX-MOTOR_THETA_MIN)/65535.0f*MOTOR_RAD_TO_DEG;
  for (unsigned i=0;i<2;i++)
    assert(fabsf(motor_states[i].feedback_position_rad*MOTOR_RAD_TO_DEG-30)<
           position_lsb_deg/motor_states[i].gear_ratio+0.0001f);
  assert(fabsf(motor_states[0].feedback_velocity_rad_s-0.3f)<0.005f);
  assert(fabsf(motor_states[1].feedback_velocity_rad_s-0.3f)<0.005f);
  /* Both signed conversions remain within the output limits, including quantization. */
  for (unsigned index=0;index<2;index++)
    for (int angle=-10;angle<=55;angle++)
      for (int velocity=-1;velocity<=1;velocity++)
      {
        MotorState_t *m=&motor_states[index];
        Motorevo_PackMit(angle*MOTOR_DEG_TO_RAD,velocity*0.5f,30,2,0,m,frames[index]);
        float output=native_position(frames[index])/m->gear_ratio*m->direction*MOTOR_RAD_TO_DEG;
        assert(output>=0 && output<=45);
        assert(fabsf(native_velocity(frames[index])-velocity*0.5f*m->gear_ratio*m->direction)<0.005f);
      }

  puts("PASS: retained motor direction, gear ratio, limits, feedback and output limits.");
  return 0;
}
