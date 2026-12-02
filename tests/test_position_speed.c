/* Exercise 6-motor direct MIT PD position control and MIT frames, without motor hardware. */
#include "main.h"
#include "motor_command.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "motor_control_under_test.inc"

static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }

static void near(float actual, float expected)
{
  assert(fabsf(actual - expected) < 0.00002f);
}

static MotorState_t axis(unsigned index, float start, float target)
{
  MotorState_t motor = motor_states[index];
  motor.feedback_seen = 0;
  motor.velocity_mode = 0;
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.command_velocity_rad_s = 0;
  return motor;
}

static void step(MotorState_t *motor, unsigned milliseconds)
{
  float dt = milliseconds * 0.001f;
  uint8_t frame[8];
  tick += milliseconds;
  Motorevo_RunMotorControl(motor, tick, dt, frame);
  assert(motor->command_position_rad >= (motor->position_min_deg * MOTOR_DEG_TO_RAD));
  assert(motor->command_position_rad <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
  if (!motor->velocity_mode)
  {
    near(motor->command_position_rad,
         Motorevo_Clamp(motor->target_position_rad,
                        motor->position_min_deg * MOTOR_DEG_TO_RAD,
                        motor->position_max_deg * MOTOR_DEG_TO_RAD));
    near(motor->command_velocity_rad_s, 0.0f);
  }
  float velocity = Motorevo_UnmapU12((frame[2] << 4) | (frame[3] >> 4), -10, 10);
  float expected = motor->command_velocity_rad_s * motor->gear_ratio * motor->direction;
  assert(fabsf(velocity - expected) < .005f);
  float position = Motorevo_UnmapU16((frame[0] << 8) | frame[1], -12.5f, 12.5f);
  position = position / motor->gear_ratio * motor->direction;
  assert(position >= motor->position_min_deg * MOTOR_DEG_TO_RAD &&
         position <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
}

static void test_direct_pd_move(unsigned index, int reverse)
{
  float lower = index % 3 == 2 ? -35 : 0;
  float upper = index % 3 == 2 ? 35 : 90;
  MotorState_t motor = axis(index, reverse ? upper : lower, reverse ? lower : upper);
  step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
  for (unsigned i = 0; i < 20; i++) step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_retarget_and_velocity_mode(unsigned index)
{
  MotorState_t motor = axis(index, 0, 30);
  step(&motor, 5);
  near(motor.command_position_rad, 30 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.target_position_rad = 10 * MOTOR_DEG_TO_RAD;
  step(&motor, 5);
  near(motor.command_position_rad, 10 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  /* Out-of-bounds targets are clamped to software limits with zero velocity feedforward. */
  motor.target_position_rad = 120 * MOTOR_DEG_TO_RAD;
  step(&motor, 5);
  near(motor.command_position_rad, motor.position_max_deg * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  /* Signed velocity mode remains intact. */
  motor = axis(index, 0, 0);
  motor.velocity_mode = 1;
  motor.velocity_command_rad_s = 1;
  step(&motor, 5);
  near(motor.command_position_rad, .005f);
  near(motor.command_velocity_rad_s, 1.0f);
}

int main(void)
{
  for (unsigned index = 0; index < MOTOR_COUNT; index++)
  {
    test_direct_pd_move(index, 0);
    test_direct_pd_move(index, 1);
    test_retarget_and_velocity_mode(index);
  }
  puts("PASS: 6-motor direct MIT PD target output, zero velocity feedforward, limit clamping,");
  puts("      immediate retargeting, native MIT frames and intact signed velocity mode.");
  return 0;
}
