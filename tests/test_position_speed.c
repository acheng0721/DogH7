/* Exercise 12-motor direct MIT PD and constant-speed position modes + MIT frames. */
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

static MotorState_t axis(unsigned index, float start, float target, float speed, uint8_t speed_mode)
{
  MotorState_t motor = motor_states[index];
  motor.feedback_seen = 0;
  motor.velocity_mode = 0;
  motor.position_speed_mode = speed_mode;
  motor.position_speed_rad_s = speed;
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.command_velocity_rad_s = 0;
  return motor;
}

static void step(MotorState_t *motor, unsigned milliseconds)
{
  float previous = motor->command_position_rad;
  float target = motor->target_position_rad;
  float dt = milliseconds * 0.001f;
  uint8_t frame[8];
  tick += milliseconds;
  Motorevo_RunMotorControl(motor, tick, dt, frame);
  assert(motor->command_position_rad >= (motor->position_min_deg * MOTOR_DEG_TO_RAD));
  assert(motor->command_position_rad <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
  if (!motor->velocity_mode)
  {
    if (!motor->position_speed_mode)
    {
      near(motor->command_position_rad,
           Motorevo_Clamp(target,
                          motor->position_min_deg * MOTOR_DEG_TO_RAD,
                          motor->position_max_deg * MOTOR_DEG_TO_RAD));
      near(motor->command_velocity_rad_s, 0.0f);
    }
    else
    {
      float speed = motor->position_speed_rad_s;
      assert(fabsf(motor->command_position_rad - previous) <= speed * dt + .000001f);
      assert(motor->command_position_rad >= fminf(previous, target) - .000001f);
      assert(motor->command_position_rad <= fmaxf(previous, target) + .000001f);
      if (motor->command_position_rad == target) near(motor->command_velocity_rad_s, 0.0f);
      else if (dt > 0) near(motor->command_velocity_rad_s, target > previous ? speed : -speed);
    }
  }
  float velocity = Motorevo_UnmapU12((frame[2] << 4) | (frame[3] >> 4), -10, 10);
  float expected = motor->command_velocity_rad_s * motor->gear_ratio * motor->direction;
  assert(fabsf(velocity - expected) < .005f);
  float position = Motorevo_UnmapU16((frame[0] << 8) | frame[1], -12.5f, 12.5f);
  position = position / motor->gear_ratio * motor->direction +
             motor->drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
  assert(position >= motor->position_min_deg * MOTOR_DEG_TO_RAD &&
         position <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
}

static void test_direct_pd_move(unsigned index, int reverse)
{
  float lower = index % 3 == 0 ? -30 : (index % 3 == 1 ? -90 : -35);
  float upper = index % 3 == 0 ? 60 : (index % 3 == 1 ? 0 : 35);
  MotorState_t motor = axis(index, reverse ? upper : lower, reverse ? lower : upper, 0.0f, 0U);
  step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
  for (unsigned i = 0; i < 20; i++) step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_speed_ramp_move(unsigned index, int reverse, float speed, unsigned duration)
{
  float lower = index % 3 == 0 ? -30 : (index % 3 == 1 ? -90 : -35);
  float upper = index % 3 == 0 ? 60 : (index % 3 == 1 ? 0 : 35);
  MotorState_t motor = axis(index, reverse ? upper : lower, reverse ? lower : upper, speed, 1U);
  float sign = reverse ? -1 : 1;
  float origin = motor.command_position_rad;
  step(&motor, 5);
  near(motor.command_position_rad, origin + sign * speed * .005f);
  near(motor.command_velocity_rad_s, sign * speed);
  unsigned elapsed = 5;
  while (motor.command_position_rad != motor.target_position_rad)
  {
    step(&motor, 5);
    elapsed += 5;
    assert(elapsed <= duration);
  }
  assert(elapsed == duration);
  for (unsigned i = 0; i < 20; i++) step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_retarget_and_velocity_mode(unsigned index)
{
  MotorState_t motor = axis(index, -30, -10, 0.0f, 0U);
  step(&motor, 5);
  near(motor.command_position_rad, -10 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.target_position_rad = -20 * MOTOR_DEG_TO_RAD;
  step(&motor, 5);
  near(motor.command_position_rad, -20 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.target_position_rad = 120 * MOTOR_DEG_TO_RAD;
  step(&motor, 5);
  near(motor.command_position_rad, motor.position_max_deg * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor = axis(index, -30, -30, 0.1f, 0U);
  motor.velocity_mode = 1;
  motor.velocity_command_rad_s = 1;
  step(&motor, 5);
  near(motor.command_position_rad, -30 * MOTOR_DEG_TO_RAD + .005f);
  near(motor.command_velocity_rad_s, 1.0f);
}

int main(void)
{
  for (unsigned index = 0; index < MOTOR_COUNT; index++)
  {
    unsigned slow_duration = index % 3 == 2 ? 4075 : 5240;
    unsigned fast_duration = index % 3 == 2 ? 1225 : 1575;
    test_direct_pd_move(index, 0);
    test_direct_pd_move(index, 1);
    test_speed_ramp_move(index, 0, .3f, slow_duration);
    test_speed_ramp_move(index, 1, .3f, slow_duration);
    test_speed_ramp_move(index, 0, 1.0f, fast_duration);
    test_speed_ramp_move(index, 1, 1.0f, fast_duration);
    test_retarget_and_velocity_mode(index);
  }
  puts("PASS: 12-motor direct MIT PD and constant-speed position modes, limit clamping,");
  puts("      retargeting, native MIT frames and intact signed velocity mode.");
  return 0;
}
