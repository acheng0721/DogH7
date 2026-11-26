/* Exercise actual position references and MIT frames, without motor hardware. */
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

static MotorState_t axis(unsigned index, float start, float target, float speed)
{
  MotorState_t motor = motor_states[index];
  motor.feedback_seen = 0;
  motor.velocity_mode = 0;
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.position_speed_rad_s = speed;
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
    float speed = motor->position_speed_rad_s;
    assert(fabsf(motor->command_position_rad - previous) <= speed * dt + .000001f);
    assert(motor->command_position_rad >= fminf(previous, target) - .000001f);
    assert(motor->command_position_rad <= fmaxf(previous, target) + .000001f);
    if (motor->command_position_rad == target) near(motor->command_velocity_rad_s, 0);
    else if (dt > 0)
      near(motor->command_velocity_rad_s, target > previous ? speed : -speed);
  }
  float velocity = Motorevo_UnmapU12((frame[2] << 4) | (frame[3] >> 4), -10, 10);
  float expected = motor->command_velocity_rad_s * motor->gear_ratio * motor->direction;
  assert(fabsf(velocity - expected) < .005f);
  float position = Motorevo_UnmapU16((frame[0] << 8) | frame[1], -12.5f, 12.5f);
  position = position / motor->gear_ratio * motor->direction;
  assert(position >= motor->position_min_deg * MOTOR_DEG_TO_RAD && position <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
}

static void test_full_move(unsigned index, int reverse, float speed, unsigned duration)
{
  float lower = index % 3 == 2 ? -35 : 0;
  float upper = index == 0 ? 85 : (index % 3 == 2 ? 35 : 90);
  MotorState_t motor = axis(index, reverse ? upper : lower, reverse ? lower : upper, speed);
  float sign = reverse ? -1 : 1;
  float origin = motor.command_position_rad;
  step(&motor, 5);
  near(motor.command_position_rad, origin + sign * speed * .005f);
  near(motor.command_velocity_rad_s, sign * speed); /* Full speed at the first tick. */
  unsigned elapsed = 5;
  while (motor.command_position_rad != motor.target_position_rad)
  {
    step(&motor, 5);
    elapsed += 5;
    assert(elapsed <= duration);
  }
  assert(elapsed == duration);
  for (unsigned i = 0; i < 200; i++) step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
}

static void test_retarget_and_jitter(unsigned index)
{
  MotorState_t motor = axis(index, 0, 30, .3f);
  for (unsigned i = 0; i < 100; i++) step(&motor, 5);
  near(motor.command_position_rad, .15f);
  motor.position_speed_rad_s = 1;
  step(&motor, 5);
  near(motor.command_position_rad, .155f);
  near(motor.command_velocity_rad_s, 1);
  motor.target_position_rad = 0;
  step(&motor, 5);
  near(motor.command_position_rad, .15f);
  near(motor.command_velocity_rad_s, -1); /* Immediate reverse, no T profile. */
  static const unsigned intervals[] = {1, 7, 20, 3, 5, 11};
  for (unsigned i = 0; i < 100; i++) step(&motor, intervals[i % 6]);
  near(motor.command_position_rad, 0);
  motor = axis(index, 20, 20.01f, .3f);
  step(&motor, 5); /* Shortened final step must not pass the endpoint. */
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
  motor = axis(index, 10, 30, .3f);
  step(&motor, 0);
  near(motor.command_position_rad, 10 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  /* Position speed must never change the existing signed velocity mode. */
  motor = axis(index, 0, 0, .1f);
  motor.velocity_mode = 1;
  motor.velocity_command_rad_s = 1;
  step(&motor, 5);
  near(motor.command_position_rad, .005f);
  near(motor.command_velocity_rad_s, 1);
}

int main(void)
{
  for (unsigned index = 0; index < MOTOR_COUNT; index++)
  {
    unsigned slow_duration = index == 0 ? 4950 : (index % 3 == 2 ? 4075 : 5240);
    unsigned fast_duration = index == 0 ? 1485 : (index % 3 == 2 ? 1225 : 1575);
    test_full_move(index, 0, .3f, slow_duration);
    test_full_move(index, 1, .3f, slow_duration);
    test_full_move(index, 0, 1, fast_duration);
    test_full_move(index, 1, 1, fast_duration);
    test_retarget_and_jitter(index);
  }
  puts("PASS: full travel of all six axes at 0.3 and 1 rad/s, first-tick constant speed,");
  puts("      endpoint hold, immediate reverse/speed changes, jitter and native MIT frames.");
}
