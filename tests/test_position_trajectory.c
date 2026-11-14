/* Exercise the actual main.c trajectory and MIT packing, without a motor. */
#include "main.h"
#include "motor_command.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.command_velocity_rad_s = 0;
  motor.velocity_mode = 0;
  Motorevo_ResetPositionTrajectory(&motor);
  return motor;
}

static void step(MotorState_t *motor, unsigned milliseconds)
{
  float previous_position = motor->command_position_rad;
  float previous_velocity = motor->command_velocity_rad_s;
  float dt = milliseconds * 0.001f;
  uint8_t frame[8];
  tick += milliseconds;
  Motorevo_RunMotorControl(motor, tick, dt, frame);
  assert(motor->command_position_rad >= MOTOR_POSITION_LIMIT_MIN_RAD);
  assert(motor->command_position_rad <= MOTOR_POSITION_LIMIT_MAX_RAD);
  assert(fabsf(motor->command_velocity_rad_s) <= motor->position_speed_rad_s + 0.00001f);
  assert(fabsf(motor->command_velocity_rad_s - previous_velocity) <=
         motor->position_accel_rad_s2 * dt + 0.00001f);
  assert(fabsf(motor->command_position_rad - previous_position) <=
         motor->position_speed_rad_s * dt + 0.00001f);
  float native_velocity = Motorevo_UnmapU12((frame[2] << 4) | (frame[3] >> 4), -10, 10);
  assert(fabsf(native_velocity - motor->command_velocity_rad_s * motor->gear_ratio * motor->direction) < 0.005f);
}

static void run(MotorState_t *motor, unsigned milliseconds)
{
  for (unsigned elapsed = 0; elapsed < milliseconds; elapsed += 5) step(motor, 5);
}

static void test_rest_to_rest(unsigned index, int reverse)
{
  MotorState_t motor = axis(index, reverse ? 30 : 0, reverse ? 0 : 30);
  float origin = motor.command_position_rad;
  float sign = reverse ? -1 : 1;
  /* 12 deg/s and 20 deg/s^2: 0.6 s ramp, 1.9 s cruise, 0.6 s brake. */
  run(&motor, 250);
  near(motor.command_position_rad, origin + sign * 0.625f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 5 * MOTOR_DEG_TO_RAD);
  run(&motor, 750);
  near(motor.command_position_rad, origin + sign * 8.4f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12 * MOTOR_DEG_TO_RAD);
  run(&motor, 1850);
  near(motor.command_position_rad, origin + sign * 29.375f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 5 * MOTOR_DEG_TO_RAD);
  run(&motor, 250);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
  run(&motor, 1000);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
}

static void test_short_and_stationary(unsigned index)
{
  MotorState_t motor = axis(index, 10, 11);
  float peak = 0;
  for (unsigned i = 0; i < 90; i++)
  {
    step(&motor, 5);
    if (motor.command_velocity_rad_s > peak) peak = motor.command_velocity_rad_s;
    assert(motor.command_position_rad <= 11 * MOTOR_DEG_TO_RAD + 0.000001f);
  }
  /* 1 deg is triangular: peak sqrt(20*1) deg/s, duration about 0.4472 s. */
  assert(peak > 4.4f * MOTOR_DEG_TO_RAD && peak < 4.48f * MOTOR_DEG_TO_RAD);
  near(motor.command_position_rad, 11 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);
  motor = axis(index, 20, 20);
  run(&motor, 100);
  near(motor.command_position_rad, 20 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);
}

static void test_retarget_and_jitter(unsigned index)
{
  MotorState_t motor = axis(index, 0, 40);
  run(&motor, 1000);
  /* Reverse a running move. First stop at 12 deg, then return to 1 deg. */
  motor.target_position_rad = MOTOR_DEG_TO_RAD;
  run(&motor, 600);
  near(motor.command_position_rad, 12 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);
  run(&motor, 2000);
  near(motor.command_position_rad, MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  /* Repeated identical targets must not keep restarting acceleration. */
  motor = axis(index, 0, 30);
  for (unsigned i = 0; i < 620; i++)
  {
    motor.target_position_rad = 30 * MOTOR_DEG_TO_RAD;
    step(&motor, 5);
  }
  near(motor.command_position_rad, 30 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  /* Irregular ticks cross phase boundaries and still end at rest. */
  static const unsigned intervals[] = {1, 7, 20, 3, 5, 11};
  motor = axis(index, 45, 0);
  for (unsigned i = 0; i < 900; i++) step(&motor, intervals[i % 6]);
  near(motor.command_position_rad, 0);
  near(motor.command_velocity_rad_s, 0);

  /* Retarget during acceleration, cruise and braking, including both bounds. */
  motor = axis(index, 0, 45);
  uint32_t random = 17;
  for (unsigned i = 0; i < 6000; i++)
  {
    if (i % 73 == 0)
    {
      random = random * 1664525U + 1013904223U;
      motor.target_position_rad = (float)(random % 46U) * MOTOR_DEG_TO_RAD;
    }
    step(&motor, 5);
  }
  motor.target_position_rad = 0;
  run(&motor, 6000);
  near(motor.command_position_rad, 0);
  near(motor.command_velocity_rad_s, 0);
}

int main(void)
{
  for (unsigned index = 0; index < MOTOR_COUNT; index++)
  {
    test_rest_to_rest(index, 0);
    test_rest_to_rest(index, 1);
    test_short_and_stationary(index);
    test_retarget_and_jitter(index);
  }
  puts("PASS: trapezoid/triangle timing, equal output-axis speeds, motor gearing/sign,");
  puts("      bounded acceleration, no fixed-target reference overshoot, retargeting and jitter.");
}
