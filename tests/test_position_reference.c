/* Exercise the actual constant-speed position reference and MIT packing. */
#include "main.h"
#include "motor_command.h"
#include "motor_homing.h"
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
  motor.position_speed_rad_s = 12 * MOTOR_DEG_TO_RAD; /* Explicit regression fixture. */
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.velocity_mode = 0;
  motor.position_speed_mode = 1;
  Motorevo_ResetPositionReference(&motor);
  return motor;
}

static void step(MotorState_t *motor, unsigned milliseconds)
{
  float previous = motor->command_position_rad;
  float target = motor->target_position_rad;
  float speed = Motorevo_Clamp(motor->position_speed_rad_s, 0,
                               MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio);
  float dt = milliseconds * 0.001f;
  uint8_t frame[8];
  tick += milliseconds;
  Motorevo_RunMotorControl(motor, tick, dt, frame);
  assert(motor->command_position_rad >= (motor->position_min_deg * MOTOR_DEG_TO_RAD));
  assert(motor->command_position_rad <= (motor->position_max_deg * MOTOR_DEG_TO_RAD));
  assert(fabsf(motor->command_velocity_rad_s) <= speed + 0.00001f);
  assert(fabsf(motor->command_position_rad - previous) <= speed * dt + 0.00001f);
  /* A reference may approach its new target, but must never cross it. */
  assert(motor->command_position_rad >= fminf(previous, target) - 0.000001f);
  assert(motor->command_position_rad <= fmaxf(previous, target) + 0.000001f);
  float native_velocity = Motorevo_UnmapU12((frame[2] << 4) | (frame[3] >> 4), -10, 10);
  if (motor->command_position_rad == target) near(motor->command_velocity_rad_s, 0);
  assert(fabsf(native_velocity - motor->command_velocity_rad_s * motor->gear_ratio * motor->direction) < 0.005f);
}

static void run(MotorState_t *motor, unsigned milliseconds)
{
  assert(milliseconds % 5 == 0);
  for (unsigned elapsed = 0; elapsed < milliseconds; elapsed += 5) step(motor, 5);
}

static void test_constant_speed(unsigned index, int reverse)
{
  MotorState_t motor = axis(index, reverse ? 20 : 0, reverse ? 0 : 20);
  float origin = motor.command_position_rad;
  float sign = reverse ? -1 : 1;
  /* First tick is already 12 deg/s; no acceleration or deceleration ramps. */
  step(&motor, 5);
  near(motor.command_position_rad, origin + sign * 0.06f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12 * MOTOR_DEG_TO_RAD);
  run(&motor, 245);
  near(motor.command_position_rad, origin + sign * 3 * MOTOR_DEG_TO_RAD);
  run(&motor, 750);
  near(motor.command_position_rad, origin + sign * 12 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12 * MOTOR_DEG_TO_RAD);
  run(&motor, 665);
  near(motor.command_position_rad, motor.target_position_rad - sign * 0.02f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12 * MOTOR_DEG_TO_RAD);
  step(&motor, 5); /* Shortened final position step, then zero-speed hold. */
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
  run(&motor, 2000);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
}

static void test_short_retarget_and_jitter(unsigned index)
{
  MotorState_t motor = axis(index, 10, 10.02f);
  step(&motor, 5);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0);
  motor = axis(index, 20, 20);
  run(&motor, 100);
  near(motor.command_position_rad, 20 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  motor = axis(index, 0, 30);
  run(&motor, 500);
  near(motor.command_position_rad, 6 * MOTOR_DEG_TO_RAD);
  motor.target_position_rad = motor.position_max_deg * MOTOR_DEG_TO_RAD;
  step(&motor, 5);
  near(motor.command_position_rad, 6.06f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 12 * MOTOR_DEG_TO_RAD);
  motor.target_position_rad = MOTOR_DEG_TO_RAD;
  step(&motor, 5); /* Reverse immediately; no old-direction braking segment. */
  near(motor.command_position_rad, 6 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, -12 * MOTOR_DEG_TO_RAD);
  run(&motor, 500);
  near(motor.command_position_rad, MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  motor = axis(index, 0, 20);
  for (unsigned i = 0; i < 334; i++)
  {
    motor.target_position_rad = 20 * MOTOR_DEG_TO_RAD;
    step(&motor, 5);
  }
  near(motor.command_position_rad, 20 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);

  static const unsigned intervals[] = {1, 7, 20, 3, 5, 11};
  motor = axis(index, index % 3 == 2 ? 35 : 45, 0);
  for (unsigned i = 0; i < 900; i++) step(&motor, intervals[i % 6]);
  near(motor.command_position_rad, 0);
  near(motor.command_velocity_rad_s, 0);
}

static void test_speed_configuration(unsigned index)
{
  MotorState_t motor = axis(index, 10, 20);
  motor.position_speed_rad_s = 0;
  run(&motor, 100);
  near(motor.command_position_rad, 10 * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0);
  motor.position_speed_rad_s = 100;
  step(&motor, 5);
  near(motor.command_velocity_rad_s, MOTOR_VELOCITY_LIMIT_RAD_S / motor.gear_ratio);
  float previous = motor.command_position_rad;
  Motorevo_StepPositionReference(&motor, 0);
  near(motor.command_position_rad, previous);
  near(motor.command_velocity_rad_s, 0);
}

int main(void)
{
  for (unsigned index = 0; index < MOTOR_COUNT; index++)
  {
    test_constant_speed(index, 0);
    test_constant_speed(index, 1);
    test_short_retarget_and_jitter(index);
    test_speed_configuration(index);
  }
  puts("PASS: fixed 12 deg/s position references, immediate reverse, endpoint hold,");
  puts("      shortened final step, repeated targets, jitter, gearing/sign and speed bounds.");
}
