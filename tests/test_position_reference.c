/* Exercise the actual constant-speed position reference and MIT packing via real modules. */
#include "dog_controller.h"
#include "motor_mock.h"
#include "motor_motorevo.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t s_tick;
static uint32_t mock_tick(void *ctx) { (void)ctx; return s_tick; }

static DogController s_ctrl;
static MotorDriver s_drv;
static MotorMockCtx s_mock;

static void near(float actual, float expected)
{
  assert(fabsf(actual - expected) < 0.00002f);
}

static MotorAxisState make_axis(unsigned index, float start, float target)
{
  MotorAxisState motor = s_ctrl.axes[index];
  motor.feedback_seen = 0;
  motor.position_speed_rad_s = 12.0f * MOTOR_DEG_TO_RAD;
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.velocity_mode = 0;
  motor.position_speed_mode = 1;
  DogController_ResetPositionReference(&motor);
  return motor;
}

static void step(MotorAxisState *motor, unsigned milliseconds)
{
  float previous = motor->command_position_rad;
  float target = motor->target_position_rad;
  float speed = Motorevo_Clamp(motor->position_speed_rad_s, 0.0f,
                               MOTOR_VELOCITY_LIMIT_RAD_S / motor->cfg.gear_ratio);
  float dt = (float)milliseconds * 0.001f;
  uint8_t frame[8];
  s_tick += milliseconds;
  DogController_RunMotorControl(&s_ctrl, motor, s_tick, dt, frame);
  assert(motor->command_position_rad >= (motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD));
  assert(motor->command_position_rad <= (motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD));
  assert(fabsf(motor->command_velocity_rad_s) <= speed + 0.00001f);
  assert(fabsf(motor->command_position_rad - previous) <= speed * dt + 0.00001f);
  assert(motor->command_position_rad >= fminf(previous, target) - 0.000001f);
  assert(motor->command_position_rad <= fmaxf(previous, target) + 0.000001f);
  float native_velocity = Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2] << 4) | (frame[3] >> 4)), -10.0f, 10.0f);
  if (motor->command_position_rad == target) near(motor->command_velocity_rad_s, 0.0f);
  assert(fabsf(native_velocity - motor->command_velocity_rad_s * motor->cfg.gear_ratio * motor->cfg.direction) < 0.005f);
}

static void run(MotorAxisState *motor, unsigned milliseconds)
{
  assert(milliseconds % 5U == 0U);
  for (unsigned elapsed = 0; elapsed < milliseconds; elapsed += 5U) step(motor, 5U);
}

static void test_constant_speed(unsigned index, int reverse)
{
  MotorAxisState motor = make_axis(index, reverse ? 20.0f : 0.0f, reverse ? 0.0f : 20.0f);
  float origin = motor.command_position_rad;
  float sign = reverse ? -1.0f : 1.0f;
  step(&motor, 5U);
  near(motor.command_position_rad, origin + sign * 0.06f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12.0f * MOTOR_DEG_TO_RAD);
  run(&motor, 245U);
  near(motor.command_position_rad, origin + sign * 3.0f * MOTOR_DEG_TO_RAD);
  run(&motor, 750U);
  near(motor.command_position_rad, origin + sign * 12.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12.0f * MOTOR_DEG_TO_RAD);
  run(&motor, 665U);
  near(motor.command_position_rad, motor.target_position_rad - sign * 0.02f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, sign * 12.0f * MOTOR_DEG_TO_RAD);
  step(&motor, 5U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
  run(&motor, 2000U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_short_retarget_and_jitter(unsigned index)
{
  MotorAxisState motor = make_axis(index, 10.0f, 10.02f);
  step(&motor, 5U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
  motor = make_axis(index, 20.0f, 20.0f);
  run(&motor, 100U);
  near(motor.command_position_rad, 20.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor = make_axis(index, 0.0f, 30.0f);
  run(&motor, 500U);
  near(motor.command_position_rad, 6.0f * MOTOR_DEG_TO_RAD);
  motor.target_position_rad = motor.cfg.position_max_deg * MOTOR_DEG_TO_RAD;
  step(&motor, 5U);
  near(motor.command_position_rad, 6.06f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 12.0f * MOTOR_DEG_TO_RAD);
  motor.target_position_rad = MOTOR_DEG_TO_RAD;
  step(&motor, 5U);
  near(motor.command_position_rad, 6.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, -12.0f * MOTOR_DEG_TO_RAD);
  run(&motor, 500U);
  near(motor.command_position_rad, MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor = make_axis(index, 0.0f, 20.0f);
  for (unsigned i = 0; i < 334U; i++) {
    motor.target_position_rad = 20.0f * MOTOR_DEG_TO_RAD;
    step(&motor, 5U);
  }
  near(motor.command_position_rad, 20.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor = make_axis(index, 0.0f, 10.0f);
  const unsigned steps[] = {3U, 7U, 10U, 5U, 20U};
  unsigned elapsed = 0U;
  while (motor.command_position_rad < motor.target_position_rad) {
    unsigned dt_ms = steps[elapsed % 5U];
    step(&motor, dt_ms);
    elapsed++;
  }
  near(motor.command_position_rad, 10.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);
}

int main(void)
{
  MotorMock_Init(&s_drv, &s_mock);
  const ClockOps clk = { .get_tick_ms = mock_tick };
  DogController_Init(&s_ctrl, &s_drv, NULL, NULL, NULL, &clk);

  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    test_constant_speed(i, 0);
    test_constant_speed(i, 1);
    test_short_retarget_and_jitter(i);
  }
  puts("PASS: fixed 12 deg/s position references, immediate reverse, endpoint hold,");
  puts("      shortened final step, repeated targets, jitter, gearing/sign and speed bounds.");
  return 0;
}
