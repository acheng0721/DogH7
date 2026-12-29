/* Exercise 12-motor direct MIT PD and constant-speed position modes + MIT frames. */
#include "dog_controller.h"
#include "motor_mock.h"
#include "motor_motorevo.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t s_tick;
static uint32_t mock_tick(void *ctx) { (void)ctx; return s_tick; }

static DogController s_ctrl;
static MotorDriver s_drv;
static MotorMockCtx s_mock;

static void near(float actual, float expected)
{
  assert(fabsf(actual - expected) < 0.00002f);
}

static MotorAxisState make_axis(unsigned index, float start, float target, float speed, uint8_t speed_mode)
{
  MotorAxisState motor = s_ctrl.axes[index];
  motor.feedback_seen = 0;
  motor.velocity_mode = 0;
  motor.position_speed_mode = speed_mode;
  motor.position_speed_rad_s = speed;
  motor.command_position_rad = start * MOTOR_DEG_TO_RAD;
  motor.target_position_rad = target * MOTOR_DEG_TO_RAD;
  motor.command_velocity_rad_s = 0.0f;
  return motor;
}

static void step(MotorAxisState *motor, unsigned milliseconds)
{
  float previous = motor->command_position_rad;
  float target = motor->target_position_rad;
  float dt = (float)milliseconds * 0.001f;
  uint8_t frame[8];
  s_tick += milliseconds;
  DogController_RunMotorControl(&s_ctrl, motor, s_tick, dt, frame);
  assert(motor->command_position_rad >= (motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD));
  assert(motor->command_position_rad <= (motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD));
  if (!motor->velocity_mode) {
    if (!motor->position_speed_mode) {
      near(motor->command_position_rad,
           Motorevo_Clamp(target,
                          motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD,
                          motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD));
      near(motor->command_velocity_rad_s, 0.0f);
    } else {
      float speed = motor->position_speed_rad_s;
      assert(fabsf(motor->command_position_rad - previous) <= speed * dt + 0.000001f);
      assert(motor->command_position_rad >= fminf(previous, target) - 0.000001f);
      assert(motor->command_position_rad <= fmaxf(previous, target) + 0.000001f);
      if (motor->command_position_rad == target) near(motor->command_velocity_rad_s, 0.0f);
      else if (dt > 0.0f) near(motor->command_velocity_rad_s, target > previous ? speed : -speed);
    }
  }
  float velocity = Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2] << 4) | (frame[3] >> 4)), -10.0f, 10.0f);
  float expected = motor->command_velocity_rad_s * motor->cfg.gear_ratio * motor->cfg.direction;
  assert(fabsf(velocity - expected) < 0.005f);
  float position = Motorevo_UnmapU16((uint16_t)(((uint16_t)frame[0] << 8) | frame[1]), -12.5f, 12.5f);
  position = position / motor->cfg.gear_ratio * motor->cfg.direction +
             motor->cfg.drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
  assert(position >= motor->cfg.position_min_deg * MOTOR_DEG_TO_RAD &&
         position <= motor->cfg.position_max_deg * MOTOR_DEG_TO_RAD);
}

static void test_direct_pd_move(unsigned index, int reverse)
{
  float lower = (index % 3U == 0U) ? -25.0f : -90.0f;
  float upper = (index % 3U == 0U) ? 65.0f : ((index % 3U == 1U) ? 0.0f : 90.0f);
  MotorAxisState motor = make_axis(index, reverse ? upper : lower, reverse ? lower : upper, 0.0f, 0U);
  step(&motor, 5U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
  for (unsigned i = 0; i < 20U; i++) step(&motor, 5U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_speed_ramp_move(unsigned index, int reverse, float speed, unsigned duration)
{
  float lower = (index % 3U == 0U) ? -25.0f : -90.0f;
  float upper = (index % 3U == 0U) ? 65.0f : ((index % 3U == 1U) ? 0.0f : 90.0f);
  MotorAxisState motor = make_axis(index, reverse ? upper : lower, reverse ? lower : upper, speed, 1U);
  float sign = reverse ? -1.0f : 1.0f;
  float origin = motor.command_position_rad;
  step(&motor, 5U);
  near(motor.command_position_rad, origin + sign * speed * 0.005f);
  near(motor.command_velocity_rad_s, sign * speed);
  unsigned elapsed = 5U;
  while (motor.command_position_rad != motor.target_position_rad) {
    step(&motor, 5U);
    elapsed += 5U;
    assert(elapsed <= duration);
  }
  assert(elapsed == duration);
  for (unsigned i = 0; i < 20U; i++) step(&motor, 5U);
  near(motor.command_position_rad, motor.target_position_rad);
  near(motor.command_velocity_rad_s, 0.0f);
}

static void test_retarget_and_velocity_mode(unsigned index)
{
  MotorAxisState motor = make_axis(index, -25.0f, -10.0f, 0.0f, 0U);
  step(&motor, 5U);
  near(motor.command_position_rad, -10.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.target_position_rad = -20.0f * MOTOR_DEG_TO_RAD;
  step(&motor, 5U);
  near(motor.command_position_rad, -20.0f * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.target_position_rad = 120.0f * MOTOR_DEG_TO_RAD;
  step(&motor, 5U);
  near(motor.command_position_rad, motor.cfg.position_max_deg * MOTOR_DEG_TO_RAD);
  near(motor.command_velocity_rad_s, 0.0f);

  motor.velocity_mode = 1U;
  motor.velocity_command_rad_s = -0.5f;
  step(&motor, 5U);
  near(motor.command_velocity_rad_s, -0.5f);
  motor.velocity_command_rad_s = 0.0f;
  step(&motor, 5U);
  near(motor.command_velocity_rad_s, 0.0f);
}

int main(void)
{
  MotorMock_Init(&s_drv, &s_mock);
  const ClockOps clk = { .get_tick_ms = mock_tick };
  DogController_Init(&s_ctrl, &s_drv, NULL, NULL, NULL, &clk);

  for (unsigned i = 0; i < MOTOR_COUNT; i++) {
    test_direct_pd_move(i, 0);
    test_direct_pd_move(i, 1);
    const float spans_deg[] = {90.0f, 90.0f, 180.0f};
    float span_rad = spans_deg[i % 3U] * MOTOR_DEG_TO_RAD;
    float speed = (i % 3U == 0U) ? 0.5f : 1.0f;
    unsigned expected_ms = (unsigned)(ceilf(span_rad / speed / 0.005f) * 5.0f);
    test_speed_ramp_move(i, 0, speed, expected_ms);
    test_speed_ramp_move(i, 1, speed, expected_ms);
    test_retarget_and_velocity_mode(i);
  }
  puts("PASS: 12-motor direct MIT PD and constant-speed position modes, limit clamping,");
  puts("      retargeting, native MIT frames and intact signed velocity mode.");
  return 0;
}
