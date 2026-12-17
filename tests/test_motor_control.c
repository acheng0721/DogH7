#include "main.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "motor_command.h"

static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus, uint16_t id, uint32_t length, const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t id);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t id);
static FDCAN_TypeDef fdcan1_regs, fdcan2_regs;
static FDCAN_HandleTypeDef hfdcan1 = {&fdcan1_regs}, hfdcan2 = {&fdcan2_regs};
#include "motor_control_under_test.inc"
#include "motor_can_under_test.inc"

static uint32_t tick;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t milliseconds) { tick += milliseconds; }
uint32_t HAL_FDCAN_GetError(void *handle)
{
  if (handle == &hfdcan1) return 42U;
  if (handle == &hfdcan2) return 84U;
  assert(0);
  return 0U;
}
static uint8_t transmitted[MOTOR_CAN_BUS_COUNT][64];
static uint16_t operations[128];
static unsigned operation_count;
static uint32_t transmissions[MOTOR_CAN_BUS_COUNT];
static HAL_StatusTypeDef tx_result[MOTOR_CAN_BUS_COUNT];
static uint8_t fail_mode_display_id, fail_enable_display_id;
static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus, uint16_t id, uint32_t length, const uint8_t *data)
{
  assert(bus < MOTOR_CAN_BUS_COUNT && id == 0x20 && length == FDCAN_DLC_BYTES_64);
  memcpy(transmitted[bus], data, sizeof(transmitted[bus]));
  transmissions[bus]++;
  return tx_result[bus];
}
static uint8_t display_id_of(uint8_t bus, uint8_t id)
{
  assert(bus < MOTOR_CAN_BUS_COUNT && id >= 1 && id <= 6);
  return (uint8_t)(bus * 6U + id);
}
static void record(uint8_t operation, uint8_t bus, uint8_t id)
{
  uint8_t display_id = display_id_of(bus, id);
  assert(operation_count < sizeof(operations) / sizeof(operations[0]));
  operations[operation_count++] = (uint16_t)(((uint16_t)operation << 8) | display_id);
}
static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t id)
{ record(0x40, bus, id); return display_id_of(bus, id) == fail_enable_display_id ? HAL_ERROR : HAL_OK; }
HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t id)
{ record(0x10, bus, id); return HAL_OK; }
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t id)
{ record(0x20, bus, id); return display_id_of(bus, id) == fail_mode_display_id ? HAL_TIMEOUT : HAL_OK; }
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t id)
{ record(0x30, bus, id); return HAL_OK; }

static void test_twelve_motor_dual_can(void)
{
  assert(MOTOR_COUNT == 12U && MOTOR_CAN_BUS_COUNT == 2U);
  assert(Motorevo_TryStartup() == HAL_OK);
  assert(operation_count == 4U * MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    assert(operations[2U * i] == (uint16_t)(0x1000U | (i + 1U)));
    assert(operations[2U * i + 1U] == (uint16_t)(0x2000U | (i + 1U)));
    assert(operations[2U * MOTOR_COUNT + 2U * i] == (uint16_t)(0x3000U | (i + 1U)));
    assert(operations[2U * MOTOR_COUNT + 2U * i + 1U] == (uint16_t)(0x4000U | (i + 1U)));
  }
  for (unsigned id = 1; id <= MOTOR_COUNT; id++)
  {
    operation_count = 0; fail_mode_display_id = (uint8_t)id;
    assert(Motorevo_TryStartup() == HAL_TIMEOUT);
    assert(operation_count == 2U * id); /* No motor enabled until all twelve mode replies succeed. */
  }
  fail_mode_display_id = 0;
  for (unsigned id = 1; id <= MOTOR_COUNT; id++)
  {
    operation_count = 0; fail_enable_display_id = (uint8_t)id;
    assert(Motorevo_TryStartup() == HAL_ERROR);
    assert(operation_count == 3U * MOTOR_COUNT + 2U * id);
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
      assert(operations[2U * MOTOR_COUNT + 2U * id + i] == (uint16_t)(0x1000U | (i + 1U)));
  }
  operation_count = 0; fail_enable_display_id = 0;

  motor_usb_control_started = 0;
  Motorevo_RunControlCycle(tick);
  static const uint8_t neutral[8] = {0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
    for (unsigned slot = 0; slot < 8; slot++)
      assert(!memcmp(transmitted[bus] + slot * 8, neutral, 8));

  motor_usb_control_started = 1;
  const float target[12] = {10,-20,-30,40,-50,25, 15,-25,-20,35,-45,15};
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].target_position_rad = motor_states[i].command_position_rad = target[i] * MOTOR_DEG_TO_RAD;
    motor_states[i].velocity_mode = 0;
    motor_states[i].position_speed_mode = 0;
  }
  uint32_t before0 = transmissions[0], before1 = transmissions[1];
  Motorevo_RunControlCycle(tick + 5);
  assert(transmissions[0] == before0 + 1 && transmissions[1] == before1 + 1);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    uint8_t expected[8];
    Motorevo_PackMit(target[i] * MOTOR_DEG_TO_RAD, 0, motor_states[i].mit_kp, motor_states[i].mit_kd,
                     0, &motor_states[i], expected);
    assert(!memcmp(transmitted[motor_states[i].bus] + (motor_states[i].id - 1U) * 8U, expected, 8));
  }
  for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
    for (unsigned slot = 6; slot < 8; slot++)
      assert(!memcmp(transmitted[bus] + slot * 8, neutral, 8));

  tx_result[0] = HAL_BUSY;
  tx_result[1] = HAL_BUSY;
  Motorevo_RunControlCycle(tick + 10);
  assert(motor_control_tx_busy_count == 2);
  for (unsigned i = 0; i < 6; i++) assert(motor_states[i].last_can_error == 42U);
  for (unsigned i = 6; i < 12; i++) assert(motor_states[i].last_can_error == 84U);
  tx_result[0] = tx_result[1] = HAL_OK;

  /* CAN timeout recovery works across all 12 motors on both buses. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].feedback_seen = 1;
    motor_states[i].last_feedback_tick = tick;
    motor_states[i].feedback_status = MOTOR_CAN_TIMEOUT_FAULT_MASK;
    motor_states[i].next_enable_retry_tick = 0;
  }
  Motorevo_ServiceFaultRecovery(tick);
  assert(operation_count == MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++) assert(operations[i] == (uint16_t)(0x3000U | (i + 1U)));
  Motorevo_ServiceFaultRecovery(tick + MOTOR_RECOVERY_ENABLE_DELAY_MS);
  assert(operation_count == 2U * MOTOR_COUNT);
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    assert(operations[MOTOR_COUNT + i] == (uint16_t)(0x4000U | (i + 1U)));
    assert(motor_states[i].fault_recovery_count == 1);
  }

  /* Over-torque smooth soft-landing protection: 60 ms debounce, zero-bang S-curve Kp fade -> strong Kd_damp -> latched neutral. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    float expected_limit = (i % 3U == 0U) ? 8.0f : ((i % 3U == 1U) ? 28.0f : 18.0f);
    assert(motor_states[i].torque_limit_nm == expected_limit);
    if (i % 3U == 0U)
    {
      assert(fabsf(motor_states[i].mit_kp - 18.0f) < 1e-4f);
      assert(fabsf(motor_states[i].mit_kd - 0.55f) < 1e-4f);
      assert(fabsf(motor_states[i].damp_kd - 1.60f) < 1e-4f);
    }
    else if (i % 3U == 1U)
    {
      assert(fabsf(motor_states[i].mit_kp - 90.0f) < 1e-4f);
      assert(fabsf(motor_states[i].mit_kd - 4.00f) < 1e-4f);
      assert(fabsf(motor_states[i].damp_kd - 9.00f) < 1e-4f);
    }
    else
    {
      assert(fabsf(motor_states[i].mit_kp - 90.0f) < 1e-4f);
      assert(fabsf(motor_states[i].mit_kd - 4.00f) < 1e-4f);
      assert(fabsf(motor_states[i].damp_kd - 7.00f) < 1e-4f);
    }
    motor_usb_control_started = 1U;
    motor_usb_motion_active = 1U;
    motor_usb_torque_latched = 0U;
    motor_usb_torque_report_pending = 0U;
    motor_usb_torque_trip_axis = '\0';
    motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_NONE;
    motor_usb_torque_still_ms = 0U;
    motor_usb_torque_hard_trip = 0U;
    uint32_t t = tick;
    for (unsigned j = 0; j < MOTOR_COUNT; j++)
    {
      motor_states[j].feedback_seen = 1U;
      motor_states[j].last_feedback_tick = t;
      motor_states[j].feedback_position_rad = -20.0f * MOTOR_DEG_TO_RAD;
      motor_states[j].feedback_velocity_rad_s = 0.5f;
      motor_states[j].feedback_torque_nm = 0.5f;
      motor_states[j].torque_over_ms = 0U;
      motor_states[j].torque_hard_over_ms = 0U;
      motor_states[j].torque_trip_overloaded = 0U;
      motor_states[j].control_output_suspended = 0U;
      motor_states[j].command_position_rad = motor_states[j].target_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
      motor_states[j].velocity_mode = 0U;
      motor_states[j].position_speed_mode = 0U;
    }
    motor_last_position_update_tick = t;

    /* Just under threshold must NOT trip. */
    t += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    motor_states[i].feedback_torque_nm = -(expected_limit - 0.05f);
    Motorevo_RunControlCycle(t);
    assert(motor_usb_control_started == 1U && motor_usb_torque_latched == 0U);
    assert(motor_states[i].torque_over_ms == 0U);

    /* Brief 55 ms (11 * 5 ms) spike must NOT trip (debounce = 60 ms). */
    motor_states[i].feedback_torque_nm = (i % 2U == 0U ? 1.0f : -1.0f) * (expected_limit + 0.05f);
    for (unsigned step = 0; step < 11U; step++)
    {
      t += 5U;
      for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
      Motorevo_RunControlCycle(t);
      assert(motor_usb_control_started == 1U && motor_usb_torque_latched == 0U);
    }

    /* 12th consecutive 5 ms tick (60 ms) trips into FADE_DAMP with ZERO t=0 torque cliff! */
    t += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    Motorevo_RunControlCycle(t);
    assert(motor_usb_control_started == 0U && motor_usb_motion_active == 0U);
    assert(motor_usb_torque_latched == 1U && motor_usb_torque_report_pending == 1U);
    assert(motor_usb_torque_trip_axis == motor_states[i].axis_label);
    assert(motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP);
    assert(motor_usb_torque_hard_trip == 0U);
    assert(motor_states[i].torque_trip_overloaded == 1U);
    unsigned other = (i + 1U) % MOTOR_COUNT;
    assert(motor_states[other].torque_trip_overloaded == 0U);
    uint8_t t0_frame[8];
    Motorevo_PackMit(-15.0f * MOTOR_DEG_TO_RAD, 0.0f,
                     motor_states[other].mit_kp, motor_states[other].mit_kd,
                     MOTOR_MIT_TORQUE, &motor_states[other], t0_frame);
    assert(!memcmp(transmitted[motor_states[other].bus] + (motor_states[other].id - 1U) * 8U, t0_frame, 8));

    /* At t_trip + 90 ms (midpoint of 180 ms tripped-axis S-curve), tripped axis outputs 50% Kp & blended pos/Kd. */
    t += 90U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    Motorevo_RunControlCycle(t);
    uint8_t mid_frame[8];
    Motorevo_PackMit(-17.5f * MOTOR_DEG_TO_RAD, 0.0f,
                     motor_states[i].mit_kp * 0.5f,
                     motor_states[i].mit_kd * 0.5f + motor_states[i].damp_kd * 0.5f,
                     MOTOR_MIT_TORQUE, &motor_states[i], mid_frame);
    assert(!memcmp(transmitted[motor_states[i].bus] + (motor_states[i].id - 1U) * 8U, mid_frame, 8));

    /* At t_trip + 400 ms (midpoint of 800 ms healthy-axis S-curve), healthy axis outputs 50% Kp while tripped axis is in pure damping. */
    t += 310U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    Motorevo_RunControlCycle(t);
    uint8_t healthy_mid[8];
    Motorevo_PackMit(-17.5f * MOTOR_DEG_TO_RAD, 0.0f,
                     motor_states[other].mit_kp * 0.5f,
                     motor_states[other].mit_kd * 0.5f + motor_states[other].damp_kd * 0.5f,
                     MOTOR_MIT_TORQUE, &motor_states[other], healthy_mid);
    assert(!memcmp(transmitted[motor_states[other].bus] + (motor_states[other].id - 1U) * 8U, healthy_mid, 8));

    /* At t_trip + 800 ms (after full S-curve fade), all 12 axes output pure strong passive damping. */
    t += 400U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    Motorevo_RunControlCycle(t);
    assert(motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP);
    for (unsigned j = 0; j < MOTOR_COUNT; j++)
    {
      uint8_t damp_frame[8];
      Motorevo_PackMit(motor_states[j].torque_hold_position_rad, 0.0f,
                       0.0f, motor_states[j].damp_kd, MOTOR_MIT_TORQUE, &motor_states[j], damp_frame);
      assert(!memcmp(transmitted[motor_states[j].bus] + (motor_states[j].id - 1U) * 8U, damp_frame, 8));
    }

    /* Once landed and still (< 0.08 rad/s) after 1000 ms for 350 ms, transitions to LATCHED neutral zero output. */
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].feedback_velocity_rad_s = 0.01f;
    t += 200U; /* t_trip + 1000 ms */
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
    Motorevo_RunControlCycle(t);
    assert(motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP);
    for (unsigned step = 0; step < 70U; step++)
    {
      t += 5U;
      for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = t;
      Motorevo_RunControlCycle(t);
    }
    assert(motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_LATCHED);
    for (unsigned bus = 0; bus < MOTOR_CAN_BUS_COUNT; bus++)
      for (unsigned slot = 0; slot < 8; slot++)
        assert(!memcmp(transmitted[bus] + slot * 8, neutral, 8));
    tick = t + 10U;
  }

  /* Hard 1.6x threshold requires 15 ms (3 ticks) debounce and still performs smooth fast fade (100 ms tripped / 300 ms healthy). */
  motor_usb_control_started = 1U;
  motor_usb_motion_active = 1U;
  motor_usb_torque_latched = 0U;
  motor_usb_torque_report_pending = 0U;
  motor_usb_torque_trip_axis = '\0';
  motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_NONE;
  motor_usb_torque_still_ms = 0U;
  motor_usb_torque_hard_trip = 0U;
  motor_last_position_update_tick = tick;
  for (unsigned j = 0; j < MOTOR_COUNT; j++)
  {
    motor_states[j].feedback_seen = 1U;
    motor_states[j].last_feedback_tick = tick;
    motor_states[j].feedback_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
    motor_states[j].command_position_rad = motor_states[j].target_position_rad = -12.0f * MOTOR_DEG_TO_RAD;
    motor_states[j].feedback_velocity_rad_s = 0.5f;
    motor_states[j].feedback_torque_nm = 0.2f;
    motor_states[j].torque_over_ms = 0U;
    motor_states[j].torque_hard_over_ms = 0U;
    motor_states[j].torque_trip_overloaded = 0U;
    motor_states[j].control_output_suspended = 0U;
  }
  motor_states[0].feedback_torque_nm = 13.0f; /* > 8.0 * 1.6 = 12.8 Nm */
  uint32_t ht = tick;
  for (unsigned step = 0; step < 2U; step++)
  {
    ht += 5U;
    for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = ht;
    Motorevo_RunControlCycle(ht);
    assert(motor_usb_torque_latched == 0U);
  }
  ht += 5U; /* 15 ms */
  for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = ht;
  Motorevo_RunControlCycle(ht);
  assert(motor_usb_torque_latched == 1U && motor_usb_torque_hard_trip == 1U);
  assert(motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP);
  /* Tripped axis finishes fast fade at +100 ms; healthy axis finishes at +300 ms. */
  ht += 100U;
  for (unsigned j = 0; j < MOTOR_COUNT; j++) motor_states[j].last_feedback_tick = ht;
  Motorevo_RunControlCycle(ht);
  uint8_t hard_damp[8];
  Motorevo_PackMit(motor_states[0].torque_hold_position_rad, 0.0f,
                   0.0f, motor_states[0].damp_kd, MOTOR_MIT_TORQUE, &motor_states[0], hard_damp);
  assert(!memcmp(transmitted[0], hard_damp, 8));

  motor_usb_torque_latched = 0U;
  motor_usb_torque_report_pending = 0U;
  motor_usb_torque_trip_axis = '\0';
  motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_NONE;
  motor_usb_torque_still_ms = 0U;
  motor_usb_torque_hard_trip = 0U;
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
  uint16_t p = Motorevo_MapU16(degrees * MOTOR_DEG_TO_RAD, -12.5f, 12.5f);
  uint16_t v = Motorevo_MapU12(velocity, -10, 10);
  uint8_t bytes[8] = {(uint8_t)(p>>8),(uint8_t)p,(uint8_t)(v>>4),(uint8_t)(v<<4),0,65,0,1};
  FDCAN_RxHeaderTypeDef header = {FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, motor_states[index].id};
  Motorevo_ProcessFeedbackFrame(motor_states[index].bus, &header, bytes);
}

/* Exercise each physical axis across its entire interval, in all three modes and both directions. */
static void test_axis_limit_control(void)
{
  const float lower[12] = {-30,-90,-90,-30,-90,-90, -30,-90,-90,-30,-90,-90};
  const float upper[12] = {60,0,90,60,0,90, 60,0,90,60,0,90};
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    assert(motor_states[i].position_min_deg == lower[i]);
    assert(motor_states[i].position_max_deg == upper[i]);
    for (unsigned mode = 0; mode < 3; mode++) /* 0=MIT PD, 1=pos+speed ramp, 2=velocity */
      for (unsigned reverse = 0; reverse < 2; reverse++)
      {
        MotorState_t motor = motor_states[i];
        float start = (reverse ? upper[i] : lower[i]) * MOTOR_DEG_TO_RAD;
        float endpoint = (reverse ? lower[i] : upper[i]) * MOTOR_DEG_TO_RAD;
        motor.command_position_rad = start;
        motor.target_position_rad = (mode == 2U) ? start : endpoint;
        motor.position_speed_rad_s = 0.3f;
        motor.velocity_mode = (mode == 2U) ? 1U : 0U;
        motor.position_speed_mode = (mode == 1U) ? 1U : 0U;
        motor.velocity_command_rad_s = reverse ? -0.3f : 0.3f;
        motor.feedback_seen = 1;
        uint8_t frame[8];
        for (unsigned n = 0; n < 2200; n++)
        {
          tick += 5;
          motor.last_feedback_tick = tick;
          motor.feedback_position_rad = motor.command_position_rad;
          float previous = motor.command_position_rad;
          Motorevo_RunMotorControl(&motor, tick, 0.005f, frame);
          assert(motor.command_position_rad >= lower[i] * MOTOR_DEG_TO_RAD);
          assert(motor.command_position_rad <= upper[i] * MOTOR_DEG_TO_RAD);
          if (mode != 0U)
            assert(fabsf(motor.command_position_rad - previous) <= 0.001501f);
          else
          {
            assert(fabsf(motor.command_position_rad - endpoint) < 0.00001f);
            assert(fabsf(motor.command_velocity_rad_s) < 0.00001f);
            assert(fabsf(native_velocity(frame)) < 0.003f);
          }
          float output = native_position(frame) / motor.gear_ratio * motor.direction * MOTOR_RAD_TO_DEG +
                         motor.drive_zero_angle_deg;
          assert(output >= lower[i] && output <= upper[i]);
        }
        assert(fabsf(motor.command_position_rad - endpoint) < 0.00001f);
        assert(fabsf(motor.command_velocity_rad_s) < 0.00001f);
        assert(fabsf(native_velocity(frame)) < 0.003f);
        if (mode == 2U)
        {
          motor.velocity_command_rad_s = -motor.velocity_command_rad_s;
          motor.feedback_position_rad = endpoint;
          motor.last_feedback_tick = tick += 5;
          Motorevo_RunMotorControl(&motor, tick, 0.005f, frame);
          assert(reverse ? motor.command_position_rad > endpoint : motor.command_position_rad < endpoint);
        }
      }
  }
  puts("PASS: 12 axes (A..F, a..f) limits, MIT PD / pos+speed / velocity modes and endpoint holds.");
}

int main(void)
{
  uint8_t frames[MOTOR_COUNT][8];
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].target_position_rad = motor_states[i].command_position_rad = -15.0f * MOTOR_DEG_TO_RAD;
    motor_states[i].velocity_mode = 1;
    motor_states[i].velocity_command_rad_s = 0.3f;
    Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  /* URDF-aligned directions: A/a +1(3:1), D/d -1(3:1), B/b -1, E/e +1, C/f +1, F/c -1 */
  assert(fabsf(native_velocity(frames[0]) - 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[1]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[2]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[3]) + 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[4]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[5]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[6]) - 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[7]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[8]) + 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[9]) + 0.9f) < 0.005f);
  assert(fabsf(native_velocity(frames[10]) - 0.3f) < 0.005f);
  assert(fabsf(native_velocity(frames[11]) - 0.3f) < 0.005f);

  const float sample_deg[12] = {30,-30,20, 30,-30,20, 30,-30,20, 30,-30,20};
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    motor_states[i].velocity_mode = 0;
    motor_states[i].position_speed_mode = 0;
    Motorevo_ResetPositionReference(&motor_states[i]);
    motor_states[i].target_position_rad = sample_deg[i] * MOTOR_DEG_TO_RAD;
  }
  for (unsigned step = 0; step < 10; step++)
  {
    tick += 5;
    for (unsigned i = 0; i < MOTOR_COUNT; i++)
      Motorevo_RunMotorControl(&motor_states[i], tick, 0.005f, frames[i]);
  }
  /* Knee drive zero = +60 deg -> URDF +30 deg is -30 deg from drive zero -> ±90 deg motor side. */
  assert(fabsf(native_position(frames[0]) * MOTOR_RAD_TO_DEG + 90) < 0.03f);
  assert(fabsf(native_position(frames[1]) * MOTOR_RAD_TO_DEG - 30) < 0.03f);
  assert(fabsf(native_position(frames[2]) * MOTOR_RAD_TO_DEG - 20) < 0.03f);
  assert(fabsf(native_position(frames[3]) * MOTOR_RAD_TO_DEG - 90) < 0.03f);
  assert(fabsf(native_position(frames[4]) * MOTOR_RAD_TO_DEG + 30) < 0.03f);
  assert(fabsf(native_position(frames[5]) * MOTOR_RAD_TO_DEG + 20) < 0.03f);
  assert(fabsf(native_position(frames[6]) * MOTOR_RAD_TO_DEG + 90) < 0.03f);
  assert(fabsf(native_position(frames[7]) * MOTOR_RAD_TO_DEG - 30) < 0.03f);
  assert(fabsf(native_position(frames[8]) * MOTOR_RAD_TO_DEG + 20) < 0.03f);
  assert(fabsf(native_position(frames[9]) * MOTOR_RAD_TO_DEG - 90) < 0.03f);
  assert(fabsf(native_position(frames[10]) * MOTOR_RAD_TO_DEG + 30) < 0.03f);
  assert(fabsf(native_position(frames[11]) * MOTOR_RAD_TO_DEG - 20) < 0.03f);

  const char *expected_labels = MOTOR_COMMAND_AXIS_LABELS;
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    MotorState_t *m = &motor_states[i];
    assert(m->axis_label == expected_labels[i]);
    assert(m->display_id == i + 1U);
    assert(m->bus == (i < 6U ? MOTOR_CAN_BUS_1 : MOTOR_CAN_BUS_2));
    assert(m->id == (i % 6U) + 1U);
    feedback(i, (sample_deg[i] - m->drive_zero_angle_deg) * m->gear_ratio * m->direction,
             0.3f * m->gear_ratio * m->direction);
    assert(Motorevo_FindMotorIndex(m->bus, m->id) == (int)i);
    if (i >= 6)
    {
      /* Rear legs a..f inherit front legs A..F parameters (rear hip-roll c/f negate C/F). */
      MotorState_t *front = &motor_states[i - 6];
      assert(m->gear_ratio == front->gear_ratio);
      assert(m->direction == (i % 3U == 2U ? -front->direction : front->direction));
      assert(m->drive_zero_angle_deg == front->drive_zero_angle_deg);
      assert(m->position_min_deg == front->position_min_deg);
      assert(m->position_max_deg == front->position_max_deg);
      assert(m->mit_kp == front->mit_kp && m->mit_kd == front->mit_kd);
      assert(!memcmp(m->range, front->range, sizeof(*m->range)));
    }
  }
  assert(Motorevo_FindMotorIndex(0, 0) == -1 && Motorevo_FindMotorIndex(0, 7) == -1);
  assert(Motorevo_FindMotorIndex(1, 0) == -1 && Motorevo_FindMotorIndex(1, 7) == -1);

  float position_lsb_deg = (MOTOR_THETA_MAX - MOTOR_THETA_MIN) / 65535.0f * MOTOR_RAD_TO_DEG;
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
    assert(fabsf(motor_states[i].feedback_position_rad * MOTOR_RAD_TO_DEG - sample_deg[i]) <
           position_lsb_deg / motor_states[i].gear_ratio + 0.0001f);

  /* Drive mechanical zero (0 deg motor-side) must report +60 deg for knees and 0 deg for hips/rolls. */
  for (unsigned i = 0; i < MOTOR_COUNT; i++)
  {
    feedback(i, 0.0f, 0.0f);
    assert(fabsf(motor_states[i].feedback_position_rad * MOTOR_RAD_TO_DEG -
                 motor_states[i].drive_zero_angle_deg) <
           position_lsb_deg / motor_states[i].gear_ratio + 0.0001f);
  }

  for (unsigned index = 0; index < MOTOR_COUNT; index++)
    for (int angle = -110; angle <= 80; angle += 5)
      for (int velocity = -1; velocity <= 1; velocity++)
      {
        MotorState_t *m = &motor_states[index];
        Motorevo_PackMit(angle * MOTOR_DEG_TO_RAD, velocity * 0.5f, 30, 2, 0, m, frames[index]);
        float output = native_position(frames[index]) / m->gear_ratio * m->direction * MOTOR_RAD_TO_DEG +
                       m->drive_zero_angle_deg;
        assert(output >= m->position_min_deg && output <= m->position_max_deg);
        assert(fabsf(native_velocity(frames[index]) - velocity * 0.5f * m->gear_ratio * m->direction) < 0.005f);
      }

  test_twelve_motor_dual_can();
  puts("PASS: twelve motor conversions, dual-FDCAN broadcast slots, startup rollback and timeout recovery.");
  test_axis_limit_control();
  return 0;
}
