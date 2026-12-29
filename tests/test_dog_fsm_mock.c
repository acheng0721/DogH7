/*
 * Host-side end-to-end FSM verification using ONLY pure App/ + Middleware/ + MotorMock
 * (zero STM32 HAL headers, zero modifications to App/).
 *
 * Exercises:
 *   INIT -> IDLE -> RUNNING (stand) -> STANDING (SZ hold)
 *        -> RUNNING -> position out-of-limits protection -> STANDING
 *        -> RUNNING -> over-torque debounce & cubic S-curve FAULT_DAMPING -> ESTOP
 *        -> ESTOP command rejection -> SZ recovery -> IDLE -> RUNNING
 */
#include "dog_controller.h"
#include "dog_fsm.h"
#include "log.h"
#include "motor_mock.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  int connected;
  uint32_t session;
  uint8_t rx_buf[2048];
  uint32_t rx_head;
  uint32_t rx_tail;
  char tx_buf[65536];
  uint32_t tx_len;
} MockComm;

static void mc_service(void *ctx) { (void)ctx; }
static int mc_connected(void *ctx) { return ((MockComm *)ctx)->connected; }
static uint32_t mc_session(void *ctx) { return ((MockComm *)ctx)->session; }

static uint32_t mc_read(void *ctx, uint8_t *dst, uint32_t cap, uint32_t *sess)
{
  MockComm *c = (MockComm *)ctx;
  if (sess != NULL) *sess = c->session;
  uint32_t avail = c->rx_head - c->rx_tail;
  uint32_t n = (avail < cap) ? avail : cap;
  for (uint32_t i = 0U; i < n; i++) {
    dst[i] = c->rx_buf[c->rx_tail++ % sizeof(c->rx_buf)];
  }
  return n;
}

static int mc_send(void *ctx, const char *data, uint32_t len)
{
  MockComm *c = (MockComm *)ctx;
  if (!c->connected || c->tx_len + len >= sizeof(c->tx_buf)) return 0;
  memcpy(c->tx_buf + c->tx_len, data, len);
  c->tx_len += len;
  c->tx_buf[c->tx_len] = '\0';
  return 1;
}

static void mc_discard(void *ctx)
{
  MockComm *c = (MockComm *)ctx;
  c->rx_tail = c->rx_head;
  c->session++;
}

static const CommTransportOps s_mock_comm_ops = {
  .service       = mc_service,
  .connected     = mc_connected,
  .session       = mc_session,
  .read          = mc_read,
  .send          = mc_send,
  .discard_input = mc_discard
};

static uint32_t s_now_ms = 1000U;
static uint32_t mock_get_tick(void *ctx) { (void)ctx; return s_now_ms; }
static void mock_delay_ms(void *ctx, uint32_t ms) { (void)ctx; s_now_ms += ms; }
static void mock_wait_irq(void *ctx) { (void)ctx; }

static char s_log_capture[4096];
static size_t s_log_len;

static void test_log_sink(const char *text, size_t len, void *ctx)
{
  (void)ctx;
  if (s_log_len + len < sizeof(s_log_capture)) {
    memcpy(s_log_capture + s_log_len, text, len);
    s_log_len += len;
    s_log_capture[s_log_len] = '\0';
  }
}

static void comm_push_cmd(MockComm *mc, const char *cmd)
{
  size_t len = strlen(cmd);
  for (size_t i = 0; i < len; i++) {
    mc->rx_buf[mc->rx_head++ % sizeof(mc->rx_buf)] = (uint8_t)cmd[i];
  }
}

static void comm_clear_tx(MockComm *mc)
{
  mc->tx_len = 0U;
  mc->tx_buf[0] = '\0';
}

static void push_all_axes_feedback(MotorMockCtx *mock, const DogController *ctrl,
                                   const float pos_deg[MOTOR_COUNT],
                                   const float vel_rad_s[MOTOR_COUNT],
                                   const float torque_nm[MOTOR_COUNT])
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    assert(MotorMock_PushAxisFeedback(mock, &ctrl->axes[i].cfg, ctrl->axes[i].position_zero_rad,
                                      pos_deg[i] * MOTOR_DEG_TO_RAD, vel_rad_s[i],
                                      torque_nm[i], 32, 0x0001U));
  }
}

static void test_knee_power_cycle(void)
{
  const float reboot[MOTOR_COUNT] = {
    121.17f, -34.39f, 0.71f, 121.03f, -34.17f, 1.28f,
    120.67f, -34.04f, 1.15f, 120.70f, -33.78f, 1.17f
  };
  const float previous[] = {-15.51f, -15.63f, -16.00f, -15.96f};
  const float older[MOTOR_COUNT] = {
    115.65f, -38.76f, 4.05f, 115.56f, -31.14f, 0.91f,
    115.81f, -31.18f, 0.97f, 115.70f, -31.68f, 1.19f
  };
  const float lean[MOTOR_COUNT] = {
    128.35f, -38.20f, -2.70f, 128.34f, -38.22f, 0.91f,
    122.82f, -34.33f, 0.86f, 122.90f, -34.22f, 1.17f
  };
  const float before_lean[] = {-8.32f, -8.33f, -13.85f, -13.77f};
  const float level[MOTOR_COUNT] = {
    128.83f, -39.05f, 1.19f, 129.51f, -37.04f, 1.69f,
    129.42f, -37.26f, 2.55f, 128.97f, -37.39f, 1.96f
  };
  enum { STAND297, STAND305, LEAN, LEVEL, LOADED, MIXED_POSE, MIXED, MOVING, FAULT, STALE, NORMAL, LATE, WRONG_POSE, OVERLOAD };
  for (int scenario = STAND297; scenario <= OVERLOAD; ++scenario) {
    DogController ctrl;
    MotorDriver drv;
    MotorMockCtx mock;
    MockComm mc = {0};
    CommTransport comm = { .ops = &s_mock_comm_ops, .ctx = &mc };
    ClockOps clk = { .get_tick_ms = mock_get_tick };
    MotorMock_Init(&drv, &mock);
    DogController_Init(&ctrl, &drv, NULL, NULL, &comm, &clk);
    DogController_MarkReady(&ctrl, s_now_ms);
    const float *raw = reboot;
    if (scenario == STAND305) raw = older;
    if (scenario == LEAN || scenario == MIXED_POSE || scenario == LOADED) raw = lean;
    if (scenario == LEVEL) raw = level;
    if (scenario == LATE) s_now_ms += KNEE_BOOT_CHECK_MS;
    for (unsigned elapsed = 0; elapsed <= 300; elapsed += 5) {
      for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (scenario == STALE && i == 9 && elapsed >= 100 && elapsed <= 200) continue;
        float angle = raw[i];
        if (scenario == LOADED && i == 6) angle = 125.54f;
        if (scenario == LOADED && i == 9) angle = 124.43f;
        if (scenario == MIXED_POSE && i == 9) angle = level[i];
        if (scenario == MIXED && i == 9) angle = -16;
        if (scenario == WRONG_POSE && i == 1) angle = -70;
        if (scenario == NORMAL && i % 3 == 0 && elapsed < 100) angle = -16;
        /* Always inject the original drive bytes, even after recovery. */
        assert(MotorMock_PushAxisFeedback(&mock, &ctrl.axes[i].cfg, 0.0f, angle * MOTOR_DEG_TO_RAD,
                                          scenario == MOVING && i == 3 ? 0.1f : 0.0f,
                                          scenario == OVERLOAD && i == 0 ? 15.0f : 0.0f, 24,
                                          scenario == FAULT && i == 6 ? 3U : 1U));
      }
      DogController_StepMainLoop(&ctrl);
      assert(ctrl.fsm.state == DOG_STATE_IDLE && mock.zero_start_count == 0);
      if (elapsed < MOTOR_ZERO_STATIONARY_MS || scenario > LOADED) {
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) assert(ctrl.axes[i].position_zero_rad == 0);
      }
      s_now_ms += 5;
    }
    if (scenario > LOADED) {
      assert(DogController_PositionOutsideLimits(&ctrl.axes[0]));
      continue;
    }
    mc.connected = 1;
    comm_push_cmd(&mc, "QZ");
    DogController_StepMainLoop(&ctrl);
    assert(strstr(mc.tx_buf, "KNEE_BOOT A subtract=+136.67 deg RAM"));
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
      MotorAxisState *axis = &ctrl.axes[i];
      assert(!DogController_PositionOutsideLimits(axis));
      if (i % 3 != 0) {
        assert(axis->position_zero_rad == 0);
        continue;
      }
      float kp, kd;
      MotorMock_DecodeLastMitSlot(&mock, &axis->cfg, 0, NULL, NULL, &kp, &kd, NULL);
      assert(kp < 0.01f && kd < 0.01f);
      float expected = raw[i] - 136.667f;
      if (scenario == STAND297) expected = previous[i/3];
      if (scenario == LEAN) expected = before_lean[i/3];
      if (scenario == LOADED && i == 6) expected = -11.13f;
      if (scenario == LOADED && i == 9) expected = -12.24f;
      assert(fabsf(axis->feedback_position_rad * MOTOR_RAD_TO_DEG - expected) < 0.03f);
    }
    if (scenario != STAND297 && scenario != LEAN) continue;
    comm_clear_tx(&mc);
    comm_push_cmd(&mc, scenario == LEAN ?
        "AL-8.32BL-38.20CL-2.70DL-8.33EL-38.22FL0.91aL-13.85bL-34.33cL0.86dL-13.77eL-34.22fL1.17Z" :
        "AL-15.51BL-34.39CL0.71DL-15.63EL-34.17FL1.28aL-16bL-34.04cL1.15dL-15.96eL-33.78fL1.17Z");
    s_now_ms += 5;
    DogController_StepMainLoop(&ctrl);
    assert(ctrl.fsm.state == DOG_STATE_RUNNING && !strstr(mc.tx_buf, "ERR "));
    for (unsigned i = 0; i < MOTOR_COUNT; i += 3) {
      float native, kp;
      MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[i].cfg, 0, &native, NULL, &kp, NULL, NULL);
      assert(fabsf(native * MOTOR_RAD_TO_DEG - raw[i]) < 0.03f && kp > 19.0f);
    }
    /* A subsequent drive reset must trip protection, never auto-remap mid-motion. */
    assert(MotorMock_PushAxisFeedback(&mock, &ctrl.axes[0].cfg, 0, -16 * MOTOR_DEG_TO_RAD, 0, 0, 24, 1));
    s_now_ms += 5;
    DogController_StepMainLoop(&ctrl);
    assert(strstr(mc.tx_buf, "ERR POS_LIMIT A") && ctrl.axes[0].control_output_suspended);
  }
  s_now_ms = 0;
  puts("PASS: cold-start knee offsets, native MIT continuity and invalid pose rejection.");
}

int main(void)
{
  DogController ctrl;
  MotorDriver drv;
  MotorMockCtx mock;
  MockComm mc = { .connected = 1, .session = 1U };
  CommTransport comm = { .ops = &s_mock_comm_ops, .ctx = &mc };
  ClockOps clk = { .get_tick_ms = mock_get_tick, .delay_ms = mock_delay_ms, .wait_irq = mock_wait_irq };

  Log_Init(LOG_LEVEL_INFO, test_log_sink, NULL);
  test_knee_power_cycle();
  MotorMock_Init(&drv, &mock);
  DogController_Init(&ctrl, &drv, NULL, NULL, &comm, &clk);

  /* 1. Boot starts in INIT; motion commands are rejected until startup succeeds. */
  assert(ctrl.fsm.state == DOG_STATE_INIT);
  assert(DogController_StartBuses(&ctrl) == BSP_OK);
  assert(mock.bus_init_count[0] == 1U && mock.bus_init_count[1] == 1U);
  assert(DogController_TryStartup(&ctrl) == BSP_OK);
  DogController_MarkReady(&ctrl, s_now_ms);
  assert(ctrl.fsm.state == DOG_STATE_IDLE);
  assert(strstr(s_log_capture, "INIT -> IDLE") != NULL);

  /* Verify IDLE emits neutral MIT slots (kp=0, kd=0). */
  float pos_deg[MOTOR_COUNT] = {30, -45, 0, 30, -45, 0, 30, -45, 0, 30, -45, 0};
  float vel_rad[MOTOR_COUNT] = {0};
  float torque[MOTOR_COUNT]  = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};

  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  float kp_out = 0.0f, kd_out = 0.0f;
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[0].cfg, 0.0f, NULL, NULL, &kp_out, &kd_out, NULL);
  assert(kp_out < 0.01f && kd_out < 0.01f);

  /* 2. Standing command transitions IDLE -> RUNNING with full PD stiffness. */
  const char *stand_cmd =
      "AL20.0BL-45.0CL0.0DL20.0EL-45.0FL0.0aL20.0bL-45.0cL0.0dL20.0eL-45.0fL0.0Z";
  comm_clear_tx(&mc);
  comm_push_cmd(&mc, stand_cmd);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_RUNNING);
  assert(strstr(mc.tx_buf, "ERR ") == NULL);
  float cmd_pos = 0.0f;
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[0].cfg, 0.0f, &cmd_pos, NULL, &kp_out, &kd_out, NULL);
  assert(fabsf(cmd_pos * MOTOR_RAD_TO_DEG - 20.0f) < 0.2f);
  assert(fabsf(kp_out - 19.5f) < 0.2f);
  assert(fabsf(kd_out - 0.55f) < 0.05f);

  /* Update simulated pose to standing angle, then send SZ -> STANDING (holds position). */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    pos_deg[i] = (i % 3U == 0U) ? 20.0f : ((i % 3U == 1U) ? -45.0f : 0.0f);
  }
  comm_push_cmd(&mc, "SZ");
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_STANDING);
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[0].cfg, 0.0f, NULL, NULL, &kp_out, &kd_out, NULL);
  assert(fabsf(kp_out - 19.5f) < 0.2f); /* Still actively holding stance in STANDING. */

  /* 3. Position out-of-limits during RUNNING suspends axis, reports ERR POS_LIMIT, and transitions to STANDING. */
  comm_clear_tx(&mc);
  comm_push_cmd(&mc, stand_cmd);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_RUNNING);

  pos_deg[3] = 71.0f; /* Axis D exceeds +65 + 5 deg margin */
  comm_clear_tx(&mc);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(strstr(mc.tx_buf, "ERR POS_LIMIT D\r\n") != NULL);
  assert(ctrl.fsm.state == DOG_STATE_STANDING);
  assert(ctrl.axes[3].control_output_suspended == 1U);

  /* Bring axis D back in range and resume RUNNING. */
  pos_deg[3] = 20.0f;
  comm_clear_tx(&mc);
  comm_push_cmd(&mc, stand_cmd);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_RUNNING);
  assert(ctrl.axes[3].control_output_suspended == 0U);

  /* 4. Over-torque soft protection: brief 30 ms spike ignored, sustained 60 ms triggers FAULT_DAMPING. */
  torque[0] = 12.5f; /* Knee A limit is 11.5 Nm */
  for (unsigned step = 0U; step < 6U; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
    assert(ctrl.fsm.state == DOG_STATE_RUNNING);
  }
  /* Drop back below limit -> debounce resets. */
  torque[0] = 2.0f;
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_RUNNING && ctrl.axes[0].torque_over_ms == 0U);

  /* Sustained 60 ms (12 * 5 ms) overload trips into FAULT_DAMPING. */
  torque[0] = 12.5f;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) vel_rad[i] = 0.4f;
  comm_clear_tx(&mc);
  for (unsigned step = 0U; step < 12U; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
  }
  assert(ctrl.fsm.state == DOG_STATE_FAULT_DAMPING);
  assert(strstr(s_log_capture, "RUNNING -> FAULT_DAMPING") != NULL);

  /* Next host service emits ERR TORQUE A. */
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(strstr(mc.tx_buf, "ERR TORQUE A\r\n") != NULL);

  /* Mid-fade check (~400 ms into descent): tripped axis A is already at pure damping (kp=0, kd=1.6),
   * while healthy thigh B (800 ms fade) still carries partial Kp (~45 Nm/rad). */
  for (unsigned step = 0U; step < 80U; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
  }
  assert(ctrl.fsm.state == DOG_STATE_FAULT_DAMPING);
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[0].cfg, 0.0f, NULL, NULL, &kp_out, &kd_out, NULL);
  assert(kp_out < 0.1f && fabsf(kd_out - 1.60f) < 0.05f);
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[1].cfg, 0.0f, NULL, NULL, &kp_out, &kd_out, NULL);
  assert(kp_out > 35.0f && kp_out < 55.0f);

  /* Robot settles still after 1000 ms -> transitions FAULT_DAMPING -> ESTOP with neutral output. */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) {
    vel_rad[i] = 0.01f;
    torque[i]  = 0.2f;
  }
  for (unsigned step = 0U; step < 220U && ctrl.fsm.state != DOG_STATE_ESTOP; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
  }
  assert(ctrl.fsm.state == DOG_STATE_ESTOP);
  assert(strstr(s_log_capture, "FAULT_DAMPING -> ESTOP") != NULL);

  /* Run one more cycle in ESTOP -> verify neutral zero-stiffness MIT output. */
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  MotorMock_DecodeLastMitSlot(&mock, &ctrl.axes[1].cfg, 0.0f, NULL, NULL, &kp_out, &kd_out, NULL);
  assert(kp_out < 0.01f && kd_out < 0.01f);

  /* 5. ESTOP rejects motion commands until SZ clears it back to IDLE. */
  comm_clear_tx(&mc);
  comm_push_cmd(&mc, stand_cmd);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(strstr(mc.tx_buf, "ERR TORQUE A\r\n") != NULL);
  assert(ctrl.fsm.state == DOG_STATE_ESTOP);

  comm_clear_tx(&mc);
  comm_push_cmd(&mc, "SZ");
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_IDLE);
  assert(strstr(s_log_capture, "ESTOP -> IDLE") != NULL);

  /* 6. After SZ recovery, standing command cleanly enters RUNNING again. */
  comm_clear_tx(&mc);
  comm_push_cmd(&mc, stand_cmd);
  s_now_ms += 5U;
  push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
  DogController_StepMainLoop(&ctrl);
  assert(ctrl.fsm.state == DOG_STATE_RUNNING);
  assert(strstr(mc.tx_buf, "ERR ") == NULL);

  /* 7. Hard 1.6x overload trips in 15 ms and reaches ESTOP at max 3000 ms timeout even if moving. */
  torque[6] = 19.0f; /* Rear knee a > 11.5 * 1.6 = 18.4 Nm */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++) vel_rad[i] = 0.5f;
  for (unsigned step = 0U; step < 3U; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
  }
  assert(ctrl.fsm.state == DOG_STATE_FAULT_DAMPING && ctrl.torque_hard_trip == 1U);
  for (unsigned step = 0U; step < 610U && ctrl.fsm.state != DOG_STATE_ESTOP; step++) {
    s_now_ms += 5U;
    push_all_axes_feedback(&mock, &ctrl, pos_deg, vel_rad, torque);
    DogController_StepMainLoop(&ctrl);
  }
  assert(ctrl.fsm.state == DOG_STATE_ESTOP);

  puts("PASS: Host Mock FSM (INIT -> IDLE -> RUNNING -> STANDING -> POS_LIMIT -> FAULT_DAMPING -> ESTOP -> SZ recovery).");
  return 0;
}
