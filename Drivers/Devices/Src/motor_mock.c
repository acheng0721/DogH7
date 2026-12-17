#include "motor_mock.h"
#include "motor_motorevo.h"
#include <stddef.h>
#include <string.h>

static void record_op(MotorMockCtx *ctx, uint8_t op, uint8_t bus, uint8_t node_id)
{
  if (ctx->op_count < MOTOR_MOCK_MAX_OPS) {
    ctx->ops[ctx->op_count].op      = op;
    ctx->ops[ctx->op_count].bus     = bus;
    ctx->ops[ctx->op_count].node_id = node_id;
    ctx->op_count++;
  }
}

static BspStatus mock_init_bus(MotorDriver *drv, uint8_t bus)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES) return BSP_INVALID_PARAM;
  ctx->bus_init_count[bus]++;
  return BSP_OK;
}

static BspStatus mock_restart_bus(MotorDriver *drv, uint8_t bus)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES) return BSP_INVALID_PARAM;
  ctx->bus_restart_count[bus]++;
  if (ctx->restart_result[bus] == BSP_OK) {
    ctx->bus_off[bus] = 0U;
  }
  return ctx->restart_result[bus];
}

static BspStatus mock_enable(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  record_op(ctx, MOTOR_MOCK_OP_ENABLE, bus, node_id);
  if (ctx->fail_enable_node_id != 0U &&
      ctx->fail_enable_bus == bus &&
      ctx->fail_enable_node_id == node_id) {
    return BSP_ERROR;
  }
  return BSP_OK;
}

static BspStatus mock_disable(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  record_op(ctx, MOTOR_MOCK_OP_DISABLE, bus, node_id);
  return BSP_OK;
}

static BspStatus mock_clear_fault(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  record_op(ctx, MOTOR_MOCK_OP_CLEAR_FAULT, bus, node_id);
  return BSP_OK;
}

static BspStatus mock_set_mit_mode(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                                   uint32_t timeout_ms,
                                   MotorRxFeedbackCb on_feedback,
                                   MotorIdleCb on_idle,
                                   void *cb_ctx)
{
  (void)timeout_ms;
  (void)on_feedback;
  (void)on_idle;
  (void)cb_ctx;
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  record_op(ctx, MOTOR_MOCK_OP_SET_MIT, bus, node_id);
  if (ctx->fail_mode_node_id != 0U &&
      ctx->fail_mode_bus == bus &&
      ctx->fail_mode_node_id == node_id) {
    return BSP_TIMEOUT;
  }
  return BSP_OK;
}

static BspStatus mock_send_mit_broadcast(MotorDriver *drv, uint8_t bus,
                                         const uint8_t frame[MOTOR_BROADCAST_FRAME_SIZE])
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES) return BSP_INVALID_PARAM;
  memcpy(ctx->last_broadcast[bus], frame, MOTOR_BROADCAST_FRAME_SIZE);
  ctx->broadcast_tx_count[bus]++;
  return ctx->tx_result[bus];
}

static int mock_poll_feedback(MotorDriver *drv, uint8_t bus, MotorFeedbackFrame *out_frame)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES || out_frame == NULL) return 0;
  if (ctx->rx_head[bus] == ctx->rx_tail[bus]) return 0;
  *out_frame = ctx->rx_queue[bus][ctx->rx_tail[bus] % MOTOR_MOCK_RX_QUEUE];
  ctx->rx_tail[bus]++;
  return 1;
}

static BspStatus mock_set_zero_start(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                                     uint32_t *out_tx_token)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (ctx->zero_start_status != BSP_OK) {
    return ctx->zero_start_status;
  }
  record_op(ctx, MOTOR_MOCK_OP_SET_ZERO, bus, node_id);
  ctx->zero_start_count++;
  ctx->last_zero_bus = bus;
  ctx->last_zero_node_id = node_id;
  ctx->zero_tx_pending = 1U;
  ctx->zero_tx_ok = 0U;
  if (out_tx_token != NULL) *out_tx_token = 1U;
  return BSP_OK;
}

static BspStatus mock_set_zero_poll(MotorDriver *drv, uint8_t bus, uint32_t tx_token,
                                    int abort_if_pending, int *out_pending, int *out_tx_ok)
{
  (void)bus;
  (void)tx_token;
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (ctx->zero_tx_pending != 0U) {
    if (abort_if_pending) {
      ctx->zero_abort_count++;
      ctx->zero_tx_pending = 0U;
    }
    if (out_pending != NULL) *out_pending = 1;
    if (out_tx_ok != NULL) *out_tx_ok = 0;
    return BSP_OK;
  }
  if (out_pending != NULL) *out_pending = 0;
  if (out_tx_ok != NULL) *out_tx_ok = ctx->zero_tx_ok ? 1 : 0;
  return BSP_OK;
}

static BspStatus mock_check_bus_off(MotorDriver *drv, uint8_t bus, int *out_bus_off)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES || out_bus_off == NULL) return BSP_INVALID_PARAM;
  *out_bus_off = ctx->bus_off[bus] ? 1 : 0;
  return BSP_OK;
}

static uint32_t mock_get_bus_error(MotorDriver *drv, uint8_t bus)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES) return 0U;
  return ctx->bus_error[bus];
}

static BspStatus mock_get_bus_diag(MotorDriver *drv, uint8_t bus, MotorBusDiag *out_diag)
{
  MotorMockCtx *ctx = (MotorMockCtx *)drv->ctx;
  if (bus >= MOTOR_MOCK_MAX_BUSES || out_diag == NULL) return BSP_INVALID_PARAM;
  memset(out_diag, 0, sizeof(*out_diag));
  out_diag->bus_off = ctx->bus_off[bus];
  return BSP_OK;
}

const MotorDriverOps g_motor_mock_ops = {
  .init_bus           = mock_init_bus,
  .restart_bus        = mock_restart_bus,
  .enable             = mock_enable,
  .disable            = mock_disable,
  .clear_fault        = mock_clear_fault,
  .set_mit_mode       = mock_set_mit_mode,
  .send_mit_broadcast = mock_send_mit_broadcast,
  .poll_feedback      = mock_poll_feedback,
  .parse_feedback     = Motorevo_ParseFeedbackSlot,
  .pack_mit           = Motorevo_PackMitSlot,
  .pack_raw_mit       = Motorevo_PackRawMitSlot,
  .fill_neutral_slot  = Motorevo_FillNeutralSlot,
  .set_zero_start     = mock_set_zero_start,
  .set_zero_poll      = mock_set_zero_poll,
  .check_bus_off      = mock_check_bus_off,
  .get_bus_error      = mock_get_bus_error,
  .get_bus_diag       = mock_get_bus_diag
};

void MotorMock_Init(MotorDriver *drv, MotorMockCtx *ctx)
{
  memset(ctx, 0, sizeof(*ctx));
  drv->ops = &g_motor_mock_ops;
  drv->ctx = ctx;
}

void MotorMock_ClearOps(MotorMockCtx *ctx)
{
  ctx->op_count = 0U;
}

int MotorMock_PushFeedbackFrame(MotorMockCtx *ctx, const MotorFeedbackFrame *frame)
{
  if (ctx == NULL || frame == NULL || frame->bus >= MOTOR_MOCK_MAX_BUSES) return 0;
  uint8_t bus = frame->bus;
  if ((ctx->rx_head[bus] - ctx->rx_tail[bus]) >= MOTOR_MOCK_RX_QUEUE) return 0;
  ctx->rx_queue[bus][ctx->rx_head[bus] % MOTOR_MOCK_RX_QUEUE] = *frame;
  ctx->rx_head[bus]++;
  return 1;
}

int MotorMock_PushAxisFeedback(MotorMockCtx *ctx,
                               const MotorAxisConfig *cfg,
                               float position_zero_rad,
                               float output_pos_rad,
                               float output_vel_rad_s,
                               float torque_nm,
                               int16_t temp_c,
                               uint16_t status)
{
  if (ctx == NULL || cfg == NULL) return 0;
  float motor_pos = (output_pos_rad + position_zero_rad - cfg->drive_zero_angle_deg * MOTOR_DEG_TO_RAD)
                    * cfg->gear_ratio * cfg->direction;
  float motor_vel = output_vel_rad_s * cfg->gear_ratio * cfg->direction;
  uint16_t p = Motorevo_MapU16(motor_pos, cfg->range->theta_min, cfg->range->theta_max);
  uint16_t v = Motorevo_MapU12(motor_vel, cfg->range->velocity_min, cfg->range->velocity_max);
  uint16_t t = Motorevo_MapU12(torque_nm, cfg->range->torque_min, cfg->range->torque_max);

  MotorFeedbackFrame fb = {0};
  fb.bus         = cfg->bus;
  fb.id          = cfg->id;
  fb.is_extended = 0U;
  fb.is_remote   = 0U;
  fb.length      = 8U;
  fb.data[0]     = (uint8_t)(p >> 8);
  fb.data[1]     = (uint8_t)(p & 0xFFU);
  fb.data[2]     = (uint8_t)(v >> 4);
  fb.data[3]     = (uint8_t)(((v & 0x0FU) << 4) | ((t >> 8) & 0x0FU));
  fb.data[4]     = (uint8_t)(t & 0xFFU);
  fb.data[5]     = (uint8_t)(temp_c + 40);
  fb.data[6]     = (uint8_t)(status >> 8);
  fb.data[7]     = (uint8_t)(status & 0xFFU);
  return MotorMock_PushFeedbackFrame(ctx, &fb);
}

void MotorMock_DecodeLastMitSlot(const MotorMockCtx *ctx,
                                 const MotorAxisConfig *cfg,
                                 float position_zero_rad,
                                 float *out_pos_rad,
                                 float *out_vel_rad_s,
                                 float *out_kp,
                                 float *out_kd,
                                 float *out_torque_nm)
{
  const uint8_t *slot = &ctx->last_broadcast[cfg->bus][((uint32_t)cfg->id - 1U) * 8U];
  uint16_t p_raw  = ((uint16_t)slot[0] << 8) | slot[1];
  uint16_t v_raw  = ((uint16_t)slot[2] << 4) | ((slot[3] >> 4) & 0x0FU);
  uint16_t kp_raw = ((uint16_t)(slot[3] & 0x0FU) << 8) | slot[4];
  uint16_t kd_raw = ((uint16_t)slot[5] << 4) | ((slot[6] >> 4) & 0x0FU);
  uint16_t t_raw  = ((uint16_t)(slot[6] & 0x0FU) << 8) | slot[7];

  float motor_pos = Motorevo_UnmapU16(p_raw, cfg->range->theta_min, cfg->range->theta_max);
  float motor_vel = Motorevo_UnmapU12(v_raw, cfg->range->velocity_min, cfg->range->velocity_max);

  if (out_pos_rad != NULL) {
    *out_pos_rad = motor_pos / cfg->gear_ratio * cfg->direction
                   + cfg->drive_zero_angle_deg * MOTOR_DEG_TO_RAD - position_zero_rad;
  }
  if (out_vel_rad_s != NULL) {
    *out_vel_rad_s = motor_vel / cfg->gear_ratio * cfg->direction;
  }
  if (out_kp != NULL) {
    *out_kp = Motorevo_UnmapU12(kp_raw, cfg->range->kp_min, cfg->range->kp_max);
  }
  if (out_kd != NULL) {
    *out_kd = Motorevo_UnmapU12(kd_raw, cfg->range->kd_min, cfg->range->kd_max);
  }
  if (out_torque_nm != NULL) {
    *out_torque_nm = Motorevo_UnmapU12(t_raw, cfg->range->torque_min, cfg->range->torque_max);
  }
}
