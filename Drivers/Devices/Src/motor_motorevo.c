#include "motor_motorevo.h"
#include <stddef.h>
#include <string.h>

float Motorevo_Clamp(float value, float min_val, float max_val)
{
  if (value < min_val) {
    return min_val;
  }
  if (value > max_val) {
    return max_val;
  }
  return value;
}

uint16_t Motorevo_MapU16(float value, float min_val, float max_val)
{
  float ratio = (Motorevo_Clamp(value, min_val, max_val) - min_val) / (max_val - min_val);
  return (uint16_t)(ratio * 65535.0f);
}

float Motorevo_UnmapU16(uint16_t raw, float min_val, float max_val)
{
  return min_val + ((float)raw / 65535.0f) * (max_val - min_val);
}

uint16_t Motorevo_MapU12(float value, float min_val, float max_val)
{
  float ratio = (Motorevo_Clamp(value, min_val, max_val) - min_val) / (max_val - min_val);
  return (uint16_t)(ratio * 4095.0f);
}

float Motorevo_UnmapU12(uint16_t raw, float min_val, float max_val)
{
  if (raw > 4095U) {
    raw = 4095U;
  }
  return min_val + ((float)raw / 4095.0f) * (max_val - min_val);
}

void Motorevo_FillNeutralSlot(uint8_t out_slot[8])
{
  static const uint8_t neutral_mit_data[8] = {
    0x7FU, 0xFFU, 0x7FU, 0xF0U,
    0x00U, 0x00U, 0x07U, 0xFFU
  };
  memcpy(out_slot, neutral_mit_data, 8U);
}

void Motorevo_PackMitSlot(const MotorAxisConfig *cfg,
                          float position_zero_rad,
                          float min_deg,
                          float max_deg,
                          float position_rad,
                          float velocity_rad_s,
                          float kp,
                          float kd,
                          float torque_nm,
                          uint8_t out_slot[8])
{
  const MotorRange *range = cfg->range;
  float output_to_motor_scale = cfg->gear_ratio * cfg->direction;
  float zero_offset_rad = position_zero_rad - cfg->drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
  float min_position_rad = (min_deg * MOTOR_DEG_TO_RAD + zero_offset_rad) * output_to_motor_scale;
  float max_position_rad = (max_deg * MOTOR_DEG_TO_RAD + zero_offset_rad) * output_to_motor_scale;

  if (min_position_rad > max_position_rad) {
    float tmp = min_position_rad;
    min_position_rad = max_position_rad;
    max_position_rad = tmp;
  }

  position_rad = Motorevo_Clamp(position_rad,
                                min_deg * MOTOR_DEG_TO_RAD,
                                max_deg * MOTOR_DEG_TO_RAD);
  position_rad = (position_rad + zero_offset_rad) * output_to_motor_scale;
  velocity_rad_s = Motorevo_Clamp(velocity_rad_s * output_to_motor_scale,
                                  -MOTOR_VELOCITY_LIMIT_RAD_S,
                                  MOTOR_VELOCITY_LIMIT_RAD_S);

  uint16_t position_raw = Motorevo_MapU16(position_rad, range->theta_min, range->theta_max);
  uint16_t velocity_raw = Motorevo_MapU12(velocity_rad_s, range->velocity_min, range->velocity_max);
  uint16_t kp_raw = Motorevo_MapU12(kp, range->kp_min, range->kp_max);
  uint16_t kd_raw = Motorevo_MapU12(kd, range->kd_min, range->kd_max);
  uint16_t torque_raw = Motorevo_MapU12(torque_nm, range->torque_min, range->torque_max);

  if (Motorevo_UnmapU16(position_raw, range->theta_min, range->theta_max) < min_position_rad) {
    position_raw++;
  } else if (Motorevo_UnmapU16(position_raw, range->theta_min, range->theta_max) > max_position_rad) {
    position_raw--;
  }

  out_slot[0] = (uint8_t)(position_raw >> 8);
  out_slot[1] = (uint8_t)(position_raw & 0xFFU);
  out_slot[2] = (uint8_t)(velocity_raw >> 4);
  out_slot[3] = (uint8_t)(((velocity_raw & 0x0FU) << 4) | ((kp_raw >> 8) & 0x0FU));
  out_slot[4] = (uint8_t)(kp_raw & 0xFFU);
  out_slot[5] = (uint8_t)(kd_raw >> 4);
  out_slot[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | ((torque_raw >> 8) & 0x0FU));
  out_slot[7] = (uint8_t)(torque_raw & 0xFFU);
}

void Motorevo_PackRawMitSlot(const MotorRange *range,
                             float motor_position_rad,
                             float motor_velocity_rad_s,
                             float kp,
                             float kd,
                             float torque_nm,
                             uint8_t out_slot[8])
{
  uint16_t position_raw = Motorevo_MapU16(motor_position_rad, range->theta_min, range->theta_max);
  uint16_t velocity_raw = Motorevo_MapU12(motor_velocity_rad_s, range->velocity_min, range->velocity_max);
  uint16_t kp_raw = Motorevo_MapU12(kp, range->kp_min, range->kp_max);
  uint16_t kd_raw = Motorevo_MapU12(kd, range->kd_min, range->kd_max);
  uint16_t torque_raw = Motorevo_MapU12(torque_nm, range->torque_min, range->torque_max);

  out_slot[0] = (uint8_t)(position_raw >> 8);
  out_slot[1] = (uint8_t)(position_raw & 0xFFU);
  out_slot[2] = (uint8_t)(velocity_raw >> 4);
  out_slot[3] = (uint8_t)(((velocity_raw & 0x0FU) << 4) | ((kp_raw >> 8) & 0x0FU));
  out_slot[4] = (uint8_t)(kp_raw & 0xFFU);
  out_slot[5] = (uint8_t)(kd_raw >> 4);
  out_slot[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | ((torque_raw >> 8) & 0x0FU));
  out_slot[7] = (uint8_t)(torque_raw & 0xFFU);
}

int Motorevo_ParseFeedbackSlot(const MotorAxisConfig *cfg,
                               float position_zero_rad,
                               const MotorFeedbackFrame *raw,
                               MotorFeedbackParsed *out)
{
  if (cfg == NULL || raw == NULL || out == NULL) {
    return 0;
  }
  if (raw->is_extended != 0U || raw->is_remote != 0U || raw->length != 8U) {
    return 0;
  }

  const uint8_t *data = raw->data;
  out->position_raw    = ((uint16_t)data[0] << 8) | data[1];
  out->velocity_raw    = ((uint16_t)data[2] << 4) | ((data[3] >> 4) & 0x0FU);
  out->torque_raw      = ((uint16_t)(data[3] & 0x0FU) << 8) | data[4];
  out->temperature_raw = data[5];
  out->status          = ((uint16_t)data[6] << 8) | data[7];

  out->position_rad =
      Motorevo_UnmapU16(out->position_raw, cfg->range->theta_min, cfg->range->theta_max)
          / cfg->gear_ratio * cfg->direction
      + cfg->drive_zero_angle_deg * MOTOR_DEG_TO_RAD - position_zero_rad;
  out->velocity_rad_s =
      Motorevo_UnmapU12(out->velocity_raw, cfg->range->velocity_min, cfg->range->velocity_max)
          / cfg->gear_ratio * cfg->direction;
  out->torque_nm =
      Motorevo_UnmapU12(out->torque_raw, cfg->range->torque_min, cfg->range->torque_max);
  out->temperature_c = (int16_t)data[5] - 40;
  return 1;
}

static const MotorevoCanOps *get_can(MotorDriver *drv)
{
  if (drv == NULL || drv->ctx == NULL) {
    return NULL;
  }
  return ((MotorevoDriverCtx *)drv->ctx)->can;
}

static BspStatus motorevo_init_bus(MotorDriver *drv, uint8_t bus)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->start == NULL) return BSP_INVALID_PARAM;
  return can->start(bus);
}

static BspStatus motorevo_restart_bus(MotorDriver *drv, uint8_t bus)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->restart == NULL) return BSP_INVALID_PARAM;
  return can->restart(bus);
}

static BspStatus motorevo_send8(MotorDriver *drv, uint8_t bus, uint16_t std_id, const uint8_t data[8])
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->send == NULL) return BSP_INVALID_PARAM;
  return can->send(bus, std_id, 8U, data);
}

static BspStatus motorevo_enable(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  const uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU};
  return motorevo_send8(drv, bus, (uint16_t)(0x100U + node_id), data);
}

static BspStatus motorevo_disable(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  const uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU};
  return motorevo_send8(drv, bus, (uint16_t)(0x100U + node_id), data);
}

static BspStatus motorevo_clear_fault(MotorDriver *drv, uint8_t bus, uint8_t node_id)
{
  const uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFBU};
  return motorevo_send8(drv, bus, (uint16_t)(0x100U + node_id), data);
}

static BspStatus motorevo_set_mit_mode(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                                       uint32_t timeout_ms,
                                       MotorRxFeedbackCb on_feedback,
                                       MotorIdleCb on_idle,
                                       void *cb_ctx)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->send == NULL || can->receive == NULL || can->get_tick_ms == NULL) {
    return BSP_INVALID_PARAM;
  }

  const uint8_t cmd[8] = {
    0x67U,
    MOTOREVO_CONTROL_MODE_INDEX,
    MOTOREVO_CONTROL_MODE_MIT, 0x00U, 0x00U, 0x00U,
    0x15U,
    0x76U
  };

  BspStatus status = can->send(bus, (uint16_t)(0x600U + node_id), 8U, cmd);
  if (status != BSP_OK) {
    return status;
  }

  uint32_t wait_start = can->get_tick_ms();
  while ((uint32_t)(can->get_tick_ms() - wait_start) < timeout_ms) {
    uint32_t rx_id = 0U;
    uint8_t is_ext = 0U, is_rtr = 0U, rx_len = 0U;
    uint8_t reply[64];
    while (can->receive(bus, &rx_id, &is_ext, &is_rtr, &rx_len, reply)) {
      if (on_feedback != NULL && rx_len == 8U) {
        MotorFeedbackFrame fb;
        fb.bus         = bus;
        fb.id          = rx_id;
        fb.is_extended = is_ext;
        fb.is_remote   = is_rtr;
        fb.length      = rx_len;
        memcpy(fb.data, reply, 8U);
        on_feedback(cb_ctx, &fb);
      }
      if (is_ext == 0U && is_rtr == 0U && rx_len == 8U &&
          rx_id == (uint32_t)(0x600U + node_id) &&
          reply[0] == node_id &&
          reply[1] == MOTOREVO_CONTROL_MODE_INDEX &&
          reply[2] == MOTOREVO_CONTROL_MODE_MIT &&
          reply[3] == 0x00U && reply[4] == 0x00U && reply[5] == 0x00U &&
          reply[6] == 0x00U && reply[7] == 0xFFU) {
        return BSP_OK;
      }
    }
    if (on_idle != NULL) {
      on_idle(cb_ctx);
    }
    if (can->delay_ms != NULL) {
      can->delay_ms(1U);
    }
  }
  return BSP_TIMEOUT;
}

static BspStatus motorevo_send_mit_broadcast(MotorDriver *drv, uint8_t bus,
                                             const uint8_t frame[MOTOR_BROADCAST_FRAME_SIZE])
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->send == NULL) return BSP_INVALID_PARAM;
  return can->send(bus, MOTOR_BROADCAST_ID, MOTOR_BROADCAST_FRAME_SIZE, frame);
}

static int motorevo_poll_feedback(MotorDriver *drv, uint8_t bus, MotorFeedbackFrame *out_frame)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->receive == NULL || out_frame == NULL) {
    return 0;
  }
  uint8_t raw_buf[64];
  uint32_t rx_id = 0U;
  uint8_t is_ext = 0U, is_rtr = 0U, rx_len = 0U;
  if (!can->receive(bus, &rx_id, &is_ext, &is_rtr, &rx_len, raw_buf)) {
    return 0;
  }
  out_frame->bus         = bus;
  out_frame->id          = rx_id;
  out_frame->is_extended = is_ext;
  out_frame->is_remote   = is_rtr;
  out_frame->length      = rx_len;
  uint8_t copy_len = (rx_len <= 8U) ? rx_len : 8U;
  memcpy(out_frame->data, raw_buf, copy_len);
  return 1;
}

static BspStatus motorevo_set_zero_start(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                                         uint32_t *out_tx_token)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->send == NULL || can->get_latest_tx_buffer == NULL || out_tx_token == NULL) {
    return BSP_INVALID_PARAM;
  }
  static const uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU};
  BspStatus st = can->send(bus, (uint16_t)(0x100U + node_id), 8U, data);
  if (st != BSP_OK) {
    return st;
  }
  *out_tx_token = can->get_latest_tx_buffer(bus);
  return BSP_OK;
}

static BspStatus motorevo_set_zero_poll(MotorDriver *drv, uint8_t bus, uint32_t tx_token,
                                        int abort_if_pending, int *out_pending, int *out_tx_ok)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->is_tx_buffer_pending == NULL || can->is_tx_buffer_occurred == NULL) {
    return BSP_INVALID_PARAM;
  }
  if (can->is_tx_buffer_pending(bus, tx_token)) {
    if (abort_if_pending && can->abort_tx_request != NULL) {
      (void)can->abort_tx_request(bus, tx_token);
    }
    if (out_pending != NULL) *out_pending = 1;
    if (out_tx_ok != NULL) *out_tx_ok = 0;
    return BSP_OK;
  }
  if (out_pending != NULL) *out_pending = 0;
  if (out_tx_ok != NULL) *out_tx_ok = can->is_tx_buffer_occurred(bus, tx_token) ? 1 : 0;
  return BSP_OK;
}

static BspStatus motorevo_check_bus_off(MotorDriver *drv, uint8_t bus, int *out_bus_off)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->get_diag == NULL || out_bus_off == NULL) {
    return BSP_INVALID_PARAM;
  }
  MotorBusDiag diag;
  BspStatus st = can->get_diag(bus, &diag);
  if (st != BSP_OK) {
    *out_bus_off = 0;
    return st;
  }
  *out_bus_off = (diag.bus_off != 0U) ? 1 : 0;
  return BSP_OK;
}

static uint32_t motorevo_get_bus_error(MotorDriver *drv, uint8_t bus)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->get_error == NULL) return 0U;
  return can->get_error(bus);
}

static BspStatus motorevo_get_bus_diag(MotorDriver *drv, uint8_t bus, MotorBusDiag *out_diag)
{
  const MotorevoCanOps *can = get_can(drv);
  if (can == NULL || can->get_diag == NULL || out_diag == NULL) {
    return BSP_INVALID_PARAM;
  }
  return can->get_diag(bus, out_diag);
}

const MotorDriverOps g_motor_motorevo_ops = {
  .init_bus           = motorevo_init_bus,
  .restart_bus        = motorevo_restart_bus,
  .enable             = motorevo_enable,
  .disable            = motorevo_disable,
  .clear_fault        = motorevo_clear_fault,
  .set_mit_mode       = motorevo_set_mit_mode,
  .send_mit_broadcast = motorevo_send_mit_broadcast,
  .poll_feedback      = motorevo_poll_feedback,
  .parse_feedback     = Motorevo_ParseFeedbackSlot,
  .pack_mit           = Motorevo_PackMitSlot,
  .pack_raw_mit       = Motorevo_PackRawMitSlot,
  .fill_neutral_slot  = Motorevo_FillNeutralSlot,
  .set_zero_start     = motorevo_set_zero_start,
  .set_zero_poll      = motorevo_set_zero_poll,
  .check_bus_off      = motorevo_check_bus_off,
  .get_bus_error      = motorevo_get_bus_error,
  .get_bus_diag       = motorevo_get_bus_diag
};

void Motorevo_InitDriver(MotorDriver *drv, MotorevoDriverCtx *ctx, const MotorevoCanOps *can_ops)
{
  ctx->can = can_ops;
  drv->ops = &g_motor_motorevo_ops;
  drv->ctx = ctx;
}
