#ifndef MOTOR_MOTOREVO_H
#define MOTOR_MOTOREVO_H

#include <stdint.h>
#include "motor_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOREVO_CONTROL_MODE_INDEX  (11U)
#define MOTOREVO_CONTROL_MODE_MIT    (2U)

typedef struct {
  BspStatus (*start)(uint8_t bus);
  BspStatus (*restart)(uint8_t bus);
  BspStatus (*send)(uint8_t bus, uint16_t std_id, uint8_t length, const uint8_t *data);
  int (*receive)(uint8_t bus, uint32_t *out_id, uint8_t *out_ext, uint8_t *out_rtr,
                 uint8_t *out_len, uint8_t out_data[64]);
  uint32_t (*get_error)(uint8_t bus);
  BspStatus (*get_diag)(uint8_t bus, MotorBusDiag *out_diag);
  uint32_t (*get_latest_tx_buffer)(uint8_t bus);
  int (*is_tx_buffer_pending)(uint8_t bus, uint32_t tx_buffer);
  BspStatus (*abort_tx_request)(uint8_t bus, uint32_t tx_buffer);
  int (*is_tx_buffer_occurred)(uint8_t bus, uint32_t tx_buffer);
  uint32_t (*get_tick_ms)(void);
  void (*delay_ms)(uint32_t ms);
} MotorevoCanOps;

typedef struct {
  const MotorevoCanOps *can;
} MotorevoDriverCtx;

extern const MotorDriverOps g_motor_motorevo_ops;

void Motorevo_InitDriver(MotorDriver *drv, MotorevoDriverCtx *ctx, const MotorevoCanOps *can_ops);
const MotorevoCanOps *Motorevo_GetBspCanOps(void);

/* Pure protocol codec helpers (usable on both target and host unit tests). */
float Motorevo_Clamp(float value, float min_val, float max_val);
uint16_t Motorevo_MapU16(float value, float min_val, float max_val);
float Motorevo_UnmapU16(uint16_t raw, float min_val, float max_val);
uint16_t Motorevo_MapU12(float value, float min_val, float max_val);
float Motorevo_UnmapU12(uint16_t raw, float min_val, float max_val);
void Motorevo_FillNeutralSlot(uint8_t out_slot[8]);
void Motorevo_PackMitSlot(const MotorAxisConfig *cfg,
                          float position_zero_rad,
                          float min_deg,
                          float max_deg,
                          float position_rad,
                          float velocity_rad_s,
                          float kp,
                          float kd,
                          float torque_nm,
                          uint8_t out_slot[8]);
void Motorevo_PackRawMitSlot(const MotorRange *range,
                             float motor_position_rad,
                             float motor_velocity_rad_s,
                             float kp,
                             float kd,
                             float torque_nm,
                             uint8_t out_slot[8]);
int Motorevo_ParseFeedbackSlot(const MotorAxisConfig *cfg,
                               float position_zero_rad,
                               const MotorFeedbackFrame *raw,
                               MotorFeedbackParsed *out);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_MOTOREVO_H */
