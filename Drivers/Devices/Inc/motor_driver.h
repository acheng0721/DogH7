#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>
#include "bsp_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_DEG_TO_RAD             (0.01745329251994329577f)
#define MOTOR_RAD_TO_DEG             (57.295779513082320876f)
#define MOTOR_BROADCAST_ID           (0x20U)
#define MOTOR_BROADCAST_SLOTS        (8U)
#define MOTOR_BROADCAST_FRAME_SIZE   (64U)
#define MOTOR_VELOCITY_LIMIT_RAD_S   (3.0f)

/* Defined fault bits in motor feedback status (Bit0 is enabled flag). */
#define MOTOR_FAULT_STATUS_MASK \
  ((uint16_t)((1U << 1)  | (1U << 2)  | (1U << 3)  | (1U << 4)  | \
              (1U << 8)  | (1U << 10) | (1U << 11) | (1U << 12) | \
              (1U << 13)))
#define MOTOR_CAN_TIMEOUT_FAULT_MASK ((uint16_t)(1U << 13))

typedef struct {
  float theta_min;
  float theta_max;
  float velocity_min;
  float velocity_max;
  float kp_min;
  float kp_max;
  float kd_min;
  float kd_max;
  float torque_min;
  float torque_max;
} MotorRange;

typedef struct {
  uint8_t bus;
  uint8_t id;
  uint8_t display_id;
  char axis_label;
  const MotorRange *range;
  float gear_ratio;
  float direction;
  float drive_zero_angle_deg;
  float position_min_deg;
  float position_max_deg;
  float default_position_speed_deg_s;
  float mit_kp;
  float mit_kd;
  float damp_kd;
  float torque_limit_nm;
  float motor_speed_warn_rad_s;
} MotorAxisConfig;

typedef struct {
  uint8_t bus;
  uint32_t id;
  uint8_t is_extended;
  uint8_t is_remote;
  uint8_t length;
  uint8_t data[8];
} MotorFeedbackFrame;

typedef struct {
  uint16_t position_raw;
  uint16_t velocity_raw;
  uint16_t torque_raw;
  uint8_t temperature_raw;
  uint16_t status;
  float position_rad;
  float velocity_rad_s;
  float torque_nm;
  int16_t temperature_c;
} MotorFeedbackParsed;

typedef struct {
  uint32_t tx_error_cnt;
  uint32_t rx_error_cnt;
  uint32_t bus_off;
  uint32_t last_error_code;
  uint32_t data_last_error_code;
} MotorBusDiag;

typedef struct MotorDriver MotorDriver;

typedef void (*MotorRxFeedbackCb)(void *ctx, const MotorFeedbackFrame *frame);
typedef void (*MotorIdleCb)(void *ctx);

typedef struct {
  BspStatus (*init_bus)(MotorDriver *drv, uint8_t bus);
  BspStatus (*restart_bus)(MotorDriver *drv, uint8_t bus);
  BspStatus (*enable)(MotorDriver *drv, uint8_t bus, uint8_t node_id);
  BspStatus (*disable)(MotorDriver *drv, uint8_t bus, uint8_t node_id);
  BspStatus (*clear_fault)(MotorDriver *drv, uint8_t bus, uint8_t node_id);
  BspStatus (*set_mit_mode)(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                            uint32_t timeout_ms,
                            MotorRxFeedbackCb on_feedback,
                            MotorIdleCb on_idle,
                            void *cb_ctx);
  BspStatus (*send_mit_broadcast)(MotorDriver *drv, uint8_t bus,
                                  const uint8_t frame[MOTOR_BROADCAST_FRAME_SIZE]);
  int (*poll_feedback)(MotorDriver *drv, uint8_t bus, MotorFeedbackFrame *out_frame);
  int (*parse_feedback)(const MotorAxisConfig *cfg,
                        float position_zero_rad,
                        const MotorFeedbackFrame *raw,
                        MotorFeedbackParsed *out);
  void (*pack_mit)(const MotorAxisConfig *cfg,
                   float position_zero_rad,
                   float min_deg,
                   float max_deg,
                   float position_rad,
                   float velocity_rad_s,
                   float kp,
                   float kd,
                   float torque_nm,
                   uint8_t out_slot[8]);
  void (*pack_raw_mit)(const MotorRange *range,
                       float motor_position_rad,
                       float motor_velocity_rad_s,
                       float kp,
                       float kd,
                       float torque_nm,
                       uint8_t out_slot[8]);
  void (*fill_neutral_slot)(uint8_t out_slot[8]);
  BspStatus (*set_zero_start)(MotorDriver *drv, uint8_t bus, uint8_t node_id,
                              uint32_t *out_tx_token);
  BspStatus (*set_zero_poll)(MotorDriver *drv, uint8_t bus, uint32_t tx_token,
                             int abort_if_pending, int *out_pending, int *out_tx_ok);
  BspStatus (*check_bus_off)(MotorDriver *drv, uint8_t bus, int *out_bus_off);
  uint32_t (*get_bus_error)(MotorDriver *drv, uint8_t bus);
  BspStatus (*get_bus_diag)(MotorDriver *drv, uint8_t bus, MotorBusDiag *out_diag);
} MotorDriverOps;

struct MotorDriver {
  const MotorDriverOps *ops;
  void *ctx;
};

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DRIVER_H */
