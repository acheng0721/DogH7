#ifndef MOTOR_MOCK_H
#define MOTOR_MOCK_H

#include <stdint.h>
#include "motor_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_MOCK_MAX_BUSES   (2U)
#define MOTOR_MOCK_MAX_OPS     (256U)
#define MOTOR_MOCK_RX_QUEUE    (64U)

typedef enum {
  MOTOR_MOCK_OP_DISABLE     = 0x10U,
  MOTOR_MOCK_OP_SET_MIT     = 0x20U,
  MOTOR_MOCK_OP_CLEAR_FAULT = 0x30U,
  MOTOR_MOCK_OP_ENABLE      = 0x40U,
  MOTOR_MOCK_OP_SET_ZERO    = 0x50U
} MotorMockOpCode;

typedef struct {
  uint8_t op;
  uint8_t bus;
  uint8_t node_id;
} MotorMockOpRecord;

typedef struct {
  /* Call recording */
  MotorMockOpRecord ops[MOTOR_MOCK_MAX_OPS];
  uint32_t op_count;
  uint32_t bus_init_count[MOTOR_MOCK_MAX_BUSES];
  uint32_t bus_restart_count[MOTOR_MOCK_MAX_BUSES];
  uint32_t broadcast_tx_count[MOTOR_MOCK_MAX_BUSES];
  uint8_t last_broadcast[MOTOR_MOCK_MAX_BUSES][MOTOR_BROADCAST_FRAME_SIZE];

  /* Fault / result injection */
  uint8_t fail_mode_bus;
  uint8_t fail_mode_node_id;
  uint8_t fail_enable_bus;
  uint8_t fail_enable_node_id;
  BspStatus tx_result[MOTOR_MOCK_MAX_BUSES];
  uint32_t bus_error[MOTOR_MOCK_MAX_BUSES];
  uint8_t bus_off[MOTOR_MOCK_MAX_BUSES];
  BspStatus restart_result[MOTOR_MOCK_MAX_BUSES];

  /* Drive-zero TX simulation */
  BspStatus zero_start_status;
  uint8_t zero_tx_pending;
  uint8_t zero_tx_ok;
  uint32_t zero_start_count;
  uint32_t zero_abort_count;
  uint8_t last_zero_bus;
  uint8_t last_zero_node_id;

  /* Feedback RX FIFO per bus */
  MotorFeedbackFrame rx_queue[MOTOR_MOCK_MAX_BUSES][MOTOR_MOCK_RX_QUEUE];
  uint32_t rx_head[MOTOR_MOCK_MAX_BUSES];
  uint32_t rx_tail[MOTOR_MOCK_MAX_BUSES];
} MotorMockCtx;

extern const MotorDriverOps g_motor_mock_ops;

void MotorMock_Init(MotorDriver *drv, MotorMockCtx *ctx);
void MotorMock_ClearOps(MotorMockCtx *ctx);
int MotorMock_PushFeedbackFrame(MotorMockCtx *ctx, const MotorFeedbackFrame *frame);
int MotorMock_PushAxisFeedback(MotorMockCtx *ctx,
                               const MotorAxisConfig *cfg,
                               float position_zero_rad,
                               float output_pos_rad,
                               float output_vel_rad_s,
                               float torque_nm,
                               int16_t temp_c,
                               uint16_t status);
/* Decode the commanded MIT slot for a given axis from the last broadcast frame. */
void MotorMock_DecodeLastMitSlot(const MotorMockCtx *ctx,
                                 const MotorAxisConfig *cfg,
                                 float position_zero_rad,
                                 float *out_pos_rad,
                                 float *out_vel_rad_s,
                                 float *out_kp,
                                 float *out_kd,
                                 float *out_torque_nm);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_MOCK_H */
