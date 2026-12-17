#include "motor_motorevo.h"
#include "bsp_fdcan.h"
#include "bsp_system.h"
#include <string.h>

static int bsp_can_receive_adapter(uint8_t bus, uint32_t *out_id, uint8_t *out_ext,
                                   uint8_t *out_rtr, uint8_t *out_len, uint8_t out_data[64])
{
  BspCanFrame frame;
  if (!Bsp_FdcanReceive(bus, &frame)) {
    return 0;
  }
  *out_id  = frame.id;
  *out_ext = frame.is_extended;
  *out_rtr = frame.is_remote;
  *out_len = frame.length;
  memcpy(out_data, frame.data, frame.length);
  return 1;
}

static BspStatus bsp_can_get_diag_adapter(uint8_t bus, MotorBusDiag *out_diag)
{
  BspCanStatus st;
  BspStatus ret = Bsp_FdcanGetStatus(bus, &st);
  if (ret != BSP_OK) {
    return ret;
  }
  out_diag->tx_error_cnt         = st.tx_error_cnt;
  out_diag->rx_error_cnt         = st.rx_error_cnt;
  out_diag->bus_off              = st.bus_off;
  out_diag->last_error_code      = st.last_error_code;
  out_diag->data_last_error_code = st.data_last_error_code;
  return BSP_OK;
}

static const MotorevoCanOps s_bsp_can_ops = {
  .start                 = Bsp_FdcanStart,
  .restart               = Bsp_FdcanRestart,
  .send                  = Bsp_FdcanSend,
  .receive               = bsp_can_receive_adapter,
  .get_error             = Bsp_FdcanGetError,
  .get_diag              = bsp_can_get_diag_adapter,
  .get_latest_tx_buffer  = Bsp_FdcanGetLatestTxBuffer,
  .is_tx_buffer_pending  = Bsp_FdcanIsTxBufferPending,
  .abort_tx_request      = Bsp_FdcanAbortTxRequest,
  .is_tx_buffer_occurred = Bsp_FdcanIsTxBufferOccurred,
  .get_tick_ms           = Bsp_GetTickMs,
  .delay_ms              = Bsp_DelayMs
};

const MotorevoCanOps *Motorevo_GetBspCanOps(void)
{
  return &s_bsp_can_ops;
}
