#include "bsp_fdcan.h"
#include "fdcan.h"
#include <string.h>

static FDCAN_HandleTypeDef *bus_handle(uint8_t bus)
{
#if DOGH7_MOTOR1_CALIBRATION
  (void)bus;
  return &hfdcan1;
#else
  return (bus == BSP_CAN_BUS_2) ? &hfdcan2 : &hfdcan1;
#endif
}

static BspStatus from_hal(HAL_StatusTypeDef status)
{
  switch (status) {
    case HAL_OK: return BSP_OK;
    case HAL_BUSY: return BSP_BUSY;
    case HAL_TIMEOUT: return BSP_TIMEOUT;
    default: return BSP_ERROR;
  }
}

static uint32_t length_to_dlc(uint8_t length)
{
  switch (length) {
    case 0U: return FDCAN_DLC_BYTES_0;
    case 1U: return FDCAN_DLC_BYTES_1;
    case 2U: return FDCAN_DLC_BYTES_2;
    case 3U: return FDCAN_DLC_BYTES_3;
    case 4U: return FDCAN_DLC_BYTES_4;
    case 5U: return FDCAN_DLC_BYTES_5;
    case 6U: return FDCAN_DLC_BYTES_6;
    case 7U: return FDCAN_DLC_BYTES_7;
    case 8U: return FDCAN_DLC_BYTES_8;
    case 12U: return FDCAN_DLC_BYTES_12;
    case 16U: return FDCAN_DLC_BYTES_16;
    case 20U: return FDCAN_DLC_BYTES_20;
    case 24U: return FDCAN_DLC_BYTES_24;
    case 32U: return FDCAN_DLC_BYTES_32;
    case 48U: return FDCAN_DLC_BYTES_48;
    case 64U: return FDCAN_DLC_BYTES_64;
    default: return 0xFFFFFFFFUL;
  }
}

static uint8_t dlc_to_length(uint32_t dlc)
{
  switch (dlc) {
    case FDCAN_DLC_BYTES_0: return 0U;
    case FDCAN_DLC_BYTES_1: return 1U;
    case FDCAN_DLC_BYTES_2: return 2U;
    case FDCAN_DLC_BYTES_3: return 3U;
    case FDCAN_DLC_BYTES_4: return 4U;
    case FDCAN_DLC_BYTES_5: return 5U;
    case FDCAN_DLC_BYTES_6: return 6U;
    case FDCAN_DLC_BYTES_7: return 7U;
    case FDCAN_DLC_BYTES_8: return 8U;
    case FDCAN_DLC_BYTES_12: return 12U;
    case FDCAN_DLC_BYTES_16: return 16U;
    case FDCAN_DLC_BYTES_20: return 20U;
    case FDCAN_DLC_BYTES_24: return 24U;
    case FDCAN_DLC_BYTES_32: return 32U;
    case FDCAN_DLC_BYTES_48: return 48U;
    case FDCAN_DLC_BYTES_64: return 64U;
    default: return 0U;
  }
}

BspStatus Bsp_FdcanStart(uint8_t bus)
{
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  FDCAN_FilterTypeDef filter = {0};

  filter.IdType       = FDCAN_STANDARD_ID;
  filter.FilterIndex  = 0;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1    = 0x000U;
  filter.FilterID2    = 0x000U;

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
    return BSP_ERROR;
  }
  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK) {
    return BSP_ERROR;
  }
  return from_hal(HAL_FDCAN_Start(hfdcan));
}

BspStatus Bsp_FdcanRestart(uint8_t bus)
{
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  HAL_StatusTypeDef status = HAL_FDCAN_Stop(hfdcan);
  if (status != HAL_OK) {
    return from_hal(status);
  }
  return from_hal(HAL_FDCAN_Start(hfdcan));
}

BspStatus Bsp_FdcanSend(uint8_t bus, uint16_t std_id, uint8_t length, const uint8_t *data)
{
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  uint32_t dlc = length_to_dlc(length);
  if (data == NULL || dlc == 0xFFFFFFFFUL) {
    return BSP_INVALID_PARAM;
  }
  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U) {
    return BSP_BUSY;
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.Identifier          = std_id;
  tx_header.IdType              = FDCAN_STANDARD_ID;
  tx_header.TxFrameType         = FDCAN_DATA_FRAME;
  tx_header.DataLength          = dlc;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch       = FDCAN_BRS_ON;
  tx_header.FDFormat            = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker       = 0;

  return from_hal(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, (uint8_t *)data));
}

int Bsp_FdcanReceive(uint8_t bus, BspCanFrame *out_frame)
{
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  if (out_frame == NULL || HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) == 0U) {
    return 0;
  }

  FDCAN_RxHeaderTypeDef rx_header;
  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, out_frame->data) != HAL_OK) {
    return 0;
  }

  out_frame->id          = rx_header.Identifier;
  out_frame->is_extended = (rx_header.IdType != FDCAN_STANDARD_ID) ? 1U : 0U;
  out_frame->is_remote   = (rx_header.RxFrameType != FDCAN_DATA_FRAME) ? 1U : 0U;
  out_frame->length      = dlc_to_length(rx_header.DataLength);
  return 1;
}

uint32_t Bsp_FdcanGetError(uint8_t bus)
{
  return HAL_FDCAN_GetError(bus_handle(bus));
}

BspStatus Bsp_FdcanGetStatus(uint8_t bus, BspCanStatus *out_status)
{
  if (out_status == NULL) {
    return BSP_INVALID_PARAM;
  }
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  FDCAN_ProtocolStatusTypeDef protocol = {0};
  FDCAN_ErrorCountersTypeDef errors = {0};

  if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol) != HAL_OK) {
    return BSP_ERROR;
  }
  if (HAL_FDCAN_GetErrorCounters(hfdcan, &errors) != HAL_OK) {
    return BSP_ERROR;
  }

  out_status->tx_error_cnt         = errors.TxErrorCnt;
  out_status->rx_error_cnt         = errors.RxErrorCnt;
  out_status->bus_off              = protocol.BusOff;
  out_status->last_error_code      = protocol.LastErrorCode;
  out_status->data_last_error_code = protocol.DataLastErrorCode;
  return BSP_OK;
}

uint32_t Bsp_FdcanGetLatestTxBuffer(uint8_t bus)
{
  return HAL_FDCAN_GetLatestTxFifoQRequestBuffer(bus_handle(bus));
}

int Bsp_FdcanIsTxBufferPending(uint8_t bus, uint32_t tx_buffer)
{
  return HAL_FDCAN_IsTxBufferMessagePending(bus_handle(bus), tx_buffer) != 0U;
}

BspStatus Bsp_FdcanAbortTxRequest(uint8_t bus, uint32_t tx_buffer)
{
  return from_hal(HAL_FDCAN_AbortTxRequest(bus_handle(bus), tx_buffer));
}

int Bsp_FdcanIsTxBufferOccurred(uint8_t bus, uint32_t tx_buffer)
{
  FDCAN_HandleTypeDef *hfdcan = bus_handle(bus);
  return (hfdcan->Instance->TXBTO & tx_buffer) != 0U;
}
