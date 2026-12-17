#include "imu_wt.h"
#include "bsp_system.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>

static void imu_wt_arm_rx(ImuWtCtx *ctx)
{
  ctx->rearm_pending = (Bsp_Uart1StartRxByte() != BSP_OK);
}

static void imu_wt_on_rx_byte(void *arg, uint8_t byte, uint32_t error_code, uint32_t tick_ms)
{
  ImuWtCtx *ctx = (ImuWtCtx *)arg;
  if (ctx == NULL || !ctx->initialized) return;

  ++ctx->rx_bytes;
  uint16_t next = (uint16_t)((ctx->head + 1U) % IMU_WT_RX_CAPACITY);
  if (error_code != 0U) {
    ctx->reset_pending = true;
    ctx->rearm_pending = true;
    return;
  } else if (next == ctx->tail) {
    ++ctx->dropped_bytes;
    ctx->reset_pending = true;
  } else {
    ctx->rx_buffer[ctx->head] = byte;
    ctx->rx_at[ctx->head] = tick_ms;
    ctx->head = next;
  }
  imu_wt_arm_rx(ctx);
}

static void imu_wt_on_error(void *arg, uint32_t error_code)
{
  ImuWtCtx *ctx = (ImuWtCtx *)arg;
  if (ctx == NULL || !ctx->initialized) return;

  ++ctx->uart_errors;
  ctx->last_error = error_code;
  ctx->reset_pending = true;
  Bsp_Uart1AbortAndFlushRx();
  imu_wt_arm_rx(ctx);
}

static BspStatus imu_wt_init(ImuDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return BSP_INVALID_PARAM;
  ImuWtCtx *ctx = (ImuWtCtx *)dev->ctx;

  memset(ctx, 0, sizeof(*ctx));
  WtImuParser_Init(&ctx->parser);
  ctx->initialized = true;

  Bsp_Uart1RegisterCallbacks(imu_wt_on_rx_byte, imu_wt_on_error, ctx);
  Bsp_Uart1ClearAndFlushRx();
  BspStatus result = Bsp_Uart1StartRxByte();
  if (result != BSP_OK) {
    ctx->rearm_pending = true;
  }
  return result;
}

static void imu_wt_process(ImuDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return;
  ImuWtCtx *ctx = (ImuWtCtx *)dev->ctx;
  if (!ctx->initialized) return;

  uint32_t retry_state = Bsp_CriticalEnter();
  if (ctx->rearm_pending) {
    Bsp_Uart1AbortAndFlushRx();
    ++ctx->uart_errors;
    ctx->reset_pending = true;
    imu_wt_arm_rx(ctx);
  }
  Bsp_CriticalExit(retry_state);

  for (unsigned i = 0U; i < IMU_WT_RX_CAPACITY; ++i) {
    uint32_t irq_state = Bsp_CriticalEnter();
    if (ctx->reset_pending) {
      ctx->tail = ctx->head;
      ctx->reset_pending = false;
      WtImuParser_ResetFrame(&ctx->parser);
    }
    bool available = (ctx->tail != ctx->head);
    uint8_t byte = 0U;
    uint32_t received_at = 0U;
    if (available) {
      byte = ctx->rx_buffer[ctx->tail];
      received_at = ctx->rx_at[ctx->tail];
      ctx->tail = (uint16_t)((ctx->tail + 1U) % IMU_WT_RX_CAPACITY);
    }
    Bsp_CriticalExit(irq_state);

    if (!available) break;
    (void)WtImuParser_Feed(&ctx->parser, byte, received_at);
  }
}

static const WtImuData *imu_wt_get_data(const ImuDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return NULL;
  const ImuWtCtx *ctx = (const ImuWtCtx *)dev->ctx;
  return &ctx->parser.data;
}

static ImuDiagnostics imu_wt_get_diagnostics(const ImuDevice *dev)
{
  ImuDiagnostics out = {0};
  if (dev == NULL || dev->ctx == NULL) return out;
  const ImuWtCtx *ctx = (const ImuWtCtx *)dev->ctx;

  uint32_t irq_state = Bsp_CriticalEnter();
  out.rx_bytes        = ctx->rx_bytes;
  out.uart_errors     = ctx->uart_errors;
  out.dropped_bytes   = ctx->dropped_bytes;
  out.last_error      = ctx->last_error;
  out.checksum_errors = ctx->parser.checksum_errors;
  out.gyro_frames     = ctx->parser.data.frames[1];
  out.angle_frames    = ctx->parser.data.frames[2];
  Bsp_CriticalExit(irq_state);
  return out;
}

static bool imu_wt_is_recovering(const ImuDevice *dev)
{
  if (dev == NULL || dev->ctx == NULL) return true;
  const ImuWtCtx *ctx = (const ImuWtCtx *)dev->ctx;
  return !ctx->initialized || ctx->reset_pending || ctx->rearm_pending;
}

const ImuOps g_imu_wt_ops = {
  .init            = imu_wt_init,
  .process         = imu_wt_process,
  .get_data        = imu_wt_get_data,
  .get_diagnostics = imu_wt_get_diagnostics,
  .is_recovering   = imu_wt_is_recovering
};

void ImuWt_Bind(ImuDevice *dev, ImuWtCtx *ctx)
{
  dev->ops = &g_imu_wt_ops;
  dev->ctx = ctx;
}
