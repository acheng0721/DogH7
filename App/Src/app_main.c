//用于实现狗的主应用程序功能，包括初始化应用程序、运行主循环以及处理USB通信等功能。
#include "app_main.h"
#include "bsp_system.h"
#include "bsp_usb.h"

#if DOGH7_ECHO_DEMO

void App_Init(void)
{
  Bsp_InitDebug();
}

void App_Loop(void)
{
  Bsp_UsbEchoService();
  Bsp_WaitForInterrupt();
}

#else

#include "dog_config.h"
#include "dog_controller.h"
#include "dog_telemetry.h"
#include "log.h"
#include "motor_motorevo.h"
#include "tof_driver.h"
#if !DOGH7_MOTOR1_CALIBRATION
#include "imu_wt.h"
#endif
#include <stddef.h>

static DogController g_dog_ctrl;
static MotorDriver s_motor_drv;
static MotorevoDriverCtx s_motorevo_ctx;
static TofDevice s_tof_dev;
static TofVl53l0xCtx s_tof_ctx;
#if !DOGH7_MOTOR1_CALIBRATION
static ImuDevice s_imu_dev;
static ImuWtCtx s_imu_ctx;
#endif

static void comm_usb_service(void *ctx) { (void)ctx; Bsp_UsbService(); }
static int comm_usb_connected(void *ctx) { (void)ctx; return Bsp_UsbConnected(); }
static uint32_t comm_usb_session(void *ctx) { (void)ctx; return Bsp_UsbSession(); }
static uint32_t comm_usb_read(void *ctx, uint8_t *data, uint32_t cap, uint32_t *sess)
{
  (void)ctx;
  return Bsp_UsbRead(data, cap, sess);
}
static int comm_usb_send(void *ctx, const char *data, uint32_t len)
{
  (void)ctx;
  return Bsp_UsbSend(data, len);
}
static void comm_usb_discard(void *ctx) { (void)ctx; Bsp_UsbDiscardInput(); }

static const CommTransportOps s_usb_comm_ops = {
  .service       = comm_usb_service,
  .connected     = comm_usb_connected,
  .session       = comm_usb_session,
  .read          = comm_usb_read,
  .send          = comm_usb_send,
  .discard_input = comm_usb_discard
};

static CommTransport s_usb_comm = {
  .ops = &s_usb_comm_ops,
  .ctx = NULL
};

static uint32_t clock_get_tick(void *ctx) { (void)ctx; return Bsp_GetTickMs(); }
static void clock_delay_ms(void *ctx, uint32_t ms) { (void)ctx; Bsp_DelayMs(ms); }
static void clock_wait_irq(void *ctx) { (void)ctx; Bsp_WaitForInterrupt(); }

void App_Init(void)
{
  Bsp_InitDebug();
  /* Structured logging initialized with NULL sink (physical isolation from USB CDC;
   * Phase 1.2 plugs SEGGER RTT directly here without touching App or Middleware). */
  Log_Init(LOG_LEVEL_INFO, NULL, NULL);

  Motorevo_InitDriver(&s_motor_drv, &s_motorevo_ctx, Motorevo_GetBspCanOps());
  TofVl53l0x_Bind(&s_tof_dev, &s_tof_ctx, VL53L0X_I2C_TIMEOUT_MS);

  ImuDevice *imu_ptr = NULL;
#if !DOGH7_MOTOR1_CALIBRATION
  ImuWt_Bind(&s_imu_dev, &s_imu_ctx);
  (void)s_imu_dev.ops->init(&s_imu_dev);
  imu_ptr = &s_imu_dev;
#endif

  const ClockOps clk = {
    .get_tick_ms = clock_get_tick,
    .delay_ms    = clock_delay_ms,
    .wait_irq    = clock_wait_irq,
    .ctx         = NULL
  };

  DogController_Init(&g_dog_ctrl, &s_motor_drv, imu_ptr, &s_tof_dev, &s_usb_comm, &clk);
  DogTelemetry_TofInit(&g_dog_ctrl, Bsp_GetTickMs());

  if (DogController_StartBuses(&g_dog_ctrl) != BSP_OK) {
    Bsp_ErrorTrap();
  }

  DogController_DelayWithFeedback(&g_dog_ctrl, MOTOR_STARTUP_SETTLE_MS);
  for (;;) {
    BspStatus status = DogController_TryStartup(&g_dog_ctrl);
    if (status == BSP_OK) {
      break;
    }
#if DOGH7_MOTOR1_CALIBRATION
    g_dog_ctrl.startup_failure_stage  = g_dog_ctrl.startup_stage;
    g_dog_ctrl.startup_failure_status = status;
    (void)s_motor_drv.ops->get_bus_diag(&s_motor_drv, MOTOR_CAN_BUS_1, &g_dog_ctrl.startup_diag);
#endif
    (void)DogController_RestartBuses(&g_dog_ctrl);
    DogController_DelayWithFeedback(&g_dog_ctrl, MOTOR_STARTUP_RETRY_MS);
  }

  DogController_MarkReady(&g_dog_ctrl, Bsp_GetTickMs());
}

void App_Loop(void)
{
  DogController_StepMainLoop(&g_dog_ctrl);
}

#endif
