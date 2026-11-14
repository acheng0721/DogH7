/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "motor_command.h"
#if DOGH7_ECHO_DEMO
#include "usb_echo_demo.h"
#else
#include "usb_motor.h"
#endif

/*
 * 工程功能概览：
 * 1. Echo 固件通过 USB CDC 原样回显，不启动电机；
 * 2. 电机固件通过 USB CDC 接收三电机指令，5 ms 周期生成 MIT 控制量；
 * 3. 三台电机的控制量放入同一个 ID=0x20、DLC=64 的 CAN FD 广播帧；
 * 4. 接收电机反馈，用于角度限位、故障诊断和 CAN 超时恢复。
 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * 电机节点 ID，对应电机参数表中的 Motor ID。
 * 广播帧有 8 个槽位，Motor ID 1~8 分别使用 Byte 0~7、8~15……56~63。
 */
#define MOTOR_COUNT                 (3U)
#define MOTOR1_ID                   (1U)
#define MOTOR2_ID                   (2U)
#define MOTOR3_ID                   (3U)
#define MOTOR_BROADCAST_ID          (0x20U)
#define MOTOR_BROADCAST_FRAME_SIZE  (64U)

/* A/B 输出轴按用户观察的顺时针为正；C 默认沿用 B 方向；倍率取正，方向在控制和反馈中统一换算。 */
#define MOTOR1_GEAR_RATIO           (3.0f) /* 电机转 3 圈，输出轴转 1 圈 */
#define MOTOR2_GEAR_RATIO           (1.0f)
#define MOTOR3_GEAR_RATIO           (1.0f) /* C 无额外减速 */
#define MOTOR1_DIRECTION            ( 1.0f) /* A 顺时针为正，保留 3 倍减速 */
#define MOTOR2_DIRECTION            (-1.0f) /* B 顺时针为正 */
#define MOTOR3_DIRECTION            (-1.0f) /* C 暂按 B 安装方向，实机核对 */

/*
 * CAN 通信参数映射范围，必须与电机上位机中保存的参数完全一致。
 * 物理量在发送前会按照这些范围线性映射为无符号整数。
 */
#define MOTOR_THETA_MIN             (-12.5f)  /* 位置下限，单位 rad */
#define MOTOR_THETA_MAX             ( 12.5f)  /* 位置上限，单位 rad */
#define MOTOR_VELOCITY_MIN          (-10.0f)  /* 新型号 CAN COM Velocity MIN，单位 rad/s */
#define MOTOR_VELOCITY_MAX          ( 10.0f)  /* 新型号 CAN COM Velocity MAX，单位 rad/s */
#define MOTOR_KP_MIN                ( 0.0f)   /* Kp 映射下限 */
#define MOTOR_KP_MAX                ( 250.0f) /* 新型号 CAN COM Kp MAX */
#define MOTOR_KD_MIN                ( 0.0f)   /* Kd 映射下限 */
#define MOTOR_KD_MAX                ( 50.0f)  /* 新型号 CAN COM Kd MAX */
#define MOTOR1_TORQUE_MIN           (-50.0f)  /* 新型号 CAN COM Torque MIN，单位 Nm */
#define MOTOR1_TORQUE_MAX           ( 50.0f)  /* 新型号 CAN COM Torque MAX，单位 Nm */
#define MOTOR2_TORQUE_MIN           (-50.0f)  /* 沿用现有新型号扭矩范围 */
#define MOTOR2_TORQUE_MAX           ( 50.0f)  /* 沿用现有新型号扭矩范围 */
#define MOTOR3_TORQUE_MIN           (-50.0f)  
#define MOTOR3_TORQUE_MAX           ( 50.0f)

/*
 * MIT（力位混合）模式控制参数。
 * 启动时会把电机参数 Control Mode（索引 11）临时设置为 2，但不会写入 Flash。
 * 目标角度、反馈角度及速度目标均以外部输出轴为准，零位沿用电机机械零位。
 */
#define MOTOR_INITIAL_POSITION_DEG   (0.0f) /* 电机固件的初始目标角度 */
#define MOTOR_DEG_TO_RAD             (0.01745329251994329577f)
#define MOTOR_RAD_TO_DEG             (57.295779513082320876f)
#define MOTOR_POSITION_LIMIT_MIN_RAD (0.0f) /* 外部输出轴的软件位置下限 */
#define MOTOR_POSITION_LIMIT_MAX_RAD (45.0f * MOTOR_DEG_TO_RAD) /* 外部输出轴上限 45 度 */
#define MOTOR_VELOCITY_LIMIT_RAD_S   ( 3.0f)  /* 电机侧速度上限；输出轴上限需除以减速比 */
/* 位置模式独立的输出轴轨迹限制，不改变 V 命令的原速度范围。
 * 三台输出轴均为 12 deg/s、20 deg/s^2；A 在封包时自动乘外接减速比 3。
 */
#define MOTOR1_POSITION_SPEED_DEG_S  (12.0f)
#define MOTOR2_POSITION_SPEED_DEG_S  (12.0f)
#define MOTOR3_POSITION_SPEED_DEG_S  (12.0f)
#define MOTOR1_POSITION_ACCEL_DEG_S2 (20.0f)
#define MOTOR2_POSITION_ACCEL_DEG_S2 (20.0f)
#define MOTOR3_POSITION_ACCEL_DEG_S2 (20.0f)
#define MOTOR_POSITION_PHASE_COUNT  (4U)      /* 可选刹停 + 加速 + 匀速 + 减速 */
#define MOTOR_MIT_KP                 (30.0f)  /* MIT 位置刚度，Nm/rad */
#define MOTOR_MIT_KD                 ( 2.0f)  /* MIT 速度阻尼，Nm/(rad/s) */
#define MOTOR_MIT_TORQUE             ( 0.0f)  /* MIT 前馈扭矩，Nm */
#define MOTOR_CONTROL_MODE_INDEX     (11U)
#define MOTOR_CONTROL_MODE_MIT       ( 2U)

/*
 * 电机反馈状态中的已定义故障位：
 * Bit1 母线过压，Bit2 相电流过流，Bit3 线圈过温，Bit4 超速，
 * Bit8 堵转，Bit10 驱动板过温，Bit11 母线欠压，Bit12 位置超限，
 * Bit13 CAN 通信超时。Bit0 是使能标志，不属于故障位。
 */
#define MOTOR_FAULT_STATUS_MASK \
  ((uint16_t)((1U << 1)  | (1U << 2)  | (1U << 3)  | (1U << 4)  | \
              (1U << 8)  | (1U << 10) | (1U << 11) | (1U << 12) | \
              (1U << 13)))
#define MOTOR_CAN_TIMEOUT_FAULT_MASK   ((uint16_t)(1U << 13))

#define MOTOR_ENABLE_RETRY_MS          ( 200U) /* 故障恢复命令的最小重试间隔 */
#define MOTOR_PARAMETER_REPLY_TIMEOUT_MS (100U)
#define MOTOR_STARTUP_SETTLE_MS         (500U) /* 等待电机上电完成 */
#define MOTOR_STARTUP_RETRY_MS          (500U) /* 通信失败后保留诊断并重试 */
#define MOTOR_CONTROL_PERIOD_MS         ( 5U)   /* 控制帧固定发送周期 */
#define MOTOR_CONTROL_DT_MAX_MS         (20U)   /* 调度延迟时轨迹积分的最大步长 */
#define MOTOR_FEEDBACK_FRESH_MS         (50U)   /* 角度显示和故障恢复只使用近期反馈 */
#define MOTOR_RECOVERY_ENABLE_DELAY_MS  (10U)   /* 清错后非阻塞等待再使能 */
#define MOTOR_BUS_OFF_RETRY_MS          (20U)
#define MOTOR_USB_FEEDBACK_PERIOD_MS    (20U) /* 50 Hz 输出三台电机解包后的完整反馈 */
#define MOTOR_USB_FRAME_TIMEOUT_MS      (100U)


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
typedef struct
{
  float theta_min;    /* 位置映射下限 */
  float theta_max;    /* 位置映射上限 */
  float velocity_min; /* 速度映射下限 */
  float velocity_max; /* 速度映射上限 */
  float kp_min;       /* Kp 映射下限 */
  float kp_max;       /* Kp 映射上限 */
  float kd_min;       /* Kd 映射下限 */
  float kd_max;       /* Kd 映射上限 */
  float torque_min;   /* 扭矩映射下限 */
  float torque_max;   /* 扭矩映射上限 */
} MotorevoRange_t;


/* 当前电机使用的通信映射范围。 */
static const MotorevoRange_t motor1_range =
{
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR1_TORQUE_MIN, MOTOR1_TORQUE_MAX
};

static const MotorevoRange_t motor2_range =
{
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR2_TORQUE_MIN, MOTOR2_TORQUE_MAX
};

static const MotorevoRange_t motor3_range =
{
  MOTOR_THETA_MIN, MOTOR_THETA_MAX,
  MOTOR_VELOCITY_MIN, MOTOR_VELOCITY_MAX,
  MOTOR_KP_MIN, MOTOR_KP_MAX,
  MOTOR_KD_MIN, MOTOR_KD_MAX,
  MOTOR3_TORQUE_MIN, MOTOR3_TORQUE_MAX
};

/*
 * 最近一次收到的电机反馈原始值，可在调试器 Watch 窗口中观察。
 * position_raw 为 16 位；velocity_raw 和 torque_raw 的有效宽度为 12 位。
 */
typedef struct
{
  float duration[MOTOR_POSITION_PHASE_COUNT];
  float acceleration[MOTOR_POSITION_PHASE_COUNT];
  float phase_position_rad, phase_velocity_rad_s, phase_elapsed_s;
  float target_rad;
  uint8_t phase, count, valid;
} MotorPositionTrajectory_t;

typedef struct
{
  uint8_t id;                         /* 电机 CAN 节点 ID，同时决定广播槽位 */
  const MotorevoRange_t *range;       /* 该型号电机的 MIT 物理量映射范围 */
  float gear_ratio;                   /* 电机转角幅值 / 外部输出轴转角幅值 */
  float direction;                    /* 输出轴到电机侧的方向系数：+1 或 -1 */
  volatile uint16_t feedback_position_raw;
  volatile uint16_t feedback_velocity_raw;
  volatile uint16_t feedback_torque_raw;
  volatile uint8_t feedback_temperature;
  volatile uint16_t feedback_status;
  volatile float feedback_position_rad;    /* 外部输出轴实际位置，单位 rad */
  volatile float feedback_velocity_rad_s;  /* 外部输出轴实际速度，单位 rad/s */
  volatile float feedback_torque_nm;       /* 电机侧反馈扭矩，未换算外接齿轮，单位 Nm */
  volatile int16_t feedback_temperature_c; /* 解包后的线圈温度，单位 °C */
  volatile uint32_t last_feedback_tick;
  volatile uint32_t can_tx_error_count;
  volatile uint32_t last_can_error;
  volatile uint32_t fault_recovery_count;
  volatile uint8_t feedback_seen;
  volatile uint32_t control_tx_count;
  volatile float target_position_deg;    /* 外部输出轴目标角度，供 Watch 查看 */
  volatile float target_position_rad;    /* 外部输出轴目标角度，单位 rad */
  volatile float velocity_command_rad_s; /* 输出轴目标速度 */
  volatile uint8_t velocity_mode; /* 0=位置模式，非 0=速度模式 */
  float command_position_rad;            /* 输出轴位置参考，封包时换算倍率和方向 */
  float command_velocity_rad_s;          /* 输出轴速度参考，供 Watch 观察轨迹 */
  float position_speed_rad_s;            /* 位置模式输出轴速度上限 */
  float position_accel_rad_s2;            /* 位置模式输出轴加/减速度上限 */
  MotorPositionTrajectory_t position_trajectory;
  uint32_t next_enable_retry_tick;       /* CAN 超时故障允许再次清错的时刻 */
  uint32_t recovery_enable_tick;         /* 清错后允许重新使能的时刻 */
  uint8_t recovery_enable_pending;       /* 已清错，正在等待重新使能 */
} MotorState_t;

static MotorState_t motor_states[MOTOR_COUNT] =
{
  {
    .id = MOTOR1_ID,
    .range = &motor1_range,
    .gear_ratio = MOTOR1_GEAR_RATIO,
    .direction = MOTOR1_DIRECTION,
    .position_speed_rad_s = MOTOR1_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .position_accel_rad_s2 = MOTOR1_POSITION_ACCEL_DEG_S2 * MOTOR_DEG_TO_RAD,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .id = MOTOR2_ID,
    .range = &motor2_range,
    .gear_ratio = MOTOR2_GEAR_RATIO,
    .direction = MOTOR2_DIRECTION,
    .position_speed_rad_s = MOTOR2_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .position_accel_rad_s2 = MOTOR2_POSITION_ACCEL_DEG_S2 * MOTOR_DEG_TO_RAD,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .id = MOTOR3_ID,
    .range = &motor3_range,
    .gear_ratio = MOTOR3_GEAR_RATIO,
    .direction = MOTOR3_DIRECTION,
    .position_speed_rad_s = MOTOR3_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .position_accel_rad_s2 = MOTOR3_POSITION_ACCEL_DEG_S2 * MOTOR_DEG_TO_RAD,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  }
};

/* 以下计数器仅用于调试，不参与控制决策，可直接加入 Watch 窗口。 */
static volatile uint32_t motor_control_deadline_miss_count; /* 5 ms 调度超期次数 */
static volatile uint32_t motor_control_tx_busy_count;       /* CAN TX FIFO 满次数 */
static volatile uint32_t motor_fdcan_bus_off_count;         /* 检测到 Bus-Off 的次数 */
static volatile uint32_t motor_fdcan_restart_error_count;   /* Bus-Off 重启失败次数 */
static uint32_t motor_next_control_tick;
static uint32_t motor_next_fdcan_restart_tick;
static const char *motor_startup_stage = "INIT";
static uint8_t motor_startup_id;

/* 控制调度器每 5 ms 读取一次输出轴目标。 */
static uint32_t motor_last_position_update_tick;

#if !DOGH7_ECHO_DEMO
static MotorCommandParser motor_usb_parser;
static uint32_t motor_usb_session, motor_usb_last_byte_tick;
static uint32_t motor_usb_next_feedback_tick;
static uint8_t motor_usb_connected;
static uint8_t motor_usb_ready;
static uint8_t motor_usb_control_started; /* 首条有效运动命令前保持零刚度，不自动回零。 */
static uint8_t motor_usb_motion_active;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
/* CAN FD 协议封装与电机管理命令。 */
static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id,
                                            uint32_t data_length,
                                            const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Send8(uint16_t id, const uint8_t data[8]);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t motor_id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t motor_id);
static int8_t Motorevo_FindMotorIndex(uint32_t motor_id);
static float Motorevo_Clamp(float value, float min, float max);
static float Motorevo_UnmapU16(uint16_t raw, float min, float max);
static float Motorevo_UnmapU12(uint16_t raw, float min, float max);
static uint16_t Motorevo_MapU12(float value, float min, float max);
static void Motorevo_PackMit(float position_ref,
                             float velocity_ref,
                             float kp,
                             float kd,
                             float torque_ref,
                             const MotorState_t *motor,
                             uint8_t data[8]);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t motor_id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t motor_id);
static HAL_StatusTypeDef Motorevo_TryStartup(void);

/* 反馈接收、周期控制以及故障恢复任务。 */
static void Motorevo_ConfigRxFilter(void);
static void Motorevo_DrainRxFifo(void);
static void Motorevo_ProcessFeedbackFrame(const FDCAN_RxHeaderTypeDef *header,
                                           const uint8_t *data);
static void Motorevo_DelayWithFeedback(uint32_t delay_ms);
static void Motorevo_RunControlCycle(uint32_t now);
static void Motorevo_ResetPositionTrajectory(MotorState_t *motor);
static void Motorevo_PlanPositionTrajectory(MotorState_t *motor);
static void Motorevo_StepPositionTrajectory(MotorState_t *motor, float dt);
static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8]);
static void Motorevo_ServiceFaultRecovery(uint32_t now);
static void Motorevo_ServiceFdcan(uint32_t now);
static HAL_StatusTypeDef Motorevo_RestartFdcan(void);


#if !DOGH7_ECHO_DEMO
static void Motorevo_ServiceUsb(uint32_t now);
static void Motorevo_ReportFeedback(uint32_t now);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

#if defined(DEBUG)
  /* Keep SWD accessible while the main loop sleeps between SysTick interrupts. */
  HAL_DBGMCU_EnableDBGSleepMode();
#endif

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

#if DOGH7_ECHO_DEMO
  /* Echo 固件不进入下方电机启动流程，也不发送 CAN 控制或角度报告。 */
  for (;;)
  {
    UsbEcho_Service();
    __WFI();
  }
#endif

  /* 配置电机反馈帧接收过滤器，然后启动 FDCAN 外设。 */
  Motorevo_ConfigRxFilter();
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动失败时重试通信；未确认三台电机的模式前不使能。 */
  Motorevo_DelayWithFeedback(MOTOR_STARTUP_SETTLE_MS);
  for (;;)
  {
    HAL_StatusTypeDef status = Motorevo_TryStartup();
    if (status == HAL_OK)
    {
      break;
    }

    /* 重启 CAN 控制器，随后按原周期重试启动。 */
    (void)Motorevo_RestartFdcan();
    Motorevo_DelayWithFeedback(MOTOR_STARTUP_RETRY_MS);
  }

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    motor_states[motor_index].next_enable_retry_tick = 0U;
  }

  motor_last_position_update_tick = HAL_GetTick();
  motor_next_control_tick = motor_last_position_update_tick;
#if !DOGH7_ECHO_DEMO
  /* 丢弃电机初始化期间排队的运动指令，电脑应等待角度回传后再控制。 */
  UsbMotor_DiscardInput();
  motor_usb_session = UsbMotor_Session();
  motor_usb_ready = 1U;
  motor_usb_next_feedback_tick = motor_last_position_update_tick;
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    Motorevo_DrainRxFifo();
    now = HAL_GetTick();
    Motorevo_ServiceFdcan(now);
    Motorevo_ServiceFaultRecovery(now);
    now = HAL_GetTick();
#if !DOGH7_ECHO_DEMO
    Motorevo_ServiceUsb(now);
#endif

    if ((int32_t)(now - motor_next_control_tick) >= 0)
    {
      /* 固定 5 ms 周期发送一帧广播控制数据。 */
      Motorevo_RunControlCycle(now);
      motor_next_control_tick += MOTOR_CONTROL_PERIOD_MS;

      if ((int32_t)(now - motor_next_control_tick) >= 0)
      {
        /* 已落后完整周期时不追发旧帧，只安排下一次最新控制量。 */
        motor_next_control_tick = now + MOTOR_CONTROL_PERIOD_MS;
        motor_control_deadline_miss_count++;
      }
    }

    /* SysTick 每 1 ms 唤醒，避免 HAL_Delay(1) 额外占用调度时间。 */
    __WFI();

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 160;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 10;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static HAL_StatusTypeDef Motorevo_TryStartup(void)
{
  HAL_StatusTypeDef status;

  /* 先确认全部电机的 MIT 模式，避免后续电机未就绪时反复使能前面的电机。 */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    motor_startup_id = motor_states[i].id;
    motor_startup_stage = "DISABLE";
    status = Motorevo_Disable(motor_startup_id);
    if (status != HAL_OK)
    {
      return status;
    }
    HAL_Delay(20U);

    motor_startup_stage = "SET_MIT";
    status = Motorevo_SetControlModeMit(motor_startup_id);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    motor_startup_id = motor_states[i].id;
    motor_startup_stage = "CLEAR_FAULT";
    status = Motorevo_ClearFault(motor_startup_id);
    if (status != HAL_OK)
    {
      break;
    }
    HAL_Delay(20U);

    motor_startup_stage = "ENABLE";
    status = Motorevo_Enable(motor_startup_id);
    if (status != HAL_OK)
    {
      break;
    }
  }

  if (status != HAL_OK)
  {
    /* 若使能阶段发送失败，尽力撤销已使能的电机，不下发运动控制帧。 */
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      (void)Motorevo_Disable(motor_states[i].id);
    }
  }
  return status;
}

/* 将反馈帧中的 Motor ID 映射为 motor_states 数组下标；找不到时返回 -1。 */
static int8_t Motorevo_FindMotorIndex(uint32_t motor_id)
{
  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    if (motor_states[motor_index].id == motor_id)
    {
      return (int8_t)motor_index;
    }
  }

  return -1;
}

static float Motorevo_Clamp(float value, float min, float max)
{
  /* 将输入限制在电机参数允许的通信范围内。 */
  if (value < min)
  {
    return min;
  }
  if (value > max)
  {
    return max;
  }
  return value;
}

static uint16_t Motorevo_MapU16(float value, float min, float max)
{
  /* 将物理量线性映射为 16 位无符号原始值（0~65535）。 */
  float ratio = (Motorevo_Clamp(value, min, max) - min) / (max - min);
  return (uint16_t)(ratio * 65535.0f);
}

static float Motorevo_UnmapU16(uint16_t raw, float min, float max)
{
  /* 将反馈位置原始值反算为物理位置，供角度限幅保护使用。 */
  return min + ((float)raw / 65535.0f) * (max - min);
}

static float Motorevo_UnmapU12(uint16_t raw, float min, float max)
{
  /* 将反馈帧中的 12 位速度/扭矩原始值反算为物理量。 */
  if (raw > 4095U)
  {
    raw = 4095U;
  }

  return min + ((float)raw / 4095.0f) * (max - min);
}

static uint16_t Motorevo_MapU12(float value, float min, float max)
{
  /* MIT 模式的速度、Kp、Kd 和前馈扭矩均映射为 12 位。 */
  float ratio = (Motorevo_Clamp(value, min, max) - min) / (max - min);
  return (uint16_t)(ratio * 4095.0f);
}

static HAL_StatusTypeDef Motorevo_SendFrame(uint16_t id,
                                            uint32_t data_length,
                                            const uint8_t *data)
{
  FDCAN_TxHeaderTypeDef tx_header = {0};

  /*
   * 控制线程不能在发送队列满时等待，否则一次总线异常就会破坏
   * 后续控制帧的固定周期。队列满交给上层统计，下一周期再发送最新目标。
   */
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)
  {
    return HAL_BUSY;
  }

  /* Motorevo 使用标准 ID、CAN FD 数据帧，并开启 BRS 数据段加速。 */
  tx_header.Identifier          = id;
  tx_header.IdType              = FDCAN_STANDARD_ID;
  tx_header.TxFrameType         = FDCAN_DATA_FRAME;
  tx_header.DataLength          = data_length;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch       = FDCAN_BRS_ON;
  tx_header.FDFormat            = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker       = 0;

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,
                                       &tx_header,
                                       (uint8_t *)data);
}

static HAL_StatusTypeDef Motorevo_Send8(uint16_t id, const uint8_t data[8])
{
  return Motorevo_SendFrame(id, FDCAN_DLC_BYTES_8, data);
}

static HAL_StatusTypeDef Motorevo_Enable(uint8_t motor_id)
{
  /* 管理命令：0xFC 表示使能，前 7 个字节必须为 0xFF。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFC
  };
  return Motorevo_Send8((uint16_t)(0x100U + motor_id), data);
}

static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t motor_id)
{
  /* 管理命令：0xFB 表示清除故障。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFB
  };
  return Motorevo_Send8((uint16_t)(0x100U + motor_id), data);
}

HAL_StatusTypeDef Motorevo_Disable(uint8_t motor_id)
{
  /* 管理命令：0xFD 表示失能；该函数可供其他文件调用。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFD
  };
  return Motorevo_Send8((uint16_t)(0x100U + motor_id), data);
}

static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t motor_id)
{
  /*
   * 参数写命令（ID = 0x600 + Motor ID）：
   * Index 11 为 Int32 类型的 Control Mode，数值 2 表示 MIT 模式。
   * Data0~Data3 使用小端序。这里只修改运行值，不发送 Index 0 保存命令。
   */
  const uint8_t data[8] =
  {
    0x67,
    MOTOR_CONTROL_MODE_INDEX,
    MOTOR_CONTROL_MODE_MIT, 0x00, 0x00, 0x00,
    0x15,
    0x76
  };
  HAL_StatusTypeDef status =
      Motorevo_Send8((uint16_t)(0x600U + motor_id), data);

  if (status != HAL_OK)
  {
    return status;
  }

  /* 收到参数写回包后才允许使能，避免旧模式误解后续 MIT 控制帧。 */
  uint32_t wait_start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - wait_start) <
         MOTOR_PARAMETER_REPLY_TIMEOUT_MS)
  {
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
    {
      FDCAN_RxHeaderTypeDef rx_header;
      uint8_t reply[MOTOR_BROADCAST_FRAME_SIZE]; /* HAL 按实际 DLC 复制，最多 64 字节 */

      if (HAL_FDCAN_GetRxMessage(&hfdcan1,
                                 FDCAN_RX_FIFO0,
                                 &rx_header,
                                 reply) == HAL_OK)
      {
        /* 等待参数确认时也保留角度反馈，避免启动阶段丢弃电机数据。 */
        Motorevo_ProcessFeedbackFrame(&rx_header, reply);
        if (rx_header.IdType == FDCAN_STANDARD_ID &&
            rx_header.RxFrameType == FDCAN_DATA_FRAME &&
            rx_header.DataLength == FDCAN_DLC_BYTES_8 &&
            rx_header.Identifier == (uint32_t)(0x600U + motor_id) &&
            reply[0] == motor_id &&
            reply[1] == MOTOR_CONTROL_MODE_INDEX &&
            reply[2] == MOTOR_CONTROL_MODE_MIT &&
            reply[3] == 0x00U && reply[4] == 0x00U && reply[5] == 0x00U &&
            reply[6] == 0x00U && reply[7] == 0xFFU)
        {
          return HAL_OK;
        }
      }
    }

#if !DOGH7_ECHO_DEMO
    Motorevo_ServiceUsb(HAL_GetTick());
#endif
    HAL_Delay(1);
  }

  return HAL_TIMEOUT;
}

static void Motorevo_PackMit(float position_ref,
                             float velocity_ref,
                             float kp,
                             float kd,
                             float torque_ref,
                             const MotorState_t *motor,
                             uint8_t data[8])
{
  /*
   * MIT 8-byte payload, used by both individual and broadcast control frames:
   * Byte0~1: theta_ref(16 bit)；Byte2 + Byte3 高半字节: Vref(12 bit)；
   * Byte3 低半字节 + Byte4: Kp(12 bit)；
   * Byte5 + Byte6 高半字节: Kd(12 bit)；
   * Byte6 低半字节 + Byte7: Tref(12 bit)。
   */
  const MotorevoRange_t *range = motor->range;
  float output_to_motor_scale = motor->gear_ratio * motor->direction;
  float min_position_rad = MOTOR_POSITION_LIMIT_MIN_RAD * output_to_motor_scale;
  float max_position_rad = MOTOR_POSITION_LIMIT_MAX_RAD * output_to_motor_scale;

  /* 反向电机的两个限位端点次序相反，排序后用于检查电机侧量化边界。 */
  if (min_position_rad > max_position_rad)
  {
    float temporary = min_position_rad;
    min_position_rad = max_position_rad;
    max_position_rad = temporary;
  }

  /* 上层控制量使用输出轴坐标，封包时统一转换到电机侧；通信映射范围保持原值。 */
  position_ref = Motorevo_Clamp(position_ref,
                                MOTOR_POSITION_LIMIT_MIN_RAD,
                                MOTOR_POSITION_LIMIT_MAX_RAD) * output_to_motor_scale;
  velocity_ref = Motorevo_Clamp(velocity_ref * output_to_motor_scale,
                                -MOTOR_VELOCITY_LIMIT_RAD_S,
                                MOTOR_VELOCITY_LIMIT_RAD_S);
  uint16_t position_raw = Motorevo_MapU16(position_ref,
                                          range->theta_min,
                                          range->theta_max);
  uint16_t velocity_raw = Motorevo_MapU12(velocity_ref,
                                          range->velocity_min,
                                          range->velocity_max);
  uint16_t kp_raw = Motorevo_MapU12(kp, range->kp_min, range->kp_max);
  uint16_t kd_raw = Motorevo_MapU12(kd, range->kd_min, range->kd_max);
  uint16_t torque_raw = Motorevo_MapU12(torque_ref,
                                        range->torque_min,
                                        range->torque_max);

  /* 量化后也必须留在电机侧边界内，兼容同向和反向电机。 */
  if (Motorevo_UnmapU16(position_raw, range->theta_min, range->theta_max) <
      min_position_rad)
  {
    position_raw++;
  }
  else if (Motorevo_UnmapU16(position_raw, range->theta_min, range->theta_max) >
           max_position_rad)
  {
    position_raw--;
  }

  /* 按手册规定的高字节在前顺序组帧。 */
  data[0] = (uint8_t)(position_raw >> 8);
  data[1] = (uint8_t)(position_raw & 0xFFU);
  data[2] = (uint8_t)(velocity_raw >> 4);
  data[3] = (uint8_t)(((velocity_raw & 0x0FU) << 4) |
                      ((kp_raw >> 8) & 0x0FU));
  data[4] = (uint8_t)(kp_raw & 0xFFU);
  data[5] = (uint8_t)(kd_raw >> 4);
  data[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) |
                      ((torque_raw >> 8) & 0x0FU));
  data[7] = (uint8_t)(torque_raw & 0xFFU);

}

static void Motorevo_ConfigRxFilter(void)
{
  FDCAN_FilterTypeDef filter = {0};

  /* 暂时接收所有标准帧，随后在软件中只解析配置电机的反馈 ID。 */
  filter.IdType       = FDCAN_STANDARD_ID;
  filter.FilterIndex  = 0;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;

  filter.FilterID1 = 0x000U;
  filter.FilterID2 = 0x000U;

  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Motorevo_ProcessFeedbackFrame(const FDCAN_RxHeaderTypeDef *header,
                                           const uint8_t *data)
{
  if ((header->IdType != FDCAN_STANDARD_ID) ||
      (header->RxFrameType != FDCAN_DATA_FRAME) ||
      (header->DataLength != FDCAN_DLC_BYTES_8))
  {
    return;
  }

  int8_t motor_index = Motorevo_FindMotorIndex(header->Identifier);
  if (motor_index < 0)
  {
    return;
  }
  MotorState_t *motor = &motor_states[(uint8_t)motor_index];

  /*
   * CAN_MASTER=-1 时反馈 ID 为 Motor ID。
   * Byte0~1 是高字节在前的实际位置，不是控制命令的目标角度。
   * 按 CAN COM Theta MIN/MAX 还原电机 rad，再换算减速比和方向得到输出轴 rad。
   */
  motor->feedback_position_raw = ((uint16_t)data[0] << 8) | data[1];
  motor->feedback_velocity_raw =
      ((uint16_t)data[2] << 4) | ((data[3] >> 4) & 0x0FU);
  motor->feedback_torque_raw =
      ((uint16_t)(data[3] & 0x0FU) << 8) | data[4];
  motor->feedback_temperature = data[5];
  motor->feedback_status = ((uint16_t)data[6] << 8) | data[7];
  motor->feedback_position_rad =
      Motorevo_UnmapU16(motor->feedback_position_raw,
                        motor->range->theta_min,
                        motor->range->theta_max) / motor->gear_ratio * motor->direction;
  motor->feedback_velocity_rad_s =
      Motorevo_UnmapU12(motor->feedback_velocity_raw,
                        motor->range->velocity_min,
                        motor->range->velocity_max) / motor->gear_ratio * motor->direction;
  motor->feedback_torque_nm =
      Motorevo_UnmapU12(motor->feedback_torque_raw,
                        motor->range->torque_min,
                        motor->range->torque_max);
  motor->feedback_temperature_c = (int16_t)data[5] - 40;
  motor->last_feedback_tick = HAL_GetTick();
  motor->feedback_seen = 1U;
}

static void Motorevo_DrainRxFifo(void)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t data[MOTOR_BROADCAST_FRAME_SIZE];

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0,
                               &rx_header, data) == HAL_OK)
    {
      Motorevo_ProcessFeedbackFrame(&rx_header, data);
    }
  }
}

/* 启动/重试等待期间继续接收角度反馈，不下发新的运动控制帧。 */
static void Motorevo_DelayWithFeedback(uint32_t delay_ms)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < delay_ms)
  {
    Motorevo_DrainRxFifo();
#if !DOGH7_ECHO_DEMO
    Motorevo_ServiceUsb(HAL_GetTick());
#endif
    HAL_Delay(1U);
  }
}

static HAL_StatusTypeDef Motorevo_RestartFdcan(void)
{
  /* Bus-Off 后由 HAL 停止并重新启动控制器，不改动过滤器和位时序。 */
  HAL_StatusTypeDef status = HAL_FDCAN_Stop(&hfdcan1);

  if (status != HAL_OK)
  {
    return status;
  }

  return HAL_FDCAN_Start(&hfdcan1);
}

/* SE、USB 会话变化及模式切换清理轨迹；这些停止操作优先于加速度限制。 */
static void Motorevo_ResetPositionTrajectory(MotorState_t *motor)
{
  memset(&motor->position_trajectory, 0, sizeof(motor->position_trajectory));
  motor->command_velocity_rad_s = 0.0f;
}

static void Motorevo_PlanPositionTrajectory(MotorState_t *motor)
{
  MotorPositionTrajectory_t *trajectory = &motor->position_trajectory;
  float acceleration = motor->position_accel_rad_s2;
  float speed = Motorevo_Clamp(motor->position_speed_rad_s, 0.0f,
                               MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio);
  float position = motor->command_position_rad;
  float velocity = motor->command_velocity_rad_s;
  memset(trajectory, 0, sizeof(*trajectory));
  trajectory->valid = 1U;
  trajectory->target_rad = motor->target_position_rad;
  trajectory->phase_position_rad = position;
  trajectory->phase_velocity_rad_s = velocity;

  /* Invalid configuration must hold, never jump directly to a target. */
  if (!(acceleration > 0.0f && speed > 0.0f))
  {
    trajectory->target_rad = position;
    motor->command_velocity_rad_s = 0.0f;
    return;
  }

  /* Retargeting preserves reference position/velocity: brake first, then plan
   * a rest-to-rest move. Repeated identical L commands do not restart this plan.
   */
  if (velocity != 0.0f)
  {
    float time = fabsf(velocity) / acceleration;
    trajectory->duration[trajectory->count] = time;
    trajectory->acceleration[trajectory->count++] = velocity > 0.0f ? -acceleration : acceleration;
    position += 0.5f * velocity * time;
  }
  float distance = trajectory->target_rad - position;
  float direction = distance >= 0.0f ? 1.0f : -1.0f;
  distance = fabsf(distance);
  if (distance > 0.0f)
  {
    /* Short moves reach a smaller peak velocity (triangle); longer moves cruise. */
    float peak_speed = sqrtf(acceleration * distance);
    if (peak_speed > speed) peak_speed = speed;
    float ramp_time = peak_speed / acceleration;
    float cruise_distance = distance - peak_speed * ramp_time;
    trajectory->duration[trajectory->count] = ramp_time;
    trajectory->acceleration[trajectory->count++] = direction * acceleration;
    if (cruise_distance > 0.0f)
    {
      trajectory->duration[trajectory->count] = cruise_distance / peak_speed;
      trajectory->acceleration[trajectory->count++] = 0.0f;
    }
    trajectory->duration[trajectory->count] = ramp_time;
    trajectory->acceleration[trajectory->count++] = -direction * acceleration;
  }
}

static void Motorevo_StepPositionTrajectory(MotorState_t *motor, float dt)
{
  MotorPositionTrajectory_t *trajectory = &motor->position_trajectory;
  if (trajectory->valid == 0U || trajectory->target_rad != motor->target_position_rad)
    Motorevo_PlanPositionTrajectory(motor);

  /* Evaluate each constant-acceleration segment analytically. A control tick
   * can cross a phase boundary without losing time or abruptly dropping speed.
   */
  while (trajectory->phase < trajectory->count && dt > 0.0f)
  {
    uint8_t phase = trajectory->phase;
    float remaining = trajectory->duration[phase] - trajectory->phase_elapsed_s;
    float step = dt < remaining ? dt : remaining;
    trajectory->phase_elapsed_s += step;
    dt -= step;
    if (step < remaining) break;
    float time = trajectory->duration[phase];
    float acceleration = trajectory->acceleration[phase];
    trajectory->phase_position_rad += trajectory->phase_velocity_rad_s * time +
                                     0.5f * acceleration * time * time;
    trajectory->phase_velocity_rad_s += acceleration * time;
    /* Every ramp ends at its exact planned velocity, up to float roundoff. */
    if (fabsf(trajectory->phase_velocity_rad_s) < 0.000001f)
      trajectory->phase_velocity_rad_s = 0.0f;
    trajectory->phase_elapsed_s = 0.0f;
    trajectory->phase++;
  }
  if (trajectory->phase >= trajectory->count)
  {
    motor->command_position_rad = trajectory->target_rad;
    motor->command_velocity_rad_s = 0.0f;
  }
  else
  {
    float time = trajectory->phase_elapsed_s;
    float acceleration = trajectory->acceleration[trajectory->phase];
    motor->command_position_rad = trajectory->phase_position_rad +
        trajectory->phase_velocity_rad_s * time + 0.5f * acceleration * time * time;
    motor->command_velocity_rad_s = trajectory->phase_velocity_rad_s + acceleration * time;
  }
}

static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8])
{
  /*
   * 该函数只计算一台电机的 8 字节 MIT 数据：
   * L 命令使用独立的输出轴加速度受限梯形轨迹；
   * V 命令保留原有积分/限速行为；最终统一执行软件限位并换算到电机侧。
   */
  float velocity_ref_rad_s = 0.0f;
  float velocity_limit_rad_s = MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio;
  float min_position_rad = MOTOR_POSITION_LIMIT_MIN_RAD;
  float max_position_rad = MOTOR_POSITION_LIMIT_MAX_RAD;
  uint8_t velocity_mode = motor->velocity_mode;
  float requested_velocity_rad_s = motor->velocity_command_rad_s;

  /* 使用近期反馈阻止速度命令继续向机械角度边界外推进。 */
  if ((velocity_mode != 0U) &&
      (motor->feedback_seen != 0U) &&
      ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS))
  {
    float actual_position_rad = motor->feedback_position_rad;

    if ((actual_position_rad <= min_position_rad) &&
        (requested_velocity_rad_s < 0.0f))
    {
      motor->target_position_rad = min_position_rad;
      motor->command_position_rad = min_position_rad;
      motor->target_position_deg = min_position_rad * MOTOR_RAD_TO_DEG;
    }
    else if ((actual_position_rad >= max_position_rad) &&
             (requested_velocity_rad_s > 0.0f))
    {
      motor->target_position_rad = max_position_rad;
      motor->command_position_rad = max_position_rad;
      motor->target_position_deg = max_position_rad * MOTOR_RAD_TO_DEG;
    }
  }

  if (velocity_mode != 0U)
  {
    float next_position_rad = motor->target_position_rad +
                              requested_velocity_rad_s * position_dt;

    next_position_rad = Motorevo_Clamp(next_position_rad,
                                       min_position_rad,
                                       max_position_rad);
    motor->target_position_rad = next_position_rad;
    motor->target_position_deg = next_position_rad * MOTOR_RAD_TO_DEG;
  }

  /* 在计算速度参考前再次限幅，位于边界时不能产生继续向外的速度。 */
  motor->target_position_rad = Motorevo_Clamp(motor->target_position_rad,
                                              min_position_rad,
                                              max_position_rad);
  motor->command_position_rad = Motorevo_Clamp(motor->command_position_rad,
                                               min_position_rad,
                                               max_position_rad);

  if (velocity_mode == 0U)
  {
    Motorevo_StepPositionTrajectory(motor, position_dt);
    velocity_ref_rad_s = motor->command_velocity_rad_s;
  }
  else
  {
    motor->position_trajectory.valid = 0U;
    float position_error = motor->target_position_rad - motor->command_position_rad;
    float max_position_step = velocity_limit_rad_s * position_dt;

    if (position_error > max_position_step)
    {
      motor->command_position_rad += max_position_step;
      velocity_ref_rad_s = velocity_limit_rad_s;
    }
    else if (position_error < -max_position_step)
    {
      motor->command_position_rad -= max_position_step;
      velocity_ref_rad_s = -velocity_limit_rad_s;
    }
    else
    {
      motor->command_position_rad = motor->target_position_rad;
      velocity_ref_rad_s = position_error / position_dt;
    }
  }

  velocity_ref_rad_s = Motorevo_Clamp(velocity_ref_rad_s,
                                      -velocity_limit_rad_s,
                                      velocity_limit_rad_s);

  /* 位置模式和速度模式都使用近期反馈，禁止边界处继续给出向外的速度参考。
   * 位置参考仍保留在软件范围内，允许电机向范围内纠偏。
   */
  if ((motor->feedback_seen != 0U) &&
      ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS))
  {
    float actual_position_rad = motor->feedback_position_rad;
    if (((actual_position_rad <= min_position_rad) && (velocity_ref_rad_s < 0.0f)) ||
        ((actual_position_rad >= max_position_rad) && (velocity_ref_rad_s > 0.0f)))
    {
      velocity_ref_rad_s = 0.0f;
    }
  }

  /* Normal position plans stay within bounds. Software boundaries take priority
   * if a mode transition or abnormal state would put the reference outside them.
   */
  float bounded_position = Motorevo_Clamp(motor->command_position_rad,
                                          min_position_rad, max_position_rad);
  if (bounded_position != motor->command_position_rad)
  {
    motor->command_position_rad = bounded_position;
    velocity_ref_rad_s = 0.0f;
    Motorevo_ResetPositionTrajectory(motor);
  }
  motor->command_velocity_rad_s = velocity_ref_rad_s;

  Motorevo_PackMit(motor->command_position_rad,
                   velocity_ref_rad_s,
                   MOTOR_MIT_KP,
                   MOTOR_MIT_KD,
                   MOTOR_MIT_TORQUE,
                   motor,
                   data);
}

static void Motorevo_RunControlCycle(uint32_t now)
{
  uint32_t elapsed_ms = now - motor_last_position_update_tick;
  static const uint8_t neutral_mit_data[8] =
  {
    0x7F, 0xFF, 0x7F, 0xF0,
    0x00, 0x00, 0x07, 0xFF
  };
  uint8_t broadcast_data[MOTOR_BROADCAST_FRAME_SIZE];
  HAL_StatusTypeDef tx_status;

  /*
   * 未使用的广播槽位也必须填入“零输出”的 MIT 编码。
   * 不能直接清零：全 0 在 MIT 映射中代表最小速度和最小扭矩，并不安全。
   */
  for (uint32_t slot = 0U; slot < (MOTOR_BROADCAST_FRAME_SIZE / 8U); slot++)
  {
    for (uint32_t byte_index = 0U; byte_index < 8U; byte_index++)
    {
      broadcast_data[slot * 8U + byte_index] = neutral_mit_data[byte_index];
    }
  }

  if (elapsed_ms == 0U)
  {
    elapsed_ms = MOTOR_CONTROL_PERIOD_MS;
  }
  else if (elapsed_ms > MOTOR_CONTROL_DT_MAX_MS)
  {
    elapsed_ms = MOTOR_CONTROL_DT_MAX_MS;
  }

  motor_last_position_update_tick = now;

  {
    float position_dt = (float)elapsed_ms * 0.001f;

    for (uint8_t motor_index = 0U;
         motor_index < MOTOR_COUNT;
         motor_index++)
    {
      MotorState_t *motor = &motor_states[motor_index];
      /* Motor ID 从 1 开始，因此 ID=n 对应广播帧中的第 n 个 8 字节槽位。 */
      uint32_t slot_offset = ((uint32_t)motor->id - 1U) * 8U;

#if !DOGH7_ECHO_DEMO
      if (motor_usb_control_started == 0U) continue;
#endif
      Motorevo_RunMotorControl(motor,
                               now,
                               position_dt,
                               &broadcast_data[slot_offset]);
    }
  }

  /* 一个 64 字节广播帧同时更新全部电机，只占用一个 TX FIFO 元素。 */
  tx_status = Motorevo_SendFrame(MOTOR_BROADCAST_ID,
                                 FDCAN_DLC_BYTES_64,
                                 broadcast_data);

  if (tx_status == HAL_OK)
  {
    for (uint8_t motor_index = 0U;
         motor_index < MOTOR_COUNT;
         motor_index++)
    {
      motor_states[motor_index].control_tx_count++;
    }
    return;
  }

  if (tx_status == HAL_BUSY)
  {
    motor_control_tx_busy_count++;
  }

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    motor_states[motor_index].can_tx_error_count++;
    motor_states[motor_index].last_can_error = HAL_FDCAN_GetError(&hfdcan1);
  }
}

static void Motorevo_ServiceFdcan(uint32_t now)
{
  FDCAN_ProtocolStatusTypeDef protocol_status;

  if ((int32_t)(now - motor_next_fdcan_restart_tick) < 0)
  {
    return;
  }

  /* 仅 Bus-Off 才重启外设；普通发送繁忙不应打断 5 ms 控制节拍。 */
  if ((HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol_status) != HAL_OK) ||
      (protocol_status.BusOff == 0U))
  {
    return;
  }

  motor_next_fdcan_restart_tick = now + MOTOR_BUS_OFF_RETRY_MS;
  motor_fdcan_bus_off_count++;

  if (Motorevo_RestartFdcan() != HAL_OK)
  {
    motor_fdcan_restart_error_count++;
  }
}

static void Motorevo_ServiceFaultRecovery(uint32_t now)
{
  /*
   * 只自动恢复 CAN 通信超时故障。过压、过流、过温、堵转和位置超限
   * 必须保留现场，禁止自动反复清错/使能。
   */
  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    MotorState_t *motor = &motor_states[motor_index];
    uint8_t feedback_is_fresh =
        ((motor->feedback_seen != 0U) &&
         ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS));
    uint16_t active_faults = motor->feedback_status & MOTOR_FAULT_STATUS_MASK;
    uint8_t has_nonrecoverable_fault =
        ((active_faults & (uint16_t)~MOTOR_CAN_TIMEOUT_FAULT_MASK) != 0U);

    /* 发现非 CAN 超时故障后，立即取消尚未执行的重新使能动作。 */
    if ((feedback_is_fresh != 0U) && (has_nonrecoverable_fault != 0U))
    {
      motor->recovery_enable_pending = 0U;
      continue;
    }

    /* 清错后的使能使用定时状态机，期间控制帧仍按 5 ms 周期发送。 */
    if (motor->recovery_enable_pending != 0U)
    {
      if ((int32_t)(now - motor->recovery_enable_tick) >= 0)
      {
        if (Motorevo_Enable(motor->id) == HAL_OK)
        {
          motor->recovery_enable_pending = 0U;
          motor->fault_recovery_count++;
        }
        else
        {
          motor->recovery_enable_tick = now + MOTOR_CONTROL_PERIOD_MS;
        }
      }
      continue;
    }

    /* 没有反馈不能证明电机失能，避免周期性插入清错/使能帧。 */
    if ((feedback_is_fresh == 0U) ||
        ((active_faults & MOTOR_CAN_TIMEOUT_FAULT_MASK) == 0U))
    {
      continue;
    }

    if ((int32_t)(now - motor->next_enable_retry_tick) < 0)
    {
      continue;
    }

    motor->next_enable_retry_tick = now + MOTOR_ENABLE_RETRY_MS;
    if (Motorevo_ClearFault(motor->id) == HAL_OK)
    {
      motor->recovery_enable_pending = 1U;
      motor->recovery_enable_tick = now + MOTOR_RECOVERY_ENABLE_DELAY_MS;
    }
  }
}

#if !DOGH7_ECHO_DEMO
static int Motorevo_HasFreshFeedback(uint32_t now)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    if (motor_states[i].feedback_seen == 0U ||
        (uint32_t)(now - motor_states[i].last_feedback_tick) > MOTOR_FEEDBACK_FRESH_MS ||
        (motor_states[i].feedback_status & MOTOR_FAULT_STATUS_MASK) != 0U) return 0;
  return 1;
}

static void Motorevo_HoldPosition(uint32_t now)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    MotorState_t *motor = &motor_states[i];
    float hold = motor->command_position_rad;
    if (motor->feedback_seen != 0U &&
        (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS)
      hold = motor->feedback_position_rad;
    hold = Motorevo_Clamp(hold, MOTOR_POSITION_LIMIT_MIN_RAD, MOTOR_POSITION_LIMIT_MAX_RAD);
    motor->velocity_mode = 0U;
    motor->velocity_command_rad_s = 0.0f;
    motor->target_position_rad = motor->command_position_rad = hold;
    motor->target_position_deg = hold * MOTOR_RAD_TO_DEG;
    Motorevo_ResetPositionTrajectory(motor);
  }
  motor_usb_motion_active = 0U;
}

static void Motorevo_FormatFeedbackValue(char *text, size_t capacity,
                                          float value, unsigned decimals)
{
  unsigned long scale = decimals == 2U ? 100UL : 1000UL;
  long rounded = (long)(value * (float)scale + (value < 0.0f ? -0.5f : 0.5f));
  unsigned long magnitude = (unsigned long)(rounded < 0 ? -rounded : rounded);
  (void)snprintf(text, capacity, "%c%lu.%0*lu", rounded < 0 ? '-' : '+',
                 magnitude / scale, (int)decimals, magnitude % scale);
}

static void Motorevo_FormatFaults(uint16_t status, char *text, size_t capacity)
{
  static const struct { uint16_t mask; const char *name; } faults[] =
  {
    {1U << 1, "BUS_OVERVOLT"},
    {1U << 2, "PHASE_OVERCURRENT"},
    {1U << 3, "WINDING_OVERTEMP"},
    {1U << 4, "OVERSPEED"},
    {1U << 8, "STALL"},
    {1U << 10, "DRIVER_OVERTEMP"},
    {1U << 11, "BUS_UNDERVOLT"},
    {1U << 12, "POS_LIMIT"},
    {1U << 13, "CAN_TIMEOUT"}
  };
  size_t used = 0U;
  if (capacity == 0U) return;
  text[0] = '\0';
  for (size_t i = 0U; i < sizeof(faults) / sizeof(faults[0]); i++)
  {
    if ((status & faults[i].mask) == 0U) continue;
    int n = snprintf(text + used, capacity - used, "%s%s", used == 0U ? "" : "|", faults[i].name);
    if (n < 0 || (size_t)n >= capacity - used) return;
    used += (size_t)n;
  }
  if (used == 0U) (void)snprintf(text, capacity, "NONE");
}

static void Motorevo_ReportFeedback(uint32_t now)
{
  if (!UsbMotor_Connected()) return;
  char message[384U * MOTOR_COUNT];
  size_t used = 0U;
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    const MotorState_t *motor = &motor_states[i];
    uint32_t age = now - motor->last_feedback_tick;
    int n;
    if (motor->feedback_seen == 0U)
      n = snprintf(message + used, sizeof(message) - used,
                    "[%lu ms] %c(id=%u) NO_DATA\r\n",
                    (unsigned long)now, 'A' + i, (unsigned)motor->id);
    else if (age > MOTOR_FEEDBACK_FRESH_MS)
      n = snprintf(message + used, sizeof(message) - used,
                    "[%lu ms] %c(id=%u) STALE | age=%lu ms\r\n",
                    (unsigned long)now, 'A' + i, (unsigned)motor->id, (unsigned long)age);
    else
    {
      char angle[24], speed[24], torque[24], faults[160];
      uint16_t status = motor->feedback_status;
      Motorevo_FormatFeedbackValue(angle, sizeof(angle), motor->feedback_position_rad * MOTOR_RAD_TO_DEG, 2U);
      Motorevo_FormatFeedbackValue(speed, sizeof(speed), motor->feedback_velocity_rad_s, 3U);
      /* Native motor-side torque: do not apply external gearing or output direction. */
      Motorevo_FormatFeedbackValue(torque, sizeof(torque), motor->feedback_torque_nm, 3U);
      Motorevo_FormatFaults(status, faults, sizeof(faults));
      n = snprintf(message + used, sizeof(message) - used,
                    "[%lu ms] %c(id=%u) angle=%s deg | speed=%s rad/s | torque_motor=%s Nm"
                    " | temp=%d C | enabled=%s | status=0x%04X | faults=%s | age=%lu ms\r\n",
                    (unsigned long)now, 'A' + i, (unsigned)motor->id, angle, speed, torque,
                    (int)motor->feedback_temperature_c, (status & 1U) != 0U ? "ON" : "OFF",
                    (unsigned)status, faults, (unsigned long)age);
    }
    if (n < 0 || (size_t)n >= sizeof(message) - used) return;
    used += (size_t)n;
  }
  /* A/B/C share one timestamp; enqueue the complete report atomically, never wait for USB. */
  (void)UsbMotor_Send(message, (uint32_t)used);
}

static void Motorevo_UsbError(const char *message)
{
  (void)UsbMotor_Send(message, (uint32_t)strlen(message));
}

static void Motorevo_ApplyUsbCommand(const MotorCommand *command, uint32_t now)
{
  if (command->kind == MOTOR_COMMAND_QUERY) { Motorevo_ReportFeedback(now); return; }
  if (command->kind == MOTOR_COMMAND_STOP)
  {
    Motorevo_HoldPosition(now);
    Motorevo_ReportFeedback(now);
    return;
  }
  if (motor_usb_ready == 0U)
  { Motorevo_UsbError("ERR NOT_READY\r\n"); return; }
  const float values[MOTOR_COUNT] = {command->a, command->b, command->c};
  /* Validate all three motors before updating any target. */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    float min_value, max_value;
    if (command->kind == MOTOR_COMMAND_POSITION)
    {
      min_value = MOTOR_POSITION_LIMIT_MIN_RAD * MOTOR_RAD_TO_DEG;
      max_value = MOTOR_POSITION_LIMIT_MAX_RAD * MOTOR_RAD_TO_DEG;
    }
    else
    {
      max_value = MOTOR_VELOCITY_LIMIT_RAD_S / motor_states[i].gear_ratio;
      min_value = -max_value;
    }
    if (!(values[i] >= min_value && values[i] <= max_value))
    { Motorevo_UsbError("ERR RANGE\r\n"); return; }
  }
  if (!Motorevo_HasFreshFeedback(now))
  { Motorevo_UsbError("ERR FEEDBACK\r\n"); return; }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    MotorState_t *motor = &motor_states[i];
    if (motor_usb_motion_active == 0U ||
        (command->kind == MOTOR_COMMAND_VELOCITY && motor->velocity_mode == 0U) ||
        (command->kind == MOTOR_COMMAND_POSITION && motor->velocity_mode != 0U))
    {
      float position = Motorevo_Clamp(motor->feedback_position_rad,
                                       MOTOR_POSITION_LIMIT_MIN_RAD, MOTOR_POSITION_LIMIT_MAX_RAD);
      motor->command_position_rad = motor->target_position_rad = position;
      motor->target_position_deg = position * MOTOR_RAD_TO_DEG;
      Motorevo_ResetPositionTrajectory(motor);
    }
    /* 速度目标保持有效，由 5 ms 控制周期持续积分；不依赖 USB 重发频率。 */
    motor->velocity_mode = command->kind == MOTOR_COMMAND_VELOCITY;
    motor->velocity_command_rad_s = motor->velocity_mode ? values[i] : 0.0f;
    if (motor->velocity_mode == 0U)
    {
      motor->target_position_deg = values[i];
      motor->target_position_rad = values[i] * MOTOR_DEG_TO_RAD;
    }
  }
  motor_usb_control_started = motor_usb_motion_active = 1U;
  Motorevo_ReportFeedback(now);
}

static void Motorevo_ServiceUsb(uint32_t now)
{
  UsbMotor_Service();
  int connected = UsbMotor_Connected();
  if (motor_usb_session != UsbMotor_Session() || (motor_usb_connected != 0U && !connected))
  {
    Motorevo_HoldPosition(now);
    MotorCommand_Reset(&motor_usb_parser);
    UsbMotor_DiscardInput();
    motor_usb_session = UsbMotor_Session();
  }
  motor_usb_connected = (uint8_t)connected;
  if (motor_usb_motion_active != 0U)
  {
    if (!connected || !Motorevo_HasFreshFeedback(now))
    {
      Motorevo_HoldPosition(now);
      if (connected) Motorevo_UsbError("ERR FEEDBACK\r\n");
    }
  }
  if (!connected) return;
  if ((int32_t)(now - motor_usb_next_feedback_tick) >= 0)
  {
    Motorevo_ReportFeedback(now);
    motor_usb_next_feedback_tick = now + MOTOR_USB_FEEDBACK_PERIOD_MS;
  }
  if ((motor_usb_parser.length != 0U || motor_usb_parser.discard != 0U) &&
      (uint32_t)(now - motor_usb_last_byte_tick) >= MOTOR_USB_FRAME_TIMEOUT_MS)
  {
    MotorCommand_Reset(&motor_usb_parser);
    Motorevo_UsbError("ERR FRAME_TIMEOUT\r\n");
  }
  uint8_t data[256];
  uint32_t session;
  uint32_t length = UsbMotor_Read(data, sizeof(data), &session);
  if (session != motor_usb_session) return;
  for (uint32_t i = 0U; i < length; i++)
  {
    MotorCommand command;
    MotorParseResult result = MotorCommand_Feed(&motor_usb_parser, data[i], &command);
    motor_usb_last_byte_tick = now;
    if (session != UsbMotor_Session() || !UsbMotor_Connected()) break;
    if (result == MOTOR_PARSE_READY) Motorevo_ApplyUsbCommand(&command, now);
    else if (result == MOTOR_PARSE_ERROR) Motorevo_UsbError("ERR FORMAT\r\n");
  }
}
#endif

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
