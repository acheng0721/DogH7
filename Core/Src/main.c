//git add .
//git commit -m "修改说明"
//git push origin main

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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stddef.h>
#include <stdio.h>
#include <stdint.h>

/*
 * 工程功能概览：
 * 1. USART1 接收形如 LA30B30E、VA1B-1E 的双输出轴控制命令；
 * 2. 主循环以 5 ms 周期生成 Motorevo MIT 控制量；
 * 3. 两台电机的控制量放入同一个 ID=0x20、DLC=64 的 CAN FD 广播帧；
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
#define MOTOR_COUNT                 (2U)
#define MOTOR1_ID                   (1U)
#define MOTOR2_ID                   (2U)
#define MOTOR_BROADCAST_ID          (0x20U)
#define MOTOR_BROADCAST_FRAME_SIZE  (64U)

/* 外接减速倍率使用正数；方向系数为 +1 同向、-1 反向。 */
#define MOTOR1_GEAR_RATIO           (3.0f) /* 电机转 3 圈，输出轴转 1 圈 */
#define MOTOR2_GEAR_RATIO           (1.0f)
#define MOTOR1_DIRECTION            (-1.0f) /* A 电机反向，保留 3 倍减速 */
#define MOTOR2_DIRECTION            ( 1.0f)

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
#define MOTOR2_TORQUE_MIN           (-50.0f)  /* 两台电机为同一新型号，使用相同扭矩范围 */
#define MOTOR2_TORQUE_MAX           ( 50.0f)  /* 两台电机为同一新型号，使用相同扭矩范围 */

/*
 * MIT（力位混合）模式控制参数。
 * 启动时会把电机参数 Control Mode（索引 11）临时设置为 2，但不会写入 Flash。
 * 目标角度、反馈角度及串口速度均以外部输出轴为准，零位沿用电机机械零位。
 */
#define MOTOR_INITIAL_POSITION_DEG   (0.0f) /* 未收到串口命令时的初始目标角度 */
#define MOTOR_DEG_TO_RAD             (0.01745329251994329577f)
#define MOTOR_RAD_TO_DEG             (57.295779513082320876f)
#define MOTOR_POSITION_LIMIT_MIN_RAD (0.0f) /* 外部输出轴的软件位置下限 */
#define MOTOR_POSITION_LIMIT_MAX_RAD (45.0f * MOTOR_DEG_TO_RAD) /* 外部输出轴上限 45 度 */
#define MOTOR_VELOCITY_LIMIT_RAD_S   ( 3.0f)  /* 电机侧速度上限；输出轴上限需除以减速比 */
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
#define MOTOR_FEEDBACK_REPORT_PERIOD_MS (100U)  /* UART 双电机角度报告周期 */
#define MOTOR_RECOVERY_ENABLE_DELAY_MS  (10U)   /* 清错后非阻塞等待再使能 */
#define MOTOR_BUS_OFF_RETRY_MS          (20U)

/*
 * 串口控制协议：
 * L A<输出轴 1 角度>B<输出轴 2 角度>E：位置模式，单位度，例如 LA30B30E；
 * V A<输出轴 1 速度>B<输出轴 2 速度>E：速度模式，单位 rad/s，例如 VA1B-1E。
 */
#define UART_COMMAND_BUFFER_SIZE       (24U)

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

typedef enum
{
  UART_COMMAND_MODE_NONE = 0U,     /* 尚未收到有效命令 */
  UART_COMMAND_MODE_POSITION = 1U, /* L 命令，输入单位为度 */
  UART_COMMAND_MODE_VELOCITY = 2U  /* V 命令，输入单位为 rad/s */
} UartCommandMode_t;

/* uart_last_parse_result 使用这些值，便于在调试器中判断命令失败原因。 */
typedef enum
{
  UART_PARSE_NOT_RUN = 0U,       /* 尚未执行过完整命令解析 */
  UART_PARSE_OK = 1U,            /* 命令合法且已更新电机目标 */
  UART_PARSE_ERROR_FORMAT = 2U,  /* 缺少 L/V、A、B 等协议标记 */
  UART_PARSE_ERROR_NUMBER = 3U,  /* 数值为空或包含非法字符 */
  UART_PARSE_ERROR_RANGE = 4U    /* 数值超出电机通信映射范围 */
} UartParseResult_t;

typedef struct
{
  UartCommandMode_t mode;           /* 本条命令选择的位置/速度模式 */
  float motor_values[MOTOR_COUNT];  /* 按 motor_states 顺序保存目标值 */
} UartMotorCommand_t;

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

/*
 * 最近一次收到的电机反馈原始值，可在调试器 Watch 窗口中观察。
 * position_raw 为 16 位；velocity_raw 和 torque_raw 的有效宽度为 12 位。
 */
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
  volatile float velocity_command_rad_s; /* 最近一次 V 命令的输出轴速度 */
  volatile uint8_t serial_velocity_mode; /* 0=位置模式，非 0=速度模式 */
  float command_position_rad;            /* 速度斜坡后的输出轴角度；封包时换算倍率和方向 */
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
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .id = MOTOR2_ID,
    .range = &motor2_range,
    .gear_ratio = MOTOR2_GEAR_RATIO,
    .direction = MOTOR2_DIRECTION,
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
static volatile uint8_t motor_startup_complete;             /* 1=已进入正常主循环 */
static const char *motor_startup_stage = "INIT";
static uint8_t motor_startup_id;

/* USART1 中断只负责拼帧；完整命令由主循环解析。 */
static uint8_t uart_rx_byte;
static uint8_t uart_command_buffer[UART_COMMAND_BUFFER_SIZE];
static volatile uint8_t uart_command_length;
static volatile uint8_t uart_command_receiving;
/* pending 缓冲区隔离中断和主循环，避免在 UART 中断内做浮点解析。 */
static uint8_t uart_pending_buffer[UART_COMMAND_BUFFER_SIZE];
static volatile uint8_t uart_pending_length;
static volatile uint8_t uart_command_pending;
static volatile uint32_t uart_valid_command_count;    /* 成功应用的命令数 */
static volatile uint32_t uart_invalid_command_count;  /* 解析失败或过长的命令数 */
static volatile uint32_t uart_receive_error_count;    /* HAL 报告的 UART 错误数 */
static volatile uint32_t uart_received_byte_count;    /* UART 中断实际收到的字节数 */
static volatile uint32_t uart_completed_frame_count;  /* 收到 E 结束符的完整帧数 */
static volatile uint32_t uart_dropped_frame_count;    /* 主循环繁忙导致的新帧丢弃数 */
static volatile uint32_t uart_frame_overflow_count;   /* 超过 24 字节的帧数 */
static volatile uint8_t uart_last_parse_result = UART_PARSE_NOT_RUN;
static volatile uint8_t uart_last_command_mode = UART_COMMAND_MODE_NONE;
static volatile uint8_t uart_last_received_byte;      /* 最近收到的原始 ASCII 字节 */
static volatile float uart_last_motor1_value;         /* 最近成功解析的电机 1 目标 */
static volatile float uart_last_motor2_value;         /* 最近成功解析的电机 2 目标 */

/* UART 反馈输出使用独立发送缓冲区，与接收中断并行工作。 */
static uint8_t uart_feedback_tx_buffer[96U];
static volatile uint8_t uart_feedback_tx_busy;
static volatile uint32_t uart_feedback_tx_count;
static volatile uint32_t uart_feedback_tx_busy_count;
static volatile uint32_t uart_feedback_tx_error_count;
static uint32_t uart_next_feedback_report_tick;

/* 串口命令实时更新两个电机的目标变量，控制调度器每 5 ms 读取一次。 */
static uint32_t motor_last_position_update_tick;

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
static void Motorevo_ReportStartup(const char *stage, uint8_t motor_id,
                                   HAL_StatusTypeDef status);

/* 反馈接收、周期控制以及故障恢复任务。 */
static void Motorevo_ConfigRxFilter(void);
static void Motorevo_DrainRxFifo(void);
static void Motorevo_ProcessFeedbackFrame(const FDCAN_RxHeaderTypeDef *header,
                                           const uint8_t *data);
static void Motorevo_DelayWithFeedback(uint32_t delay_ms);
static void Motorevo_RunControlCycle(uint32_t now);
static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8]);
static void Motorevo_ServiceFaultRecovery(uint32_t now);
static void Motorevo_ServiceFdcan(uint32_t now);
static HAL_StatusTypeDef Motorevo_RestartFdcan(void);
static void Motorevo_ServiceFeedbackUart(uint32_t now);
static int Motorevo_FormatSignedMilli(char *buffer, size_t buffer_size,
                                      float value);

/* UART 文本协议的数值解析、整帧解析和中断拼帧函数。 */
static uint8_t Motorevo_ParseNumber(const uint8_t *text,
                                     uint8_t length,
                                     float *value);
/*
 * 解析不含结束符 E 的完整命令。
 * 函数只读取输入并填写 command_out，不直接修改电机状态，便于独立测试。
 */
static UartParseResult_t Motorevo_ParseUartCommand(
    const uint8_t *command_buffer,
    uint8_t command_length,
    UartMotorCommand_t *command_out);
static void Motorevo_ServiceUartCommand(void);
static void Motorevo_ProcessUartByte(uint8_t byte);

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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */

  /* 启动 USART1 单字节中断接收，后续在接收完成回调中持续重新挂载。 */
  if (HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置电机反馈帧接收过滤器，然后启动 FDCAN 外设。 */
  Motorevo_ConfigRxFilter();
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动失败时保持串口可用，重试通信；未确认两台电机的模式前不使能。 */
  Motorevo_ReportStartup("CAN_STARTED", 0U, HAL_OK);
  Motorevo_DelayWithFeedback(MOTOR_STARTUP_SETTLE_MS);
  for (;;)
  {
    HAL_StatusTypeDef status = Motorevo_TryStartup();
    if (status == HAL_OK)
    {
      break;
    }

    /* 在重启控制器前读取错误，保留 ACK/位错误、Bus-Off 等现场。 */
    Motorevo_ReportStartup(motor_startup_stage, motor_startup_id, status);
    status = Motorevo_RestartFdcan();
    if (status != HAL_OK)
    {
      Motorevo_ReportStartup("CAN_RESTART", 0U, status);
    }
    Motorevo_DelayWithFeedback(MOTOR_STARTUP_RETRY_MS);
  }
  Motorevo_ReportStartup("READY", 0U, HAL_OK);

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    motor_states[motor_index].next_enable_retry_tick = 0U;
  }

  motor_last_position_update_tick = HAL_GetTick();
  motor_next_control_tick = motor_last_position_update_tick;
  motor_startup_complete = 1U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 高频非阻塞服务：应用串口目标、读取反馈、维护 CAN 和故障状态。 */
    Motorevo_ServiceUartCommand();
    Motorevo_DrainRxFifo();
    Motorevo_ServiceFeedbackUart(HAL_GetTick());
    Motorevo_ServiceFdcan(now);
    Motorevo_ServiceFaultRecovery(now);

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

    HAL_Delay(1);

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 10;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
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

/* 只在启动阶段用阻塞串口输出；正常控制循环仍使用原来的中断发送。 */
static void Motorevo_ReportStartup(const char *stage, uint8_t motor_id,
                                   HAL_StatusTypeDef status)
{
#if MOTOR_UART_DIAGNOSTICS_ENABLED
  FDCAN_ProtocolStatusTypeDef protocol = {0};
  FDCAN_ErrorCountersTypeDef counters = {0};
  char line[224];

  (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol);
  (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &counters);
  int length = snprintf(line, sizeof(line),
      "BOOT step=%s id=%u hal=%u clk=%lu lec=%lu dlec=%lu tec=%lu rec=%lu bo=%lu free=%lu err=0x%08lX\r\n",
      stage, (unsigned)motor_id, (unsigned)status,
      (unsigned long)HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN),
      (unsigned long)protocol.LastErrorCode,
      (unsigned long)protocol.DataLastErrorCode,
      (unsigned long)counters.TxErrorCnt,
      (unsigned long)counters.RxErrorCnt,
      (unsigned long)protocol.BusOff,
      (unsigned long)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1),
      (unsigned long)HAL_FDCAN_GetError(&hfdcan1));
  if ((length > 0) && ((size_t)length < sizeof(line)))
  {
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)length, 100U);
  }
#else
  (void)stage;
  (void)motor_id;
  (void)status;
#endif
}

static HAL_StatusTypeDef Motorevo_TryStartup(void)
{
  HAL_StatusTypeDef status;

  /* 先确认全部电机的 MIT 模式，避免第二台未就绪时反复使能第一台。 */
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

    Motorevo_ServiceFeedbackUart(HAL_GetTick());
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

  /* 暂时接收所有标准帧，随后在软件中只解析两个电机的反馈 ID。 */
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

/* 启动/重试等待期间继续收角度并输出，不下发新的运动控制帧。 */
static void Motorevo_DelayWithFeedback(uint32_t delay_ms)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < delay_ms)
  {
    Motorevo_DrainRxFifo();
    Motorevo_ServiceFeedbackUart(HAL_GetTick());
    HAL_Delay(1U);
  }
}

static int Motorevo_FormatSignedMilli(char *buffer,
                                      size_t buffer_size,
                                      float value)
{
  int32_t scaled_value;
  uint32_t magnitude;
  char sign;

  /* 用整数格式化三位小数，避免启用 printf 的浮点格式化而增大固件。 */
  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return -1;
  }

  scaled_value = (value >= 0.0f)
                   ? (int32_t)(value * 1000.0f + 0.5f)
                   : (int32_t)(value * 1000.0f - 0.5f);
  sign = (scaled_value < 0) ? '-' : '+';
  magnitude = (scaled_value < 0)
                ? (uint32_t)(-scaled_value)
                : (uint32_t)scaled_value;

  return snprintf(buffer,
                  buffer_size,
                  "%c%ld.%03ld",
                  sign,
                  (long)(magnitude / 1000U),
                  (long)(magnitude % 1000U));
}

static void Motorevo_ServiceFeedbackUart(uint32_t now)
{
  size_t buffer_offset = 0U;

  if ((int32_t)(now - uart_next_feedback_report_tick) < 0)
  {
    return;
  }
  uart_next_feedback_report_tick = now + MOTOR_FEEDBACK_REPORT_PERIOD_MS;

  /* 发送上一帧尚未完成时跳过本次报告，避免阻塞控制任务。 */
  if (uart_feedback_tx_busy != 0U)
  {
    uart_feedback_tx_busy_count++;
    return;
  }

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    const MotorState_t *motor = &motor_states[motor_index];
    char angle_text[24] = "NA";
    uint8_t fresh = (motor->feedback_seen != 0U) &&
        ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS);

    /* 不把未收到或已过期的位置当成 0 度，也不重复发送旧角度。 */
    if (fresh != 0U)
    {
      int angle_length = Motorevo_FormatSignedMilli(
          angle_text, sizeof(angle_text), motor->feedback_position_rad * MOTOR_RAD_TO_DEG);
      if ((angle_length < 0) || ((size_t)angle_length >= sizeof(angle_text)))
      {
        uart_feedback_tx_error_count++;
        return;
      }
    }

    int line_length = snprintf(
        (char *)&uart_feedback_tx_buffer[buffer_offset],
        sizeof(uart_feedback_tx_buffer) - buffer_offset,
        "M%u=%s%s%s",
        (unsigned)motor->id, angle_text, (fresh != 0U) ? "deg" : "",
        (motor_index + 1U < MOTOR_COUNT) ? "," : "\r\n");
    if ((line_length < 0) ||
        ((size_t)line_length >= sizeof(uart_feedback_tx_buffer) - buffer_offset))
    {
      uart_feedback_tx_error_count++;
      return;
    }
    buffer_offset += (size_t)line_length;
  }

  uart_feedback_tx_busy = 1U;
  if (HAL_UART_Transmit_IT(&huart1, uart_feedback_tx_buffer,
                           (uint16_t)buffer_offset) != HAL_OK)
  {
    uart_feedback_tx_busy = 0U;
    uart_feedback_tx_error_count++;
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

static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8])
{
  /*
   * 该函数只计算一台电机的 8 字节 MIT 数据：
   * 速度模式先积分为位置目标，位置模式直接采用串口目标；随后通过
   * 速度斜坡限制相邻控制周期的角度变化，最后执行安全角度钳位。
   */
  float velocity_ref_rad_s = 0.0f;
  float velocity_limit_rad_s = MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio;
  float min_position_rad = MOTOR_POSITION_LIMIT_MIN_RAD;
  float max_position_rad = MOTOR_POSITION_LIMIT_MAX_RAD;
  uint8_t velocity_mode = motor->serial_velocity_mode;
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

  {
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

/*
 * 解析一条命令中的一个数值字段。
 * 支持正负整数和小数，例如 30、-30、12.5；不接受空格和其他字符。
 */
static uint8_t Motorevo_ParseNumber(const uint8_t *text,
                                    uint8_t length,
                                    float *value_out)
{
  uint8_t index = 0U;
  uint8_t digit_seen = 0U;
  uint8_t decimal_seen = 0U;
  float sign = 1.0f;
  float value = 0.0f;
  float decimal_factor = 0.1f;

  if ((text == NULL) || (value_out == NULL) || (length == 0U))
  {
    return 0U;
  }

  if ((text[index] == (uint8_t)'-') || (text[index] == (uint8_t)'+'))
  {
    if (text[index] == (uint8_t)'-')
    {
      sign = -1.0f;
    }
    index++;
  }

  for (; index < length; index++)
  {
    uint8_t character = text[index];

    if ((character >= (uint8_t)'0') && (character <= (uint8_t)'9'))
    {
      float digit = (float)(character - (uint8_t)'0');
      digit_seen = 1U;

      if (decimal_seen)
      {
        value += digit * decimal_factor;
        decimal_factor *= 0.1f;
      }
      else
      {
        value = value * 10.0f + digit;
      }
    }
    else if ((character == (uint8_t)'.') && !decimal_seen)
    {
      decimal_seen = 1U;
    }
    else
    {
      return 0U;
    }
  }

  if (!digit_seen)
  {
    return 0U;
  }

  value *= sign;

  *value_out = value;
  return 1U;
}

/*
 * 解析不含结束符 E 的完整命令。
 * 函数只读取输入并填写 command_out，不直接修改电机状态，便于独立测试。
 */
static UartParseResult_t Motorevo_ParseUartCommand(
    const uint8_t *command_buffer,
    uint8_t command_length,
    UartMotorCommand_t *command_out)
{
  uint8_t motor_b_marker_index = 0U;
  float requested_values[MOTOR_COUNT];
  UartCommandMode_t command_mode;

  if ((command_buffer == NULL) || (command_out == NULL) ||
      (command_length < 5U) ||
      ((command_buffer[0] != (uint8_t)'L') &&
       (command_buffer[0] != (uint8_t)'V')) ||
      (command_buffer[1] != (uint8_t)'A'))
  {
    return UART_PARSE_ERROR_FORMAT;
  }

  command_mode = (command_buffer[0] == (uint8_t)'L')
                     ? UART_COMMAND_MODE_POSITION
                     : UART_COMMAND_MODE_VELOCITY;

  /* B 将电机 1 和电机 2 的数值字段分开。 */
  for (uint8_t character_index = 2U;
       character_index < command_length;
       character_index++)
  {
    if (command_buffer[character_index] == (uint8_t)'B')
    {
      motor_b_marker_index = character_index;
      break;
    }
  }

  if ((motor_b_marker_index <= 2U) ||
      (motor_b_marker_index + 1U >= command_length))
  {
    return UART_PARSE_ERROR_FORMAT;
  }

  if (!Motorevo_ParseNumber(&command_buffer[2],
                            (uint8_t)(motor_b_marker_index - 2U),
                            &requested_values[0]) ||
      !Motorevo_ParseNumber(&command_buffer[motor_b_marker_index + 1U],
                            (uint8_t)(command_length - motor_b_marker_index - 1U),
                            &requested_values[1]))
  {
    return UART_PARSE_ERROR_NUMBER;
  }

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    float value = requested_values[motor_index];
    const MotorState_t *motor = &motor_states[motor_index];

    if (command_mode == UART_COMMAND_MODE_POSITION)
    {
      /* 串口输入为输出轴角度，先换算到电机侧检查通信映射范围。 */
      float motor_position_rad =
          value * MOTOR_DEG_TO_RAD * motor->gear_ratio * motor->direction;
      if ((motor_position_rad < motor->range->theta_min) ||
          (motor_position_rad > motor->range->theta_max))
      {
        return UART_PARSE_ERROR_RANGE;
      }

      /* 保持 L 命令的单位为度，软件边界以 rad 为准。 */
      value = Motorevo_Clamp(value,
                             MOTOR_POSITION_LIMIT_MIN_RAD * MOTOR_RAD_TO_DEG,
                             MOTOR_POSITION_LIMIT_MAX_RAD * MOTOR_RAD_TO_DEG);
      requested_values[motor_index] = value;
    }
    else
    {
      /* V 命令同样使用输出轴坐标，电机侧仍不超过原来的速度上限。 */
      float motor_velocity_rad_s = value * motor->gear_ratio * motor->direction;
      float output_velocity_limit = MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio;
      if ((motor_velocity_rad_s < motor->range->velocity_min) ||
          (motor_velocity_rad_s > motor->range->velocity_max))
      {
        return UART_PARSE_ERROR_RANGE;
      }

      requested_values[motor_index] =
          Motorevo_Clamp(value,
                         -output_velocity_limit,
                         output_velocity_limit);
    }
  }

  command_out->mode = command_mode;
  command_out->motor_values[0] = requested_values[0];
  command_out->motor_values[1] = requested_values[1];
  return UART_PARSE_OK;
}

static void Motorevo_ServiceUartCommand(void)
{
  uint8_t command_buffer[UART_COMMAND_BUFFER_SIZE];
  uint8_t command_length;
  uint32_t interrupt_mask;
  UartMotorCommand_t command;
  UartParseResult_t parse_result;

  /* 接收回调重新挂载失败时，主循环重试；正常接收期间不改动接收状态。 */
  if (huart1.RxState == HAL_UART_STATE_READY)
  {
    interrupt_mask = __get_PRIMASK();
    __disable_irq();
    if ((huart1.RxState == HAL_UART_STATE_READY) &&
        (HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U) != HAL_OK))
    {
      uart_receive_error_count++;
    }
    if (interrupt_mask == 0U)
    {
      __enable_irq();
    }
  }

  if (!uart_command_pending)
  {
    return;
  }

  /*
   * pending 缓冲区由 UART 中断写入。复制期间短暂关中断，防止主循环读到
   * 一半旧数据、一半新数据；复制完成后才进行耗时的浮点解析。
   */
  interrupt_mask = __get_PRIMASK();
  __disable_irq();

  if (!uart_command_pending)
  {
    if (interrupt_mask == 0U)
    {
      __enable_irq();
    }
    return;
  }

  command_length = uart_pending_length;
  for (uint8_t index = 0U; index < command_length; index++)
  {
    command_buffer[index] = uart_pending_buffer[index];
  }
  uart_command_pending = 0U;

  if (interrupt_mask == 0U)
  {
    __enable_irq();
  }

  parse_result = Motorevo_ParseUartCommand(command_buffer,
                                           command_length,
                                           &command);
  uart_last_parse_result = (uint8_t)parse_result;

  if (parse_result != UART_PARSE_OK)
  {
    uart_last_command_mode = UART_COMMAND_MODE_NONE;
    uart_invalid_command_count++;
    return;
  }

  /* 整条命令全部校验成功后再同时更新两台电机，避免只更新其中一台。 */
  uart_last_command_mode = (uint8_t)command.mode;
  uart_last_motor1_value = command.motor_values[0];
  uart_last_motor2_value = command.motor_values[1];

  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    MotorState_t *motor = &motor_states[motor_index];

    if (command.mode == UART_COMMAND_MODE_POSITION)
    {
      motor->target_position_rad =
          Motorevo_Clamp(command.motor_values[motor_index] * MOTOR_DEG_TO_RAD,
                         MOTOR_POSITION_LIMIT_MIN_RAD,
                         MOTOR_POSITION_LIMIT_MAX_RAD);
      motor->target_position_deg = motor->target_position_rad * MOTOR_RAD_TO_DEG;
      motor->serial_velocity_mode = 0U;
    }
    else
    {
      motor->velocity_command_rad_s = command.motor_values[motor_index];
      motor->serial_velocity_mode = 1U;
    }
  }

  uart_valid_command_count++;
}

/* USART1 字节状态机：L/V 开始一帧，E 结束一帧。 */
static void Motorevo_ProcessUartByte(uint8_t byte)
{
  if ((byte == (uint8_t)'L') || (byte == (uint8_t)'V'))
  {
    /* 新的帧头会丢弃之前尚未完成的命令，便于串口自动重新同步。 */
    uart_command_length = 0U;
    uart_command_receiving = 1U;
    uart_command_buffer[uart_command_length++] = byte;
    return;
  }

  if (!uart_command_receiving)
  {
    /* 帧头 L/V 以前的字符（包括终端自动发送的 CR/LF）全部忽略。 */
    return;
  }

  if (byte == (uint8_t)'E')
  {
    uart_command_receiving = 0U;

    if (!uart_command_pending)
    {
      /* 中断只复制原始字符，解析工作留给主循环，缩短中断占用时间。 */
      for (uint8_t index = 0U; index < uart_command_length; index++)
      {
        uart_pending_buffer[index] = uart_command_buffer[index];
      }
      uart_pending_length = uart_command_length;
      __DMB();
      uart_command_pending = 1U;
      uart_completed_frame_count++;
    }
    else
    {
      /* 主循环尚未取走上一帧时保留旧帧，并记录本次丢弃。 */
      uart_dropped_frame_count++;
    }

    uart_command_length = 0U;
    return;
  }

  if (uart_command_length < UART_COMMAND_BUFFER_SIZE)
  {
    uart_command_buffer[uart_command_length++] = byte;
  }
  else
  {
    /* 命令过长时直接废弃本帧，等待下一个 L/V 重新同步。 */
    uart_command_receiving = 0U;
    uart_command_length = 0U;
    uart_frame_overflow_count++;
    uart_invalid_command_count++;
  }
}

/* USART1 每收到一个字节都会进入此回调，先挂载下一字节再拼帧。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint8_t received_byte = uart_rx_byte;

    uart_last_received_byte = received_byte;
    uart_received_byte_count++;

    if (HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U) != HAL_OK)
    {
      uart_receive_error_count++;
    }

    Motorevo_ProcessUartByte(received_byte);
  }
}

/* UART 双电机反馈报告发送完成后，允许下一次周期报告启动。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_feedback_tx_busy = 0U;
    uart_feedback_tx_count++;
  }
}

/* 发生串口错误时复位当前半帧；若接收已停止，则重新启动接收中断。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_receive_error_count++;
    uart_feedback_tx_busy = 0U;
    uart_feedback_tx_error_count++;
    uart_command_receiving = 0U;
    uart_command_length = 0U;

    if (huart->RxState == HAL_UART_STATE_READY)
    {
      (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
    }
  }
}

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
#if MOTOR_UART_DIAGNOSTICS_ENABLED
  /* 串口已初始化时报告外设初始化错误，避免无提示停止。 */
  if ((huart1.Instance == USART1) && (huart1.gState == HAL_UART_STATE_READY))
  {
    static const uint8_t message[] = "FATAL peripheral init failed; check FDCAN/UART in debugger\r\n";
    (void)HAL_UART_Transmit(&huart1, message, sizeof(message) - 1U, 100U);
  }
#endif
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
