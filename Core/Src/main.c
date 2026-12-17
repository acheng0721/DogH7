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
#include "i2c.h"
#include "usart.h"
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
#include "motor_velocity_reference.h"
#if DOGH7_MOTOR1_CALIBRATION
#include "motor_homing.h"
#endif
#if DOGH7_ECHO_DEMO
#include "usb_echo_demo.h"
#else
#include "usb_motor.h"
#include "vl53l0x.h"
#if !DOGH7_MOTOR1_CALIBRATION && !defined(DOGH7_HOST_TEST)
#include "wt_imu.h"
#endif
#endif

/*
 * 工程功能概览：
 * 1. Echo 固件通过 USB CDC 原样回显，不启动电机；
 * 2. 电机固件通过 USB CDC 接收 12 电机指令（同时支持 MIT 纯 PD 与位置+速度斜坡），5 ms 周期生成 MIT 控制量；
 * 3. FDCAN1（A~F，前腿 1~6）与 FDCAN2（a~f，后腿 7~12，总线上 CAN ID 1~6）各自每 5 ms 发送一帧 ID=0x20、DLC=64 的 CAN FD 广播帧；
 * 4. 接收双总线电机反馈，映射为 A(id=1)~F(id=6)、a(id=7)~f(id=12)，用于角度限位、故障诊断和 CAN 超时恢复。
 */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#if !DOGH7_ECHO_DEMO && !DOGH7_MOTOR1_CALIBRATION
#include "motion_log.h"
#endif
/*
 * 电机节点 ID，对应电机参数表中的 Motor ID。
 * 广播帧有 8 个槽位，Motor ID 1~8 分别使用 Byte 0~7、8~15……56~63。
 */
/* Temporary USB debug view: 0 restores periodic calibration telemetry. */
#define MOTOR1_CALIBRATION_DEBUG_ONLY (1U)
/* DOGH7_VL53L0X_ENABLE_LOG: 1 = 通过 USB 打印 VL53L0X 测距信息（单位 m）；0 = 屏蔽激光打印。
 * DOGH7_VL53L0X_ONLY_LOG:   1 = 仅打印激光信息并屏蔽电机反馈；0 = 同时保留电机反馈打印。
 * DOGH7_IMU_ENABLE_LOG:     1 = 在电机回传中附加 IMU 姿态/角速度/加速度打印；0 = 屏蔽 IMU 打印（后台仍持续解析）。
 * DOGH7_IMU_ONLY_LOG:       1 = 仅打印 IMU 姿态/角速度/加速度并屏蔽 12 轴电机打印；0 = 恢复 12 轴电机打印。 */
#ifndef DOGH7_VL53L0X_ENABLE_LOG
#define DOGH7_VL53L0X_ENABLE_LOG    (0U)
#endif
#ifndef DOGH7_VL53L0X_ONLY_LOG
#define DOGH7_VL53L0X_ONLY_LOG      (0U)
#endif
#ifndef DOGH7_IMU_ENABLE_LOG
#define DOGH7_IMU_ENABLE_LOG        (1U)
#endif
#ifndef DOGH7_IMU_ONLY_LOG
#define DOGH7_IMU_ONLY_LOG          (0U)
#endif
#define VL53L0X_POLL_PERIOD_MS      (20U)
#define VL53L0X_REPORT_PERIOD_MS    (100U)
#define VL53L0X_RETRY_PERIOD_MS     (1000U)
#define VL53L0X_I2C_TIMEOUT_MS      (10U)
#define MOTOR_COUNT                 MOTOR_COMMAND_AXIS_COUNT
#define MOTOR_CAN_BUS_1             (0U) /* FDCAN1: 前腿 A~C(1~3), D~F(4~6) */
#define MOTOR_CAN_BUS_2             (1U) /* FDCAN2: 后腿 a~c(7~9), d~f(10~12)，总线节点 ID 1~6 */
#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR_CAN_BUS_COUNT         (1U)
#else
#define MOTOR_CAN_BUS_COUNT         (2U)
#endif
#define MOTOR1_ID                   (1U)
#define MOTOR2_ID                   (2U)
#define MOTOR3_ID                   (3U)
#define MOTOR4_ID                   (4U)
#define MOTOR5_ID                   (5U)
#define MOTOR6_ID                   (6U)
#define MOTOR7_ID                   (1U) /* FDCAN2 CAN ID=1，对外映射 id=7 (a) */
#define MOTOR8_ID                   (2U) /* FDCAN2 CAN ID=2，对外映射 id=8 (b) */
#define MOTOR9_ID                   (3U) /* FDCAN2 CAN ID=3，对外映射 id=9 (c) */
#define MOTOR10_ID                  (4U) /* FDCAN2 CAN ID=4，对外映射 id=10 (d) */
#define MOTOR11_ID                  (5U) /* FDCAN2 CAN ID=5，对外映射 id=11 (e) */
#define MOTOR12_ID                  (6U) /* FDCAN2 CAN ID=6，对外映射 id=12 (f) */
#define MOTOR_BROADCAST_ID          (0x20U)
#define MOTOR_BROADCAST_FRAME_SIZE  (64U)

/* D/E 分别与 A/B 方向相反，F 沿用 C；在控制和反馈中统一换算。 */
#if DOGH7_MOTOR1_CALIBRATION
/* Single-motor calibration with the external 3:1 reducer installed. */
#ifndef MOTOR1_CALIBRATION_GEAR_RATIO
#define MOTOR1_CALIBRATION_GEAR_RATIO (3.0f)
#endif
#define MOTOR1_GEAR_RATIO           MOTOR1_CALIBRATION_GEAR_RATIO
#else
#define MOTOR1_GEAR_RATIO           (3.0f) /* 电机转 3 圈，输出轴转 1 圈 */
#endif
#define MOTOR2_GEAR_RATIO           (1.0f)
#define MOTOR3_GEAR_RATIO           (1.0f) /* C 无额外减速 */
#define MOTOR1_DIRECTION            ( 1.0f) /* A/a(左膝) +1，D/d(右膝) 取反为 -1：对齐 URDF 折紧为正、外伸为负 */
#define MOTOR2_DIRECTION            (-1.0f) /* B/b(左大腿) -1，E/e(右大腿) 取反为 +1：对齐 URDF 前摆为正、后摆为负 */
#define MOTOR3_DIRECTION            ( 1.0f) /* C/c(左侧摆) +1，F/f(右侧摆) 取反为 -1：对齐 URDF 外撇为正、内收为负 */
/* 单电机速度命令 (<轴>V<速度>Z) 统一方向基准：+1 表示电机本体原生正方向为顺时针、负方向为逆时针。 */
#define MOTOR_NATIVE_CW_SIGN        ( 1.0f)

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
#define MOTOR_POSITION_MARGIN_RAD    (5.0f * MOTOR_DEG_TO_RAD)
/* 各电机的外部输出轴软件限位及机械零位对应的 URDF 角度（单位：度）。 */
#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR1_POSITION_MIN_DEG      (  0.0f)
#define MOTOR1_POSITION_MAX_DEG      ( 90.0f)
#define MOTOR1_DRIVE_ZERO_DEG        (  0.0f)
#else
/* 12 电机协议全面对齐 robot.urdf 原生关节角（单位：度）：
 *   膝关节 A/D/a/d: 贴紧大腿机械限位标零 = URDF +60°，向外展开减小，限位 [-30°, +60°]
 *   大腿   B/E/b/e: 竖直朝下标零 = URDF 0°，向后摆为负，限位 [-90°, 0°]
 *   侧摆   C/F/c/f: 腿面竖直标零 = URDF 0°，外展为正，限位 [-90°, +90°]
 */
#define MOTOR1_POSITION_MIN_DEG      (-30.0f)
#define MOTOR1_POSITION_MAX_DEG      ( 60.0f)
#define MOTOR1_DRIVE_ZERO_DEG        ( 60.0f)
#endif
#define MOTOR2_POSITION_MIN_DEG      (-90.0f)
#define MOTOR2_POSITION_MAX_DEG      (  0.0f)
#define MOTOR2_DRIVE_ZERO_DEG        (  0.0f)
#define MOTOR3_POSITION_MIN_DEG      (-90.0f)
#define MOTOR3_POSITION_MAX_DEG      ( 90.0f)
#define MOTOR3_DRIVE_ZERO_DEG        (  0.0f)
#define MOTOR_VELOCITY_LIMIT_RAD_S   ( 3.0f)  /* 电机侧速度上限；输出轴上限需除以减速比 */
/* 位置命令按指定速度推进输出轴参考，不使用加减速规划。
 * 位置命令每路必须指定速度；启动时的默认状态为 20 deg/s。
 * A 在封包时乘配置的外接减速比，六电机和单电机标定的默认值均为 3。
 */
#define MOTOR1_POSITION_SPEED_DEG_S  (20.0f)
#define MOTOR2_POSITION_SPEED_DEG_S  (20.0f)
#define MOTOR3_POSITION_SPEED_DEG_S  (20.0f)
/* 4/5/6 号复用 1/2/3 号的减速比和默认速度；左右镜像关节 4、5、6 号方向相对 1、2、3 号均取反。 */
#define MOTOR4_GEAR_RATIO              MOTOR1_GEAR_RATIO
#define MOTOR4_DIRECTION               (-MOTOR1_DIRECTION)
#define MOTOR4_POSITION_MIN_DEG        MOTOR1_POSITION_MIN_DEG
#define MOTOR4_POSITION_MAX_DEG        MOTOR1_POSITION_MAX_DEG
#define MOTOR4_DRIVE_ZERO_DEG          MOTOR1_DRIVE_ZERO_DEG
#define MOTOR4_POSITION_SPEED_DEG_S    MOTOR1_POSITION_SPEED_DEG_S
#define MOTOR5_GEAR_RATIO              MOTOR2_GEAR_RATIO
#define MOTOR5_DIRECTION               (-MOTOR2_DIRECTION)
#define MOTOR5_POSITION_MIN_DEG        MOTOR2_POSITION_MIN_DEG
#define MOTOR5_POSITION_MAX_DEG        MOTOR2_POSITION_MAX_DEG
#define MOTOR5_DRIVE_ZERO_DEG          MOTOR2_DRIVE_ZERO_DEG
#define MOTOR5_POSITION_SPEED_DEG_S    MOTOR2_POSITION_SPEED_DEG_S
#define MOTOR6_GEAR_RATIO              MOTOR3_GEAR_RATIO
#define MOTOR6_DIRECTION               (-MOTOR3_DIRECTION)
#define MOTOR6_POSITION_MIN_DEG        MOTOR3_POSITION_MIN_DEG
#define MOTOR6_POSITION_MAX_DEG        MOTOR3_POSITION_MAX_DEG
#define MOTOR6_DRIVE_ZERO_DEG          MOTOR3_DRIVE_ZERO_DEG
#define MOTOR6_POSITION_SPEED_DEG_S    MOTOR3_POSITION_SPEED_DEG_S
/* 后腿 7~9 (a~c 左后腿) 沿用左前腿 1~3 (A~C)，10~12 (d~f 右后腿) 沿用右前腿 4~6 (D~F)。 */
#define MOTOR7_GEAR_RATIO              MOTOR1_GEAR_RATIO
#define MOTOR7_DIRECTION               MOTOR1_DIRECTION
#define MOTOR7_POSITION_MIN_DEG        MOTOR1_POSITION_MIN_DEG
#define MOTOR7_POSITION_MAX_DEG        MOTOR1_POSITION_MAX_DEG
#define MOTOR7_DRIVE_ZERO_DEG          MOTOR1_DRIVE_ZERO_DEG
#define MOTOR7_POSITION_SPEED_DEG_S    MOTOR1_POSITION_SPEED_DEG_S
#define MOTOR8_GEAR_RATIO              MOTOR2_GEAR_RATIO
#define MOTOR8_DIRECTION               MOTOR2_DIRECTION
#define MOTOR8_POSITION_MIN_DEG        MOTOR2_POSITION_MIN_DEG
#define MOTOR8_POSITION_MAX_DEG        MOTOR2_POSITION_MAX_DEG
#define MOTOR8_DRIVE_ZERO_DEG          MOTOR2_DRIVE_ZERO_DEG
#define MOTOR8_POSITION_SPEED_DEG_S    MOTOR2_POSITION_SPEED_DEG_S
#define MOTOR9_GEAR_RATIO              MOTOR3_GEAR_RATIO
#define MOTOR9_DIRECTION               (-MOTOR3_DIRECTION) /* 后髋侧摆 c 与前髋 C 前后对装，方向取反 */
#define MOTOR9_POSITION_MIN_DEG        MOTOR3_POSITION_MIN_DEG
#define MOTOR9_POSITION_MAX_DEG        MOTOR3_POSITION_MAX_DEG
#define MOTOR9_DRIVE_ZERO_DEG          MOTOR3_DRIVE_ZERO_DEG
#define MOTOR9_POSITION_SPEED_DEG_S    MOTOR3_POSITION_SPEED_DEG_S
#define MOTOR10_GEAR_RATIO             MOTOR4_GEAR_RATIO
#define MOTOR10_DIRECTION              MOTOR4_DIRECTION
#define MOTOR10_POSITION_MIN_DEG       MOTOR4_POSITION_MIN_DEG
#define MOTOR10_POSITION_MAX_DEG       MOTOR4_POSITION_MAX_DEG
#define MOTOR10_DRIVE_ZERO_DEG         MOTOR4_DRIVE_ZERO_DEG
#define MOTOR10_POSITION_SPEED_DEG_S   MOTOR4_POSITION_SPEED_DEG_S
#define MOTOR11_GEAR_RATIO             MOTOR5_GEAR_RATIO
#define MOTOR11_DIRECTION              MOTOR5_DIRECTION
#define MOTOR11_POSITION_MIN_DEG       MOTOR5_POSITION_MIN_DEG
#define MOTOR11_POSITION_MAX_DEG       MOTOR5_POSITION_MAX_DEG
#define MOTOR11_DRIVE_ZERO_DEG         MOTOR5_DRIVE_ZERO_DEG
#define MOTOR11_POSITION_SPEED_DEG_S   MOTOR5_POSITION_SPEED_DEG_S
#define MOTOR12_GEAR_RATIO             MOTOR6_GEAR_RATIO
#define MOTOR12_DIRECTION              (-MOTOR6_DIRECTION) /* 后髋侧摆 f 与前髋 F 前后对装，方向取反 */
#define MOTOR12_POSITION_MIN_DEG       MOTOR6_POSITION_MIN_DEG
#define MOTOR12_POSITION_MAX_DEG       MOTOR6_POSITION_MAX_DEG
#define MOTOR12_DRIVE_ZERO_DEG         MOTOR6_DRIVE_ZERO_DEG
#define MOTOR12_POSITION_SPEED_DEG_S   MOTOR6_POSITION_SPEED_DEG_S
#define MOTOR_MIT_KP                 (30.0f)  /* 默认 MIT 位置刚度（单电机标定沿用），Nm/rad */
#define MOTOR_MIT_KD                 ( 2.0f)  /* 默认 MIT 速度阻尼（单电机标定沿用），Nm/(rad/s) */
#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR1_MIT_KP                MOTOR_MIT_KP
#define MOTOR1_MIT_KD                MOTOR_MIT_KD
#else
/* 实机基础纯 PD 刚度参数（无速度前馈 V_ref = 0）：
 *   膝关节 A/D/a/d (3:1) 电机侧 Kp=18.0 / Kd=0.55（输出轴等效 162 / 4.95，压低承重压弯误差）；
 *   大腿 B/E/b/e 与髋侧摆 C/F/c/f (1:1) 电机侧 Kp=90.0 / Kd=4.00。 */
#define MOTOR_OUT_MIT_KP             (90.0f)  /* 1:1 基准 MIT 刚度，Nm/rad */
#define MOTOR_OUT_MIT_KD             ( 4.0f)  /* 1:1 基准 MIT 阻尼，Nm/(rad/s) */
#define MOTOR1_MIT_KP                (18.0f)  /* A/D/a/d 3:1 -> 电机侧 18.00 */
#define MOTOR1_MIT_KD                ( 0.55f) /* A/D/a/d 3:1 -> 电机侧 0.55 */
#define MOTOR2_MIT_KP                (MOTOR_OUT_MIT_KP / MOTOR2_GEAR_RATIO) /* B/E 1:1 -> 90.00 */
#define MOTOR2_MIT_KD                (MOTOR_OUT_MIT_KD / MOTOR2_GEAR_RATIO) /* B/E 1:1 -> 4.000 */
#define MOTOR3_MIT_KP                (MOTOR_OUT_MIT_KP / MOTOR3_GEAR_RATIO) /* C/F 1:1 -> 90.00 */
#define MOTOR3_MIT_KD                (MOTOR_OUT_MIT_KD / MOTOR3_GEAR_RATIO) /* C/F 1:1 -> 4.000 */
#endif
#define MOTOR_MIT_TORQUE             ( 0.0f)  /* MIT 前馈扭矩，Nm */
/* 电机侧过载保护阈值（Nm）：A/D/a/d (3:1 膝关节) > 8 Nm（输出轴 24 Nm）、B/E/b/e (1:1 大腿) > 28 Nm、C/F/c/f (1:1 髋侧摆) > 18 Nm 触发无冲击渐进缓降保护。 */
#define MOTOR1_TORQUE_LIMIT_NM         ( 8.0f)
#define MOTOR2_TORQUE_LIMIT_NM         (28.0f)
#define MOTOR3_TORQUE_LIMIT_NM         (18.0f)
#define MOTOR4_TORQUE_LIMIT_NM         MOTOR1_TORQUE_LIMIT_NM
#define MOTOR5_TORQUE_LIMIT_NM         MOTOR2_TORQUE_LIMIT_NM
#define MOTOR6_TORQUE_LIMIT_NM         MOTOR3_TORQUE_LIMIT_NM
#define MOTOR7_TORQUE_LIMIT_NM         MOTOR1_TORQUE_LIMIT_NM
#define MOTOR8_TORQUE_LIMIT_NM         MOTOR2_TORQUE_LIMIT_NM
#define MOTOR9_TORQUE_LIMIT_NM         MOTOR3_TORQUE_LIMIT_NM
#define MOTOR10_TORQUE_LIMIT_NM        MOTOR4_TORQUE_LIMIT_NM
#define MOTOR11_TORQUE_LIMIT_NM        MOTOR5_TORQUE_LIMIT_NM
#define MOTOR12_TORQUE_LIMIT_NM        MOTOR6_TORQUE_LIMIT_NM
/* 超扭矩无冲击渐进缓降保护参数：
 *   1) 抗毛刺去抖：任一电机连续超软阈值 >= 60 ms（12 个 5 ms 周期）才触发，过滤落脚冲击尖峰；
 *   2) 零跳变 S 曲线退刚度：从触发瞬间的指令位置 command_position_rad 起步（t=0 扭矩 0 跳变，消除齿轮背隙“哐当”异响），
 *      超限轴在 180 ms 内平滑泄压，其余健康支撑轴在 800 ms 内按三次 S 曲线平滑退刚度并切入强被动阻尼；
 *   3) 落稳静默卸力：缓降满 1000 ms 且 12 轴速度均 < 0.08 rad/s 持续 350 ms（或最长 3000 ms，末尾 300 ms 阻尼归零）后锁存；
 *   4) 硬阈值兜底：连续 15 ms 超过 1.6x 软阈值时启用快速平滑缓降（超限轴 100 ms / 其余轴 300 ms），同样无瞬断冲击。 */
#define MOTOR_TORQUE_DEBOUNCE_MS       (  60U)
#define MOTOR_TORQUE_HARD_MULT         ( 1.6f)
#define MOTOR_TORQUE_HARD_DEBOUNCE_MS  (  15U)
#define MOTOR_TORQUE_KP_FADE_MS        ( 800U)
#define MOTOR_TORQUE_TRIP_AXIS_FADE_MS ( 180U)
#define MOTOR_TORQUE_HARD_FADE_MS      ( 300U)
#define MOTOR_TORQUE_HARD_TRIP_FADE_MS ( 100U)
#define MOTOR_TORQUE_DAMP_MIN_MS       (1000U)
#define MOTOR_TORQUE_DAMP_MAX_MS       (3000U)
#define MOTOR_TORQUE_KD_TAIL_FADE_MS   ( 300U)
#define MOTOR_TORQUE_STILL_HOLD_MS     ( 350U)
#define MOTOR_TORQUE_STILL_VEL_RAD_S   (0.08f)
#define MOTOR1_DAMP_KD                 (1.60f) /* A/D/a/d 3:1 电机侧阻尼（关节等效 14.4 Nm/(rad/s)） */
#define MOTOR2_DAMP_KD                 (9.00f) /* B/E/b/e 1:1 电机侧阻尼 */
#define MOTOR3_DAMP_KD                 (7.00f) /* C/F/c/f 1:1 电机侧阻尼 */
#define MOTOR_TORQUE_PROTECT_NONE     (0U)
#define MOTOR_TORQUE_PROTECT_FADE_DAMP (1U)
#define MOTOR_TORQUE_PROTECT_LATCHED  (2U)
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
#define MOTOR_USB_FEEDBACK_PERIOD_MS    (10U) /* 100 Hz 输出 12 台电机解包后的完整反馈 */
#define MOTOR_USB_FRAME_TIMEOUT_MS      (100U)
#define MOTOR_USB_ZERO_IDLE_MS           (20U)
#define MOTOR_ZERO_TX_TIMEOUT_MS         (100U)
#define MOTOR_ZERO_FLASH_MS              (1000U)
#define MOTOR_ZERO_VERIFY_TIMEOUT_MS     (1500U)
#define MOTOR_ZERO_STATIONARY_MS         (250U)
#define MOTOR_ZERO_STATIONARY_RAD_S      (0.03f)
#define MOTOR_ZERO_STATIONARY_DRIFT_RAD  (0.1f * MOTOR_DEG_TO_RAD)
#define MOTOR_ZERO_VERIFY_RAD            (0.1f * MOTOR_DEG_TO_RAD)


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

#if !DOGH7_MOTOR1_CALIBRATION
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

#endif

/*
 * 最近一次收到的电机反馈原始值，可在调试器 Watch 窗口中观察。
 * position_raw 为 16 位；velocity_raw 和 torque_raw 的有效宽度为 12 位。
 */
typedef struct
{
  uint8_t bus;                        /* CAN 总线编号：0=FDCAN1，1=FDCAN2 */
  uint8_t id;                         /* 该总线上的电机 CAN 节点 ID（1~6），同时决定广播槽位 */
  uint8_t display_id;                 /* 上报给上位机的全局电机编号（1~12） */
  char axis_label;                    /* 协议轴名：A~F, a~f */
  const MotorevoRange_t *range;       /* 该型号电机的 MIT 物理量映射范围 */
  float gear_ratio;                   /* 电机转角幅值 / 外部输出轴转角幅值 */
  float direction;                    /* 输出轴到电机侧的方向系数：+1 或 -1 */
  float position_zero_rad;             /* 减速和方向换算后的软件零点偏移，断电清零 */
  float drive_zero_angle_deg;          /* 电机机械零位对应的输出轴(URDF)角度，如膝关节 +60° */
  float position_min_deg;             /* 本电机输出轴的软件角度下限 */
  float position_max_deg;             /* 本电机输出轴的软件角度上限 */
  volatile uint16_t feedback_position_raw;
  volatile uint16_t feedback_velocity_raw;
  volatile uint16_t feedback_torque_raw;
  volatile uint8_t feedback_temperature;
  volatile uint16_t feedback_status;
  volatile float feedback_position_rad;    /* 外部输出轴实际位置，单位 rad */
  volatile float feedback_velocity_rad_s;  /* 外部输出轴实际速度，单位 rad/s */
  volatile float feedback_torque_nm;       /* 电机侧反馈扭矩，未换算外接齿轮，单位 Nm */
  volatile int16_t feedback_temperature_c; /* 解包后的线圈温度，单位 °C */
  volatile uint32_t feedback_sequence;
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
  volatile uint8_t position_speed_mode; /* 位置模式下：0=MIT纯PD直发，非0=匀速斜坡推进 */
  volatile uint8_t raw_velocity_mode; /* 非 0 = 单电机原生速度模式（不受软件角度限位约束） */
  float command_position_rad;            /* 输出轴位置参考，封包时换算倍率和方向 */
  float command_velocity_rad_s;          /* 输出轴速度参考，供 Watch 观察 */
  float raw_motor_position_rad;          /* 电机侧原生位置参考（rad，不经 direction/gear_ratio） */
  float raw_motor_velocity_rad_s;        /* 电机侧原生速度指令（rad/s，+正转/-反转） */
  float position_speed_rad_s;            /* 位置模式输出轴速度上限 */
  float mit_kp;                          /* 电机侧 MIT 位置刚度，Nm/rad */
  float mit_kd;                          /* 电机侧 MIT 速度阻尼，Nm/(rad/s) */
  float damp_kd;                         /* 超扭矩纯阻尼缓降时的电机侧阻尼，Nm/(rad/s) */
  float torque_limit_nm;                 /* 电机侧过载保护阈值，Nm（0 表示不启用） */
  uint32_t torque_over_ms;               /* 连续超软扭矩去抖累计时长，ms */
  uint32_t torque_hard_over_ms;          /* 连续超硬扭矩去抖累计时长，ms */
  float torque_hold_start_rad;           /* 触发超扭矩保护前的指令位置（用于 t=0 无跳变平滑过渡），rad */
  float torque_hold_position_rad;        /* 触发超扭矩保护瞬间锁定的实际输出轴位置，rad */
  uint8_t torque_trip_overloaded;        /* 触发瞬间本轴是否处于超限状态（1=快速平滑泄压，0=缓慢支撑缓降） */
  uint32_t next_enable_retry_tick;       /* CAN 超时故障允许再次清错的时刻 */
  uint32_t recovery_enable_tick;         /* 清错后允许重新使能的时刻 */
  uint8_t recovery_enable_pending;       /* 已清错，正在等待重新使能 */
#if !DOGH7_ECHO_DEMO
  uint32_t zero_stationary_since;
  uint32_t zero_last_feedback_tick;
  float zero_stationary_position_rad;
  uint8_t zero_stationary;
  uint8_t control_output_suspended;    /* 设零或越界后等待有效运动命令。 */
#endif
} MotorState_t;

static MotorState_t motor_states[MOTOR_COUNT] =
{
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR1_ID,
    .display_id = 1U,
    .axis_label = 'A',
    .range = &motor1_range,
    .gear_ratio = MOTOR1_GEAR_RATIO,
    .direction = MOTOR1_DIRECTION,
    .position_min_deg = MOTOR1_POSITION_MIN_DEG,
    .position_max_deg = MOTOR1_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR1_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR1_MIT_KP,
    .mit_kd = MOTOR1_MIT_KD,
    .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR1_TORQUE_LIMIT_NM,
    .drive_zero_angle_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD
  },
#if !DOGH7_MOTOR1_CALIBRATION
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR2_ID,
    .display_id = 2U,
    .axis_label = 'B',
    .range = &motor2_range,
    .gear_ratio = MOTOR2_GEAR_RATIO,
    .direction = MOTOR2_DIRECTION,
    .position_min_deg = MOTOR2_POSITION_MIN_DEG,
    .position_max_deg = MOTOR2_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR2_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR2_MIT_KP,
    .mit_kd = MOTOR2_MIT_KD,
    .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR2_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR3_ID,
    .display_id = 3U,
    .axis_label = 'C',
    .range = &motor3_range,
    .gear_ratio = MOTOR3_GEAR_RATIO,
    .direction = MOTOR3_DIRECTION,
    .position_min_deg = MOTOR3_POSITION_MIN_DEG,
    .position_max_deg = MOTOR3_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR3_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR3_MIT_KP,
    .mit_kd = MOTOR3_MIT_KD,
    .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR3_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR4_ID,
    .display_id = 4U,
    .axis_label = 'D',
    .range = &motor1_range,
    .gear_ratio = MOTOR4_GEAR_RATIO,
    .direction = MOTOR4_DIRECTION,
    .position_min_deg = MOTOR4_POSITION_MIN_DEG,
    .position_max_deg = MOTOR4_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR4_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR1_MIT_KP,
    .mit_kd = MOTOR1_MIT_KD,
    .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR1_TORQUE_LIMIT_NM,
    .drive_zero_angle_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR5_ID,
    .display_id = 5U,
    .axis_label = 'E',
    .range = &motor2_range,
    .gear_ratio = MOTOR5_GEAR_RATIO,
    .direction = MOTOR5_DIRECTION,
    .position_min_deg = MOTOR5_POSITION_MIN_DEG,
    .position_max_deg = MOTOR5_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR5_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR2_MIT_KP,
    .mit_kd = MOTOR2_MIT_KD,
    .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR2_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_1,
    .id = MOTOR6_ID,
    .display_id = 6U,
    .axis_label = 'F',
    .range = &motor3_range,
    .gear_ratio = MOTOR6_GEAR_RATIO,
    .direction = MOTOR6_DIRECTION,
    .position_min_deg = MOTOR6_POSITION_MIN_DEG,
    .position_max_deg = MOTOR6_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR6_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR3_MIT_KP,
    .mit_kd = MOTOR3_MIT_KD,
    .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR3_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR7_ID,
    .display_id = 7U,
    .axis_label = 'a',
    .range = &motor1_range,
    .gear_ratio = MOTOR7_GEAR_RATIO,
    .direction = MOTOR7_DIRECTION,
    .position_min_deg = MOTOR7_POSITION_MIN_DEG,
    .position_max_deg = MOTOR7_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR7_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR1_MIT_KP,
    .mit_kd = MOTOR1_MIT_KD,
    .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR1_TORQUE_LIMIT_NM,
    .drive_zero_angle_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR8_ID,
    .display_id = 8U,
    .axis_label = 'b',
    .range = &motor2_range,
    .gear_ratio = MOTOR8_GEAR_RATIO,
    .direction = MOTOR8_DIRECTION,
    .position_min_deg = MOTOR8_POSITION_MIN_DEG,
    .position_max_deg = MOTOR8_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR8_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR2_MIT_KP,
    .mit_kd = MOTOR2_MIT_KD,
    .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR2_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR9_ID,
    .display_id = 9U,
    .axis_label = 'c',
    .range = &motor3_range,
    .gear_ratio = MOTOR9_GEAR_RATIO,
    .direction = MOTOR9_DIRECTION,
    .position_min_deg = MOTOR9_POSITION_MIN_DEG,
    .position_max_deg = MOTOR9_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR9_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR3_MIT_KP,
    .mit_kd = MOTOR3_MIT_KD,
    .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR3_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR10_ID,
    .display_id = 10U,
    .axis_label = 'd',
    .range = &motor1_range,
    .gear_ratio = MOTOR10_GEAR_RATIO,
    .direction = MOTOR10_DIRECTION,
    .position_min_deg = MOTOR10_POSITION_MIN_DEG,
    .position_max_deg = MOTOR10_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR10_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR1_MIT_KP,
    .mit_kd = MOTOR1_MIT_KD,
    .damp_kd = MOTOR1_DAMP_KD,
    .torque_limit_nm = MOTOR1_TORQUE_LIMIT_NM,
    .drive_zero_angle_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_deg = MOTOR1_DRIVE_ZERO_DEG,
    .target_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR1_DRIVE_ZERO_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR11_ID,
    .display_id = 11U,
    .axis_label = 'e',
    .range = &motor2_range,
    .gear_ratio = MOTOR11_GEAR_RATIO,
    .direction = MOTOR11_DIRECTION,
    .position_min_deg = MOTOR11_POSITION_MIN_DEG,
    .position_max_deg = MOTOR11_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR11_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR2_MIT_KP,
    .mit_kd = MOTOR2_MIT_KD,
    .damp_kd = MOTOR2_DAMP_KD,
    .torque_limit_nm = MOTOR2_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  },
  {
    .bus = MOTOR_CAN_BUS_2,
    .id = MOTOR12_ID,
    .display_id = 12U,
    .axis_label = 'f',
    .range = &motor3_range,
    .gear_ratio = MOTOR12_GEAR_RATIO,
    .direction = MOTOR12_DIRECTION,
    .position_min_deg = MOTOR12_POSITION_MIN_DEG,
    .position_max_deg = MOTOR12_POSITION_MAX_DEG,
    .position_speed_rad_s = MOTOR12_POSITION_SPEED_DEG_S * MOTOR_DEG_TO_RAD,
    .mit_kp = MOTOR3_MIT_KP,
    .mit_kd = MOTOR3_MIT_KD,
    .damp_kd = MOTOR3_DAMP_KD,
    .torque_limit_nm = MOTOR3_TORQUE_LIMIT_NM,
    .target_position_deg = MOTOR_INITIAL_POSITION_DEG,
    .target_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD,
    .command_position_rad = MOTOR_INITIAL_POSITION_DEG * MOTOR_DEG_TO_RAD
  }
#endif
};

/* 以下计数器仅用于调试，不参与控制决策，可直接加入 Watch 窗口。 */
static volatile uint32_t motor_control_deadline_miss_count; /* 5 ms 调度超期次数 */
static volatile uint32_t motor_control_tx_busy_count;       /* CAN TX FIFO 满次数 */
static volatile uint32_t motor_fdcan_bus_off_count;         /* 检测到 Bus-Off 的次数 */
static volatile uint32_t motor_fdcan_restart_error_count;   /* Bus-Off 重启失败次数 */
static uint32_t motor_next_control_tick;
static uint32_t motor_next_fdcan_restart_tick[MOTOR_CAN_BUS_COUNT];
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
#if !DOGH7_MOTOR1_CALIBRATION
static uint8_t motor_usb_torque_latched;
static uint8_t motor_usb_torque_report_pending;
static char motor_usb_torque_trip_axis;
static uint8_t motor_usb_torque_protect_state;
static uint32_t motor_usb_torque_trip_tick;
static uint32_t motor_usb_torque_still_ms;
static uint8_t motor_usb_torque_hard_trip;
static MotionLog_t motor_motion_log;
#define MOTION_LOG_TX_NONE      (0U)
#define MOTION_LOG_TX_SUMMARY   (1U)
#define MOTION_LOG_TX_DUMP_AXIS (2U)
#define MOTION_LOG_TX_DUMP_ALL  (3U)
static struct
{
  uint8_t mode;
  uint8_t axis;
  uint16_t step;
  uint32_t first_tick_ms;
} motor_motion_log_tx;
#endif
static struct
{
  uint32_t tx_buffer;
  uint32_t phase_tick;
  uint8_t axis_number; /* 1～12，0 表示无设零操作。 */
  uint8_t abort_requested;
} motor_usb_zero;
#if DOGH7_MOTOR1_CALIBRATION
static uint32_t motor1_stationary_since;
static uint8_t motor1_stationary;
static MotorHoming motor1_home;
static float motor1_torque_peak_nm;
static uint32_t motor1_torque_log_sequence;
static uint32_t motor1_control_max_gap_ms;
static const char *motor1_startup_failure_stage;
static HAL_StatusTypeDef motor1_startup_failure_status;
static FDCAN_ProtocolStatusTypeDef motor1_startup_protocol;
static FDCAN_ErrorCountersTypeDef motor1_startup_errors;
#endif
#if !defined(DOGH7_HOST_TEST)
static Vl53l0xDevice dog_tof;
static uint32_t dog_tof_next_poll_tick;
static uint32_t dog_tof_next_retry_tick;
static uint32_t dog_tof_next_report_tick;
static uint8_t dog_tof_consecutive_errors;
#endif
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
/* CAN FD 协议封装与电机管理命令。 */
static FDCAN_HandleTypeDef *Motorevo_BusHandle(uint8_t bus);
static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus,
                                            uint16_t id,
                                            uint32_t data_length,
                                            const uint8_t *data);
static HAL_StatusTypeDef Motorevo_Send8(uint8_t bus, uint16_t id, const uint8_t data[8]);
static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t motor_id);
HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t motor_id);
static int8_t Motorevo_FindMotorIndex(uint8_t bus, uint32_t motor_id);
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
static void Motorevo_PackRawMit(float motor_position_rad,
                                float motor_velocity_rad_s,
                                float kp,
                                float kd,
                                float torque_ref,
                                const MotorevoRange_t *range,
                                uint8_t data[8]);
static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t motor_id);
static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t motor_id);
static HAL_StatusTypeDef Motorevo_TryStartup(void);

/* 反馈接收、周期控制以及故障恢复任务。 */
static void Motorevo_ConfigRxFilter(FDCAN_HandleTypeDef *hfdcan);
static void Motorevo_DrainRxFifoBus(uint8_t bus);
static void Motorevo_DrainRxFifo(void);
static void Motorevo_ProcessFeedbackFrame(uint8_t bus,
                                           const FDCAN_RxHeaderTypeDef *header,
                                           const uint8_t *data);
static void Motorevo_DelayWithFeedback(uint32_t delay_ms);
static void Motorevo_RunControlCycle(uint32_t now);
static void Motorevo_ResetPositionReference(MotorState_t *motor);
static void Motorevo_StepPositionReference(MotorState_t *motor, float dt);
static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8]);
static void Motorevo_ServiceFaultRecovery(uint32_t now);
static void Motorevo_ServiceFdcan(uint32_t now);
static HAL_StatusTypeDef Motorevo_RestartFdcanBus(uint8_t bus);
static HAL_StatusTypeDef Motorevo_RestartFdcan(void);


#if !DOGH7_ECHO_DEMO
static void Motorevo_ServiceUsb(uint32_t now);
static void Motorevo_ReportFeedback(uint32_t now);
#if !defined(DOGH7_HOST_TEST)
static void DogTof_Init(uint32_t now);
static void DogTof_Service(uint32_t now, int usb_connected);
#endif
#if DOGH7_MOTOR1_CALIBRATION
static void Motorevo_RunHoming(uint32_t now, float dt, uint8_t data[8]);
#endif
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
  MX_FDCAN2_Init();
  MX_USB_DEVICE_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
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
#if !DOGH7_ECHO_DEMO && !defined(DOGH7_HOST_TEST)
  DogTof_Init(HAL_GetTick());
#if !DOGH7_MOTOR1_CALIBRATION
  /* USART1 (PA9 TX / PA10 RX, 115200) 接入维特 IMU；屏蔽 wt_imu 自带串口打印，改由 USB 同步输出。 */
  (void)WtImu_Init(&huart1, NULL);
  WtImu_SetReportingEnabled(false);
#endif
#endif
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++)
  {
    FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(bus);
    Motorevo_ConfigRxFilter(hfdcan);
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /* 启动失败时重试通信；确认配置电机的 MIT 模式后才使能。 */
  Motorevo_DelayWithFeedback(MOTOR_STARTUP_SETTLE_MS);
  for (;;)
  {
    HAL_StatusTypeDef status = Motorevo_TryStartup();
    if (status == HAL_OK)
    {
      break;
    }

#if DOGH7_MOTOR1_CALIBRATION
    /* Keep the failing attempt visible while the following retry is in progress. */
    motor1_startup_failure_stage = motor_startup_stage;
    motor1_startup_failure_status = status;
    (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &motor1_startup_protocol);
    (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &motor1_startup_errors);
#endif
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

static FDCAN_HandleTypeDef *Motorevo_BusHandle(uint8_t bus)
{
#if DOGH7_MOTOR1_CALIBRATION
  (void)bus;
  return &hfdcan1;
#else
  return bus == MOTOR_CAN_BUS_2 ? &hfdcan2 : &hfdcan1;
#endif
}

static HAL_StatusTypeDef Motorevo_TryStartup(void)
{
  HAL_StatusTypeDef status = HAL_OK;

  /* 先确认全部电机的 MIT 模式，避免后续电机未就绪时反复使能前面的电机。 */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    const MotorState_t *motor = &motor_states[i];
    motor_startup_id = motor->display_id;
    motor_startup_stage = "DISABLE";
    status = Motorevo_Disable(motor->bus, motor->id);
    if (status != HAL_OK)
    {
      return status;
    }
    HAL_Delay(20U);

    motor_startup_stage = "SET_MIT";
    status = Motorevo_SetControlModeMit(motor->bus, motor->id);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    const MotorState_t *motor = &motor_states[i];
    motor_startup_id = motor->display_id;
    motor_startup_stage = "CLEAR_FAULT";
    status = Motorevo_ClearFault(motor->bus, motor->id);
    if (status != HAL_OK)
    {
      break;
    }
    HAL_Delay(20U);

    motor_startup_stage = "ENABLE";
    status = Motorevo_Enable(motor->bus, motor->id);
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
      (void)Motorevo_Disable(motor_states[i].bus, motor_states[i].id);
    }
  }
  return status;
}

/* 将反馈帧中的 (总线, Motor ID) 映射为 motor_states 数组下标；找不到时返回 -1。 */
static int8_t Motorevo_FindMotorIndex(uint8_t bus, uint32_t motor_id)
{
  for (uint8_t motor_index = 0U;
       motor_index < MOTOR_COUNT;
       motor_index++)
  {
    if (motor_states[motor_index].bus == bus &&
        motor_states[motor_index].id == motor_id)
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

static HAL_StatusTypeDef Motorevo_SendFrame(uint8_t bus,
                                            uint16_t id,
                                            uint32_t data_length,
                                            const uint8_t *data)
{
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(bus);
  FDCAN_TxHeaderTypeDef tx_header = {0};

  /*
   * 控制线程不能在发送队列满时等待，否则一次总线异常就会破坏
   * 后续控制帧的固定周期。队列满交给上层统计，下一周期再发送最新目标。
   */
  if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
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

  return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,
                                       &tx_header,
                                       (uint8_t *)data);
}

static HAL_StatusTypeDef Motorevo_Send8(uint8_t bus, uint16_t id, const uint8_t data[8])
{
  return Motorevo_SendFrame(bus, id, FDCAN_DLC_BYTES_8, data);
}

static HAL_StatusTypeDef Motorevo_Enable(uint8_t bus, uint8_t motor_id)
{
  /* 管理命令：0xFC 表示使能，前 7 个字节必须为 0xFF。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFC
  };
  return Motorevo_Send8(bus, (uint16_t)(0x100U + motor_id), data);
}

static HAL_StatusTypeDef Motorevo_ClearFault(uint8_t bus, uint8_t motor_id)
{
  /* 管理命令：0xFB 表示清除故障。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFB
  };
  return Motorevo_Send8(bus, (uint16_t)(0x100U + motor_id), data);
}

HAL_StatusTypeDef Motorevo_Disable(uint8_t bus, uint8_t motor_id)
{
  /* 管理命令：0xFD 表示失能；该函数可供其他文件调用。 */
  const uint8_t data[8] =
  {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFD
  };
  return Motorevo_Send8(bus, (uint16_t)(0x100U + motor_id), data);
}

static HAL_StatusTypeDef Motorevo_SetControlModeMit(uint8_t bus, uint8_t motor_id)
{
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(bus);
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
      Motorevo_Send8(bus, (uint16_t)(0x600U + motor_id), data);

  if (status != HAL_OK)
  {
    return status;
  }

  /* 收到参数写回包后才允许使能，避免旧模式误解后续 MIT 控制帧。 */
  uint32_t wait_start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - wait_start) <
         MOTOR_PARAMETER_REPLY_TIMEOUT_MS)
  {
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
      FDCAN_RxHeaderTypeDef rx_header;
      uint8_t reply[MOTOR_BROADCAST_FRAME_SIZE]; /* HAL 按实际 DLC 复制，最多 64 字节 */

      if (HAL_FDCAN_GetRxMessage(hfdcan,
                                 FDCAN_RX_FIFO0,
                                 &rx_header,
                                 reply) == HAL_OK)
      {
        /* 等待参数确认时也保留角度反馈，避免启动阶段丢弃电机数据。 */
        Motorevo_ProcessFeedbackFrame(bus, &rx_header, reply);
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
  float zero_offset_rad = motor->position_zero_rad - motor->drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
  float min_position_rad = (motor->position_min_deg * MOTOR_DEG_TO_RAD + zero_offset_rad) * output_to_motor_scale;
  float max_position_rad = (motor->position_max_deg * MOTOR_DEG_TO_RAD + zero_offset_rad) * output_to_motor_scale;

  /* 反向电机的两个限位端点次序相反，排序后用于检查电机侧量化边界。 */
  if (min_position_rad > max_position_rad)
  {
    float temporary = min_position_rad;
    min_position_rad = max_position_rad;
    max_position_rad = temporary;
  }

  /* 上层控制量使用输出轴(URDF)坐标，封包时统一减去机械零位偏置再转换到电机侧；通信映射范围保持原值。 */
  position_ref = Motorevo_Clamp(position_ref,
                                (motor->position_min_deg * MOTOR_DEG_TO_RAD),
                                (motor->position_max_deg * MOTOR_DEG_TO_RAD));
  position_ref = (position_ref + zero_offset_rad) * output_to_motor_scale;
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

static void Motorevo_PackRawMit(float motor_position_rad,
                                float motor_velocity_rad_s,
                                float kp,
                                float kd,
                                float torque_ref,
                                const MotorevoRange_t *range,
                                uint8_t data[8])
{
  /* 电机侧原生 MIT 封包：不经过软件角度限位、减速比与装配方向取反。 */
  uint16_t position_raw = Motorevo_MapU16(motor_position_rad,
                                          range->theta_min,
                                          range->theta_max);
  uint16_t velocity_raw = Motorevo_MapU12(motor_velocity_rad_s,
                                          range->velocity_min,
                                          range->velocity_max);
  uint16_t kp_raw = Motorevo_MapU12(kp, range->kp_min, range->kp_max);
  uint16_t kd_raw = Motorevo_MapU12(kd, range->kd_min, range->kd_max);
  uint16_t torque_raw = Motorevo_MapU12(torque_ref,
                                        range->torque_min,
                                        range->torque_max);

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

static void Motorevo_ConfigRxFilter(FDCAN_HandleTypeDef *hfdcan)
{
  FDCAN_FilterTypeDef filter = {0};

  /* 暂时接收所有标准帧，随后在软件中只解析配置电机的反馈 ID。 */
  filter.IdType       = FDCAN_STANDARD_ID;
  filter.FilterIndex  = 0;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;

  filter.FilterID1 = 0x000U;
  filter.FilterID2 = 0x000U;

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
}

static void Motorevo_ProcessFeedbackFrame(uint8_t bus,
                                           const FDCAN_RxHeaderTypeDef *header,
                                           const uint8_t *data)
{
  if ((header->IdType != FDCAN_STANDARD_ID) ||
      (header->RxFrameType != FDCAN_DATA_FRAME) ||
      (header->DataLength != FDCAN_DLC_BYTES_8))
  {
    return;
  }

  int8_t motor_index = Motorevo_FindMotorIndex(bus, header->Identifier);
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
                        motor->range->theta_max) / motor->gear_ratio * motor->direction +
      motor->drive_zero_angle_deg * MOTOR_DEG_TO_RAD - motor->position_zero_rad;
  motor->feedback_velocity_rad_s =
      Motorevo_UnmapU12(motor->feedback_velocity_raw,
                        motor->range->velocity_min,
                        motor->range->velocity_max) / motor->gear_ratio * motor->direction;
  motor->feedback_torque_nm =
      Motorevo_UnmapU12(motor->feedback_torque_raw,
                        motor->range->torque_min,
                        motor->range->torque_max);
  motor->feedback_temperature_c = (int16_t)data[5] - 40;
#if DOGH7_MOTOR1_CALIBRATION
  if (motor_usb_motion_active && (motor->feedback_status & 1U) != 0U &&
      (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U)
    motor1_torque_peak_nm = fmaxf(motor1_torque_peak_nm,fabsf(motor->feedback_torque_nm));
#endif
  motor->feedback_sequence++;
  motor->last_feedback_tick = HAL_GetTick();
  motor->feedback_seen = 1U;
}

static void Motorevo_DrainRxFifoBus(uint8_t bus)
{
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(bus);
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t data[MOTOR_BROADCAST_FRAME_SIZE];

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                               &rx_header, data) == HAL_OK)
    {
      Motorevo_ProcessFeedbackFrame(bus, &rx_header, data);
    }
  }
}

static void Motorevo_DrainRxFifo(void)
{
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++)
  {
    Motorevo_DrainRxFifoBus(bus);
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

static HAL_StatusTypeDef Motorevo_RestartFdcanBus(uint8_t bus)
{
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(bus);
  /* Bus-Off 后由 HAL 停止并重新启动控制器，不改动过滤器和位时序。 */
  HAL_StatusTypeDef status = HAL_FDCAN_Stop(hfdcan);

  if (status != HAL_OK)
  {
    return status;
  }

  return HAL_FDCAN_Start(hfdcan);
}

static HAL_StatusTypeDef Motorevo_RestartFdcan(void)
{
  HAL_StatusTypeDef result = HAL_OK;
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++)
  {
    HAL_StatusTypeDef status = Motorevo_RestartFdcanBus(bus);
    if (status != HAL_OK)
    {
      result = status;
    }
  }
  return result;
}

/* SZ、USB 会话变化及模式切换取消速度参考。 */
static void Motorevo_ResetPositionReference(MotorState_t *motor)
{
  motor->command_velocity_rad_s = 0.0f;
}

static void Motorevo_StepPositionReference(MotorState_t *motor, float dt)
{
  float speed = Motorevo_Clamp(motor->position_speed_rad_s, 0.0f,
                               MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio);
  motor->command_velocity_rad_s = 0.0f;
  if (!(dt > 0.0f && speed > 0.0f)) return;

  /* Fixed-speed position slew: no acceleration, braking phase or brake-first
   * retargeting. Only the last position step is shortened to hit the target.
   */
  float error = motor->target_position_rad - motor->command_position_rad;
  float max_step = speed * dt;
  if (error > max_step)
  {
    motor->command_position_rad += max_step;
    motor->command_velocity_rad_s = speed;
  }
  else if (error < -max_step)
  {
    motor->command_position_rad -= max_step;
    motor->command_velocity_rad_s = -speed;
  }
  else
  {
    motor->command_position_rad = motor->target_position_rad;
    /* Reference reached the endpoint: hold it with zero velocity reference. */
  }
}

static void Motorevo_RunMotorControl(MotorState_t *motor,
                                     uint32_t now,
                                     float position_dt,
                                     uint8_t data[8])
{
  /*
   * 该函数只计算一台电机的 8 字节 MIT 数据：
   * L 命令使用逐轴指定速度的输出轴位置参考，到目标后零速保持；
   * V 命令保留原有积分/限速行为；最终统一执行软件限位并换算到电机侧。
   */
  float velocity_ref_rad_s = 0.0f;
  float velocity_limit_rad_s = MOTOR_VELOCITY_LIMIT_RAD_S / motor->gear_ratio;
  float nominal_min_rad = motor->position_min_deg * MOTOR_DEG_TO_RAD;
  float nominal_max_rad = motor->position_max_deg * MOTOR_DEG_TO_RAD;
  /* A reference initialized in the margin may move inward at the commanded
   * speed. As it returns, shrink the reference window back to the nominal limits. */
  float min_position_rad = Motorevo_Clamp(motor->command_position_rad,
                                          nominal_min_rad - MOTOR_POSITION_MARGIN_RAD, nominal_min_rad);
  float max_position_rad = Motorevo_Clamp(motor->command_position_rad,
                                          nominal_max_rad, nominal_max_rad + MOTOR_POSITION_MARGIN_RAD);
  uint8_t velocity_mode = motor->velocity_mode;
  float requested_velocity_rad_s = motor->velocity_command_rad_s;

  /* 使用近期反馈阻止速度命令继续向机械角度边界外推进。 */
  if ((velocity_mode != 0U) &&
      (motor->feedback_seen != 0U) &&
      ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS))
  {
    float actual_position_rad = motor->feedback_position_rad;

    if ((actual_position_rad <= nominal_min_rad) &&
        (requested_velocity_rad_s < 0.0f))
    {
      motor->target_position_rad = min_position_rad;
      motor->command_position_rad = min_position_rad;
      motor->target_position_deg = min_position_rad * MOTOR_RAD_TO_DEG;
    }
    else if ((actual_position_rad >= nominal_max_rad) &&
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
    if (motor->position_speed_mode != 0U)
    {
      Motorevo_StepPositionReference(motor, position_dt);
      velocity_ref_rad_s = motor->command_velocity_rad_s;
    }
    else
    {
      /* MIT 纯 PD 角度控制：直接输出限幅后的目标角度，速度前馈为 0。 */
      motor->command_position_rad = motor->target_position_rad;
      velocity_ref_rad_s = 0.0f;
    }
  }
  else
  {
    velocity_ref_rad_s = MotorVelocityReference_Step(&motor->command_position_rad,
                                                     motor->target_position_rad,
                                                     velocity_limit_rad_s, position_dt);
  }

  velocity_ref_rad_s = Motorevo_Clamp(velocity_ref_rad_s,
                                      -velocity_limit_rad_s,
                                      velocity_limit_rad_s);

  /* 位置模式和速度模式都使用近期反馈，禁止边界处继续给出向外的速度参考。
   * 只允许从余量区向原限位内运动，沿用运动指令的速度。
   */
  if ((motor->feedback_seen != 0U) &&
      ((uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS))
  {
    float actual_position_rad = motor->feedback_position_rad;
    if (((actual_position_rad <= nominal_min_rad) && (velocity_ref_rad_s < 0.0f)) ||
        ((actual_position_rad >= nominal_max_rad) && (velocity_ref_rad_s > 0.0f)))
    {
      velocity_ref_rad_s = 0.0f;
    }
  }

  /* Software boundaries take priority if an abnormal state would put the
   * reference outside the configured range.
   */
  float bounded_position = Motorevo_Clamp(motor->command_position_rad,
                                          min_position_rad, max_position_rad);
  if (bounded_position != motor->command_position_rad)
  {
    motor->command_position_rad = bounded_position;
    velocity_ref_rad_s = 0.0f;
    Motorevo_ResetPositionReference(motor);
  }
  motor->command_velocity_rad_s = velocity_ref_rad_s;

  const MotorState_t *bounds = motor;
  MotorState_t recovery_bounds;
  if (min_position_rad < nominal_min_rad || max_position_rad > nominal_max_rad)
  {
    recovery_bounds = *motor;
    recovery_bounds.position_min_deg = min_position_rad * MOTOR_RAD_TO_DEG;
    recovery_bounds.position_max_deg = max_position_rad * MOTOR_RAD_TO_DEG;
    bounds = &recovery_bounds;
  }
  Motorevo_PackMit(motor->command_position_rad, velocity_ref_rad_s,
                   motor->mit_kp, motor->mit_kd, MOTOR_MIT_TORQUE, bounds, data);
}

static int Motorevo_PositionOutsideLimits(const MotorState_t *motor)
{
  /* The drive may round an endpoint down by one native position code. */
  float tolerance = (motor->range->theta_max - motor->range->theta_min) /
                    (65535.0f * motor->gear_ratio);
  float margin = MOTOR_POSITION_MARGIN_RAD + tolerance;
  return motor->feedback_position_rad < motor->position_min_deg * MOTOR_DEG_TO_RAD - margin ||
         motor->feedback_position_rad > motor->position_max_deg * MOTOR_DEG_TO_RAD + margin;
}

static int Motorevo_TorqueOutsideLimit(const MotorState_t *motor)
{
  return (motor->torque_limit_nm > 0.0f) &&
         (fabsf(motor->feedback_torque_nm) > motor->torque_limit_nm);
}

static void Motorevo_RunControlCycle(uint32_t now)
{
  uint32_t elapsed_ms = now - motor_last_position_update_tick;
  static const uint8_t neutral_mit_data[8] =
  {
    0x7F, 0xFF, 0x7F, 0xF0,
    0x00, 0x00, 0x07, 0xFF
  };

  if (elapsed_ms == 0U)
  {
    elapsed_ms = MOTOR_CONTROL_PERIOD_MS;
  }
  else if (elapsed_ms > MOTOR_CONTROL_DT_MAX_MS)
  {
    elapsed_ms = MOTOR_CONTROL_DT_MAX_MS;
  }

#if DOGH7_MOTOR1_CALIBRATION
  if (motor_usb_motion_active)
  {
    uint32_t actual_gap = now-motor_last_position_update_tick;
    if (actual_gap > motor1_control_max_gap_ms) motor1_control_max_gap_ms = actual_gap;
  }
#endif
  motor_last_position_update_tick = now;

  float position_dt = (float)elapsed_ms * 0.001f;

#if !DOGH7_ECHO_DEMO && !DOGH7_MOTOR1_CALIBRATION
  if (motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_NONE)
  {
    if (motor_usb_control_started != 0U)
    {
      for (uint8_t motor_index = 0U; motor_index < MOTOR_COUNT; motor_index++)
      {
        MotorState_t *motor = &motor_states[motor_index];
        int fresh = (motor->feedback_seen != 0U &&
                     (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS);
        if (fresh && Motorevo_TorqueOutsideLimit(motor))
        {
          int over_hard = (fabsf(motor->feedback_torque_nm) >
                           motor->torque_limit_nm * MOTOR_TORQUE_HARD_MULT);
          motor->torque_over_ms += elapsed_ms;
          if (over_hard)
          {
            motor->torque_hard_over_ms += elapsed_ms;
          }
          else
          {
            motor->torque_hard_over_ms = 0U;
          }
          int hard_trip = (motor->torque_hard_over_ms >= MOTOR_TORQUE_HARD_DEBOUNCE_MS);
          if (hard_trip || motor->torque_over_ms >= MOTOR_TORQUE_DEBOUNCE_MS)
          {
            /* 任一电机持续超软阈值 >= 60 ms（或连续 15 ms 超 1.6x 硬阈值）：
             * 保持触发瞬间指令位置起跳（t=0 扭矩 0 跳变，消除齿轮背隙“哐当”声），
             * 超限轴快速平滑泄压，其余健康支撑轴沿三次 S 曲线缓慢退刚度并切入强被动阻尼缓降；
             * 落稳或超时后静默切零输出锁存，需收到 SZ 后解除。 */
            motor_usb_control_started = 0U;
            motor_usb_motion_active = 0U;
            motor_usb_torque_latched = 1U;
            motor_usb_torque_report_pending = 1U;
            motor_usb_torque_trip_axis = motor->axis_label;
            motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_FADE_DAMP;
            motor_usb_torque_trip_tick = now;
            motor_usb_torque_still_ms = 0U;
            motor_usb_torque_hard_trip = (uint8_t)(hard_trip ? 1U : 0U);
            MotionLog_Freeze(&motor_motion_log);
            for (uint8_t stop_index = 0U; stop_index < MOTOR_COUNT; stop_index++)
            {
              MotorState_t *sm = &motor_states[stop_index];
              int sm_fresh = (sm->feedback_seen != 0U &&
                              (uint32_t)(now - sm->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS);
              sm->torque_hold_position_rad = sm_fresh ? sm->feedback_position_rad : sm->command_position_rad;
              sm->torque_hold_start_rad = (sm->raw_velocity_mode != 0U)
                                            ? sm->torque_hold_position_rad
                                            : sm->command_position_rad;
              sm->torque_trip_overloaded = (uint8_t)((sm_fresh && Motorevo_TorqueOutsideLimit(sm)) ? 1U : 0U);
              sm->torque_over_ms = 0U;
              sm->torque_hard_over_ms = 0U;
              sm->control_output_suspended = 1U;
              sm->velocity_mode = 0U;
              sm->position_speed_mode = 0U;
              sm->raw_velocity_mode = 0U;
              sm->velocity_command_rad_s = 0.0f;
              sm->raw_motor_velocity_rad_s = 0.0f;
              Motorevo_ResetPositionReference(sm);
            }
            break;
          }
        }
        else
        {
          motor->torque_over_ms = 0U;
          motor->torque_hard_over_ms = 0U;
        }
      }
    }
    else
    {
      for (uint8_t motor_index = 0U; motor_index < MOTOR_COUNT; motor_index++)
      {
        motor_states[motor_index].torque_over_ms = 0U;
        motor_states[motor_index].torque_hard_over_ms = 0U;
      }
    }
  }
  else if (motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP)
  {
    uint32_t damp_elapsed = now - motor_usb_torque_trip_tick;
    if (damp_elapsed >= MOTOR_TORQUE_DAMP_MIN_MS)
    {
      int all_still = 1;
      for (uint8_t motor_index = 0U; motor_index < MOTOR_COUNT; motor_index++)
      {
        const MotorState_t *motor = &motor_states[motor_index];
        if (motor->feedback_seen != 0U &&
            (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
            fabsf(motor->feedback_velocity_rad_s) >= MOTOR_TORQUE_STILL_VEL_RAD_S)
        {
          all_still = 0;
          break;
        }
      }
      if (all_still)
      {
        motor_usb_torque_still_ms += elapsed_ms;
      }
      else
      {
        motor_usb_torque_still_ms = 0U;
      }
    }
    if (motor_usb_torque_still_ms >= MOTOR_TORQUE_STILL_HOLD_MS ||
        damp_elapsed >= MOTOR_TORQUE_DAMP_MAX_MS)
    {
      motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_LATCHED;
    }
  }
#endif

  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++)
  {
#if !DOGH7_ECHO_DEMO
    /* Preserve the zero command's TX result on its bus until the USB service reads it. */
    if (motor_usb_zero.tx_buffer != 0U && motor_usb_zero.axis_number != 0U &&
        motor_states[motor_usb_zero.axis_number - 1U].bus == bus)
    {
      continue;
    }
#endif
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

    for (uint8_t motor_index = 0U;
         motor_index < MOTOR_COUNT;
         motor_index++)
    {
      MotorState_t *motor = &motor_states[motor_index];
      if (motor->bus != bus) continue;
      /* Motor ID 从 1 开始，因此 ID=n 对应广播帧中的第 n 个 8 字节槽位。 */
      uint32_t slot_offset = ((uint32_t)motor->id - 1U) * 8U;

#if !DOGH7_ECHO_DEMO && !DOGH7_MOTOR1_CALIBRATION
      if (motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_FADE_DAMP)
      {
        uint32_t damp_elapsed = now - motor_usb_torque_trip_tick;
        uint32_t fade_ms;
        if (motor_usb_torque_hard_trip != 0U)
        {
          fade_ms = (motor->torque_trip_overloaded != 0U)
                      ? MOTOR_TORQUE_HARD_TRIP_FADE_MS
                      : MOTOR_TORQUE_HARD_FADE_MS;
        }
        else
        {
          fade_ms = (motor->torque_trip_overloaded != 0U)
                      ? MOTOR_TORQUE_TRIP_AXIS_FADE_MS
                      : MOTOR_TORQUE_KP_FADE_MS;
        }
        float kp_scale = 0.0f;
        if (fade_ms > 0U && damp_elapsed < fade_ms)
        {
          float u = (float)damp_elapsed / (float)fade_ms;
          kp_scale = 1.0f - u * u * (3.0f - 2.0f * u);
        }
        float kd_blend = 1.0f - kp_scale;
        float kp_eff = motor->mit_kp * kp_scale;
        float kd_eff = motor->mit_kd * kp_scale + motor->damp_kd * kd_blend;
        if (damp_elapsed > (MOTOR_TORQUE_DAMP_MAX_MS - MOTOR_TORQUE_KD_TAIL_FADE_MS))
        {
          float tail_u = (float)(damp_elapsed - (MOTOR_TORQUE_DAMP_MAX_MS - MOTOR_TORQUE_KD_TAIL_FADE_MS)) /
                         (float)MOTOR_TORQUE_KD_TAIL_FADE_MS;
          if (tail_u > 1.0f) tail_u = 1.0f;
          kd_eff *= (1.0f - tail_u * tail_u * (3.0f - 2.0f * tail_u));
        }
        float hold_pos = motor->torque_hold_position_rad +
                         (motor->torque_hold_start_rad - motor->torque_hold_position_rad) * kp_scale;
        Motorevo_PackMit(hold_pos,
                         0.0f,
                         kp_eff,
                         kd_eff,
                         MOTOR_MIT_TORQUE,
                         motor,
                         &broadcast_data[slot_offset]);
        continue;
      }
#endif
#if !DOGH7_ECHO_DEMO
      if (motor_usb_control_started == 0U || motor->control_output_suspended) continue;
#endif
#if DOGH7_MOTOR1_CALIBRATION
      if (MotorHoming_Active(&motor1_home))
      {
        Motorevo_RunHoming(now, position_dt, &broadcast_data[slot_offset]);
        continue;
      }
#endif
#if !DOGH7_ECHO_DEMO
      if (motor->raw_velocity_mode != 0U)
      {
        /* 单电机原生速度模式：不受软件角度限位约束，直接按电机侧正/反转推进。 */
        float vel = Motorevo_Clamp(motor->raw_motor_velocity_rad_s,
                                   -MOTOR_VELOCITY_LIMIT_RAD_S,
                                   MOTOR_VELOCITY_LIMIT_RAD_S);
        float next_pos = Motorevo_Clamp(motor->raw_motor_position_rad + vel * position_dt,
                                        motor->range->theta_min,
                                        motor->range->theta_max);
        float effective_vel = (next_pos != motor->raw_motor_position_rad) ? vel : 0.0f;
        motor->raw_motor_position_rad = next_pos;
        Motorevo_PackRawMit(motor->raw_motor_position_rad,
                            effective_vel,
                            motor->mit_kp,
                            motor->mit_kd,
                            MOTOR_MIT_TORQUE,
                            motor->range,
                            &broadcast_data[slot_offset]);
        continue;
      }
      if (motor->feedback_seen != 0U &&
          (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
          Motorevo_PositionOutsideLimits(motor))
      {
        motor->control_output_suspended = 1U;
        motor->command_velocity_rad_s = 0.0f;
        continue;
      }
#endif
      Motorevo_RunMotorControl(motor,
                               now,
                               position_dt,
                               &broadcast_data[slot_offset]);
    }

    /* 每条总线各自用一帧 64 字节广播更新其 6 台电机，只占用一个 TX FIFO 元素。 */
    tx_status = Motorevo_SendFrame(bus,
                                   MOTOR_BROADCAST_ID,
                                   FDCAN_DLC_BYTES_64,
                                   broadcast_data);

    if (tx_status == HAL_OK)
    {
      for (uint8_t motor_index = 0U;
           motor_index < MOTOR_COUNT;
           motor_index++)
      {
        if (motor_states[motor_index].bus == bus)
        {
          motor_states[motor_index].control_tx_count++;
        }
      }
      continue;
    }

    if (tx_status == HAL_BUSY)
    {
      motor_control_tx_busy_count++;
    }

    uint32_t can_error = HAL_FDCAN_GetError(Motorevo_BusHandle(bus));
    for (uint8_t motor_index = 0U;
         motor_index < MOTOR_COUNT;
         motor_index++)
    {
      if (motor_states[motor_index].bus == bus)
      {
        motor_states[motor_index].can_tx_error_count++;
        motor_states[motor_index].last_can_error = can_error;
      }
    }
  }

#if !DOGH7_ECHO_DEMO && !DOGH7_MOTOR1_CALIBRATION
  /* 在 5 ms 控制周期末尾按 100 Hz 自动记录 12 轴目标角、实际反馈角与电机扭矩，供 PD 调参对比。 */
  {
    uint8_t log_active = (motor_usb_control_started != 0U &&
                          motor_usb_motion_active != 0U &&
                          motor_usb_torque_protect_state == MOTOR_TORQUE_PROTECT_NONE) ? 1U : 0U;
    float log_target_deg[MOTION_LOG_AXIS_COUNT];
    float log_actual_deg[MOTION_LOG_AXIS_COUNT];
    float log_torque_nm[MOTION_LOG_AXIS_COUNT];
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      if (motor_states[i].feedback_seen == 0U) log_active = 0U;
      log_target_deg[i] = motor_states[i].command_position_rad * MOTOR_RAD_TO_DEG;
      log_actual_deg[i] = motor_states[i].feedback_position_rad * MOTOR_RAD_TO_DEG;
      log_torque_nm[i] = motor_states[i].feedback_torque_nm;
    }
    MotionLog_Step(&motor_motion_log, now, log_active,
                   log_target_deg, log_actual_deg, log_torque_nm);
  }
#endif
}

static void Motorevo_ServiceFdcan(uint32_t now)
{
  for (uint8_t bus = 0U; bus < MOTOR_CAN_BUS_COUNT; bus++)
  {
    FDCAN_ProtocolStatusTypeDef protocol_status;

    if ((int32_t)(now - motor_next_fdcan_restart_tick[bus]) < 0)
    {
      continue;
    }

    /* 仅 Bus-Off 才重启该路外设；普通发送繁忙不应打断 5 ms 控制节拍。 */
    if ((HAL_FDCAN_GetProtocolStatus(Motorevo_BusHandle(bus), &protocol_status) != HAL_OK) ||
        (protocol_status.BusOff == 0U))
    {
      continue;
    }

    motor_next_fdcan_restart_tick[bus] = now + MOTOR_BUS_OFF_RETRY_MS;
    motor_fdcan_bus_off_count++;

    if (Motorevo_RestartFdcanBus(bus) != HAL_OK)
    {
      motor_fdcan_restart_error_count++;
    }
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
#if !DOGH7_ECHO_DEMO
    if (motor_usb_zero.axis_number == motor_index + 1U) continue;
    if (motor_usb_zero.tx_buffer != 0U && motor_usb_zero.axis_number != 0U &&
        motor_states[motor_usb_zero.axis_number - 1U].bus == motor->bus)
    {
      continue;
    }
#endif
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
        if (Motorevo_Enable(motor->bus, motor->id) == HAL_OK)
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
    if (Motorevo_ClearFault(motor->bus, motor->id) == HAL_OK)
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
        (motor_states[i].feedback_status & MOTOR_FAULT_STATUS_MASK) != 0U
#if DOGH7_MOTOR1_CALIBRATION
        || (motor_states[i].feedback_status & 1U) == 0U
#endif
       ) return 0;
  return 1;
}

static void Motorevo_HoldPosition(uint32_t now)
{
#if DOGH7_MOTOR1_CALIBRATION
  if (MotorHoming_Active(&motor1_home) || motor1_home.state == HOME_DONE)
  {
    if (MotorHoming_Active(&motor1_home))
      MotorHoming_Cancel(&motor1_home, HOME_CANCELLED);
    /* A search can be below the old zero: never clamp it back into the stop. */
    motor_usb_control_started = motor_usb_motion_active = 0U;
    motor_states[0].velocity_command_rad_s = motor_states[0].command_velocity_rad_s = 0;
    motor_states[0].zero_stationary = 0U;
    motor1_stationary = 0U;
    return;
  }
#endif

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    MotorState_t *motor = &motor_states[i];
    float hold = motor->command_position_rad;
    if (motor->feedback_seen != 0U &&
        (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS)
    {
      hold = motor->feedback_position_rad;
      if (Motorevo_PositionOutsideLimits(motor))
        motor->control_output_suspended = 1U;
    }
    if (!motor->control_output_suspended)
      hold = Motorevo_Clamp(hold,
                            motor->position_min_deg * MOTOR_DEG_TO_RAD - MOTOR_POSITION_MARGIN_RAD,
                            motor->position_max_deg * MOTOR_DEG_TO_RAD + MOTOR_POSITION_MARGIN_RAD);
    motor->velocity_mode = 0U;
    motor->position_speed_mode = 0U;
    motor->raw_velocity_mode = 0U;
    motor->velocity_command_rad_s = 0.0f;
    motor->raw_motor_velocity_rad_s = 0.0f;
    motor->target_position_rad = motor->command_position_rad = hold;
    motor->target_position_deg = hold * MOTOR_RAD_TO_DEG;
    Motorevo_ResetPositionReference(motor);
    motor->zero_stationary = 0U;
  }
  motor_usb_motion_active = 0U;
#if !DOGH7_MOTOR1_CALIBRATION
  MotionLog_Freeze(&motor_motion_log);
  motor_motion_log_tx.mode = MOTION_LOG_TX_NONE;
#endif
#if DOGH7_MOTOR1_CALIBRATION
  motor1_stationary = 0U;
#endif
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

#if !DOGH7_IMU_ONLY_LOG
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
#endif

#if DOGH7_MOTOR1_CALIBRATION
static void Motorevo_ReportHomingStatus(void)
{
#if DOGH7_VL53L0X_ONLY_LOG
  return;
#endif
  if (!UsbMotor_Connected()) return;
  char home_status[256], detail[192] = "";
  if (motor1_home.error == HOME_CONFIG)
  {
    const MotorHomingConfig *config = &motor1_home.config;
    if (isfinite(config->contact_nm) && isfinite(config->speed_rad_s) &&
        isfinite(config->travel_rad) && isfinite(config->abort_nm))
    {
      char threshold[24], speed[24], travel[24], abort[24];
      Motorevo_FormatFeedbackValue(threshold,sizeof(threshold),config->contact_nm,3U);
      Motorevo_FormatFeedbackValue(speed,sizeof(speed),config->speed_rad_s,3U);
      Motorevo_FormatFeedbackValue(travel,sizeof(travel),config->travel_rad*MOTOR_RAD_TO_DEG,2U);
      Motorevo_FormatFeedbackValue(abort,sizeof(abort),config->abort_nm,3U);
      (void)snprintf(detail,sizeof(detail)," | T=%s V=%s D=%s M=%s | V_allowed=0.005..0.300 rad/s | D_allowed=(5,90] deg",
                     threshold,speed,travel,abort);
    }
  }
  else if (motor1_home.error == HOME_TIMEOUT)
  {
    const MotorState_t *motor = &motor_states[0];
    char speed[24], torque[24];
    Motorevo_FormatFeedbackValue(speed,sizeof(speed),motor->feedback_velocity_rad_s,3U);
    Motorevo_FormatFeedbackValue(torque,sizeof(torque),motor->feedback_torque_nm,3U);
    (void)snprintf(detail,sizeof(detail)," | phase=%s | speed=%s rad/s | torque_motor=%s Nm",
                   MotorHoming_StateName(motor1_home.failed_state),speed,torque);
  }
  else if (motor1_home.error == HOME_OVER_TORQUE)
  {
    char torque[24];
    Motorevo_FormatFeedbackValue(torque, sizeof(torque), motor1_home.abort_torque_nm, 3U);
    (void)snprintf(detail, sizeof(detail), " | trip_torque_motor=%s Nm | phase=%s",
                   torque, MotorHoming_StateName(motor1_home.failed_state));
  }
  else if (motor1_home.state == HOME_DONE)
  {
    char contact[24], torque[24];
    Motorevo_FormatFeedbackValue(contact,sizeof(contact),motor1_home.contact_rad*MOTOR_RAD_TO_DEG,2U);
    Motorevo_FormatFeedbackValue(torque,sizeof(torque),motor1_home.contact_torque_nm,3U);
    (void)snprintf(detail,sizeof(detail)," | contact=%s deg | contact_torque_motor=%s Nm",contact,torque);
  }
  int home_length = snprintf(home_status, sizeof(home_status), "HOME A %s | reason=%s%s\r\n",
                             MotorHoming_StateName(motor1_home.state),
                             MotorHoming_ErrorName(motor1_home.error), detail);
  if (home_length > 0 && (size_t)home_length < sizeof(home_status))
    (void)UsbMotor_Send(home_status, (uint32_t)home_length);
}
#endif

static void Motorevo_ReportFeedback(uint32_t now)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)now;
  return;
#endif
  if (!UsbMotor_Connected()) return;
#if DOGH7_MOTOR1_CALIBRATION
  (void)UsbMotor_Send("MODE MOTOR1_CALIBRATION\r\n", 25U);
  char gear[24], calibration[160];
  Motorevo_FormatFeedbackValue(gear,sizeof(gear),motor_states[0].gear_ratio,3U);
  int calibration_length=snprintf(calibration,sizeof(calibration),
                                  "CAL A gear=%s | auto_zero=OFF | home_v_max=0.300 rad/s | logic=STOP_ON_CONTACT | home_arm_deg=5.00 | done=NEUTRAL\r\n",gear);
  if (calibration_length>0 && (size_t)calibration_length<sizeof(calibration))
    (void)UsbMotor_Send(calibration,(uint32_t)calibration_length);
  Motorevo_ReportHomingStatus();

#endif
  /* 12 路反馈 + IMU 缓冲区放在静态区，避免超出 4 KiB 主栈空间。 */
  static char message[384U * (MOTOR_COUNT + 1U)];
  size_t used = 0U;
#if !DOGH7_IMU_ONLY_LOG
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    const MotorState_t *motor = &motor_states[i];
    uint32_t age = now - motor->last_feedback_tick;
    int n;
    if (motor->feedback_seen == 0U)
      n = snprintf(message + used, sizeof(message) - used,
                    "[%lu ms] %c(id=%u) NO_DATA\r\n",
                    (unsigned long)now, motor->axis_label, (unsigned)motor->display_id);
    else if (age > MOTOR_FEEDBACK_FRESH_MS)
      n = snprintf(message + used, sizeof(message) - used,
                    "[%lu ms] %c(id=%u) STALE | age=%lu ms\r\n",
                    (unsigned long)now, motor->axis_label, (unsigned)motor->display_id, (unsigned long)age);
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
                    (unsigned long)now, motor->axis_label, (unsigned)motor->display_id, angle, speed, torque,
                    (int)motor->feedback_temperature_c, (status & 1U) != 0U ? "ON" : "OFF",
                    (unsigned)status, faults, (unsigned long)age);
    }
    if (n < 0 || (size_t)n >= sizeof(message) - used) return;
    used += (size_t)n;
  }
#endif
#if (DOGH7_IMU_ENABLE_LOG || DOGH7_IMU_ONLY_LOG) && !DOGH7_MOTOR1_CALIBRATION && !defined(DOGH7_HOST_TEST)
  {
    const WtImuData *imu = WtImu_GetData();
    int imu_seen_angle = (imu->valid_mask & WT_IMU_VALID_ANGLE) != 0U;
    int imu_seen_gyro = (imu->valid_mask & WT_IMU_VALID_GYRO) != 0U;
    int imu_seen_accel = (imu->valid_mask & WT_IMU_VALID_ACCEL) != 0U;
    uint32_t age_angle = imu_seen_angle ? (uint32_t)(now - imu->received_at[2]) : UINT32_MAX;
    uint32_t age_gyro = imu_seen_gyro ? (uint32_t)(now - imu->received_at[1]) : UINT32_MAX;
    uint32_t age_accel = imu_seen_accel ? (uint32_t)(now - imu->received_at[0]) : UINT32_MAX;
    int fresh_angle = imu_seen_angle && (age_angle <= WT_IMU_FRESH_MS);
    int fresh_gyro = imu_seen_gyro && (age_gyro <= WT_IMU_FRESH_MS);
    int fresh_accel = imu_seen_accel && (age_accel <= WT_IMU_FRESH_MS);
    int n;
    if (!imu_seen_angle && !imu_seen_gyro && !imu_seen_accel)
    {
      WtImuDiagnostics diag = WtImu_GetDiagnostics();
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] IMU NO_DATA | rx=%lu | err=%lu | csum=%lu\r\n",
                   (unsigned long)now, (unsigned long)diag.rx_bytes,
                   (unsigned long)diag.uart_errors, (unsigned long)diag.checksum_errors);
    }
    else if (!fresh_angle && !fresh_gyro && !fresh_accel)
    {
      WtImuDiagnostics diag = WtImu_GetDiagnostics();
      uint32_t stale_age = age_angle < age_gyro ? age_angle : age_gyro;
      if (age_accel < stale_age) stale_age = age_accel;
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] IMU STALE | age=%lu ms | rx=%lu | err=%lu | csum=%lu\r\n",
                   (unsigned long)now, (unsigned long)stale_age,
                   (unsigned long)diag.rx_bytes, (unsigned long)diag.uart_errors,
                   (unsigned long)diag.checksum_errors);
    }
    else
    {
      char roll[24] = "---", pitch[24] = "---", yaw[24] = "---";
      char gx[24] = "---", gy[24] = "---", gz[24] = "---";
      char ax[24] = "---", ay[24] = "---", az[24] = "---";
      uint32_t imu_age = 0U;
      if (fresh_angle)
      {
        Motorevo_FormatFeedbackValue(roll, sizeof(roll), imu->angle_deg[0], 2U);
        Motorevo_FormatFeedbackValue(pitch, sizeof(pitch), imu->angle_deg[1], 2U);
        Motorevo_FormatFeedbackValue(yaw, sizeof(yaw), imu->angle_deg[2], 2U);
        if (age_angle > imu_age) imu_age = age_angle;
      }
      if (fresh_gyro)
      {
        Motorevo_FormatFeedbackValue(gx, sizeof(gx), imu->gyro_rad_s[0], 3U);
        Motorevo_FormatFeedbackValue(gy, sizeof(gy), imu->gyro_rad_s[1], 3U);
        Motorevo_FormatFeedbackValue(gz, sizeof(gz), imu->gyro_rad_s[2], 3U);
        if (age_gyro > imu_age) imu_age = age_gyro;
      }
      if (fresh_accel)
      {
        Motorevo_FormatFeedbackValue(ax, sizeof(ax), imu->accel_g[0], 3U);
        Motorevo_FormatFeedbackValue(ay, sizeof(ay), imu->accel_g[1], 3U);
        Motorevo_FormatFeedbackValue(az, sizeof(az), imu->accel_g[2], 3U);
        if (age_accel > imu_age) imu_age = age_accel;
      }
      n = snprintf(message + used, sizeof(message) - used,
                   "[%lu ms] IMU roll=%s deg | pitch=%s deg | yaw=%s deg"
                   " | gyro_x=%s rad/s | gyro_y=%s rad/s | gyro_z=%s rad/s | age=%lu ms"
                   " | accel_x=%s g | accel_y=%s g | accel_z=%s g\r\n",
                   (unsigned long)now, roll, pitch, yaw, gx, gy, gz, (unsigned long)imu_age, ax, ay, az);
    }
    if (n < 0 || (size_t)n >= sizeof(message) - used) return;
    used += (size_t)n;
  }
#endif
  /* All axes + IMU share one timestamp; enqueue the complete report atomically, never wait for USB. */
  (void)UsbMotor_Send(message, (uint32_t)used);
}

#if DOGH7_MOTOR1_CALIBRATION
static void Motorevo_ReportTorque(uint32_t now)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)now;
  return;
#endif
  const MotorState_t *motor = &motor_states[0];
  if (!motor_usb_motion_active || !Motorevo_HasFreshFeedback(now) ||
      motor->feedback_sequence == motor1_torque_log_sequence ||
      (motor->command_velocity_rad_s == 0.0f &&
       fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S)) return;

  char angle[24], speed[24], torque[24], peak[24], command_speed[24], reference[24], message[320];
  Motorevo_FormatFeedbackValue(angle, sizeof(angle), motor->feedback_position_rad * MOTOR_RAD_TO_DEG, 2U);
  Motorevo_FormatFeedbackValue(speed, sizeof(speed), motor->feedback_velocity_rad_s, 3U);
  Motorevo_FormatFeedbackValue(torque, sizeof(torque), motor->feedback_torque_nm, 3U);
  Motorevo_FormatFeedbackValue(peak, sizeof(peak), motor1_torque_peak_nm, 3U);
  Motorevo_FormatFeedbackValue(command_speed, sizeof(command_speed), motor->command_velocity_rad_s, 3U);
  Motorevo_FormatFeedbackValue(reference, sizeof(reference), motor->command_position_rad * MOTOR_RAD_TO_DEG, 2U);
  int n = snprintf(message, sizeof(message),
                   "[%lu ms] TORQUE A angle=%s deg | speed=%s rad/s | torque_motor=%s Nm | peak_abs=%s Nm"
                   " | cmd_v=%s rad/s | ref=%s deg | gap_max=%lu ms | late=%lu | tx_busy=%lu\r\n",
                   (unsigned long)now, angle, speed, torque, peak, command_speed, reference,
                   (unsigned long)motor1_control_max_gap_ms,
                   (unsigned long)motor_control_deadline_miss_count,
                   (unsigned long)motor_control_tx_busy_count);
  if (n > 0 && (size_t)n < sizeof(message) && UsbMotor_Send(message, (uint32_t)n))
    motor1_torque_log_sequence = motor->feedback_sequence;
}
#endif

static void Motorevo_ReportCommandFeedback(uint32_t now)
{
#if DOGH7_MOTOR1_CALIBRATION && MOTOR1_CALIBRATION_DEBUG_ONLY
  (void)now;
  Motorevo_ReportHomingStatus();
#else
  Motorevo_ReportFeedback(now);
#endif
}

static void Motorevo_UsbError(const char *message)
{
#if DOGH7_VL53L0X_ONLY_LOG
  (void)message;
  return;
#endif
  (void)UsbMotor_Send(message, (uint32_t)strlen(message));
}

#if !DOGH7_MOTOR1_CALIBRATION
static void Motorevo_FormatCenti(char *text, size_t capacity, int32_t centi)
{
  unsigned long mag = (unsigned long)(centi < 0 ? -centi : centi);
  (void)snprintf(text, capacity, "%c%lu.%02lu",
                 centi < 0 ? '-' : '+', mag / 100UL, mag % 100UL);
}

static void Motorevo_StartMotionLogTx(uint8_t mode, uint8_t axis)
{
  MotionLogSample_t first;
  motor_motion_log_tx.mode = mode;
  motor_motion_log_tx.axis = axis;
  motor_motion_log_tx.step = 0U;
  motor_motion_log_tx.first_tick_ms =
      MotionLog_GetSample(&motor_motion_log, 0U, &first) ? first.tick_ms : motor_motion_log.start_tick_ms;
}

static void Motorevo_ServiceMotionLogTx(void)
{
  while (motor_motion_log_tx.mode != MOTION_LOG_TX_NONE)
  {
    char line[320];
    int len = 0;
    uint8_t done = 0U;

    if (motor_motion_log_tx.mode == MOTION_LOG_TX_SUMMARY)
    {
      if (motor_motion_log.count == 0U)
      {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG END\r\n");
        done = 1U;
      }
      else if (motor_motion_log_tx.step == 0U)
      {
        char kp_k[16], kd_k[16], kp_h[16], kd_h[16];
        Motorevo_FormatFeedbackValue(kp_k, sizeof(kp_k), motor_states[0].mit_kp, 2U);
        Motorevo_FormatFeedbackValue(kd_k, sizeof(kd_k), motor_states[0].mit_kd, 2U);
        Motorevo_FormatFeedbackValue(kp_h, sizeof(kp_h), motor_states[1].mit_kp, 2U);
        Motorevo_FormatFeedbackValue(kd_h, sizeof(kd_h), motor_states[1].mit_kd, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG SUMMARY id=%lu samples=%u total=%lu duration=%lu ms state=%s"
                       " | kp_knee=%s kd_knee=%s kp_hip=%s kd_hip=%s\r\n",
                       (unsigned long)motor_motion_log.session_id,
                       (unsigned)motor_motion_log.count,
                       (unsigned long)motor_motion_log.total_samples,
                       (unsigned long)MotionLog_DurationMs(&motor_motion_log),
                       motor_motion_log.recording ? "RECORDING" : "FROZEN",
                       kp_k, kd_k, kp_h, kd_h);
      }
      else if (motor_motion_log_tx.step <= MOTOR_COUNT)
      {
        uint8_t idx = (uint8_t)(motor_motion_log_tx.step - 1U);
        const MotorState_t *m = &motor_states[idx];
        const MotionLogAxisStats_t *st = &motor_motion_log.stats[idx];
        float denom = motor_motion_log.total_samples > 0U ? (float)motor_motion_log.total_samples : 1.0f;
        float mae = st->sum_abs_err_deg / denom;
        float rmse = sqrtf(st->sum_sq_err_deg2 / denom);
        char s_mae[16], s_rmse[16], s_pos[16], s_neg[16], s_wt[16], s_wa[16], s_wtq[16], s_mtq[16];
        Motorevo_FormatFeedbackValue(s_mae, sizeof(s_mae), mae, 2U);
        Motorevo_FormatFeedbackValue(s_rmse, sizeof(s_rmse), rmse, 2U);
        Motorevo_FormatFeedbackValue(s_pos, sizeof(s_pos), st->max_pos_err_deg, 2U);
        Motorevo_FormatFeedbackValue(s_neg, sizeof(s_neg), st->min_neg_err_deg, 2U);
        Motorevo_FormatFeedbackValue(s_wt, sizeof(s_wt), st->worst_target_deg, 2U);
        Motorevo_FormatFeedbackValue(s_wa, sizeof(s_wa), st->worst_actual_deg, 2U);
        Motorevo_FormatFeedbackValue(s_wtq, sizeof(s_wtq), st->worst_torque_nm, 2U);
        Motorevo_FormatFeedbackValue(s_mtq, sizeof(s_mtq), st->max_abs_torque_nm, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG %c(id=%u) mae=%s deg | rmse=%s deg | err=%s/%s deg"
                       " (worst@%lums: tgt=%s act=%s tq=%sNm) | max_tq=%s Nm\r\n",
                       m->axis_label, (unsigned)m->display_id,
                       s_mae, s_rmse, s_pos, s_neg,
                       (unsigned long)st->worst_rel_ms, s_wt, s_wa, s_wtq, s_mtq);
      }
      else
      {
        len = snprintf(line, sizeof(line), "LOG END\r\n");
        done = 1U;
      }
    }
    else if (motor_motion_log_tx.mode == MOTION_LOG_TX_DUMP_AXIS)
    {
      uint8_t ax = motor_motion_log_tx.axis;
      if (motor_motion_log.count == 0U || ax >= MOTOR_COUNT)
      {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG DUMP END\r\n");
        done = 1U;
      }
      else if (motor_motion_log_tx.step == 0U)
      {
        char s_kp[16], s_kd[16];
        Motorevo_FormatFeedbackValue(s_kp, sizeof(s_kp), motor_states[ax].mit_kp, 2U);
        Motorevo_FormatFeedbackValue(s_kd, sizeof(s_kd), motor_states[ax].mit_kd, 2U);
        len = snprintf(line, sizeof(line),
                       "LOG DUMP id=%lu axis=%c(id=%u) samples=%u kp=%s kd=%s\r\n"
                       "t_ms,target_deg,actual_deg,error_deg,torque_nm\r\n",
                       (unsigned long)motor_motion_log.session_id,
                       motor_states[ax].axis_label, (unsigned)motor_states[ax].display_id,
                       (unsigned)motor_motion_log.count, s_kp, s_kd);
      }
      else if (motor_motion_log_tx.step <= motor_motion_log.count)
      {
        MotionLogSample_t sample;
        if (!MotionLog_GetSample(&motor_motion_log, (uint16_t)(motor_motion_log_tx.step - 1U), &sample))
        {
          len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
          done = 1U;
        }
        else
        {
          int32_t err_cdeg = (int32_t)sample.target_cdeg[ax] - (int32_t)sample.actual_cdeg[ax];
          char s_tgt[16], s_act[16], s_err[16], s_tq[16];
          Motorevo_FormatCenti(s_tgt, sizeof(s_tgt), sample.target_cdeg[ax]);
          Motorevo_FormatCenti(s_act, sizeof(s_act), sample.actual_cdeg[ax]);
          Motorevo_FormatCenti(s_err, sizeof(s_err), err_cdeg);
          Motorevo_FormatCenti(s_tq, sizeof(s_tq), sample.torque_mnm[ax]);
          len = snprintf(line, sizeof(line), "%lu,%s,%s,%s,%s\r\n",
                         (unsigned long)(sample.tick_ms - motor_motion_log_tx.first_tick_ms),
                         s_tgt, s_act, s_err, s_tq);
        }
      }
      else
      {
        len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
        done = 1U;
      }
    }
    else /* MOTION_LOG_TX_DUMP_ALL */
    {
      if (motor_motion_log.count == 0U)
      {
        len = snprintf(line, sizeof(line), "LOG EMPTY\r\nLOG DUMP END\r\n");
        done = 1U;
      }
      else if (motor_motion_log_tx.step == 0U)
      {
        len = snprintf(line, sizeof(line),
                       "LOG DUMP id=%lu axis=ALL samples=%u\r\n"
                       "t_ms,tgt_A,act_A,tgt_B,act_B,tgt_C,act_C,tgt_D,act_D,tgt_E,act_E,tgt_F,act_F,"
                       "tgt_a,act_a,tgt_b,act_b,tgt_c,act_c,tgt_d,act_d,tgt_e,act_e,tgt_f,act_f\r\n",
                       (unsigned long)motor_motion_log.session_id,
                       (unsigned)motor_motion_log.count);
      }
      else if (motor_motion_log_tx.step <= motor_motion_log.count)
      {
        MotionLogSample_t sample;
        if (!MotionLog_GetSample(&motor_motion_log, (uint16_t)(motor_motion_log_tx.step - 1U), &sample))
        {
          len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
          done = 1U;
        }
        else
        {
          size_t used = 0U;
          int n = snprintf(line, sizeof(line), "%lu",
                           (unsigned long)(sample.tick_ms - motor_motion_log_tx.first_tick_ms));
          if (n > 0 && (size_t)n < sizeof(line)) used = (size_t)n;
          for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
          {
            char s_tgt[16], s_act[16];
            Motorevo_FormatCenti(s_tgt, sizeof(s_tgt), sample.target_cdeg[i]);
            Motorevo_FormatCenti(s_act, sizeof(s_act), sample.actual_cdeg[i]);
            n = snprintf(line + used, sizeof(line) - used, ",%s,%s", s_tgt, s_act);
            if (n > 0 && (size_t)n < sizeof(line) - used) used += (size_t)n;
          }
          n = snprintf(line + used, sizeof(line) - used, "\r\n");
          if (n > 0 && (size_t)n < sizeof(line) - used) used += (size_t)n;
          len = (int)used;
        }
      }
      else
      {
        len = snprintf(line, sizeof(line), "LOG DUMP END\r\n");
        done = 1U;
      }
    }

    if (len <= 0 || (size_t)len >= sizeof(line))
    {
      motor_motion_log_tx.mode = MOTION_LOG_TX_NONE;
      return;
    }
    if (!UsbMotor_Send(line, (uint32_t)len))
    {
      /* TX 环形缓冲满，等下个主循环继续发送，绝不阻塞 5 ms 控制周期。 */
      return;
    }
    if (done != 0U)
    {
      motor_motion_log_tx.mode = MOTION_LOG_TX_NONE;
      return;
    }
    motor_motion_log_tx.step++;
  }
}
#endif

/* Callers have already checked that the feedback is current. */
static int Motorevo_CheckMotionPositionLimits(void)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (Motorevo_PositionOutsideLimits(&motor_states[i]))
    {
      char error[] = "ERR POS_LIMIT A\r\n";
      error[14] = motor_states[i].axis_label;
      Motorevo_UsbError(error);
      return 0;
    }
  }
  return 1;
}

static int Motorevo_CheckActiveMotionPositionLimits(void)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (motor_states[i].control_output_suspended != 0U ||
        motor_states[i].raw_velocity_mode != 0U) continue;
    if (Motorevo_PositionOutsideLimits(&motor_states[i]))
    {
      char error[] = "ERR POS_LIMIT A\r\n";
      error[14] = motor_states[i].axis_label;
      Motorevo_UsbError(error);
      return 0;
    }
  }
  return 1;
}

#if DOGH7_MOTOR1_CALIBRATION
static void Motorevo_ReportCalibrationCanStatus(void)
{
#if DOGH7_VL53L0X_ONLY_LOG
  return;
#endif
  FDCAN_ProtocolStatusTypeDef protocol;
  FDCAN_ErrorCountersTypeDef errors;
  char message[160];
  int n;

  if (motor_usb_ready == 0U && motor1_startup_failure_stage != NULL)
  {
    static const char *const status_names[] = {"OK", "ERROR", "BUSY", "TIMEOUT"};
    protocol = motor1_startup_protocol;
    errors = motor1_startup_errors;
    n = snprintf(message, sizeof(message),
                 "CAN A STARTUP stage=%s last_failure=%s result=%s",
                 motor_startup_stage, motor1_startup_failure_stage,
                 status_names[motor1_startup_failure_status]);
  }
  else
  {
    (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &protocol);
    (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &errors);
    n = motor_usb_ready != 0U
      ? snprintf(message, sizeof(message), "CAN A READY")
      : snprintf(message, sizeof(message), "CAN A STARTUP stage=%s", motor_startup_stage);
  }
  if (n < 0 || (size_t)n >= sizeof(message)) return;
  int tail = snprintf(message + n, sizeof(message) - (size_t)n,
                      " | TEC=%lu REC=%lu BO=%lu LEC=%lu DLEC=%lu\r\n",
                      (unsigned long)errors.TxErrorCnt, (unsigned long)errors.RxErrorCnt,
                      (unsigned long)protocol.BusOff, (unsigned long)protocol.LastErrorCode,
                      (unsigned long)protocol.DataLastErrorCode);
  if (tail > 0 && (size_t)tail < sizeof(message) - (size_t)n)
    (void)UsbMotor_Send(message, (uint32_t)(n + tail));
}

static MotorHomingSample Motorevo_HomingSample(uint32_t now)
{
  const MotorState_t *m = &motor_states[0];
  return (MotorHomingSample){m->feedback_position_rad, m->feedback_velocity_rad_s,
                            m->feedback_torque_nm, m->feedback_sequence,
                            m->last_feedback_tick, (uint8_t)Motorevo_HasFreshFeedback(now)};
}

static void Motorevo_StopHomingOutput(void)
{
  motor_usb_control_started = motor_usb_motion_active = 0U;
  motor_states[0].velocity_command_rad_s = motor_states[0].command_velocity_rad_s = 0;
  motor_states[0].zero_stationary = 0U;
  motor1_stationary = 0U;
}

static int Motorevo_CommitSoftwareZero(float relative_zero)
{
  MotorState_t *motor = &motor_states[0];
  float new_zero = motor->position_zero_rad + relative_zero;
  float scale = motor->gear_ratio * motor->direction;
  float lower_native = (new_zero + motor->position_min_deg * MOTOR_DEG_TO_RAD) * scale;
  float upper_native = (new_zero + motor->position_max_deg * MOTOR_DEG_TO_RAD) * scale;
  if (!isfinite(new_zero) || fminf(lower_native, upper_native) < motor->range->theta_min ||
      fmaxf(lower_native, upper_native) > motor->range->theta_max) return 0;
  motor->position_zero_rad = new_zero;
  motor1_home = (MotorHoming){0}; /* Only an explicit OAZ changes coordinates. */
  motor->feedback_position_rad -= relative_zero;
  motor->command_position_rad = motor->target_position_rad = 0;
  motor->target_position_deg = 0;
  motor->velocity_mode = 0U;
  motor->velocity_command_rad_s = 0;
  motor->control_output_suspended = 0U;
  Motorevo_ResetPositionReference(motor);
  motor_usb_control_started = 1U;
  motor_usb_motion_active = 0U;
  return 1;
}

static void Motorevo_StartHoming(const MotorCommand *command, uint32_t now)
{
  MotorState_t *motor = &motor_states[0];
  MotorHomingSample sample = Motorevo_HomingSample(now);
  if (sample.healthy && !Motorevo_CheckMotionPositionLimits()) return;
  MotorHomingConfig config = {command->home_contact_nm, command->home_abort_nm,
                              command->speeds_rad_s[0], command->home_travel_deg*MOTOR_DEG_TO_RAD};
  float scale = motor->gear_ratio * motor->direction;
  float lower = (sample.position_rad-config.travel_rad+motor->position_zero_rad)*scale;
  float upper = (sample.position_rad+motor->position_zero_rad)*scale;
  if (fminf(lower,upper) < motor->range->theta_min ||
      fmaxf(lower,upper) > motor->range->theta_max)
  { Motorevo_StopHomingOutput(); Motorevo_UsbError("ERR HOME RANGE\r\n"); return; }
  if (!MotorHoming_Start(&motor1_home, &config, &sample, now))
  {
    Motorevo_StopHomingOutput();
    char error[64];
    int n=snprintf(error,sizeof(error),"ERR HOME %s\r\n",MotorHoming_ErrorName(motor1_home.error));
    if (n>0 && (size_t)n<sizeof(error)) (void)UsbMotor_Send(error,(uint32_t)n);
    Motorevo_ReportCommandFeedback(now);
    return;
  }
  motor->command_position_rad = motor->target_position_rad = sample.position_rad;
  motor->target_position_deg = sample.position_rad*MOTOR_RAD_TO_DEG;
  motor->velocity_mode = 0U;
  motor->velocity_command_rad_s = motor->command_velocity_rad_s = 0;
  motor->zero_stationary = 0U;
  motor1_stationary = 0U;
  motor->control_output_suspended = 0U;
  motor1_torque_peak_nm = fabsf(sample.torque_nm);
  motor1_control_max_gap_ms = 0U;
  motor_usb_control_started = motor_usb_motion_active = 1U;
  Motorevo_UsbError("OK HOME A START\r\n");
  Motorevo_ReportCommandFeedback(now);
}



static void Motorevo_RunHoming(uint32_t now, float dt, uint8_t data[8])
{
  static const uint8_t neutral[8]={0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  MotorState_t *motor = &motor_states[0];
  MotorHomingSample sample = Motorevo_HomingSample(now);
  MotorHomingState previous_state = motor1_home.state;
  MotorHoming_Update(&motor1_home, &sample, now, dt);
  if (motor1_home.state != previous_state) Motorevo_ReportHomingStatus();
  if (motor1_home.state == HOME_DONE)
  {
    /* Completion withdraws motion/holding output and retains the result.
     * Subsequent feedback loss cannot turn a completed search into FAILED. */
    motor->command_position_rad = motor->target_position_rad = motor1_home.reference_rad;
    motor->target_position_deg = motor1_home.reference_rad*MOTOR_RAD_TO_DEG;
    motor->velocity_mode = 0U;
    Motorevo_StopHomingOutput();
    memcpy(data,neutral,8);
    if (previous_state != HOME_DONE)
      Motorevo_UsbError("OK HOME A DONE ZERO_UNCHANGED\r\n");
    return;
  }
  if (motor1_home.state == HOME_FAILED)
  {
    char error[64];
    int n=snprintf(error,sizeof(error),"ERR HOME %s\r\n",MotorHoming_ErrorName(motor1_home.error));
    if (n>0 && (size_t)n<sizeof(error)) (void)UsbMotor_Send(error,(uint32_t)n);
    Motorevo_StopHomingOutput();
    memcpy(data,neutral,8);
    return;
  }
  MotorState_t bounds = *motor;
  bounds.position_min_deg = motor1_home.floor_rad*MOTOR_RAD_TO_DEG;
  bounds.position_max_deg = motor1_home.start_rad*MOTOR_RAD_TO_DEG;
  motor->command_position_rad = motor->target_position_rad = motor1_home.reference_rad;
  motor->target_position_deg = motor1_home.reference_rad*MOTOR_RAD_TO_DEG;
  motor->command_velocity_rad_s = motor1_home.velocity_rad_s;
  /* Use the original VA MIT gains for search. */
  Motorevo_PackMit(motor1_home.reference_rad, motor1_home.velocity_rad_s,
                   MOTOR_MIT_KP, MOTOR_MIT_KD, MOTOR_MIT_TORQUE, &bounds, data);
}
#endif

static void Motorevo_StartDriveZero(uint8_t axis, uint32_t now)
{
  static const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
  if (axis >= MOTOR_COUNT)
  {
    Motorevo_UsbError("ERR ZERO_AXIS\r\n");
    return;
  }
  MotorState_t *motor = &motor_states[axis];
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(motor->bus);
  if (!motor->feedback_seen || (uint32_t)(now - motor->last_feedback_tick) > MOTOR_FEEDBACK_FRESH_MS ||
      (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) != 0U)
  {
    Motorevo_UsbError("ERR FEEDBACK\r\n");
    return;
  }
  if (motor_usb_motion_active || !motor->zero_stationary ||
      (uint32_t)(now - motor->zero_stationary_since) < MOTOR_ZERO_STATIONARY_MS)
  {
    Motorevo_UsbError("ERR ZERO_MOVING\r\n");
    return;
  }
  if (Motorevo_Send8(motor->bus, (uint16_t)(0x100U + motor->id), data) != HAL_OK)
  {
    Motorevo_UsbError("ERR ZERO_TX\r\n");
    return;
  }

  motor->control_output_suspended = 1U;
  motor_usb_zero.axis_number = axis + 1U;
  motor_usb_zero.tx_buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(hfdcan);
  motor_usb_zero.phase_tick = now;
  motor_usb_zero.abort_requested = 0U;
}

static void Motorevo_ServiceDriveZero(uint32_t now)
{
  if (motor_usb_zero.axis_number == 0U) return;

  uint8_t axis = motor_usb_zero.axis_number - 1U;
  MotorState_t *motor = &motor_states[axis];
  FDCAN_HandleTypeDef *hfdcan = Motorevo_BusHandle(motor->bus);
  uint32_t elapsed = now - motor_usb_zero.phase_tick;
  uint32_t buffer = motor_usb_zero.tx_buffer;
  if (buffer != 0U)
  {
    if (HAL_FDCAN_IsTxBufferMessagePending(hfdcan, buffer))
    {
      if (elapsed >= MOTOR_ZERO_TX_TIMEOUT_MS && !motor_usb_zero.abort_requested)
      {
        /* Auto-retransmission must not leave a late Flash write queued. */
        motor_usb_zero.abort_requested = HAL_FDCAN_AbortTxRequest(hfdcan, buffer) == HAL_OK;
      }
      return;
    }
    motor_usb_zero.tx_buffer = 0U;
    if ((hfdcan->Instance->TXBTO & buffer) == 0U)
    {
      motor_usb_zero.axis_number = 0U;
      Motorevo_UsbError("ERR ZERO_TX\r\n");
      return;
    }

    /* Feedback after the write uses the drive's new coordinate system. */
    motor->position_zero_rad = 0.0f;
    motor->feedback_seen = 0U;
    motor->zero_stationary = 0U;
    motor->velocity_mode = 0U;
    motor->position_speed_mode = 0U;
    motor->raw_velocity_mode = 0U;
    motor->velocity_command_rad_s = 0.0f;
    motor->raw_motor_velocity_rad_s = 0.0f;
    motor->target_position_deg = motor->drive_zero_angle_deg;
    motor->target_position_rad = motor->command_position_rad =
        motor->drive_zero_angle_deg * MOTOR_DEG_TO_RAD;
    Motorevo_ResetPositionReference(motor);
#if DOGH7_MOTOR1_CALIBRATION
    motor1_home = (MotorHoming){0};
    motor1_stationary = 0U;
#endif
    motor_usb_zero.phase_tick = now;
    return;
  }

  if (elapsed >= MOTOR_ZERO_FLASH_MS && motor->feedback_seen != 0U &&
      (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
      (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U &&
      fabsf(motor->feedback_position_rad - motor->drive_zero_angle_deg * MOTOR_DEG_TO_RAD) <= MOTOR_ZERO_VERIFY_RAD &&
      fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S)
  {
    char result[] = "OK ZERO A FLASH\r\n";
    result[8] = motor->axis_label;
    motor_usb_zero.axis_number = 0U;
    Motorevo_UsbError(result);
  }
  else if (elapsed >= MOTOR_ZERO_VERIFY_TIMEOUT_MS)
  {
    motor_usb_zero.axis_number = 0U;
    Motorevo_UsbError("ERR ZERO_VERIFY\r\n");
  }
}

static void Motorevo_ApplyUsbCommand(const MotorCommand *command, uint32_t now)
{
  if (command->kind == MOTOR_COMMAND_QUERY)
  {
    Motorevo_ReportFeedback(now);
#if DOGH7_MOTOR1_CALIBRATION
    Motorevo_ReportCalibrationCanStatus();
#endif
    return;
  }
#if !DOGH7_MOTOR1_CALIBRATION
  if (command->kind == MOTOR_COMMAND_LOG_SUMMARY)
  {
    Motorevo_StartMotionLogTx(MOTION_LOG_TX_SUMMARY, MOTOR_COMMAND_LOG_ALL_AXES);
    Motorevo_ServiceMotionLogTx();
    return;
  }
  if (command->kind == MOTOR_COMMAND_LOG_DUMP)
  {
    uint8_t mode = (command->axis == MOTOR_COMMAND_LOG_ALL_AXES)
                       ? MOTION_LOG_TX_DUMP_ALL
                       : MOTION_LOG_TX_DUMP_AXIS;
    Motorevo_StartMotionLogTx(mode, command->axis);
    Motorevo_ServiceMotionLogTx();
    return;
  }
  if (command->kind == MOTOR_COMMAND_LOG_CLEAR)
  {
    motor_motion_log_tx.mode = MOTION_LOG_TX_NONE;
    MotionLog_Clear(&motor_motion_log);
    Motorevo_UsbError("OK LOG CLEAR\r\n");
    return;
  }
#else
  if (command->kind == MOTOR_COMMAND_LOG_SUMMARY ||
      command->kind == MOTOR_COMMAND_LOG_DUMP ||
      command->kind == MOTOR_COMMAND_LOG_CLEAR)
  {
    Motorevo_UsbError("ERR FORMAT\r\n");
    return;
  }
#endif
  if (command->kind == MOTOR_COMMAND_STOP)
  {
#if !DOGH7_MOTOR1_CALIBRATION
    motor_usb_torque_latched = 0U;
    motor_usb_torque_report_pending = 0U;
    motor_usb_torque_trip_axis = '\0';
    motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_NONE;
    motor_usb_torque_still_ms = 0U;
    motor_usb_torque_hard_trip = 0U;
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      motor_states[i].torque_over_ms = 0U;
      motor_states[i].torque_hard_over_ms = 0U;
      motor_states[i].torque_trip_overloaded = 0U;
    }
#endif
    Motorevo_HoldPosition(now);
    Motorevo_ReportCommandFeedback(now);
    return;
  }
  if (motor_usb_ready == 0U)
  { Motorevo_UsbError("ERR NOT_READY\r\n"); return; }
  if (motor_usb_zero.axis_number != 0U)
  { Motorevo_UsbError("ERR ZERO_BUSY\r\n"); return; }
  if (command->kind == MOTOR_COMMAND_SET_DRIVE_ZERO)
  { Motorevo_StartDriveZero(command->axis, now); return; }
#if DOGH7_MOTOR1_CALIBRATION
  if (MotorHoming_Active(&motor1_home))
  { Motorevo_UsbError("ERR HOME BUSY\r\n"); return; }
  if (command->kind == MOTOR_COMMAND_HOME)
  { Motorevo_StartHoming(command,now); return; }
  if (command->kind == MOTOR_COMMAND_SET_ZERO)
  {
    MotorState_t *motor = &motor_states[0];
    if (!Motorevo_HasFreshFeedback(now) || (motor->feedback_status & 1U) == 0U)
    { Motorevo_UsbError("ERR FEEDBACK\r\n"); return; }
    /* Require no active trajectory and 250 ms of fresh stationary feedback. */
    if (motor_usb_motion_active || !motor1_stationary ||
        (uint32_t)(now - motor1_stationary_since) < MOTOR_ZERO_STATIONARY_MS ||
        fabsf(motor->feedback_velocity_rad_s) > 0.01f)
    { Motorevo_UsbError("ERR ZERO_MOVING\r\n"); return; }
    if (!Motorevo_CommitSoftwareZero(motor->feedback_position_rad))
    { Motorevo_UsbError("ERR RANGE\r\n"); return; }
    Motorevo_UsbError("OK ZERO A RAM_ONLY\r\n");
    Motorevo_ReportCommandFeedback(now);
    return;
  }
#endif
  if (command->kind == MOTOR_COMMAND_SINGLE_VELOCITY)
  {
    uint8_t axis = command->axis;
    if (axis >= MOTOR_COUNT)
    { Motorevo_UsbError("ERR RANGE\r\n"); return; }
    MotorState_t *target = &motor_states[axis];
    float cmd_motor_vel = command->values[axis];
    if (!(cmd_motor_vel >= -MOTOR_VELOCITY_LIMIT_RAD_S &&
          cmd_motor_vel <= MOTOR_VELOCITY_LIMIT_RAD_S))
    { Motorevo_UsbError("ERR RANGE\r\n"); return; }
    if (!Motorevo_HasFreshFeedback(now))
    { Motorevo_UsbError("ERR FEEDBACK\r\n"); return; }
#if !DOGH7_MOTOR1_CALIBRATION
    if (motor_usb_torque_latched != 0U)
    {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = motor_usb_torque_trip_axis != '\0' ? motor_usb_torque_trip_axis : 'A';
      Motorevo_UsbError(error);
      return;
    }
    if (Motorevo_TorqueOutsideLimit(target))
    {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = target->axis_label;
      Motorevo_UsbError(error);
      return;
    }
#endif
#if DOGH7_MOTOR1_CALIBRATION
    motor1_home = (MotorHoming){0};
#endif
    /* 未启动整机控制前，其余轴保持零刚度中性输出，仅驱动指定单轴；
     * 若整机已在控制中，其余轴保持当前位置不动。 */
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      MotorState_t *motor = &motor_states[i];
      if (i == axis) continue;
      if (motor_usb_control_started == 0U || motor->raw_velocity_mode != 0U)
      {
        motor->control_output_suspended = 1U;
      }
      else if (motor->control_output_suspended == 0U)
      {
        float other_lower = motor->position_min_deg * MOTOR_DEG_TO_RAD;
        float other_upper = motor->position_max_deg * MOTOR_DEG_TO_RAD;
        float hold = Motorevo_Clamp(motor->feedback_position_rad,
                                    other_lower - MOTOR_POSITION_MARGIN_RAD,
                                    other_upper + MOTOR_POSITION_MARGIN_RAD);
        motor->command_position_rad = motor->target_position_rad = hold;
        motor->target_position_deg = hold * MOTOR_RAD_TO_DEG;
      }
      motor->velocity_mode = 0U;
      motor->position_speed_mode = 0U;
      motor->raw_velocity_mode = 0U;
      motor->velocity_command_rad_s = 0.0f;
      motor->raw_motor_velocity_rad_s = 0.0f;
      Motorevo_ResetPositionReference(motor);
      motor->zero_stationary = 0U;
    }
    if (motor_usb_motion_active == 0U || target->control_output_suspended != 0U ||
        target->raw_velocity_mode == 0U)
    {
      /* 直接取电机侧原生角度（不经软件角度限位裁切）。 */
      float raw_pos = (target->feedback_position_rad + target->position_zero_rad) *
                      target->gear_ratio * target->direction;
      target->raw_motor_position_rad = Motorevo_Clamp(raw_pos,
                                                      target->range->theta_min,
                                                      target->range->theta_max);
    }
    target->control_output_suspended = 0U;
    target->velocity_mode = 0U;
    target->position_speed_mode = 0U;
    target->raw_velocity_mode = 1U;
    target->velocity_command_rad_s = 0.0f;
    Motorevo_ResetPositionReference(target);
    /* 直接按电机侧原生速度下发：+ 为电机正转、- 为电机反转，不受减速比与装配方向取反影响。 */
    target->raw_motor_velocity_rad_s = cmd_motor_vel * MOTOR_NATIVE_CW_SIGN;
#if DOGH7_MOTOR1_CALIBRATION
    motor1_torque_peak_nm = fabsf(motor_states[0].feedback_torque_nm);
    motor1_control_max_gap_ms = 0U;
#endif
    motor_usb_control_started = motor_usb_motion_active = 1U;
    Motorevo_ReportCommandFeedback(now);
    return;
  }
  const float *values = command->values;
  /* Validate every active motor before updating any target. */
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    float min_value, max_value;
    if (command->kind == MOTOR_COMMAND_POSITION)
    {
      min_value = motor_states[i].position_min_deg;
      max_value = motor_states[i].position_max_deg;
    }
    else
    {
      max_value = MOTOR_VELOCITY_LIMIT_RAD_S / motor_states[i].gear_ratio;
      min_value = -max_value;
    }
    if (!(values[i] >= min_value && values[i] <= max_value) ||
        (command->kind == MOTOR_COMMAND_POSITION && command->has_speed != 0U &&
         !(command->speeds_rad_s[i] > 0.0f &&
           command->speeds_rad_s[i] <= MOTOR_VELOCITY_LIMIT_RAD_S / motor_states[i].gear_ratio)))
    { Motorevo_UsbError("ERR RANGE\r\n"); return; }
  }
  if (!Motorevo_HasFreshFeedback(now))
  { Motorevo_UsbError("ERR FEEDBACK\r\n"); return; }
  if (!Motorevo_CheckMotionPositionLimits()) return;
#if !DOGH7_MOTOR1_CALIBRATION
  if (motor_usb_torque_latched != 0U)
  {
    char error[] = "ERR TORQUE A\r\n";
    error[11] = motor_usb_torque_trip_axis != '\0' ? motor_usb_torque_trip_axis : 'A';
    Motorevo_UsbError(error);
    return;
  }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (Motorevo_TorqueOutsideLimit(&motor_states[i]))
    {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = motor_states[i].axis_label;
      Motorevo_UsbError(error);
      return;
    }
  }
#endif

#if DOGH7_MOTOR1_CALIBRATION
  /* A validated manual motion starts a new measurement, clearing the old result. */
  motor1_home = (MotorHoming){0};
#endif
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    MotorState_t *motor = &motor_states[i];
    float lower = motor->position_min_deg * MOTOR_DEG_TO_RAD;
    float upper = motor->position_max_deg * MOTOR_DEG_TO_RAD;
    float actual = motor->feedback_position_rad;
    uint8_t next_velocity_mode = command->kind == MOTOR_COMMAND_VELOCITY ? 1U : 0U;
    uint8_t next_position_speed_mode =
        (command->kind == MOTOR_COMMAND_POSITION && command->has_speed != 0U) ? 1U : 0U;
    int entered_margin = (actual < lower && motor->command_position_rad >= lower) ||
                         (actual > upper && motor->command_position_rad <= upper);
    if (motor_usb_motion_active == 0U || entered_margin ||
        motor->velocity_mode != next_velocity_mode ||
        (next_velocity_mode == 0U && motor->position_speed_mode != next_position_speed_mode))
    {
      float position = Motorevo_Clamp(actual, lower - MOTOR_POSITION_MARGIN_RAD,
                                             upper + MOTOR_POSITION_MARGIN_RAD);
      motor->command_position_rad = motor->target_position_rad = position;
      motor->target_position_deg = position * MOTOR_RAD_TO_DEG;
      Motorevo_ResetPositionReference(motor);
    }
    motor->control_output_suspended = 0U;
    motor->raw_velocity_mode = 0U;
    motor->raw_motor_velocity_rad_s = 0.0f;
    /* 速度目标保持有效，由 5 ms 控制周期持续积分；不依赖 USB 重发频率。 */
    motor->velocity_mode = next_velocity_mode;
    motor->position_speed_mode = next_position_speed_mode;
    motor->velocity_command_rad_s = motor->velocity_mode ? values[i] : 0.0f;
    if (motor->velocity_mode == 0U)
    {
      motor->target_position_deg = values[i];
      motor->target_position_rad = values[i] * MOTOR_DEG_TO_RAD;
      if (motor->position_speed_mode != 0U)
      {
        motor->position_speed_rad_s = command->speeds_rad_s[i];
      }
      else
      {
        motor->command_position_rad = motor->target_position_rad;
        motor->command_velocity_rad_s = 0.0f;
      }
    }
  }
#if DOGH7_MOTOR1_CALIBRATION
  motor1_torque_peak_nm = fabsf(motor_states[0].feedback_torque_nm);
  motor1_control_max_gap_ms = 0U;
#else
  motor_motion_log_tx.mode = MOTION_LOG_TX_NONE;
#endif
  motor_usb_control_started = motor_usb_motion_active = 1U;
  Motorevo_ReportCommandFeedback(now);
}

static void Motorevo_ServiceUsb(uint32_t now)
{
#if !DOGH7_MOTOR1_CALIBRATION && !defined(DOGH7_HOST_TEST)
  WtImu_Process();
#endif
  UsbMotor_Service();
  int connected = UsbMotor_Connected();
#if !defined(DOGH7_HOST_TEST)
  DogTof_Service(now, connected);
#endif
  if (motor_usb_session != UsbMotor_Session() || (motor_usb_connected != 0U && !connected))
  {
#if !DOGH7_MOTOR1_CALIBRATION
    if (motor_usb_torque_protect_state != MOTOR_TORQUE_PROTECT_FADE_DAMP)
    {
      motor_usb_torque_latched = 0U;
      motor_usb_torque_report_pending = 0U;
      motor_usb_torque_trip_axis = '\0';
      motor_usb_torque_protect_state = MOTOR_TORQUE_PROTECT_NONE;
      motor_usb_torque_still_ms = 0U;
      motor_usb_torque_hard_trip = 0U;
      for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      motor_states[i].torque_over_ms = 0U;
      motor_states[i].torque_hard_over_ms = 0U;
      motor_states[i].torque_trip_overloaded = 0U;
    }
    }
#endif
    Motorevo_HoldPosition(now);
    MotorCommand_Reset(&motor_usb_parser);
    UsbMotor_DiscardInput();
    motor_usb_session = UsbMotor_Session();
  }
  motor_usb_connected = (uint8_t)connected;
#if !DOGH7_MOTOR1_CALIBRATION
  if (motor_usb_torque_report_pending != 0U)
  {
    motor_usb_torque_report_pending = 0U;
    if (connected)
    {
      char error[] = "ERR TORQUE A\r\n";
      error[11] = motor_usb_torque_trip_axis != '\0' ? motor_usb_torque_trip_axis : 'A';
      Motorevo_UsbError(error);
    }
  }
#endif
  Motorevo_ServiceDriveZero(now);
  if (motor_usb_motion_active != 0U)
  {
    if (!connected || !Motorevo_HasFreshFeedback(now))
    {
#if DOGH7_MOTOR1_CALIBRATION
      if (MotorHoming_Active(&motor1_home))
      {
        MotorHoming_Cancel(&motor1_home,HOME_FEEDBACK);
        Motorevo_StopHomingOutput();
        if (connected) Motorevo_ReportHomingStatus();
      }
      else
#endif
      Motorevo_HoldPosition(now);
      if (connected) Motorevo_UsbError("ERR FEEDBACK\r\n");
    }
#if DOGH7_MOTOR1_CALIBRATION
    else if (!MotorHoming_Active(&motor1_home) && !Motorevo_CheckActiveMotionPositionLimits())
#else
    else if (!Motorevo_CheckActiveMotionPositionLimits())
#endif
      Motorevo_HoldPosition(now);
  }
  if (!connected) return;
#if !DOGH7_MOTOR1_CALIBRATION
  if (motor_motion_log_tx.mode != MOTION_LOG_TX_NONE)
  {
    Motorevo_ServiceMotionLogTx();
  }
  else
#endif
  if ((int32_t)(now - motor_usb_next_feedback_tick) >= 0)
  {
#if DOGH7_MOTOR1_CALIBRATION
    Motorevo_ReportTorque(now);
#else
    Motorevo_ReportFeedback(now);
#endif
    /* Calibration streams measurements during motion; QZ requests the full status. */
    motor_usb_next_feedback_tick = now + MOTOR_USB_FEEDBACK_PERIOD_MS;
  }
  if ((motor_usb_parser.length != 0U || motor_usb_parser.discard != 0U) &&
      (uint32_t)(now - motor_usb_last_byte_tick) >= MOTOR_USB_FRAME_TIMEOUT_MS)
  {
    if (motor_usb_parser.discard != 0U || motor_usb_parser.length != 1U ||
        motor_usb_parser.data[0] != 'Z')
      Motorevo_UsbError("ERR FRAME_TIMEOUT\r\n");
    MotorCommand_Reset(&motor_usb_parser);
  }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    MotorState_t *motor = &motor_states[i];
    if (!motor_usb_motion_active && motor->feedback_seen != 0U &&
        (uint32_t)(now - motor->last_feedback_tick) <= MOTOR_FEEDBACK_FRESH_MS &&
        (motor->feedback_status & MOTOR_FAULT_STATUS_MASK) == 0U &&
        fabsf(motor->feedback_velocity_rad_s) <= MOTOR_ZERO_STATIONARY_RAD_S)
    {
      if (!motor->zero_stationary ||
          (uint32_t)(motor->last_feedback_tick - motor->zero_last_feedback_tick) >
            MOTOR_FEEDBACK_FRESH_MS ||
          fabsf(motor->feedback_position_rad - motor->zero_stationary_position_rad) >
            MOTOR_ZERO_STATIONARY_DRIFT_RAD)
      {
        motor->zero_stationary = 1U;
        motor->zero_stationary_since = now;
        motor->zero_stationary_position_rad = motor->feedback_position_rad;
      }
      motor->zero_last_feedback_tick = motor->last_feedback_tick;
    }
    else motor->zero_stationary = 0U;
  }
#if DOGH7_MOTOR1_CALIBRATION
  if (!motor_usb_motion_active && Motorevo_HasFreshFeedback(now) &&
      fabsf(motor_states[0].feedback_velocity_rad_s) <= 0.01f)
  {
    if (!motor1_stationary) { motor1_stationary = 1U; motor1_stationary_since = now; }
  }
  else motor1_stationary = 0U;
#endif
  uint8_t data[256];
  uint32_t session;
  uint32_t length = UsbMotor_Read(data, sizeof(data), &session);
  if (session != motor_usb_session) return;
  /* Plain ZERO commands can finish at a short USB idle gap. Wait for the
   * boundary so a longer malformed token cannot set a drive's zero. */
  if (length == 0U && motor_usb_parser.length >= sizeof("ZEROA") - 1U &&
      motor_usb_parser.data[0] == 'Z' &&
      (uint32_t)(now - motor_usb_last_byte_tick) >= MOTOR_USB_ZERO_IDLE_MS)
  {
    data[0] = '\n';
    length = 1U;
  }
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

#if !defined(DOGH7_HOST_TEST)
static int DogTof_I2cWrite(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                           const uint8_t *data, uint16_t len)
{
  I2C_HandleTypeDef *hi2c = (I2C_HandleTypeDef *)ctx;
  return HAL_I2C_Mem_Write(hi2c, dev_addr_8bit, reg, I2C_MEMADD_SIZE_8BIT,
                           (uint8_t *)data, len, VL53L0X_I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

static int DogTof_I2cRead(void *ctx, uint16_t dev_addr_8bit, uint8_t reg,
                          uint8_t *data, uint16_t len)
{
  I2C_HandleTypeDef *hi2c = (I2C_HandleTypeDef *)ctx;
  return HAL_I2C_Mem_Read(hi2c, dev_addr_8bit, reg, I2C_MEMADD_SIZE_8BIT,
                          data, len, VL53L0X_I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

static uint32_t DogTof_GetTick(void *ctx)
{
  (void)ctx;
  return HAL_GetTick();
}

static void DogTof_Init(uint32_t now)
{
  const Vl53l0xBus bus =
  {
    .write = DogTof_I2cWrite,
    .read = DogTof_I2cRead,
    .get_tick = DogTof_GetTick,
    .ctx = &hi2c1,
    .addr_8bit = VL53L0X_DEFAULT_ADDR_8BIT
  };

  if (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)
  {
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
  }

  dog_tof_consecutive_errors = 0U;
  if (Vl53l0x_Init(&dog_tof, &bus) == VL53L0X_OK)
  {
    dog_tof_next_poll_tick = now + VL53L0X_POLL_PERIOD_MS;
  }
  else
  {
    dog_tof_next_retry_tick = now + VL53L0X_RETRY_PERIOD_MS;
  }
  dog_tof_next_report_tick = now;
}

#if DOGH7_VL53L0X_ENABLE_LOG || DOGH7_VL53L0X_ONLY_LOG
static void DogTof_ReportUsb(uint32_t now)
{
  char line[128];
  int n;

  if (dog_tof.initialized == 0U)
  {
    if (dog_tof.last_error == VL53L0X_ERR_MODEL_ID)
    {
      n = snprintf(line, sizeof(line),
                   "[%lu ms] VL53L0X MODEL_ERR | id=0x%02X (expected 0x%02X)\r\n",
                   (unsigned long)now, (unsigned)dog_tof.model_id,
                   (unsigned)VL53L0X_MODEL_ID_EXPECTED);
    }
    else
    {
      n = snprintf(line, sizeof(line),
                   "[%lu ms] VL53L0X NOT_FOUND | check I2C1 PB6=SCL PB7=SDA 3.3V/GND\r\n",
                   (unsigned long)now);
    }
  }
  else if (dog_tof.sample_count == 0U)
  {
    n = snprintf(line, sizeof(line),
                 "[%lu ms] VL53L0X WAIT_FIRST_SAMPLE\r\n",
                 (unsigned long)now);
  }
  else if (dog_tof.sample_valid != 0U)
  {
    unsigned mm = (unsigned)dog_tof.distance_mm;
    n = snprintf(line, sizeof(line),
                 "[%lu ms] VL53L0X dist=%u.%03u m | status=OK\r\n",
                 (unsigned long)now, mm / 1000U, mm % 1000U);
  }
  else
  {
    unsigned raw_mm = (unsigned)dog_tof.raw_distance_mm;
    n = snprintf(line, sizeof(line),
                 "[%lu ms] VL53L0X dist=--- | raw=%u.%03u m | status=%s(%u)\r\n",
                 (unsigned long)now, raw_mm / 1000U, raw_mm % 1000U,
                 Vl53l0x_RangeStatusName(dog_tof.range_status),
                 (unsigned)dog_tof.range_status);
  }

  if (n > 0 && (size_t)n < sizeof(line))
  {
    (void)UsbMotor_Send(line, (uint32_t)n);
  }
}
#endif

static void DogTof_Service(uint32_t now, int usb_connected)
{
  if (dog_tof.initialized == 0U)
  {
    if ((int32_t)(now - dog_tof_next_retry_tick) >= 0)
    {
      DogTof_Init(now);
    }
  }
  else if ((int32_t)(now - dog_tof_next_poll_tick) >= 0)
  {
    Vl53l0xStatus status = Vl53l0x_PollContinuous(&dog_tof);
    if (status == VL53L0X_ERR_IO)
    {
      if (++dog_tof_consecutive_errors >= 5U)
      {
        dog_tof.initialized = 0U;
        dog_tof_next_retry_tick = now + VL53L0X_RETRY_PERIOD_MS;
      }
    }
    else
    {
      dog_tof_consecutive_errors = 0U;
    }
    dog_tof_next_poll_tick = now + VL53L0X_POLL_PERIOD_MS;
  }

#if DOGH7_VL53L0X_ENABLE_LOG || DOGH7_VL53L0X_ONLY_LOG
  if (usb_connected != 0 && (int32_t)(now - dog_tof_next_report_tick) >= 0)
  {
    DogTof_ReportUsb(now);
    dog_tof_next_report_tick = now + VL53L0X_REPORT_PERIOD_MS;
  }
#else
  (void)usb_connected;
#endif
}

#if !DOGH7_MOTOR1_CALIBRATION
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  (void)WtImu_RxCpltCallback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  (void)WtImu_ErrorCallback(huart);
}
#endif
#endif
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
