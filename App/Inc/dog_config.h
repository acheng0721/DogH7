#ifndef DOG_CONFIG_H
#define DOG_CONFIG_H

#include <stdint.h>
#include "motor_command.h"
#include "motor_driver.h"
#include "safety_monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Temporary USB debug view: 0 restores periodic calibration telemetry. */
#ifndef MOTOR1_CALIBRATION_DEBUG_ONLY
#define MOTOR1_CALIBRATION_DEBUG_ONLY (1U)
#endif

/* Telemetry log switches */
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

/* Sensor timing */
#define VL53L0X_POLL_PERIOD_MS      (20U)
#define VL53L0X_REPORT_PERIOD_MS    (100U)
#define VL53L0X_RETRY_PERIOD_MS     (1000U)
#define VL53L0X_I2C_TIMEOUT_MS      (10U)

/* Motor topology */
#define MOTOR_COUNT                 MOTOR_COMMAND_AXIS_COUNT
#define MOTOR_CAN_BUS_1             (0U)
#define MOTOR_CAN_BUS_2             (1U)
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
#define MOTOR7_ID                   (1U)
#define MOTOR8_ID                   (2U)
#define MOTOR9_ID                   (3U)
#define MOTOR10_ID                  (4U)
#define MOTOR11_ID                  (5U)
#define MOTOR12_ID                  (6U)

/* Mechanical gearing and URDF sign convention */
#if DOGH7_MOTOR1_CALIBRATION
#ifndef MOTOR1_CALIBRATION_GEAR_RATIO
#define MOTOR1_CALIBRATION_GEAR_RATIO (3.0f)
#endif
#define MOTOR1_GEAR_RATIO           MOTOR1_CALIBRATION_GEAR_RATIO
#else
#define MOTOR1_GEAR_RATIO           (3.0f)
#endif
#define MOTOR2_GEAR_RATIO           (1.0f)
#define MOTOR3_GEAR_RATIO           (1.0f)

#if DOGH7_MOTOR1_CALIBRATION
/* Single-motor bench calibration uses the native shaft direction. */
#define MOTOR1_DIRECTION            ( 1.0f)
#else
/* 12-axis left front: knee, thigh, roll. The other legs derive their signs below. */
#define MOTOR1_DIRECTION            ( 1.0f)
#define MOTOR2_DIRECTION            (-1.0f)
#define MOTOR3_DIRECTION            ( 1.0f)
#endif
#define MOTOR_NATIVE_CW_SIGN        ( 1.0f)

/* Motor CAN mapping ranges */
#define MOTOR_THETA_MIN             (-12.5f)
#define MOTOR_THETA_MAX             ( 12.5f)
#define MOTOR_VELOCITY_MIN          (-10.0f)
#define MOTOR_VELOCITY_MAX          ( 10.0f)
#define MOTOR_KP_MIN                (  0.0f)
#define MOTOR_KP_MAX                (250.0f)
#define MOTOR_KD_MIN                (  0.0f)
#define MOTOR_KD_MAX                ( 50.0f)
#define MOTOR1_TORQUE_MIN           (-50.0f)
#define MOTOR1_TORQUE_MAX           ( 50.0f)
#define MOTOR2_TORQUE_MIN           (-50.0f)
#define MOTOR2_TORQUE_MAX           ( 50.0f)
#define MOTOR3_TORQUE_MIN           (-50.0f)
#define MOTOR3_TORQUE_MAX           ( 50.0f)

/* Output-shaft software limits and mechanical zero URDF angle */
#define MOTOR_INITIAL_POSITION_DEG   (0.0f)
#define MOTOR_POSITION_MARGIN_RAD    (5.0f * MOTOR_DEG_TO_RAD)

#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR1_POSITION_MIN_DEG      (  0.0f)
#define MOTOR1_POSITION_MAX_DEG      ( 90.0f)
#define MOTOR1_DRIVE_ZERO_DEG        (  0.0f)
#else
#define MOTOR1_POSITION_MIN_DEG      (-25.0f)
#define MOTOR1_POSITION_MAX_DEG      ( 65.0f)
#define MOTOR1_DRIVE_ZERO_DEG        ( 65.0f)
/* Measured on this set of drives across power cycles, NOT a 360-degree wrap. */
#define KNEE_BOOT_SHIFT_DEG          (410.0f / MOTOR1_GEAR_RATIO)
#define KNEE_BOOT_CHECK_MS           (2000U)
#endif
#define MOTOR2_POSITION_MIN_DEG      (-90.0f)
#define MOTOR2_POSITION_MAX_DEG      (  0.0f)
#define MOTOR2_DRIVE_ZERO_DEG        (  0.0f)
#define MOTOR3_POSITION_MIN_DEG      (-90.0f)
#define MOTOR3_POSITION_MAX_DEG      ( 90.0f)
#define MOTOR3_DRIVE_ZERO_DEG        (  0.0f)

#define MOTOR1_POSITION_SPEED_DEG_S  (20.0f)
#define MOTOR2_POSITION_SPEED_DEG_S  (20.0f)
#define MOTOR3_POSITION_SPEED_DEG_S  (20.0f)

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
#define MOTOR9_DIRECTION               (-MOTOR3_DIRECTION)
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
#define MOTOR12_DIRECTION              (-MOTOR6_DIRECTION)
#define MOTOR12_POSITION_MIN_DEG       MOTOR6_POSITION_MIN_DEG
#define MOTOR12_POSITION_MAX_DEG       MOTOR6_POSITION_MAX_DEG
#define MOTOR12_DRIVE_ZERO_DEG         MOTOR6_DRIVE_ZERO_DEG
#define MOTOR12_POSITION_SPEED_DEG_S   MOTOR6_POSITION_SPEED_DEG_S

/* MIT gains */
#define MOTOR_MIT_KP                 (30.0f)
#define MOTOR_MIT_KD                 ( 2.0f)
#if DOGH7_MOTOR1_CALIBRATION
#define MOTOR1_MIT_KP                MOTOR_MIT_KP
#define MOTOR1_MIT_KD                MOTOR_MIT_KD
#else   /* 电机参数 */
#define MOTOR_OUT_MIT_KP             (90.0f)
#define MOTOR_OUT_MIT_KD             ( 4.0f)
#define MOTOR1_MIT_KP                (19.5f)
#define MOTOR1_MIT_KD                ( 0.55f)
#define MOTOR2_MIT_KP                (MOTOR_OUT_MIT_KP / MOTOR2_GEAR_RATIO)     // 90.0f
#define MOTOR2_MIT_KD                (MOTOR_OUT_MIT_KD / MOTOR2_GEAR_RATIO)     // 4.0f
#define MOTOR3_MIT_KP                (MOTOR_OUT_MIT_KP / MOTOR3_GEAR_RATIO)     // 90.0f
#define MOTOR3_MIT_KD                (MOTOR_OUT_MIT_KD / MOTOR3_GEAR_RATIO)     // 4.0f
#endif
#define MOTOR_MIT_TORQUE             ( 0.0f)

/* Motor shaft feedback only. These thresholds do not clamp commands or trip protection. */
#define MOTOR_KNEE_SPEED_WARN_RAD_S  (9.0f)
#define MOTOR_THIGH_SPEED_WARN_RAD_S (3.0f)
#define MOTOR_HIP_SPEED_WARN_RAD_S   (3.0f)

/* Over-torque protection thresholds & S-curve fade parameters */
/* 扭矩保护参数 */
#define MOTOR1_TORQUE_LIMIT_NM         (11.5f)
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

#define MOTOR1_DAMP_KD                 (1.60f)
#define MOTOR2_DAMP_KD                 (9.00f)
#define MOTOR3_DAMP_KD                 (7.00f)

/* Control & communication timing */
#define MOTOR_ENABLE_RETRY_MS            ( 200U)
#define MOTOR_PARAMETER_REPLY_TIMEOUT_MS ( 100U)
#define MOTOR_STARTUP_SETTLE_MS          ( 500U)
#define MOTOR_STARTUP_RETRY_MS           ( 500U)
#define MOTOR_CONTROL_PERIOD_MS          (   5U)
#define MOTOR_CONTROL_DT_MAX_MS          (  20U)
#define MOTOR_FEEDBACK_FRESH_MS          (  50U)
#define MOTOR_RECOVERY_ENABLE_DELAY_MS   (  10U)
#define MOTOR_BUS_OFF_RETRY_MS           (  20U)
#define MOTOR_USB_FEEDBACK_PERIOD_MS     (  10U)
#define MOTOR_USB_FRAME_TIMEOUT_MS       ( 100U)
#define MOTOR_USB_ZERO_IDLE_MS           (  20U)
#define MOTOR_ZERO_TX_TIMEOUT_MS         ( 100U)
#define MOTOR_ZERO_FLASH_MS              (1000U)
#define MOTOR_ZERO_VERIFY_TIMEOUT_MS     (1500U)
#define MOTOR_ZERO_STATIONARY_MS         ( 250U)
#define MOTOR_ZERO_STATIONARY_RAD_S      (0.03f)
#define MOTOR_ZERO_STATIONARY_DRIFT_RAD  (0.1f * MOTOR_DEG_TO_RAD)
#define MOTOR_ZERO_VERIFY_RAD            (0.1f * MOTOR_DEG_TO_RAD)

const MotorAxisConfig *DogConfig_GetAxisConfigs(void);
const SafetyTorqueConfig *DogConfig_GetSafetyTorqueConfig(void);

#ifdef __cplusplus
}
#endif

#endif /* DOG_CONFIG_H */
