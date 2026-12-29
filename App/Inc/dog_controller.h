#ifndef DOG_CONTROLLER_H
#define DOG_CONTROLLER_H

#include <stdint.h>
#include "comm_transport.h"
#include "dog_config.h"
#include "dog_fsm.h"
#include "imu_driver.h"
#include "motor_command.h"
#include "motor_driver.h"
#include "tof_driver.h"
#if !DOGH7_MOTOR1_CALIBRATION
#include "motion_log.h"
#else
#include "motor_homing.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MOTION_LOG_TX_NONE      (0U)
#define MOTION_LOG_TX_SUMMARY   (1U)
#define MOTION_LOG_TX_DUMP_AXIS (2U)
#define MOTION_LOG_TX_DUMP_ALL  (3U)

typedef struct {
  MotorAxisConfig cfg;
  float position_zero_rad;

  volatile uint16_t feedback_position_raw;
  volatile uint16_t feedback_velocity_raw;
  volatile uint16_t feedback_torque_raw;
  volatile uint8_t feedback_temperature;
  volatile uint16_t feedback_status;
  volatile float feedback_position_rad;
  volatile float feedback_velocity_rad_s;
  volatile float feedback_torque_nm;
  volatile int16_t feedback_temperature_c;
  volatile uint32_t feedback_sequence;
  volatile uint32_t last_feedback_tick;
  volatile uint32_t can_tx_error_count;
  volatile uint32_t last_can_error;
  volatile uint32_t fault_recovery_count;
  volatile uint8_t feedback_seen;
  volatile uint32_t control_tx_count;

  volatile float target_position_deg;
  volatile float target_position_rad;
  volatile float velocity_command_rad_s;
  volatile uint8_t velocity_mode;
  volatile uint8_t position_speed_mode;
  volatile uint8_t raw_velocity_mode;

  float command_position_rad;
  float command_velocity_rad_s;
  float raw_motor_position_rad;
  float raw_motor_velocity_rad_s;
  float position_speed_rad_s;

#if !DOGH7_MOTOR1_CALIBRATION
  float speed_warn_pending_rad_s;
  uint32_t speed_warn_tick;
  uint8_t speed_warn_active;
#endif

  uint32_t torque_over_ms;
  uint32_t torque_hard_over_ms;
  float torque_hold_start_rad;
  float torque_hold_position_rad;
  uint8_t torque_trip_overloaded;

  uint32_t next_enable_retry_tick;
  uint32_t recovery_enable_tick;
  uint8_t recovery_enable_pending;

  uint32_t zero_stationary_since;
  uint32_t zero_last_feedback_tick;
  float zero_stationary_position_rad;
  uint8_t zero_stationary;
  uint8_t control_output_suspended;
} MotorAxisState;

typedef struct {
  uint32_t tx_token;
  uint32_t phase_tick;
  uint8_t axis_number; /* 1..MOTOR_COUNT, 0 = idle */
  uint8_t abort_requested;
} DriveZeroState;

typedef struct {
  /* Injected dependencies (no hardware globals required). */
  MotorDriver *motor_drv;
  ImuDevice *imu_dev;
  TofDevice *tof_dev;
  CommTransport *comm;
  ClockOps clock;

  /* Explicit state machine */
  DogFsm fsm;

  /* Per-axis runtime state */
  MotorAxisState axes[MOTOR_COUNT];

  /* Scheduling & CAN diagnostics */
  volatile uint32_t deadline_miss_count;
  volatile uint32_t tx_busy_count;
  volatile uint32_t bus_off_count;
  volatile uint32_t bus_restart_error_count;
  uint32_t next_control_tick;
  uint32_t last_position_update_tick;
  uint32_t next_bus_restart_tick[MOTOR_CAN_BUS_COUNT];
  const char *startup_stage;
  uint8_t startup_id;

  /* Host command & session state */
  MotorCommandParser cmd_parser;
  uint32_t comm_session;
  uint32_t comm_last_byte_tick;
  uint32_t next_feedback_tick;
  uint8_t comm_connected;

  /* Drive zeroing state */
  DriveZeroState drive_zero;

  /* ToF periodic polling state */
  uint32_t tof_next_poll_tick;
  uint32_t tof_next_retry_tick;
  uint32_t tof_next_report_tick;
  uint8_t tof_consecutive_errors;

#if !DOGH7_MOTOR1_CALIBRATION
  /* One observation during initial IDLE, independent of USB and ZERO commands. */
  struct {
    float knee_rad[MOTOR_COUNT / 3U];
    uint32_t since_ms;
    uint32_t last_ms;
    uint8_t tracking;
    uint8_t closed;
  } boot_pose;

  /* Over-torque descent telemetry & diagnostics */
  uint8_t torque_report_pending;
  char torque_trip_axis;
  uint32_t torque_trip_tick;
  uint32_t torque_still_ms;
  uint8_t torque_hard_trip;

  /* 100 Hz motion log + non-blocking TX stream */
  MotionLog_t motion_log;
  struct {
    uint8_t mode;
    uint8_t axis;
    uint16_t step;
    uint32_t first_tick_ms;
  } motion_log_tx;
#else
  /* Single-motor calibration & homing state */
  uint32_t motor1_stationary_since;
  uint8_t motor1_stationary;
  MotorHoming motor1_home;
  float motor1_torque_peak_nm;
  uint32_t motor1_torque_log_sequence;
  uint32_t motor1_control_max_gap_ms;
  const char *startup_failure_stage;
  BspStatus startup_failure_status;
  MotorBusDiag startup_diag;
#endif
} DogController;

void DogController_Init(DogController *ctrl,
                        MotorDriver *motor_drv,
                        ImuDevice *imu_dev,
                        TofDevice *tof_dev,
                        CommTransport *comm,
                        const ClockOps *clock);

/* Bus startup, motor MIT configuration & enable sequence (with rollback on error). */
BspStatus DogController_StartBuses(DogController *ctrl);
BspStatus DogController_TryStartup(DogController *ctrl);
BspStatus DogController_RestartBuses(DogController *ctrl);
void DogController_MarkReady(DogController *ctrl, uint32_t now_ms);
void DogController_DelayWithFeedback(DogController *ctrl, uint32_t delay_ms);

/* Real-time loop services */
void DogController_DrainFeedback(DogController *ctrl);
void DogController_ProcessFeedbackFrame(DogController *ctrl,
                                        const MotorFeedbackFrame *frame,
                                        uint32_t now_ms);
void DogController_ServiceBus(DogController *ctrl, uint32_t now_ms);
void DogController_ServiceFaultRecovery(DogController *ctrl, uint32_t now_ms);
void DogController_ServiceHost(DogController *ctrl, uint32_t now_ms);
void DogController_RunControlCycle(DogController *ctrl, uint32_t now_ms);
void DogController_StepMainLoop(DogController *ctrl);

/* Per-axis control & helper APIs (also directly testable). */
int8_t DogController_FindAxisIndex(const DogController *ctrl, uint8_t bus, uint32_t node_id);
void DogController_ResetPositionReference(MotorAxisState *axis);
void DogController_StepPositionReference(MotorAxisState *axis, float dt);
void DogController_RunMotorControl(const DogController *ctrl,
                                   MotorAxisState *axis,
                                   uint32_t now_ms,
                                   float position_dt,
                                   uint8_t out_slot[8]);
int DogController_PositionOutsideLimits(const MotorAxisState *axis);
int DogController_TorqueOutsideLimit(const MotorAxisState *axis);
int DogController_HasFreshFeedback(const DogController *ctrl, uint32_t now_ms);
void DogController_HoldPosition(DogController *ctrl, uint32_t now_ms);
void DogController_ApplyCommand(DogController *ctrl, const MotorCommand *command, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* DOG_CONTROLLER_H */
