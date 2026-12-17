#ifndef DOG_TELEMETRY_H
#define DOG_TELEMETRY_H

#include <stdint.h>
#include "dog_controller.h"

#ifdef __cplusplus
extern "C" {
#endif

void DogTelemetry_SendText(DogController *ctrl, const char *message);
void DogTelemetry_ReportFeedback(DogController *ctrl, uint32_t now_ms);
void DogTelemetry_ReportCommandFeedback(DogController *ctrl, uint32_t now_ms);

#if !DOGH7_MOTOR1_CALIBRATION
void DogTelemetry_StartMotionLogTx(DogController *ctrl, uint8_t mode, uint8_t axis);
void DogTelemetry_ServiceMotionLogTx(DogController *ctrl);
#else
void DogTelemetry_ReportHomingStatus(DogController *ctrl);
void DogTelemetry_ReportTorque(DogController *ctrl, uint32_t now_ms);
void DogTelemetry_ReportCalibrationCanStatus(DogController *ctrl);
#endif

void DogTelemetry_TofInit(DogController *ctrl, uint32_t now_ms);
void DogTelemetry_TofService(DogController *ctrl, uint32_t now_ms, int comm_connected);

#ifdef __cplusplus
}
#endif

#endif /* DOG_TELEMETRY_H */
