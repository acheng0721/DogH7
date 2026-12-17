#ifndef DOG_FSM_H
#define DOG_FSM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Explicit quadruped controller device state machine:
 *
 *   INIT ──(all motors MIT + enabled)──> IDLE
 *   IDLE ──(valid motion cmd)──────────> RUNNING
 *   IDLE ──(software zero OAZ)─────────> STANDING
 *   RUNNING ──(SZ / limit / fb loss)───> STANDING
 *   RUNNING ──(homing done/fail)───────> IDLE
 *   STANDING ──(valid motion cmd)──────> RUNNING
 *   STANDING/RUNNING ──(over-torque)───> FAULT_DAMPING
 *   FAULT_DAMPING ──(still/timeout)────> ESTOP
 *   FAULT_DAMPING/ESTOP ──(SZ)─────────> IDLE
 *   ESTOP ──(USB disconnect)───────────> IDLE
 */
typedef enum {
  DOG_STATE_INIT = 0,
  DOG_STATE_IDLE,
  DOG_STATE_STANDING,
  DOG_STATE_RUNNING,
  DOG_STATE_FAULT_DAMPING,
  DOG_STATE_ESTOP
} DogState_t;

typedef struct {
  DogState_t state;
  DogState_t prev_state;
  uint32_t entered_tick_ms;
  uint32_t transition_count;
  const char *last_reason;
} DogFsm;

void DogFsm_Init(DogFsm *fsm, uint32_t now_ms);
void DogFsm_Transition(DogFsm *fsm, DogState_t next, uint32_t now_ms, const char *reason);
const char *DogFsm_StateName(DogState_t state);

static inline int DogFsm_IsReady(const DogFsm *fsm)
{
  return (fsm->state != DOG_STATE_INIT) ? 1 : 0;
}

static inline int DogFsm_IsControlActive(const DogFsm *fsm)
{
  return (fsm->state == DOG_STATE_STANDING || fsm->state == DOG_STATE_RUNNING) ? 1 : 0;
}

static inline int DogFsm_IsMotionActive(const DogFsm *fsm)
{
  return (fsm->state == DOG_STATE_RUNNING) ? 1 : 0;
}

static inline int DogFsm_IsTorqueDamping(const DogFsm *fsm)
{
  return (fsm->state == DOG_STATE_FAULT_DAMPING) ? 1 : 0;
}

static inline int DogFsm_IsTorqueLatched(const DogFsm *fsm)
{
  return (fsm->state == DOG_STATE_FAULT_DAMPING || fsm->state == DOG_STATE_ESTOP) ? 1 : 0;
}

#ifdef __cplusplus
}
#endif

#endif /* DOG_FSM_H */
