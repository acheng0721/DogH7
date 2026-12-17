//用于实现狗的有限状态机（FSM）的功能，包括初始化状态机、状态转换以及获取状态名称的功能。
#include "dog_fsm.h"
#include "log.h"
#include <stddef.h>

void DogFsm_Init(DogFsm *fsm, uint32_t now_ms)
{
  if (fsm == NULL) return;
  fsm->state            = DOG_STATE_INIT;
  fsm->prev_state       = DOG_STATE_INIT;
  fsm->entered_tick_ms  = now_ms;
  fsm->transition_count = 0U;
  fsm->last_reason      = "BOOT";
}

void DogFsm_Transition(DogFsm *fsm, DogState_t next, uint32_t now_ms, const char *reason)
{
  if (fsm == NULL || fsm->state == next) {
    return;
  }
  fsm->prev_state       = fsm->state;
  fsm->state            = next;
  fsm->entered_tick_ms  = now_ms;
  fsm->transition_count++;
  fsm->last_reason      = (reason != NULL) ? reason : "";
  LOG_I("FSM", "%s -> %s (%s)",
        DogFsm_StateName(fsm->prev_state),
        DogFsm_StateName(fsm->state),
        fsm->last_reason);
}

const char *DogFsm_StateName(DogState_t state)
{
  switch (state) {
    case DOG_STATE_INIT:          return "INIT";
    case DOG_STATE_IDLE:          return "IDLE";
    case DOG_STATE_STANDING:      return "STANDING";
    case DOG_STATE_RUNNING:       return "RUNNING";
    case DOG_STATE_FAULT_DAMPING: return "FAULT_DAMPING";
    case DOG_STATE_ESTOP:         return "ESTOP";
    default:                      return "UNKNOWN";
  }
}
