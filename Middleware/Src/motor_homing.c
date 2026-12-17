//用于实现电机归零功能，包括启动归零、更新归零状态、取消归零以及获取归零状态和错误信息等功能。
#include "motor_homing.h"
#include "motor_velocity_reference.h"
#include <math.h>

#define DEG (0.01745329251994329577f)
#define SEEK_TIMEOUT_MS 120000U
#define STARTUP_RAMP_MS 250U
#define STARTUP_TIMEOUT_MS 2000U
#define STARTUP_MIN_TRAVEL_RAD (0.25f * DEG)
#define STARTUP_MIN_SPEED_FRACTION 0.75f
#define CONTACT_ARM_TRAVEL_RAD (5.0f * DEG)
#define APPROACH_MARGIN_MS 2000U
#define MAX_LEAD_RAD (2.0f * DEG)
#define POSITION_TOLERANCE_RAD (0.05f * DEG)

int MotorHoming_Active(const MotorHoming *h)
{
  return h->state == HOME_STARTUP || h->state == HOME_APPROACH || h->state == HOME_SEEK;
}

void MotorHoming_Cancel(MotorHoming *h, MotorHomingError error)
{
  if (h->state != HOME_FAILED) h->failed_state = h->state;
  h->state = HOME_FAILED;
  h->error = error;
  h->velocity_rad_s = 0;
}

static int healthy(const MotorHomingSample *s, uint32_t now)
{
  return s->healthy && (uint32_t)(now-s->tick) <= 50U &&
         isfinite(s->position_rad) && isfinite(s->velocity_rad_s) && isfinite(s->torque_nm);
}

int MotorHoming_Start(MotorHoming *h, const MotorHomingConfig *c,
                      const MotorHomingSample *s, uint32_t now)
{
  if (MotorHoming_Active(h)) return 0;
  *h = (MotorHoming){0};
  h->config = *c;
  if (!(c->contact_nm >= 0.05f && c->abort_nm > c->contact_nm && c->abort_nm <= 50 &&
        c->speed_rad_s >= 0.005f && c->speed_rad_s <= 0.3f &&
        c->travel_rad > CONTACT_ARM_TRAVEL_RAD && c->travel_rad <= 90*DEG))
  { MotorHoming_Cancel(h, HOME_CONFIG); return 0; }
  if (!healthy(s,now))
  { MotorHoming_Cancel(h, HOME_FEEDBACK); return 0; }
  if (fabsf(s->torque_nm) >= c->abort_nm)
  {
    h->abort_torque_nm = s->torque_nm;
    MotorHoming_Cancel(h, HOME_OVER_TORQUE); return 0;
  }
  h->start_rad = h->reference_rad = s->position_rad;
  h->floor_rad = s->position_rad-c->travel_rad;
  h->start_tick = now;
  h->last_sequence = s->sequence;
  h->state = HOME_STARTUP;
  return 1;
}

void MotorHoming_Update(MotorHoming *h, const MotorHomingSample *s, uint32_t now, float dt)
{
  /* DONE is a completed result, with no holding or further feedback checks. */
  if (!MotorHoming_Active(h)) return;
  h->velocity_rad_s = 0;
  if (!healthy(s,now)) { MotorHoming_Cancel(h,HOME_FEEDBACK); return; }
  int fresh = s->sequence != h->last_sequence;
  if (fresh)
  {
    h->last_sequence = s->sequence;
    if (fabsf(s->torque_nm) >= h->config.abort_nm)
    {
      h->abort_torque_nm = s->torque_nm;
      MotorHoming_Cancel(h, HOME_OVER_TORQUE); return;
    }
  }
  if (s->position_rad < h->floor_rad-POSITION_TOLERANCE_RAD ||
      s->position_rad > h->start_rad+POSITION_TOLERANCE_RAD)
  { MotorHoming_Cancel(h,HOME_TRAVEL); return; }

  uint32_t elapsed = now - h->start_tick;
  if (elapsed >= SEEK_TIMEOUT_MS)
  { MotorHoming_Cancel(h,HOME_TIMEOUT); return; }

  float seek_speed = h->config.speed_rad_s;
  float travelled = h->start_rad - s->position_rad;
  int past_arm_position = travelled >= CONTACT_ARM_TRAVEL_RAD;
  if (h->state == HOME_STARTUP)
  {
    if (elapsed >= STARTUP_TIMEOUT_MS)
    { MotorHoming_Cancel(h, HOME_TIMEOUT); return; }
    seek_speed *= fminf((float)elapsed / STARTUP_RAMP_MS, 1.0f);
    if (fresh && elapsed >= STARTUP_RAMP_MS &&
        travelled >= STARTUP_MIN_TRAVEL_RAD &&
        s->velocity_rad_s <= -h->config.speed_rad_s * STARTUP_MIN_SPEED_FRACTION)
    {
      h->state = HOME_APPROACH;
      h->phase_tick = now;
    }
  }
  else if (h->state == HOME_APPROACH)
  {
    uint32_t timeout = (uint32_t)(CONTACT_ARM_TRAVEL_RAD / seek_speed * 1000.0f) + APPROACH_MARGIN_MS;
    if ((uint32_t)(now - h->phase_tick) >= timeout)
    { MotorHoming_Cancel(h, HOME_TIMEOUT); return; }
    if (fresh && past_arm_position) h->state = HOME_SEEK;
  }
  else if (fresh && past_arm_position && fabsf(s->torque_nm) > h->config.contact_nm)
  {
    h->contact_rad = h->reference_rad = s->position_rad;
    h->contact_torque_nm = s->torque_nm;
    h->state = HOME_DONE;
    return;
  }

  if (h->reference_rad <= h->floor_rad)
  { MotorHoming_Cancel(h,HOME_TRAVEL); return; }
  float step_dt = fminf(fmaxf(dt,0),0.02f);
  float limit = fmaxf(h->floor_rad, s->position_rad-MAX_LEAD_RAD);
  float target = fminf(h->reference_rad, fmaxf(limit,h->reference_rad-seek_speed*step_dt));
  h->velocity_rad_s = MotorVelocityReference_Step(&h->reference_rad, target,
                                                 seek_speed, step_dt);
}

const char *MotorHoming_StateName(MotorHomingState s)
{
  static const char *const names[]={"IDLE","STARTUP","APPROACH","SEEK","DONE","FAILED"};
  return s <= HOME_FAILED ? names[s] : "UNKNOWN";
}
const char *MotorHoming_ErrorName(MotorHomingError e)
{
  static const char *const names[]={"NONE","CANCELLED","FEEDBACK","OVER_TORQUE",
    "TIMEOUT","TRAVEL","CONFIG"};
  return e <= HOME_CONFIG ? names[e] : "UNKNOWN";
}
