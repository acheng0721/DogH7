#include "motor_homing.h"
#include "motor_velocity_reference.h"
#include <math.h>

#define DEG (0.01745329251994329577f)
#define SEEK_TIMEOUT_MS 120000U
#define BACKOFF_RAD (5.0f * DEG)
#define BACKOFF_MARGIN_MS 2000U
#define MAX_LEAD_RAD (2.0f * DEG)
#define POSITION_TOLERANCE_RAD (0.05f * DEG)

int MotorHoming_Active(const MotorHoming *h)
{ return h->state == HOME_SEEK || h->state == HOME_BACKOFF; }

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
        c->travel_rad >= DEG && c->travel_rad <= 90*DEG))
  { MotorHoming_Cancel(h, HOME_CONFIG); return 0; }
  if (!healthy(s,now))
  { MotorHoming_Cancel(h, HOME_FEEDBACK); return 0; }
  if (fabsf(s->torque_nm) >= c->abort_nm)
  {
    h->abort_torque_nm = s->torque_nm;
    MotorHoming_Cancel(h, HOME_OVER_TORQUE); return 0;
  }
  if (fabsf(s->torque_nm) >= c->contact_nm)
  { MotorHoming_Cancel(h, HOME_LOADED); return 0; }
  h->start_rad = h->reference_rad = s->position_rad;
  h->floor_rad = s->position_rad-c->travel_rad;
  h->ceiling_rad = s->position_rad+BACKOFF_RAD;
  h->reference_ceiling_rad = h->ceiling_rad+MAX_LEAD_RAD;
  h->start_tick = now;
  h->last_sequence = s->sequence;
  h->state = HOME_SEEK;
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
  float upper_rad = h->state == HOME_BACKOFF ? h->ceiling_rad : h->start_rad;
  if (s->position_rad < h->floor_rad-POSITION_TOLERANCE_RAD ||
      s->position_rad > upper_rad+POSITION_TOLERANCE_RAD)
  { MotorHoming_Cancel(h,HOME_TRAVEL); return; }

  float step_dt = fminf(fmaxf(dt,0),0.02f);
  if (h->state == HOME_SEEK)
  {
    if ((uint32_t)(now-h->start_tick) >= SEEK_TIMEOUT_MS)
    { MotorHoming_Cancel(h,HOME_TIMEOUT); return; }
    if (fresh && fabsf(s->torque_nm) > h->config.contact_nm)
    {
      h->contact_rad = h->reference_rad = s->position_rad;
      h->contact_torque_nm = s->torque_nm;
      h->backoff_target_rad = h->contact_rad+BACKOFF_RAD;
      h->phase_tick = now;
      h->state = HOME_BACKOFF;
      if (h->backoff_target_rad > h->ceiling_rad)
      { MotorHoming_Cancel(h,HOME_TRAVEL); return; }
    }
    else
    {
      if (h->reference_rad <= h->floor_rad)
      { MotorHoming_Cancel(h,HOME_TRAVEL); return; }
      float limit = fmaxf(h->floor_rad, s->position_rad-MAX_LEAD_RAD);
      float target = fminf(h->reference_rad,
                          fmaxf(limit,h->reference_rad-h->config.speed_rad_s*step_dt));
      h->velocity_rad_s = MotorVelocityReference_Step(&h->reference_rad, target,
                                                     h->config.speed_rad_s, step_dt);
      return;
    }
  }

  uint32_t timeout_ms = (uint32_t)(BACKOFF_RAD/h->config.speed_rad_s*1000.0f)
                        + BACKOFF_MARGIN_MS;
  if ((uint32_t)(now-h->phase_tick) >= timeout_ms)
  { MotorHoming_Cancel(h,HOME_TIMEOUT); return; }
  /* Withdraw output when fresh feedback reaches or crosses the fixed target. */
  if (fresh && s->position_rad >= h->backoff_target_rad-POSITION_TOLERANCE_RAD)
  {
    h->reference_rad = s->position_rad;
    h->state = HOME_DONE;
    return;
  }
  /* Continue the original constant-speed reference past the goal if needed to
   * overcome tracking lag; actual feedback gates DONE, with the same 2deg lead. */
  float target = fmaxf(h->reference_rad,
                      fminf(h->reference_ceiling_rad,fminf(s->position_rad+MAX_LEAD_RAD,
                                                  h->reference_rad+h->config.speed_rad_s*step_dt)));
  h->velocity_rad_s = MotorVelocityReference_Step(&h->reference_rad, target,
                                                 h->config.speed_rad_s, step_dt);
}

const char *MotorHoming_StateName(MotorHomingState s)
{
  static const char *const names[]={"IDLE","SEEK","BACKOFF","DONE","FAILED"};
  return s <= HOME_FAILED ? names[s] : "UNKNOWN";
}
const char *MotorHoming_ErrorName(MotorHomingError e)
{
  static const char *const names[]={"NONE","CANCELLED","FEEDBACK","OVER_TORQUE",
    "TIMEOUT","TRAVEL","LOADED","CONFIG"};
  return e <= HOME_CONFIG ? names[e] : "UNKNOWN";
}
