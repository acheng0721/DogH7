#include "motor_homing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DEG .01745329251994329577f
static MotorHomingConfig cfg={.8f,1.2f,.30f,7*DEG};
static MotorHomingSample sample;
static uint32_t now;
static void init(MotorHoming *h)
{
  *h=(MotorHoming){0};now=1000;
  sample=(MotorHomingSample){5*DEG,.012f,.05f,1,now,1};
  assert(MotorHoming_Start(h,&cfg,&sample,now));
  assert(h->state==HOME_SEEK && MotorHoming_Active(h));
}
static void step(MotorHoming *h,float position,float velocity,float torque)
{
  now+=5;sample=(MotorHomingSample){position,velocity,torque,sample.sequence+1,now,1};
  MotorHoming_Update(h,&sample,now,.005f);
}
static void contact(MotorHoming *h)
{
  step(h,2*DEG,-.30f,-.81f);
  assert(h->state==HOME_BACKOFF && h->velocity_rad_s>0);
  assert(fabsf(h->velocity_rad_s-.30f)<.00001f);
  assert(h->reference_rad>sample.position_rad);
  assert(fabsf(h->contact_rad-2*DEG)<.000001f);
  assert(fabsf(h->backoff_target_rad-7*DEG)<.000001f);
  assert(!MotorHoming_Start(h,&cfg,&sample,now));
}
static void test_backoff_from_contact(void)
{
  for(unsigned negative=0;negative<2;negative++)
  {
    float sign=negative ? -1 : 1;
    MotorHoming h;init(&h);
    step(&h,4*DEG,-.1f,sign*.8f);
    assert(h.state==HOME_SEEK && h.velocity_rad_s<0);
    step(&h,2*DEG,-.1f,sign*.81f);
    assert(h.state==HOME_BACKOFF && h.velocity_rad_s>0);
    assert(h.contact_rad==2*DEG && h.contact_torque_nm==sign*.81f);
    float goal=h.backoff_target_rad;
    assert(fabsf(goal-7*DEG)<.000001f);
    step(&h,3*DEG,.3f,sign*.79f);
    assert(h.state==HOME_BACKOFF && h.backoff_target_rad==goal);
    step(&h,6.9f*DEG,.3f,sign*.95f);
    assert(h.state==HOME_BACKOFF && h.velocity_rad_s>0);
    /* The original contact goal wins even when torque stays above T. */
    step(&h,7.2f*DEG,.3f,sign*.95f);
    assert(h.state==HOME_DONE && h.velocity_rad_s==0 && !MotorHoming_Active(&h));
    float stopped=h.reference_rad;
    now+=6000;sample.healthy=0;
    MotorHoming_Update(&h,&sample,now,.005f);
    assert(h.state==HOME_DONE && h.error==HOME_OK && h.reference_rad==stopped);
  }
}
static void test_ideal_plant(uint32_t first_tick,float sign)
{
  MotorHoming h;init(&h);now=first_tick;sample.tick=now;h.start_tick=now;
  float position=sample.position_rad,stop=-DEG;
  int saw_backoff=0;
  for(unsigned n=0;n<6000 && MotorHoming_Active(&h);n++)
  {
    float actual=fmaxf(stop,h.reference_rad);
    float velocity=(actual-position)/.005f;
    float torque=.05f+fmaxf(0,stop-h.reference_rad)*90;
    position=actual;step(&h,actual,velocity,sign*torque);
    if(h.state==HOME_BACKOFF) saw_backoff=1;
    assert(h.reference_rad>=h.floor_rad && h.reference_rad<=h.reference_ceiling_rad);
  }
  assert(saw_backoff && h.state==HOME_DONE && h.velocity_rad_s==0);
  assert(position>=h.backoff_target_rad-.05f*DEG);
  assert(position<=h.backoff_target_rad+.1f*DEG);
}
static void test_backoff_guards(void)
{
  MotorHoming h;init(&h);contact(&h);
  /* Reference reaching the goal alone cannot complete. A static-friction
   * plant still receives positive reference steps past the goal. */
  float goal=h.backoff_target_rad;
  h.reference_rad=goal;
  step(&h,goal-.4f*DEG,0,.1f);
  assert(h.state==HOME_BACKOFF && h.reference_rad>goal && h.velocity_rad_s>0);
  sample.position_rad=goal;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.state==HOME_BACKOFF); /* Same sequence is not new feedback. */
  step(&h,goal-.04f*DEG,.3f,.1f);
  assert(h.state==HOME_DONE && h.velocity_rad_s==0);

  init(&h);contact(&h);
  step(&h,h.backoff_target_rad,.3f,-1.2f);
  assert(h.error==HOME_OVER_TORQUE && h.failed_state==HOME_BACKOFF);
  init(&h);contact(&h);sample.healthy=0;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_FEEDBACK && h.failed_state==HOME_BACKOFF);
  init(&h);contact(&h);now+=51;
  MotorHoming_Update(&h,&sample,now,.005f);assert(h.error==HOME_FEEDBACK);
  init(&h);contact(&h);MotorHoming_Cancel(&h,HOME_CANCELLED);
  assert(h.error==HOME_CANCELLED && h.failed_state==HOME_BACKOFF && h.velocity_rad_s==0);
  init(&h);contact(&h);
  step(&h,h.ceiling_rad+DEG,0,.1f);assert(h.error==HOME_TRAVEL);
  init(&h);h.ceiling_rad=6.9f*DEG;
  step(&h,2*DEG,-.3f,.9f);
  assert(h.error==HOME_TRAVEL && h.failed_state==HOME_BACKOFF && h.velocity_rad_s==0);

  /* Contact at the starting angle can still obtain its full 5 deg. */
  init(&h);step(&h,h.start_rad,0,.9f);
  assert(h.state==HOME_BACKOFF && h.backoff_target_rad==h.ceiling_rad);
  step(&h,h.ceiling_rad-.04f*DEG,.3f,.7f);assert(h.state==HOME_DONE);
}
static void test_backoff_timeout(uint32_t first_tick,float speed)
{
  MotorHoming h;init(&h);
  now=first_tick;sample.tick=now;h.start_tick=now;h.config.speed_rad_s=speed;
  step(&h,2*DEG,-speed,.9f);
  assert(h.state==HOME_BACKOFF);
  uint32_t timeout=(uint32_t)(5*DEG/speed*1000)+2000;
  now=h.phase_tick+timeout-1;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.state==HOME_BACKOFF);
  now+=2;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_TIMEOUT && h.failed_state==HOME_BACKOFF);
}
int main(void)
{
  test_backoff_from_contact();
  test_ideal_plant(1000,1);test_ideal_plant(UINT32_MAX-500,-1);
  test_backoff_guards();
  test_backoff_timeout(1000,.3f);test_backoff_timeout(UINT32_MAX-500,.005f);
  MotorHoming h;init(&h);
  /* The selected no-load 0.3 speed starts immediately and remains constant. */
  step(&h,5*DEG,0,.1f);
  assert(fabsf(h.velocity_rad_s+.30f)<.00001f);
  MotorHoming_Cancel(&h,HOME_CANCELLED);sample.velocity_rad_s=-.3f;
  assert(MotorHoming_Start(&h,&cfg,&sample,now) && h.state==HOME_SEEK);
  step(&h,4*DEG,-.1f,-1.2f);
  assert(h.error==HOME_OVER_TORQUE && h.abort_torque_nm==-1.2f);
  init(&h);contact(&h);step(&h,2*DEG,0,1.3f);assert(h.error==HOME_OVER_TORQUE);
  init(&h);sample.healthy=0;MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_FEEDBACK);
  init(&h);now+=51;MotorHoming_Update(&h,&sample,now,.005f);assert(h.error==HOME_FEEDBACK);
  init(&h);sample.torque_nm=.9f;
  MotorHoming_Update(&h,&sample,now,.005f);assert(h.state==HOME_SEEK);
  init(&h);now+=120000;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_TIMEOUT && h.failed_state==HOME_SEEK);
  init(&h);step(&h,h.floor_rad-DEG,0,.1f);assert(h.error==HOME_TRAVEL);
  init(&h);h.reference_rad=h.floor_rad;step(&h,h.floor_rad,0,.1f);
  assert(h.error==HOME_TRAVEL);
  init(&h);h.reference_rad=h.floor_rad;step(&h,h.floor_rad,-.1f,.81f);
  assert(h.state==HOME_BACKOFF && h.velocity_rad_s>0);
  init(&h);MotorHoming_Cancel(&h,HOME_CANCELLED);assert(!MotorHoming_Active(&h));
  h=(MotorHoming){0};sample=(MotorHomingSample){0,0,.8f,1,now,1};
  assert(!MotorHoming_Start(&h,&cfg,&sample,now) && h.error==HOME_LOADED);
  sample.torque_nm=-1.2f;
  assert(!MotorHoming_Start(&h,&cfg,&sample,now) && h.error==HOME_OVER_TORQUE);
  sample.torque_nm=0;MotorHomingConfig bad=cfg;bad.abort_nm=bad.contact_nm;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  bad=cfg;bad.speed_rad_s=NAN;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  bad=cfg;bad.speed_rad_s=.301f;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  puts("PASS: threshold reversal, fixed 5 degrees from contact, terminal DONE,");
  puts("      original velocity reference, torque/feedback/travel/timeouts and tick wrap.");
}
