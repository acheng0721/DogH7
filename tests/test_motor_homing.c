#include "motor_homing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DEG .01745329251994329577f
static MotorHomingConfig cfg={.8f,1.2f,.30f,10*DEG};
static MotorHomingSample sample;
static uint32_t now;
static void init(MotorHoming *h)
{
  *h=(MotorHoming){0};now=1000;
  sample=(MotorHomingSample){8*DEG,.012f,.05f,1,now,1};
  assert(MotorHoming_Start(h,&cfg,&sample,now));
  assert(h->state==HOME_STARTUP && MotorHoming_Active(h));
}
static void step(MotorHoming *h,float position,float velocity,float torque)
{
  now+=5;sample=(MotorHomingSample){position,velocity,torque,sample.sequence+1,now,1};
  MotorHoming_Update(h,&sample,now,.005f);
}
static void reach_seek(MotorHoming *h)
{
  now=h->start_tick+245U;
  step(h,h->start_rad-DEG,-h->config.speed_rad_s,.1f);
  assert(h->state==HOME_APPROACH);
  now+=((uint32_t)(4.1f*DEG / h->config.speed_rad_s * 1000.0f));
  step(h,h->start_rad-5.1f*DEG,-h->config.speed_rad_s,.1f);
  assert(h->state==HOME_SEEK);
}
static void test_startup(void)
{
  MotorHoming h={0};now=1000;
  sample=(MotorHomingSample){5*DEG,0,.9f,1,now,1};
  assert(MotorHoming_Start(&h,&cfg,&sample,now)); /* T is inactive at command receipt. */
  step(&h,5*DEG,0,1.1f);
  assert(h.state==HOME_STARTUP && fabsf(h.velocity_rad_s+.006f)<.00001f);
  now+=240U;
  step(&h,4.6f*DEG,-.20f,1.1f); /* Below 75% of the requested speed. */
  assert(h.state==HOME_STARTUP);
  step(&h,4.9f*DEG,-.25f,1.1f); /* Insufficient movement. */
  assert(h.state==HOME_STARTUP);
  sample.position_rad=4.6f*DEG; /* A duplicate frame cannot arm T. */
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.state==HOME_STARTUP);
  step(&h,4.6f*DEG,-.25f,1.1f);
  assert(h.state==HOME_APPROACH && fabsf(h.velocity_rad_s+.30f)<.00001f);
  step(&h,.01f*DEG,-.30f,1.1f); /* 4.99 degrees, even though the ramp has finished. */
  assert(h.state==HOME_APPROACH);
  step(&h,0,-.30f,1.1f); /* The sample that confirms 5 degrees still belongs to approach. */
  assert(h.state==HOME_SEEK && fabsf(h.velocity_rad_s+.30f)<.00001f);
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.state==HOME_SEEK);
  step(&h,.01f*DEG,0,.9f);
  assert(h.state==HOME_SEEK); /* Back inside the first 5 degrees. */
  step(&h,-.10f*DEG,-.25f,.9f);
  assert(h.state==HOME_DONE && h.velocity_rad_s==0 && h.contact_rad==-.10f*DEG);

  init(&h);
  step(&h,5*DEG,0,-1.2f);
  assert(h.error==HOME_OVER_TORQUE && h.failed_state==HOME_STARTUP);
  init(&h);
  now+=2000;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_TIMEOUT && h.failed_state==HOME_STARTUP && h.velocity_rad_s==0);

  init(&h);
  now=h.start_tick+245U;
  step(&h,7*DEG,-.3f,.1f);
  assert(h.state==HOME_APPROACH);
  step(&h,6*DEG,-.3f,-1.2f);
  assert(h.error==HOME_OVER_TORQUE && h.failed_state==HOME_APPROACH);

  init(&h);
  now=h.start_tick+245U;
  step(&h,7*DEG,-.3f,.1f);
  now=h.phase_tick+2300U;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_TIMEOUT && h.failed_state==HOME_APPROACH && h.velocity_rad_s==0);
}
static void test_stop_on_contact(void)
{
  for(unsigned negative=0;negative<2;negative++)
  {
    float sign=negative ? -1 : 1;
    MotorHoming h;init(&h);
    reach_seek(&h);
    step(&h,2.9f*DEG,-.1f,sign*.8f);
    assert(h.state==HOME_SEEK && h.velocity_rad_s<0);
    step(&h,2*DEG,-.1f,sign*.81f);
    assert(h.state==HOME_DONE && h.velocity_rad_s==0 && !MotorHoming_Active(&h));
    assert(h.contact_rad==2*DEG && h.contact_torque_nm==sign*.81f);
    assert(h.reference_rad==h.contact_rad);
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
  for(unsigned n=0;n<6000 && MotorHoming_Active(&h);n++)
  {
    float actual=fmaxf(stop,h.reference_rad);
    float velocity=(actual-position)/.005f;
    float torque=.05f+fmaxf(0,stop-h.reference_rad)*90;
    position=actual;step(&h,actual,velocity,sign*torque);
    assert(h.reference_rad>=h.floor_rad && h.reference_rad<=h.start_rad);
    assert(h.velocity_rad_s<=0);
  }
  assert(h.state==HOME_DONE && h.velocity_rad_s==0);
  assert(position==stop && h.contact_rad==position && h.reference_rad==position);
}
int main(void)
{
  test_startup();
  test_stop_on_contact();
  test_ideal_plant(1000,1);test_ideal_plant(UINT32_MAX-500,-1);
  MotorHoming h;init(&h);
  MotorHoming_Cancel(&h,HOME_CANCELLED);sample.velocity_rad_s=-.3f;
  assert(MotorHoming_Start(&h,&cfg,&sample,now) && h.state==HOME_STARTUP);
  step(&h,4*DEG,-.1f,-1.2f);
  assert(h.error==HOME_OVER_TORQUE && h.abort_torque_nm==-1.2f);
  init(&h);reach_seek(&h);step(&h,2*DEG,0,1.3f);
  assert(h.error==HOME_OVER_TORQUE && h.failed_state==HOME_SEEK && h.velocity_rad_s==0);
  init(&h);sample.healthy=0;MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_FEEDBACK);
  init(&h);now+=51;MotorHoming_Update(&h,&sample,now,.005f);assert(h.error==HOME_FEEDBACK);
  init(&h);sample.torque_nm=.9f;
  MotorHoming_Update(&h,&sample,now,.005f);assert(h.state==HOME_STARTUP);
  init(&h);reach_seek(&h);now=h.start_tick+120000U;sample.tick=now;sample.sequence++;
  MotorHoming_Update(&h,&sample,now,.005f);
  assert(h.error==HOME_TIMEOUT && h.failed_state==HOME_SEEK);
  init(&h);step(&h,h.floor_rad-DEG,0,.1f);assert(h.error==HOME_TRAVEL);
  init(&h);h.reference_rad=h.floor_rad;step(&h,h.floor_rad,0,.1f);
  assert(h.error==HOME_TRAVEL);
  init(&h);reach_seek(&h);h.reference_rad=h.floor_rad;step(&h,h.floor_rad,-.1f,.81f);
  assert(h.state==HOME_DONE && h.velocity_rad_s==0 && h.contact_rad==h.floor_rad);
  init(&h);MotorHoming_Cancel(&h,HOME_CANCELLED);assert(!MotorHoming_Active(&h));
  h=(MotorHoming){0};sample=(MotorHomingSample){0,0,-1.2f,1,now,1};
  assert(!MotorHoming_Start(&h,&cfg,&sample,now) && h.error==HOME_OVER_TORQUE);
  sample.torque_nm=0;MotorHomingConfig bad=cfg;bad.abort_nm=bad.contact_nm;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  bad=cfg;bad.speed_rad_s=NAN;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  bad=cfg;bad.speed_rad_s=.301f;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  bad=cfg;bad.travel_rad=5*DEG;
  assert(!MotorHoming_Start(&h,&bad,&sample,now) && h.error==HOME_CONFIG);
  puts("PASS: soft start and immediate stop on contact after 5 degrees of initial travel,");
  puts("      original velocity reference, torque/feedback/travel/timeouts and tick wrap.");
}
