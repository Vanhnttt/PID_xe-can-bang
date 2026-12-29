// SPDX-License-Identifier: GPL-3.0-only
// gcc -std=c11 -Wall -Wextra -Werror -Isrc src/control.c test_host/control_test.c -lm -o /tmp/robot-test
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "control.h"

static const Gains g=INITIAL_GAINS;
static const float dt=.005f;

static Output step(Controller *c, Direction d, double pos)
{
    return control_step(c,g,d,true,pos,pos,0,0,dt);
}

int main(void)
{
    assert(gains_valid(g));
    Gains bad=g;bad.ki=NAN;
    assert(!gains_valid(bad));
    assert(live_direction(FORWARD,100,350099)==FORWARD);
    assert(live_direction(FORWARD,100,350100)==HOLD);
    assert(live_direction(LEFT,101,100)==HOLD);

    Controller c;
    control_reset(&c,0,0,0);
    Output o=control_step(&c,g,HOLD,true,0,0,2,0,dt);
    assert(o.left>0 && o.right==o.left);
    o=control_step(&c,g,HOLD,true,0,0,-2,0,dt);
    assert(o.left<0 && o.right==o.left);
    for (int k=0;k<80;k++) step(&c,FORWARD,0);
    assert(c.speed_ref>0 && c.lean_ref>0);
    for (int k=0;k<180;k++) step(&c,BACK,0);
    assert(c.speed_ref<0 && c.lean_ref<0);
    step(&c,HOLD,42);
    assert(c.target==42 && c.speed_i==0 && c.drive_speed==0);
    for (int k=0;k<80;k++) step(&c,HOLD,52);
    assert(c.target==42 && c.speed_ref<0 && c.lean_ref<0);
    control_reset(&c,0,0,0);
    for (int k=0;k<100;k++) o=step(&c,LEFT,0);
    assert(o.left<0 && o.right>0);
    for (int k=0;k<100;k++) o=step(&c,RIGHT,0);
    assert(o.left>0 && o.right<0);
    o=step(&c,HOLD,0);
    assert(o.left==o.right);

    Gains with_i=g;with_i.ki=.1f;
    for (int k=0;k<1000;k++) {
        o=control_step(&c,with_i,RIGHT,true,0,0,25,0,dt);
        assert(fabsf(o.left)<=DUTY_LIMIT+1e-6f && fabsf(o.right)<=DUTY_LIMIT+1e-6f);
    }
    assert(c.angle_i==0 && o.left==o.right);
    control_reset(&c,0,0,0);
    for (int k=0;k<100;k++) o=control_step(&c,g,FORWARD,false,0,0,0,0,dt);
    assert(c.speed_ref==0 && o.left==0 && o.right==0);

    TiltFilter f;
    filter_reset(&f,0);
    for (int k=0;k<3000;k++) filter_step(&f,5,.25f,1,dt);
    assert(fabsf(f.angle-5)<.05f && fabsf(f.bias-.25f)<.05f);
    TiltFilter vibrating=f;
    float before=f.angle;
    assert(fabsf(filter_step(&vibrating,12,0,1.5f,dt)-before)<
           fabsf(filter_step(&f,12,0,1,dt)-before));
    puts("PASS: pitch signs, speed/position, release, turns, timeout, saturation, angle-only, Kalman");
}
