// SPDX-License-Identifier: GPL-3.0-only
#include <math.h>
#include "control.h"

static float limit(float x, float m) { return fminf(m, fmaxf(-m, x)); }
static float approach(float x, float goal, float step) { return x + limit(goal-x, step); }

bool gains_valid(Gains g)
{
    return g.kp>=.001f && g.kp<=.25f && g.ki>=0 && g.ki<=1.5f &&
           g.kd>=0 && g.kd<=.03f && g.pos>=0 && g.pos<=5 &&
           g.sp>=0 && g.sp<=.06f && g.si>=0 && g.si<=.05f && fabsf(g.trim)<=10;
}

Direction live_direction(Direction cmd, int64_t stamp, int64_t now)
{
    return now>=stamp && now-stamp<COMMAND_TTL_US ? cmd : HOLD;
}

void filter_reset(TiltFilter *f, float angle)
{
    *f=(TiltFilter){.angle=angle, .p00=1, .p11=1};
}

// Kalman 2 trạng thái góc/bias. Giảm trọng số gia tốc khi độ lớn lệch khỏi 1 g.
float filter_step(TiltFilter *f, float accel_deg, float gyro_dps, float norm_g, float dt)
{
    float a=f->p00 + dt*(dt*f->p11-f->p10-f->p01+.001f);
    float b=f->p01-dt*f->p11, c=f->p10-dt*f->p11, d=f->p11+.003f*dt;
    float dev=norm_g-1;
    float variance=.03f*fminf(40,1+250*dev*dev);
    float k0=a/(a+variance), k1=c/(a+variance);
    f->angle+=dt*(gyro_dps-f->bias);
    float innovation=remainderf(accel_deg-f->angle,360);
    f->angle+=k0*innovation;
    f->bias+=k1*innovation;
    f->p00=(1-k0)*a;
    f->p01=(1-k0)*b;
    f->p10=c-k1*a;
    f->p11=d-k1*b;
    return f->angle;
}

static float integrate(float i, float delta, float base, float max_i, float max_output)
{
    float candidate=limit(i+delta,max_i);
    float effort=base+candidate;
    if ((effort>max_output && delta>0) || (effort< -max_output && delta<0)) return i;
    return candidate;
}

void control_reset(Controller *c, double l, double r, float trim)
{
    double pos=(l+r)*.5;
    *c=(Controller){.target=pos,.heading=l-r,.prev_position=pos,.lean_ref=trim};
}

Output control_step(Controller *c, Gains g, Direction dir, bool full, double l, double r,
                    float pitch, float rate, float dt)
{
    if (!full) dir=HOLD;
    double pos=(l+r)*.5, diff=l-r;
    bool moving=dir==FORWARD || dir==BACK;
    bool was_moving=c->last==FORWARD || c->last==BACK;
    if (dir!=c->last && !(moving && was_moving)) {
        // Chot huong & diem dung moi, giu lai speed_i (do bu lech trong tam da hoc).
        c->target=pos;
        c->heading=diff;
        c->drive_speed=0;
    }
    c->last=dir;
    if (moving)
        c->drive_speed=approach(c->drive_speed,dir==FORWARD?DRIVE_CPS:-DRIVE_CPS,ACCEL_CPS2*dt);
    else
        c->drive_speed=approach(c->drive_speed,0,ACCEL_CPS2*dt);

    // Uoc luong toc do encoder muot o 250 Hz (dong bo truc tiep voi ngat INT, khong tre 3 tang).
    float raw_cps=(float)(pos-c->prev_position)/dt;
    c->prev_position=pos;
    c->speed+=(raw_cps-c->speed)*dt/(.030f+dt);
    c->speed_ref=full?c->drive_speed:0;

    // 1. Vong goc dung thang (Upright PD) - loc gyro 14 ms chong rung tan so cao tu hop so
    c->gyro_filtered+=(rate-c->gyro_filtered)*dt/(.014f+dt);
    float angle_err=pitch-g.trim;
    float u_angle=g.kp*angle_err+g.kd*c->gyro_filtered;
    c->angle_i=integrate(c->angle_i,g.ki*angle_err*dt,u_angle,.25f,DUTY_LIMIT);
    u_angle+=c->angle_i;

    // 2. Vong khoa banh & tu bu lech trong tam (Parallel Velocity PI)
    //    Kv = g.sp * 0.05 (phanh toc do); Kpos = g.si * 0.05 (giu vi tri + tu bu lech pin len toi +-6 do)
    float u_vel=0;
    if (full) {
        float kv=g.sp*.05f;
        float kpos=g.si*.05f;
        float speed_err=c->speed-c->speed_ref;
        if (!c->saturated && fabsf(pitch)<12.0f && fabsf(c->speed)<900.0f) {
            float max_pos_i=kpos>1e-6f?.14f/kpos:0;
            c->speed_i=limit(c->speed_i+speed_err*dt,max_pos_i);
        }
        float pos_scale=moving?1.0f:fmaxf(0.0f,g.pos);
        u_vel=limit(kv*speed_err+kpos*pos_scale*c->speed_i,.45f);
    }
    c->lean_ref=g.kp>1e-4f?limit(g.trim-u_vel/g.kp,10.0f):g.trim;

    float raw=u_angle+u_vel;
    float base=limit(raw,DUTY_LIMIT);
    c->saturated=fabsf(raw)>=DUTY_LIMIT;

    // 3. Vi sai giu thang huong 2 banh (trai/phai doc lap) & re bang dien thoai
    float yaw=0;
    if (dir==LEFT) yaw=-YAW_LIMIT;
    else if (dir==RIGHT) yaw=YAW_LIMIT;
    else if (full) yaw=limit(.0008f*(float)(c->heading-diff),.05f);
    c->steer=approach(c->steer,yaw,.50f*dt);
    float turn=limit(c->steer,DUTY_LIMIT-fabsf(base));
    return (Output){base+turn,base-turn};
}
