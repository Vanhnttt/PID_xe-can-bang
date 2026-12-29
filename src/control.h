// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "config.h"

typedef enum { HOLD, FORWARD, BACK, LEFT, RIGHT } Direction;
typedef struct {float kp, ki, kd, pos, sp, si, trim;} Gains;
typedef struct {
    float angle, bias, p00, p01, p10, p11;
} TiltFilter;
typedef struct {
    double target, heading, prev_position;
    float drive_speed, speed, speed_ref, lean_goal, lean_ref, gyro_filtered;
    float angle_i, speed_i, steer, speed_clock, pos_clock;
    bool saturated;
    Direction last;
} Controller;
typedef struct { float left, right; } Output;
bool gains_valid(Gains g);
Direction live_direction(Direction cmd, int64_t stamp, int64_t now);
void filter_reset(TiltFilter *f, float angle);
float filter_step(TiltFilter *f, float accel_deg, float gyro_dps, float norm_g, float dt);
void control_reset(Controller *c, double l, double r, float trim);
Output control_step(Controller *c, Gains g, Direction dir, bool full, double l, double r,
                    float pitch, float rate, float dt);
