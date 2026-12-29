// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "control.h"
typedef enum { WAIT_CAL, CALIBRATING, READY, BALANCING, FAULT } State;
typedef enum { NONE, CAL, ARM, STOP, FULL, ANGLE_ONLY, SET_GAINS } Action;
typedef struct {
    State state;
    const char *fault;
    bool full;
    unsigned progress, epoch, sequence, revision;
    int64_t left, right;
    float pitch, rate, speed, ref, speed_ref;
    Output pwm;
    Direction dir;
    Gains gains;
} Status;
Status robot_status(void);
bool robot_action(Action a, Gains g);
bool robot_drive(Direction d, unsigned epoch, unsigned sequence);
void web_start(void);
