// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "control.h"
typedef struct {float pitch, rate, norm, up_fraction, max_gyro;} Sample;
void motors_init(void);
void motors_write(Output pwm);
void motors_coast(void);
esp_err_t sensors_init(void);
esp_err_t sensors_attach_isr(TaskHandle_t task);
uint32_t sensors_irq_count(void);
esp_err_t sensors_read(Sample *s, int *left, int *right);
