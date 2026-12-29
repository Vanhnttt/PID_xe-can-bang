// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_INT_PIN 16
#define LEFT_A 34
#define LEFT_B 35
#define RIGHT_A 36
#define RIGHT_B 39
#define LEFT_PWM 25
#define LEFT_IN1 26
#define LEFT_IN2 27
#define RIGHT_PWM 23
#define RIGHT_IN1 19
#define RIGHT_IN2 18
#define IMU_AXIS_Y 1
#define IMU_SIGN 1
// Goc lech co khi cua MPU: giu nguyen -8.45f y het ban dang chay tren ESP32.
#define MPU_PITCH_OFFSET (-8.45f)
#define LEFT_MOTOR_SIGN (-1)
#define RIGHT_MOTOR_SIGN 1
#define LEFT_ENCODER_SIGN 1
#define RIGHT_ENCODER_SIGN (-1)
// Xung 4x trên một vòng bánh. Để 1/1 khi hai cụm motor/encoder giống nhau.
// Nếu khác nhau, điền cả hai giá trị đo được. Bộ điều khiển dùng xung tương đương bánh trái.
#define LEFT_CPR 1.0f
#define RIGHT_CPR 1.0f
#define DUTY_LIMIT 0.85f
#define DRIVE_CPS 220.0f
#define HOLD_CPS 350.0f
#define ACCEL_CPS2 220.0f
#define LEAN_LIMIT 6.0f
#define DRIVE_LEAN_LIMIT 3.0f
#define YAW_LIMIT 0.055f
#define DEAD_ZONE 0.008f
#define LEFT_FRICTION 0.016f
#define RIGHT_FRICTION 0.016f
#define COMMAND_TTL_US 350000
#define AP_NAME "Robot-ESP32"
#define AP_PASSWORD "Robot8266"
// 1 = Tu dong hieu chuan gyro va can bang dung yen giu vi tri (khong can bam web).
// 0 = Che do day du, dieu khien/bat can bang tu dien thoai qua Wi-Fi.
#define AUTO_BALANCE_ONLY 1
// Thứ tự Kp góc, Ki góc, Kd góc, Kp vị trí (hệ số giữ chỗ), Kp tốc độ (sp), Ki tốc độ (si), trim (độ).
// Ban triet rung tai cho cho pin day 12.1V: bu ma sat nhe (0.016/0.045), loc gyro 14ms, khoa gon ~1cm.
#define INITIAL_GAINS {0.035f, 0.0f, 0.0015f, 1.0f, 0.0090f, 0.0015f, 0.88f}
