// SPDX-License-Identifier: GPL-3.0-only
#include <math.h>
#include <stdio.h>
#include "board.h"
#include "robot.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

_Static_assert(configTICK_RATE_HZ==1000,"Use sdkconfig.defaults: FreeRTOS tick = 1000 Hz");
typedef struct {
    Action action;
    Gains gains;
    Direction dir;
    int64_t stamp;
    unsigned sequence;
} Inbox;
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static Inbox inbox;
static Status published={.state=WAIT_CAL,.full=true,.gains=INITIAL_GAINS,.fault=""};
static bool sensors_ok;

Status robot_status(void)
{
    portENTER_CRITICAL(&lock);
    Status s=published;
    portEXIT_CRITICAL(&lock);
    return s;
}

bool robot_action(Action a, Gains g)
{
    portENTER_CRITICAL(&lock);
    State state=published.state;
    bool allow=a==STOP || (inbox.action==NONE && (
        (a==CAL && state!=BALANCING && state!=CALIBRATING) ||
        (a==SET_GAINS && (state==READY || state==BALANCING) && gains_valid(g)) ||
        (state==READY && (a==ARM || a==FULL || a==ANGLE_ONLY))));
    if (allow) {
        inbox.action=a;
        inbox.gains=g;
        inbox.dir=HOLD;
    }
    portEXIT_CRITICAL(&lock);
    return allow;
}

bool robot_drive(Direction d, unsigned epoch, unsigned sequence)
{
    portENTER_CRITICAL(&lock);
    bool allow=published.state==BALANCING && published.full && inbox.action==NONE &&
        epoch==published.epoch && sequence>inbox.sequence;
    if (allow) {
        inbox.dir=d;
        inbox.stamp=esp_timer_get_time();
        inbox.sequence=sequence;
    }
    portEXIT_CRITICAL(&lock);
    return allow;
}

static void off(Status *s, State next, const char *reason)
{
    s->pwm=(Output){0,0};
    motors_coast();
    s->state=next;
    s->fault=reason;
    s->dir=HOLD;
    s->epoch=s->sequence=0;
    s->ref=s->speed=s->speed_ref=0;
}

// Một tác vụ duy nhất ghi motor. Web chỉ gửi yêu cầu và đọc bản chụp trạng thái.
static void control_task(void *unused)
{
    Status s=robot_status();
    Controller ctl={0};
    TiltFilter filter;
    bool seeded=false;
    int prev_l=0,prev_r=0;
    bool have_encoder=false;
    int64_t cal_l=0,cal_r=0;
    float sum_a=0,sum_g=0,zero_a=MPU_PITCH_OFFSET,zero_g=0;
    (void)cal_l; (void)cal_r; (void)sum_a;
    bool calibrated=false;
    bool manual_cal=false;
    bool auto_paused=false;
    unsigned upright_ticks=0;
    unsigned bad_ticks=0;
    unsigned irq_miss=0;
    bool irq_seen=false;
    int64_t last_irq_warn=0;
    State prev_logged_state=WAIT_CAL;
    if (sensors_ok && sensors_attach_isr(xTaskGetCurrentTaskHandle())!=ESP_OK) {
        sensors_ok=false;
    }
    int64_t previous=esp_timer_get_time();
    for (;;) {
        if (!sensors_ok) {
            vTaskDelay(pdMS_TO_TICKS(50));
        } else {
            // Cho xung ngat phan cung tu chan INT (GPIO 16, 250 Hz / 4 ms).
            uint32_t got_irq=ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(20));
            if (got_irq) {
                irq_miss=0;
                if (!irq_seen) {
                    irq_seen=true;
                    ESP_LOGI("robot","Da nhan xung ngat INT GPIO %d thanh cong!",MPU_INT_PIN);
                }
            } else {
                irq_miss++;
                int64_t tnow=esp_timer_get_time();
                if (tnow-last_irq_warn>2000000) {
                    last_irq_warn=tnow;
                    ESP_LOGW("robot","Chua thay xung ngat INT tren GPIO %d (count=%lu) - kiem tra day D16->INT",
                             MPU_INT_PIN,(unsigned long)sensors_irq_count());
                }
            }
        }
        int64_t now=esp_timer_get_time();
        float dt=(now-previous)*1e-6f;
        previous=now;
        bool timing=dt<.001f || dt>.025f;
        if (timing) dt=.004f;
        portENTER_CRITICAL(&lock);
        Inbox cmd=inbox;
        inbox.action=NONE;
        portEXIT_CRITICAL(&lock);

        if (cmd.action==STOP) {
            auto_paused=true;
            if (s.state==BALANCING) off(&s,READY,"");
            else if (s.state==CALIBRATING) off(&s,WAIT_CAL,"");
        }
        int raw_l=0,raw_r=0;
        Sample m={0};
        bool ok=sensors_ok && irq_miss<5 && sensors_read(&m,&raw_l,&raw_r)==ESP_OK;
        if (!ok) {
            if (++bad_ticks>=10 || !sensors_ok || irq_miss>=5) {
                if (s.state!=FAULT)
                    off(&s,FAULT,!sensors_ok?"Khoi tao cam bien - kiem tra day va reset":
                                 irq_miss>=5?"Mat xung ngat INT GPIO 16 - kiem tra day D16->INT":
                                 "Mat mau IMU/encoder");
                seeded=false;
                upright_ticks=0;
            }
        } else {
            bad_ticks=0;
            // Tích lũy bằng delta modulo 32 bit để số đếm không nhảy khi bộ đếm dài tràn.
            if (have_encoder) {
                s.left+=(int64_t)LEFT_ENCODER_SIGN*(int32_t)((uint32_t)raw_l-(uint32_t)prev_l);
                s.right+=(int64_t)RIGHT_ENCODER_SIGN*(int32_t)((uint32_t)raw_r-(uint32_t)prev_r);
            }
            have_encoder=true;
            prev_l=raw_l;
            prev_r=raw_r;
            if (!seeded) {filter_reset(&filter,m.pitch-zero_a);seeded=true;}
            s.pitch=filter_step(&filter,m.pitch-zero_a,m.rate-zero_g,m.norm,dt);
            s.rate=m.rate-zero_g-filter.bias;
#if AUTO_BALANCE_ONLY
            // Tự hiệu chuẩn gyro ngay khi bật nguồn (không cần dựng thẳng trước).
            if (!auto_paused && !calibrated && (s.state==WAIT_CAL || s.state==FAULT)) {
                cmd.action=CAL;
                manual_cal=false;
            } else if (cmd.action==CAL) {
                // Neu nguoi dung bam nut "Hieu chuan" tren web -> chot luon goc dung hien tai lam 0 do!
                manual_cal=true;
            }
#endif
            if (cmd.action==CAL && s.state!=BALANCING) {
                auto_paused=false;
                off(&s,CALIBRATING,"");
                s.progress=0;
                sum_a=sum_g=0;
                cal_l=s.left;
                cal_r=s.right;
            }
            if (s.state==CALIBRATING) {
#if AUTO_BALANCE_ONLY
                if (m.max_gyro>15.0f) {
                    s.progress=0;
                    sum_a=0;
                    sum_g=0;
                } else {
                    sum_a+=m.pitch;
                    sum_g+=m.rate;
                    if (++s.progress>=250) {
                        zero_a=manual_cal?(sum_a/250.0f):MPU_PITCH_OFFSET;
                        zero_g=sum_g/250.0f;
                        calibrated=true;
                        manual_cal=false;
                        filter_reset(&filter,m.pitch-zero_a);
                        s.pitch=filter.angle;
                        s.rate=m.rate-zero_g;
                        off(&s,READY,"");
                        ESP_LOGI("robot","Hieu chuan xong (zero_a=%.2f, zero_g=%.2f, pitch=%.2f) -> dung thang xe de can bang",zero_a,zero_g,s.pitch);
                    }
                }
#else
                if (m.up_fraction<.94f || fabsf(m.pitch)>15 || m.max_gyro>5 || fabsf(m.norm-1)>.12f ||
                    s.left!=cal_l || s.right!=cal_r) {
                    off(&s,FAULT,"Xe dong hoac lech - giu thang roi can lai");
                } else {
                    sum_a+=m.pitch;
                    sum_g+=m.rate;
                    if (++s.progress==400) {
                        zero_a=sum_a/400;
                        zero_g=sum_g/400;
                        calibrated=true;
                        filter_reset(&filter,m.pitch-zero_a);
                        s.pitch=filter.angle;
                        s.rate=m.rate-zero_g;
                        off(&s,READY,"");
                    }
                }
#endif
            }
            double l=(double)s.left, r=(double)s.right*LEFT_CPR/RIGHT_CPR;
#if AUTO_BALANCE_ONLY
            // Tu bat can bang khi dung thang trong +-6 do va giu yen (~0.25s) - tranh kich hoat luc con nghieng 14 do.
            if (!auto_paused && calibrated && (s.state==READY || s.state==FAULT) && cmd.action==NONE) {
                if (fabsf(s.pitch)<=6.0f && fabsf(s.rate)<15.0f && m.up_fraction>.92f) {
                    if (++upright_ticks>=60) {
                        upright_ticks=0;
                        s.state=READY;
                        cmd.action=ARM;
                    }
                } else {
                    upright_ticks=0;
                }
            }
#endif
            if (cmd.action==SET_GAINS && (s.state==READY || s.state==BALANCING)) {
                s.gains=cmd.gains;
                s.revision++;
            }
            if (s.state==READY) {
                if (cmd.action==FULL || cmd.action==ANGLE_ONLY) s.full=cmd.action==FULL;
                if (cmd.action==ARM) {
                    auto_paused=false;
                    bool ok_arm=AUTO_BALANCE_ONLY
                        ? (fabsf(s.pitch)<=6.0f && fabsf(s.rate)<15.0f && m.up_fraction>.92f)
                        : (fabsf(s.pitch)<=6 && fabsf(m.pitch-zero_a)<=6 && fabsf(s.rate)<5 &&
                           fabsf(m.norm-1)<.12f && m.up_fraction>.94f);
                    if (ok_arm) {
                        s.state=BALANCING;
                        s.fault="";
                        s.epoch=esp_random()|1U;
                        cmd.dir=HOLD;
                        cmd.sequence=0;
                        portENTER_CRITICAL(&lock);
                        inbox.dir=HOLD;
                        inbox.sequence=0;
                        portEXIT_CRITICAL(&lock);
                        control_reset(&ctl,l,r,s.gains.trim);
                        ESP_LOGI("robot","BAT CAN BANG (pitch=%.2f, mode=%s)",s.pitch,s.full?"FULL":"ANGLE_ONLY");
                    } else s.fault="Giu xe thang va yen truoc khi bat";
                }
            }
            if (s.state==BALANCING) {
                if (fabsf(s.pitch)>45.0f || !isfinite(s.pitch) || !isfinite(s.rate)) {
                    off(&s,FAULT,"Nga / goc vuot gioi han");
                    upright_ticks=0;
                    ESP_LOGW("robot","Nga (pitch=%.2f) -> tat motor",s.pitch);
                } else {
                    s.dir=s.full?live_direction(cmd.dir,cmd.stamp,esp_timer_get_time()):HOLD;
                    s.sequence=cmd.sequence;
                    s.pwm=control_step(&ctl,s.gains,s.dir,s.full,l,r,s.pitch,s.rate,dt);
                    s.ref=ctl.lean_ref;
                    s.speed=ctl.speed;
                    s.speed_ref=ctl.speed_ref;
                    if (isfinite(s.pwm.left) && isfinite(s.pwm.right) && isfinite(s.pitch))
                        motors_write(s.pwm);
                    else off(&s,FAULT,"Loi tinh toan");
                }
            }
        }
        if (s.state!=prev_logged_state) {
            ESP_LOGI("robot","STATE %d -> %d (%s)",prev_logged_state,s.state,s.fault);
            prev_logged_state=s.state;
        }
        portENTER_CRITICAL(&lock);
        published=s;
        portEXIT_CRITICAL(&lock);
    }
}

void app_main(void)
{
    motors_init();
    motors_coast();
    sensors_ok=sensors_init()==ESP_OK;
    web_start();
    if (xTaskCreatePinnedToCore(control_task,"balance",6144,NULL,10,NULL,1)!=pdPASS)
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    ESP_LOGI("robot","Wi-Fi %s | http://192.168.4.1",AP_NAME);
    // CSV ở 10 Hz bên ngoài vòng PID (Serial Monitor 115200).
    puts("ms,state,pitch_deg,gyro_dps,ref_deg,speed_cps,target_cps,left,right,pwmL,pwmR");
    for (;;) {
        Status s=robot_status();
        printf("%lld,%d,%.3f,%.2f,%.3f,%.2f,%.2f,%lld,%lld,%.4f,%.4f\n",
            (long long)(esp_timer_get_time()/1000),s.state,s.pitch,s.rate,s.ref,s.speed,s.speed_ref,
            (long long)s.left,(long long)s.right,s.pwm.left,s.pwm.right);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
