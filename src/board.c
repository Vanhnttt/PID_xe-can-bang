// SPDX-License-Identifier: GPL-3.0-only
#include <math.h>
#include "board.h"
#include "esp_check.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CHECK_SENSOR(call) ESP_RETURN_ON_ERROR((call),"board","%s",#call)

static i2c_master_dev_handle_t imu;
static pcnt_unit_handle_t enc[2];
static const int in1[]={LEFT_IN1,RIGHT_IN1}, in2[]={LEFT_IN2,RIGHT_IN2};
static int direction[2];
static TaskHandle_t imu_task;
static volatile uint32_t imu_irq_hits;

static void IRAM_ATTR mpu_isr(void *arg)
{
    (void)arg;
    imu_irq_hits++;
    BaseType_t woken=pdFALSE;
    if (imu_task) vTaskNotifyGiveFromISR(imu_task,&woken);
    if (woken) portYIELD_FROM_ISR();
}

esp_err_t sensors_attach_isr(TaskHandle_t task)
{
    imu_task=task;
    gpio_config_t cfg={
        .pin_bit_mask=1ULL<<MPU_INT_PIN,
        .mode=GPIO_MODE_INPUT,
        .pull_up_en=GPIO_PULLUP_DISABLE,
        .pull_down_en=GPIO_PULLDOWN_ENABLE,
        .intr_type=GPIO_INTR_POSEDGE
    };
    CHECK_SENSOR(gpio_config(&cfg));
    esp_err_t err=gpio_install_isr_service(0);
    if (err!=ESP_OK && err!=ESP_ERR_INVALID_STATE) CHECK_SENSOR(err);
    CHECK_SENSOR(gpio_isr_handler_add(MPU_INT_PIN,mpu_isr,NULL));
    ESP_LOGI("board","Da bat ngat ngoai MPU INT tren GPIO %d (250 Hz)",MPU_INT_PIN);
    return ESP_OK;
}

uint32_t sensors_irq_count(void)
{
    return imu_irq_hits;
}

void motors_init(void)
{
    gpio_config_t cfg={
        .mode=GPIO_MODE_OUTPUT, .pin_bit_mask=(1ULL<<LEFT_PWM)|(1ULL<<RIGHT_PWM)|
        (1ULL<<LEFT_IN1)|(1ULL<<RIGHT_IN1)|(1ULL<<LEFT_IN2)|(1ULL<<RIGHT_IN2)
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    ledc_timer_config_t timer={
        .speed_mode=LEDC_LOW_SPEED_MODE, .duty_resolution=LEDC_TIMER_10_BIT,
        .timer_num=LEDC_TIMER_0, .freq_hz=20000, .clk_cfg=LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for (int i=0;i<2;i++) {
        ledc_channel_config_t ch={
            .gpio_num=i?RIGHT_PWM:LEFT_PWM,.speed_mode=LEDC_LOW_SPEED_MODE,.channel=i,
            .timer_sel=LEDC_TIMER_0,.duty=0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    }
}

static void duty(int channel, unsigned value)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE,channel,value));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE,channel));
}

static void wheel(int i, float effort, float friction)
{
    int sign=(effort>DEAD_ZONE)-(effort< -DEAD_ZONE);
    if (sign!=direction[i]) {
        duty(i,0);
        if (sign==0) {
            // TB6612 Short Brake (IN1=1, IN2=1): khoa phanh dien tu giu nguyen banh khi da can bang.
            gpio_set_level(in1[i],1);
            gpio_set_level(in2[i],1);
        } else {
            gpio_set_level(in1[i],sign>0);
            gpio_set_level(in2[i],sign<0);
        }
        direction[i]=sign;
    }
    float mag=fabsf(effort);
    if (sign) mag+=friction*fminf(1,(mag-DEAD_ZONE)/.045f);
    duty(i,sign?(unsigned)lroundf(1023*fminf(mag,DUTY_LIMIT)):0);
}

void motors_write(Output pwm)
{
    wheel(0,pwm.left*LEFT_MOTOR_SIGN,LEFT_FRICTION);
    wheel(1,pwm.right*RIGHT_MOTOR_SIGN,RIGHT_FRICTION);
}

void motors_coast(void)
{
    for (int i=0;i<2;i++) {
        duty(i,0);
        gpio_set_level(in1[i],0);
        gpio_set_level(in2[i],0);
        direction[i]=99;
    }
}

static esp_err_t encoder_init(int i, int a, int b)
{
    pcnt_unit_config_t cfg={.low_limit=-30000,.high_limit=30000,.flags.accum_count=1};
    CHECK_SENSOR(pcnt_new_unit(&cfg,&enc[i]));
    pcnt_glitch_filter_config_t filter={.max_glitch_ns=1000};
    CHECK_SENSOR(pcnt_unit_set_glitch_filter(enc[i],&filter));
    for (int phase=0;phase<2;phase++) {
        pcnt_channel_handle_t channel;
        pcnt_chan_config_t ch={.edge_gpio_num=phase?b:a,.level_gpio_num=phase?a:b};
        CHECK_SENSOR(pcnt_new_channel(enc[i],&ch,&channel));
        CHECK_SENSOR(pcnt_channel_set_edge_action(channel,
            phase?PCNT_CHANNEL_EDGE_ACTION_INCREASE:PCNT_CHANNEL_EDGE_ACTION_DECREASE,
            phase?PCNT_CHANNEL_EDGE_ACTION_DECREASE:PCNT_CHANNEL_EDGE_ACTION_INCREASE));
        CHECK_SENSOR(pcnt_channel_set_level_action(channel,PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                       PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    }
    CHECK_SENSOR(pcnt_unit_add_watch_point(enc[i],30000));
    CHECK_SENSOR(pcnt_unit_add_watch_point(enc[i],-30000));
    CHECK_SENSOR(pcnt_unit_enable(enc[i]));
    CHECK_SENSOR(pcnt_unit_clear_count(enc[i]));
    CHECK_SENSOR(pcnt_unit_start(enc[i]));
    return ESP_OK;
}

static esp_err_t reg_write(uint8_t reg, uint8_t value)
{
    uint8_t data[]={reg,value};
    CHECK_SENSOR(i2c_master_transmit(imu,data,2,20));
    return ESP_OK;
}

esp_err_t sensors_init(void)
{
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t cfg={
        .i2c_port=0,.sda_io_num=SDA_PIN,.scl_io_num=SCL_PIN,
        .clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,
        .flags.enable_internal_pullup=true
    };
    CHECK_SENSOR(i2c_new_master_bus(&cfg,&bus));
    i2c_device_config_t device={
        .dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x68,.scl_speed_hz=200000
    };
    CHECK_SENSOR(i2c_master_bus_add_device(bus,&device,&imu));
    uint8_t reg=0x75, id=0;
    esp_err_t probe=ESP_FAIL;
    for (int tries=0;tries<5;tries++) {
        probe=i2c_master_transmit_receive(imu,&reg,1,&id,1,50);
        if (probe==ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    CHECK_SENSOR(probe);
    ESP_LOGI("board","MPU WHO_AM_I = 0x%02X",id);
    // Chap nhan MPU6050 goc (0x68/0x69) va cac ban clone/tuong thich pho bien (0x70/0x71/0x72/0x73/0x98).
    bool id_ok=(id==0x68 || id==0x69 || id==0x70 || id==0x71 || id==0x72 || id==0x73 || id==0x98);
    CHECK_SENSOR(id_ok?ESP_OK:ESP_ERR_INVALID_RESPONSE);
    CHECK_SENSOR(reg_write(0x6b,0x80));
    vTaskDelay(pdMS_TO_TICKS(100));
    CHECK_SENSOR(reg_write(0x6b,0x01));
    vTaskDelay(pdMS_TO_TICKS(50));
    CHECK_SENSOR(reg_write(0x1a,2)); // DLPF ~94 Hz (internal 1 kHz)
    CHECK_SENSOR(reg_write(0x1b,8)); // ±500 °/s
    CHECK_SENSOR(reg_write(0x1c,8)); // ±4 g
    CHECK_SENSOR(reg_write(0x19,3)); // SMPLRT_DIV=3 -> 1000/(1+3) = 250 Hz (4 ms/xung ngat INT)
    CHECK_SENSOR(reg_write(0x37,0x10)); // INT active HIGH, push-pull, xung 50us, tu xoa khi doc thanh ghi
    CHECK_SENSOR(reg_write(0x38,1)); // Bat ngat DATA_RDY ra chan INT
    CHECK_SENSOR(encoder_init(0,LEFT_A,LEFT_B));
    CHECK_SENSOR(encoder_init(1,RIGHT_A,RIGHT_B));
    return ESP_OK;
}

static int16_t be16(const uint8_t *p) {return (int16_t)((p[0]<<8)|p[1]);}

esp_err_t sensors_read(Sample *s, int *left, int *right)
{
    uint8_t reg=0x3b, data[14];
    esp_err_t err=i2c_master_transmit_receive(imu,&reg,1,data,sizeof(data),10);
    if (err!=ESP_OK) return err;
    float x=be16(data+0)/8192.f, y=be16(data+2)/8192.f, z=be16(data+4)/8192.f;
    float gx=be16(data+8)/65.5f, gy=be16(data+10)/65.5f, gz=be16(data+12)/65.5f;
    s->norm=sqrtf(x*x+y*y+z*z);
    s->pitch=IMU_SIGN*atan2f(IMU_AXIS_Y?-x:y,z)*57.2957795f;
    s->rate=IMU_SIGN*(IMU_AXIS_Y?gy:gx);
    s->max_gyro=fmaxf(fabsf(gx),fmaxf(fabsf(gy),fabsf(gz)));
    if (s->norm<.05f) return ESP_ERR_INVALID_RESPONSE;
    s->up_fraction=z/s->norm;
    err=pcnt_unit_get_count(enc[0],left);
    return err==ESP_OK?pcnt_unit_get_count(enc[1],right):err;
}
