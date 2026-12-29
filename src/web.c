// SPDX-License-Identifier: GPL-3.0-only
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <errno.h>
#include "robot.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "panel.h"

static esp_err_t reply(httpd_req_t *r,const char *code,const char *message)
{
    httpd_resp_set_status(r,code);
    return httpd_resp_sendstr(r,message);
}

static esp_err_t home(httpd_req_t *r)
{
    httpd_resp_set_type(r,"text/html; charset=utf-8");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    return httpd_resp_sendstr(r,panel);
}

static esp_err_t status(httpd_req_t *r)
{
    Status s=robot_status();
    const char *states[]={"WAIT_CAL","CALIBRATING","READY","BALANCING","FAULT"};
    const char *directions[]={"Giữ vị trí","Tiến","Lùi","Trái","Phải"};
    char json[800];
    int len=snprintf(json,sizeof(json),
        "{\"state\":\"%s\",\"fault\":\"%s\",\"progress\":%u,\"full\":%d,\"motion\":\"%s\","
        "\"epoch\":%u,\"seq\":%u,\"rev\":%u,\"pitch\":%.2f,\"rate\":%.2f,"
        "\"l\":%lld,\"r\":%lld,\"ref\":%.2f,\"speed\":%.2f,\"speedRef\":%.2f,"
        "\"pwm\":[%.3f,%.3f],\"g\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f]}",
        states[s.state],s.fault,s.progress,s.full,directions[s.dir],s.epoch,s.sequence,s.revision,
        s.pitch,s.rate,(long long)s.left,(long long)s.right,s.ref,s.speed,s.speed_ref,
        s.pwm.left,s.pwm.right,s.gains.kp,s.gains.ki,s.gains.kd,s.gains.pos,s.gains.sp,s.gains.si,s.gains.trim);
    if(len<0 || len>=(int)sizeof(json)) return reply(r,"500 Internal Server Error","Status");
    httpd_resp_set_type(r,"application/json");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    return httpd_resp_send(r,json,len);
}

static bool number(const char *query,const char *key,unsigned *value)
{
    char buf[16],*end;
    if(httpd_query_key_value(query,key,buf,sizeof(buf))!=ESP_OK || buf[0]<'0' || buf[0]>'9') return false;
    errno=0;
    unsigned long n=strtoul(buf,&end,10);
    if(errno || *end || n>UINT_MAX) return false;
    *value=(unsigned)n;
    return true;
}

static bool gains_query(const char *query,Gains *g)
{
    const char *keys[]={"kp","ki","kd","pos","sp","si","trim"};
    float *out[]={&g->kp,&g->ki,&g->kd,&g->pos,&g->sp,&g->si,&g->trim};
    for(int i=0;i<7;i++) {
        char buf[24],*end;
        if(httpd_query_key_value(query,keys[i],buf,sizeof(buf))!=ESP_OK) return false;
        *out[i]=strtof(buf,&end);
        if (end==buf || *end) return false;
    }
    return gains_valid(*g);
}

static esp_err_t command(httpd_req_t *r)
{
    char header[4], q[240], op[12];
    if(httpd_req_get_hdr_value_str(r,"X-Robot-Control",header,sizeof(header))!=ESP_OK || strcmp(header,"1"))
        return reply(r,"403 Forbidden","Header");
    if(httpd_req_get_url_query_str(r,q,sizeof(q))!=ESP_OK ||
       httpd_query_key_value(q,"op",op,sizeof(op))!=ESP_OK) return reply(r,"400 Bad Request","Thieu lenh");
    Gains g=INITIAL_GAINS;
    bool accepted=false;
    if(!strcmp(op,"drive")) {
        char d[3];
        unsigned epoch,seq;
        if(httpd_query_key_value(q,"d",d,sizeof(d))!=ESP_OK || strlen(d)!=1 ||
           !number(q,"epoch",&epoch) || !number(q,"seq",&seq)) return reply(r,"400 Bad Request","Sai goi lenh");
        static const char dirs[]="hfblr";
        const char *p=strchr(dirs,d[0]);
        if (!p) return reply(r,"400 Bad Request","Sai huong");
        accepted=robot_drive((Direction)(p-dirs),epoch,seq);
    } else {
        Action a=NONE;
        if (!strcmp(op,"cal")) a=CAL;
        else if (!strcmp(op,"arm")) a=ARM;
        else if (!strcmp(op,"stop")) a=STOP;
        else if (!strcmp(op,"full")) a=FULL;
        else if (!strcmp(op,"angle")) a=ANGLE_ONLY;
        else if (!strcmp(op,"default")) a=SET_GAINS;
        else if (!strcmp(op,"gains") && gains_query(q,&g)) a=SET_GAINS;
        if(a==NONE) return reply(r,"400 Bad Request","Sai lenh hoac he so");
        accepted=robot_action(a,g);
    }
    return accepted?reply(r,"202 Accepted","OK"):reply(r,"409 Conflict","Kiem tra trang thai xe");
}

void web_start(void)
{
    esp_err_t e=nvs_flash_init();
    if (e==ESP_ERR_NVS_NO_FREE_PAGES || e==ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e=nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_create_default_wifi_ap()?ESP_OK:ESP_FAIL);
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    wifi_config_t cfg={.ap={.ssid=AP_NAME,.password=AP_PASSWORD,.channel=1,
                            .max_connection=4,.authmode=WIFI_AUTH_WPA2_PSK}};
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,&cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    httpd_handle_t server=NULL;
    httpd_config_t http=HTTPD_DEFAULT_CONFIG();
    http.core_id=0;
    http.lru_purge_enable=true;
    ESP_ERROR_CHECK(httpd_start(&server,&http));
    const httpd_uri_t routes[]={
        {.uri="/",.method=HTTP_GET,.handler=home},
        {.uri="/status",.method=HTTP_GET,.handler=status},
        {.uri="/cmd",.method=HTTP_POST,.handler=command}
    };
    for(size_t i=0;i<sizeof(routes)/sizeof(routes[0]);i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server,&routes[i]));
}
