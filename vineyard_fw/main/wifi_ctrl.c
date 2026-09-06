#include "wifi_ctrl.h"
#include "motor.h"
#include "i2c_scan.h"
#include "mpu6050.h"
#include "encoder.h"
#include "attitude.h"
#include "drive.h"
#include "ota.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "esp_mac.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>

static const char *TAG = "wifi";
static const char *NVS_NS = "vineyard";

// 固件指纹: 烧录后通过 /status 的 fw 字段确认当前跑的是哪个版本,
// 用于区分"新版本已启动" 与 "启动失败自动回滚回旧版本"。
#define FW_FINGERPRINT "mower-enc260"

// ---- STA 状态机 ----
// 用显式状态代替原先"分散 bool + 事件位 + sleep 竞态"的写法, 让任意时刻唯一知道小车处于哪种情况。
typedef enum {
    STA_OFFLINE = 0,  // STA 未连上路由器 (低频重试中 / 等待配网)
    STA_CONNECTING,   // 正在尝试连接 (手动配网或自动重连)
    STA_ONLINE,       // 已连上路由器并拿到 IP
} sta_state_t;

static EventGroupHandle_t wifi_evt;
static char g_ap_ssid[16] = {0};   // AP 热点名 (配网用): Vineyard_XXXX
static volatile sta_state_t s_sta = STA_OFFLINE;
static volatile bool s_ap_client = false;       // 有手机连了热点 (配网现场, 暂停 STA 重连)
static volatile bool s_manual_connect = false;  // 当前连接尝试是手动配网
static volatile bool s_scan_busy = false;       // 正在扫 WiFi (扫描期间暂停自动重连)
static QueueHandle_t s_connect_q = NULL;         // 配网请求队列
static char s_conn_err[96] = {0};                // 最近一次连接失败原因 (页面提示用)
static int s_last_disconnect_reason = 0;
#define WIFI_CONNECTED BIT0
#define WIFI_CONNECT_FAILED BIT1

typedef struct {
    char ssid[33];
    char pass[65];
} connect_req_t;

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t imu_html_start[]   asm("_binary_imu_html_start");
extern const uint8_t imu_html_end[]     asm("_binary_imu_html_end");
extern const uint8_t encoder_html_start[] asm("_binary_encoder_html_start");
extern const uint8_t encoder_html_end[]   asm("_binary_encoder_html_end");
extern const uint8_t pid_html_start[]     asm("_binary_pid_html_start");
extern const uint8_t pid_html_end[]       asm("_binary_pid_html_end");

static const char *wifi_reason_text(int reason);   // 前向声明: 事件处理器(前)与定义(后)共用

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        // STA 接口启动: 用保存的凭据发起连接
        s_sta = STA_CONNECTING;
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        s_last_disconnect_reason = ev->reason;
        s_sta = STA_OFFLINE;
        ESP_LOGW(TAG, "STA disconnected, reason=%d", ev->reason);
        // 手动配网期间掉线 = 尝试失败: 翻译原因给前端, 并唤醒等待中的 wifi_connect_task
        if (s_manual_connect) {
            const char *txt = wifi_reason_text(ev->reason);
            if (txt) {
                snprintf(s_conn_err, sizeof(s_conn_err), "%s", txt);
            } else {
                snprintf(s_conn_err, sizeof(s_conn_err), "连接失败 (错误码 %d)", ev->reason);
            }
            xEventGroupSetBits(wifi_evt, WIFI_CONNECT_FAILED);
        }
        // 不在此立刻重连: 由 wifi_reconnect_task 低频重试, 避免抢 AP beacon/省电
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "WiFi connected, IP: " IPSTR, IP2STR(&evt->ip_info.ip));
        s_sta = STA_ONLINE;
        xEventGroupSetBits(wifi_evt, WIFI_CONNECTED);
        s_conn_err[0] = 0;   // 连上后清掉历史失败原因
        s_last_disconnect_reason = 0;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)data;
        ESP_LOGI(TAG, "AP station " MACSTR " connected (aid=%d)", MAC2STR(ev->mac), ev->aid);
        s_ap_client = true;
        // 配网手机在场时取消正在进行的 STA 连接 (若已连上则保留, 同信道可共存)
        if (s_sta == STA_CONNECTING) {
            s_sta = STA_OFFLINE;
            esp_wifi_disconnect();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)data;
        ESP_LOGI(TAG, "AP station " MACSTR " disconnected", MAC2STR(ev->mac));
        s_ap_client = false;
    }
}

/**
 * STA 掉线后的低频重连守护:
 * 每 3s 检查一次, 未连接且不在配网页扫描期间才发起连接。
 */
static void wifi_reconnect_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        if (s_sta == STA_ONLINE)   continue;   // 已连上
        if (s_sta == STA_CONNECTING) continue; // 已有连接在途, 别叠加
        if (s_manual_connect) continue;        // 手动配网进行中
        if (s_scan_busy)         continue;     // 扫描中
        if (s_ap_client)         continue;     // 手机在场, 让位
        // 低频重连 (3s 一次), 避免抢 AP beacon
        s_sta = STA_CONNECTING;
        esp_wifi_connect();
    }
}

/** 读取 NVS 中保存的 WiFi (无则用编译期默认), 供启动与失败恢复使用 */
static void wifi_load_saved_creds(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    strncpy(ssid, CONFIG_WIFI_SSID, ssid_len - 1); ssid[ssid_len - 1] = 0;
    strncpy(pass, CONFIG_WIFI_PASS, pass_len - 1); pass[pass_len - 1] = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = ssid_len; nvs_get_str(h, "ssid", ssid, &len);
        len = pass_len; nvs_get_str(h, "pass", pass, &len);
        nvs_close(h);
    }
}

/** 配网成功后把凭据写入 NVS (失败不写, 保留旧配置) */
static void wifi_save_creds(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "pass", pass);
        nvs_commit(h);
        nvs_close(h);
    }
}

/** 把 ESP32 断开原因码翻译成用户能看懂的话 */
static const char *wifi_reason_text(int reason)
{
    switch (reason) {
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_AUTH_EXPIRE:
        return "认证失败, 请检查 WiFi 密码";
    case WIFI_REASON_NO_AP_FOUND:
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
        return "找不到该 WiFi (信号弱或已隐藏)";
    case WIFI_REASON_BEACON_TIMEOUT:
        return "连接超时, 信号不稳定";
    default:
        return NULL;
    }
}

/**
 * 手动配网执行任务 (异步, 避免 HTTP handler 长时间阻塞):
 * 断开旧连接 -> 用新凭据连接 -> 等待结果:
 *   成功: 写入 NVS, 清空错误
 *   失败: 不覆盖 NVS, 恢复旧配置, 记录原因供 /status 与页面提示
 */
static void wifi_connect_task(void *arg)
{
    connect_req_t req;
    while (xQueueReceive(s_connect_q, &req, portMAX_DELAY) == pdTRUE) {
        if (s_manual_connect) continue;
        s_manual_connect = true;
        s_conn_err[0] = 0;

        // 留 300ms 让 httpd 先把 "OK" 响应发出去, 再断开当前 STA (否则路由页提交会丢响应)
        vTaskDelay(pdMS_TO_TICKS(300));

        char old_ssid[33], old_pass[65];
        wifi_load_saved_creds(old_ssid, sizeof(old_ssid), old_pass, sizeof(old_pass));

        ESP_LOGI(TAG, "Connecting to '%s' ...", req.ssid);
        s_sta = STA_OFFLINE;
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(400));
        wifi_config_t c = { .sta = {{0}} };
        strncpy((char *)c.sta.ssid, req.ssid, 32);
        strncpy((char *)c.sta.password, req.pass, 64);
        esp_wifi_set_config(WIFI_IF_STA, &c);
        // 主动断开产生的 DISCONNECTED 事件已处理完, 此刻清位, 避免误判;
        // 同时清掉"主动断开"阶段可能留下的原因, 只保留真正连接后的失败原因
        xEventGroupClearBits(wifi_evt, WIFI_CONNECTED | WIFI_CONNECT_FAILED);
        s_last_disconnect_reason = 0;
        s_conn_err[0] = 0;
        s_sta = STA_CONNECTING;
        esp_wifi_connect();

        EventBits_t bits = xEventGroupWaitBits(wifi_evt, WIFI_CONNECTED | WIFI_CONNECT_FAILED,
                                               pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));
        if (bits & WIFI_CONNECTED) {
            wifi_save_creds(req.ssid, req.pass);
            s_conn_err[0] = 0;
            ESP_LOGI(TAG, "Connect OK, saved '%s'", req.ssid);
        } else if (bits & WIFI_CONNECT_FAILED) {
            // 具体原因已由事件处理器按 reason 翻译写入 s_conn_err, 兜底一个文案
            if (s_conn_err[0] == 0)
                snprintf(s_conn_err, sizeof(s_conn_err), "连接失败 (错误码 %d)",
                         s_last_disconnect_reason);
            ESP_LOGW(TAG, "Connect failed: %s", s_conn_err);
            // 失败不写 NVS: 恢复旧配置, 之后由 watchdog 或用户重试
            wifi_config_t old = { .sta = {{0}} };
            strncpy((char *)old.sta.ssid, old_ssid, 32);
            strncpy((char *)old.sta.password, old_pass, 64);
            esp_wifi_set_config(WIFI_IF_STA, &old);
        } else {
            snprintf(s_conn_err, sizeof(s_conn_err), "连接超时, 请检查密码和信号后重试");
            ESP_LOGW(TAG, "Connect timeout");
            wifi_config_t old = { .sta = {{0}} };
            strncpy((char *)old.sta.ssid, old_ssid, 32);
            strncpy((char *)old.sta.password, old_pass, 64);
            esp_wifi_set_config(WIFI_IF_STA, &old);
        }
        s_manual_connect = false;
    }
}

static void parse_cmd(const char *act, int speed)
{
    if (speed <= 0) speed = 600;
    if (speed > MOTOR_PWM_MAX) speed = MOTOR_PWM_MAX;
    if (strcmp(act, "up") == 0)      motor_set_all(speed, speed, speed, speed);
    else if (strcmp(act, "down") == 0)  motor_set_all(-speed, -speed, -speed, -speed);
    else if (strcmp(act, "left") == 0)  motor_set_all(-speed, -speed, speed, speed);
    else if (strcmp(act, "right") == 0) motor_set_all(speed, speed, -speed, -speed);
    else if (strcmp(act, "stop") == 0)  motor_stop();
}

static esp_err_t cmd_handler(httpd_req_t *req)
{
    drive_stop();   // /cmd 为开环直通: 先退出闭环, 避免两套控制打架
    char act[16] = {0}, spd_str[8] = {0};
    char query[64]; httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "act", act, sizeof(act));
    httpd_query_key_value(query, "spd", spd_str, sizeof(spd_str));
    parse_cmd(act, atoi(spd_str));
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t stop_handler(httpd_req_t *req) {
    drive_stop(); httpd_resp_sendstr(req, "OK"); return ESP_OK;
}

/** /imu: 返回 IMU 实时监控页面 (HTML) */
static esp_err_t imu_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)imu_html_start, imu_html_end - imu_html_start);
    return ESP_OK;
}

/** /imu/data: 返回 MPU-6050 六轴实时数据 (JSON, 车体坐标系, 已做静态校准时自动补偿) */
static esp_err_t imu_data_handler(httpd_req_t *req)
{
    mpu6050_data_t d;
    if (mpu6050_read_body(&d) != ESP_OK) {
        httpd_resp_sendstr(req, "{\"error\":\"imu_read_failed\"}");
        return ESP_OK;
    }
    char json[192];
    snprintf(json, sizeof(json),
             "{\"ax\":%d,\"ay\":%d,\"az\":%d,\"gx\":%d,\"gy\":%d,\"gz\":%d,\"temp\":%.1f}",
             d.accel_x, d.accel_y, d.accel_z, d.gyro_x, d.gyro_y, d.gyro_z, d.temp_c);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /imu/calib: GET=查询校准状态; POST body "run"/"clear" */
static esp_err_t imu_calib_handler(httpd_req_t *req)
{
    if (req->method == HTTP_POST) {
        char buf[32] = {0};
        int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
        if (len > 0) buf[len] = 0;
        if (strncmp(buf, "clear", 5) == 0) {
            mpu6050_calib_clear();
            httpd_resp_sendstr(req, "{\"ok\":true,\"msg\":\"已清除校准\"}");
            return ESP_OK;
        }
        if (mpu6050_calib_state() == IMU_CALIB_BUSY) {
            httpd_resp_sendstr(req, "{\"ok\":false,\"busy\":true}");
            return ESP_OK;
        }
        esp_err_t e = mpu6050_calib_start();
        if (e != ESP_OK) {
            httpd_resp_sendstr(req, "{\"ok\":false,\"msg\":\"启动失败, IMU 未就绪\"}");
        } else {
            httpd_resp_sendstr(req, "{\"ok\":true,\"busy\":true}");
        }
        return ESP_OK;
    }

    char msg[96];
    mpu6050_calib_msg(msg, sizeof(msg));
    const char *state = "idle";
    switch (mpu6050_calib_state()) {
    case IMU_CALIB_BUSY: state = "busy"; break;
    case IMU_CALIB_OK:   state = "ok";   break;
    case IMU_CALIB_FAIL: state = "fail"; break;
    default: break;
    }
    char json[192];
    snprintf(json, sizeof(json), "{\"state\":\"%s\",\"msg\":\"%s\"}", state, msg);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /attitude: 返回 Mahony 滤波后的姿态 (度); 支持 ?kp=&ki= 运行时调参 */
static esp_err_t attitude_handler(httpd_req_t *req)
{
    char query[64] = {0};
    bool tune = false;
    float kp = 1.0f, ki = 0.0f;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char kp_s[16] = {0}, ki_s[16] = {0};
        if (httpd_query_key_value(query, "kp", kp_s, sizeof(kp_s)) == ESP_OK) { kp = atof(kp_s); tune = true; }
        if (httpd_query_key_value(query, "ki", ki_s, sizeof(ki_s)) == ESP_OK) { ki = atof(ki_s); tune = true; }
    }
    if (tune) attitude_set_gains(kp, ki);

    float roll = 0, pitch = 0, yaw = 0;
    const bool ok = attitude_get(&roll, &pitch, &yaw);
    const float R2D = 57.2957795f;
    char json[160];
    if (ok) {
        snprintf(json, sizeof(json),
                 "{\"ok\":true,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f}",
                 (double)(roll * R2D), (double)(pitch * R2D), (double)(yaw * R2D));
    } else {
        snprintf(json, sizeof(json), "{\"ok\":false}");
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /encoder: 编码器实时监控页 */
static esp_err_t encoder_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)encoder_html_start,
                    encoder_html_end - encoder_html_start);
    return ESP_OK;
}

/** /encoder/data: 返回 4 轮编码器实时数据 (JSON)
 * counts[i] 按 motor_id_t 顺序 (FL,RL,FR,RR), 正交累计脉冲(有符号)
 * 已按 enc_polarity 归一化: 小车前进(up)=正, 后退=负
 * pps: 每秒脉冲; rps: 每秒转数(=pps/PPR); ppr: 当前换算用 PPR
 */
static esp_err_t encoder_data_handler(httpd_req_t *req)
{
    int32_t counts[MOTOR_COUNT];
    float pps[MOTOR_COUNT], rps[MOTOR_COUNT];
    int32_t raw[MOTOR_COUNT];
    uint32_t samples = 0, rd_err = 0;
    encoder_get_counts(counts);
    encoder_get_pps(pps);
    encoder_get_rps(rps);
    encoder_get_raw(raw);
    encoder_get_health(&samples, &rd_err);

    char json[384];
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"ready\":%s,\"ch\":[%d,%d,%d,%d],"
             "\"counts\":[%ld,%ld,%ld,%ld],"
             "\"pps\":[%.1f,%.1f,%.1f,%.1f],"
             "\"rps\":[%.3f,%.3f,%.3f,%.3f],"
             "\"ppr\":%lu,\"raw\":[%ld,%ld,%ld,%ld],"
             "\"samples\":%lu,\"rd_err\":%lu}",
             encoder_is_ready() ? "true" : "false",
             encoder_channel_ok(MOTOR_FL) ? 1 : 0,
             encoder_channel_ok(MOTOR_RL) ? 1 : 0,
             encoder_channel_ok(MOTOR_FR) ? 1 : 0,
             encoder_channel_ok(MOTOR_RR) ? 1 : 0,
             (long)counts[MOTOR_FL], (long)counts[MOTOR_RL],
             (long)counts[MOTOR_FR], (long)counts[MOTOR_RR],
             (double)pps[MOTOR_FL], (double)pps[MOTOR_RL],
             (double)pps[MOTOR_FR], (double)pps[MOTOR_RR],
             (double)rps[MOTOR_FL], (double)rps[MOTOR_RL],
             (double)rps[MOTOR_FR], (double)rps[MOTOR_RR],
             (unsigned long)encoder_get_ppr(),
             (long)raw[MOTOR_FL], (long)raw[MOTOR_RL],
             (long)raw[MOTOR_FR], (long)raw[MOTOR_RR],
             (unsigned long)samples, (unsigned long)rd_err);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /encoder/reset: 将编码器计数清零 (标定/重置用) */
static esp_err_t encoder_reset_handler(httpd_req_t *req)
{
    encoder_reset();
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

/** /encoder/ppr: GET 无参返回当前 PPR; GET ?value=NNN 标定并写 NVS (掉电不丢) */
static esp_err_t encoder_ppr_handler(httpd_req_t *req)
{
    char query[32] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char val[16] = {0};
        if (httpd_query_key_value(query, "value", val, sizeof(val)) == ESP_OK) {
            int ppr = atoi(val);
            if (ppr > 0 && ppr <= 100000) {
                encoder_set_ppr((uint32_t)ppr);
                char resp[48];
                snprintf(resp, sizeof(resp), "OK ppr=%d", ppr);
                httpd_resp_sendstr(req, resp);
                return ESP_OK;
            }
            httpd_resp_sendstr(req, "ERR value range 1..100000");
            return ESP_OK;
        }
    }
    char resp[32];
    snprintf(resp, sizeof(resp), "ppr=%lu", (unsigned long)encoder_get_ppr());
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

/** /vel: 轮速闭环设速 (rps, 归一化坐标系: 小车前进=四轮+, 后退=四轮-) */
static esp_err_t vel_handler(httpd_req_t *req)
{
    float t[MOTOR_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };
    char query[96] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char v[16] = {0};
        if (httpd_query_key_value(query, "fl", v, sizeof(v)) == ESP_OK) t[MOTOR_FL] = atof(v);
        if (httpd_query_key_value(query, "rl", v, sizeof(v)) == ESP_OK) t[MOTOR_RL] = atof(v);
        if (httpd_query_key_value(query, "fr", v, sizeof(v)) == ESP_OK) t[MOTOR_FR] = atof(v);
        if (httpd_query_key_value(query, "rr", v, sizeof(v)) == ESP_OK) t[MOTOR_RR] = atof(v);
    }
    drive_set_velocity(t);
    char json[160];
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"fl\":%.2f,\"rl\":%.2f,\"fr\":%.2f,\"rr\":%.2f}",
             (double)t[MOTOR_FL], (double)t[MOTOR_RL],
             (double)t[MOTOR_FR], (double)t[MOTOR_RR]);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /pid: GET 无参=查询(增益/闭环状态/当前duty); ?kp=&ki=&ff= 运行时调参 */
static esp_err_t pid_handler(httpd_req_t *req)
{
    char query[64] = {0};
    bool tune = false;
    bool want_json = false;
    float kp = 0, ki = 0, ff = 0;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char kp_s[16] = {0}, ki_s[16] = {0}, ff_s[16] = {0}, j_s[8] = {0};
        if (httpd_query_key_value(query, "json", j_s, sizeof(j_s)) == ESP_OK) want_json = true;
        if (httpd_query_key_value(query, "kp", kp_s, sizeof(kp_s)) == ESP_OK) { kp = atof(kp_s); tune = true; }
        if (httpd_query_key_value(query, "ki", ki_s, sizeof(ki_s)) == ESP_OK) { ki = atof(ki_s); tune = true; }
        if (httpd_query_key_value(query, "ff", ff_s, sizeof(ff_s)) == ESP_OK) { ff = atof(ff_s); tune = true; }
    }
    if (!tune && !want_json) {
        // 无参数: 返回 PID 控制台页面; 有 kp/ki/ff/json 参数: 返回 JSON (脚本兼容)
        httpd_resp_set_type(req, "text/html");
        httpd_resp_send(req, (const char *)pid_html_start, pid_html_end - pid_html_start);
        return ESP_OK;
    }
    if (tune) drive_set_pid(kp, ki, ff);

    drive_get_pid(&kp, &ki, &ff);
    int16_t duty[MOTOR_COUNT];
    drive_get_duty(duty);
    char json[256];
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"kp\":%.1f,\"ki\":%.2f,\"ff\":%.1f,\"active\":%s,"
             "\"ticks\":%lu,\"duty\":[%d,%d,%d,%d]}",
             (double)kp, (double)ki, (double)ff, drive_active() ? "true" : "false",
             (unsigned long)drive_get_ticks(),
             duty[MOTOR_FL], duty[MOTOR_RL], duty[MOTOR_FR], duty[MOTOR_RR]);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

/** /reboot: 远程重启 (OTA 失败/异常状态恢复用) */
static esp_err_t reboot_handler(httpd_req_t *req)
{
    drive_stop();
    motor_stop();
    httpd_resp_sendstr(req, "OK, rebooting...");
    vTaskDelay(pdMS_TO_TICKS(300));   // 留时间让响应发出
    esp_restart();
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)index_html_start, index_html_end - index_html_start);
    return ESP_OK;
}

static esp_err_t status_handler(httpd_req_t *req)
{
    char json[384];
    // IMU 检测结果: 找到返回地址+引脚, 未找到返回 "none"
    char imu_str[48];
    if (g_imu_addr != 0) {
        snprintf(imu_str, sizeof(imu_str), "0x%02X sda=%d scl=%d", g_imu_addr, g_imu_sda, g_imu_scl);
    } else {
        snprintf(imu_str, sizeof(imu_str), "none");
    }
    if (s_sta == STA_ONLINE) {
        wifi_ap_record_t ap;
        esp_wifi_sta_get_ap_info(&ap);
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t ip;
        esp_netif_get_ip_info(netif, &ip);
        snprintf(json, sizeof(json),
                 "{\"ssid\":\"%s\",\"ip\":\"" IPSTR "\",\"rssi\":%d,\"state\":\"connected\",\"imu\":\"%s\",\"fw\":\"%s\"}",
                 (char *)ap.ssid, IP2STR(&ip.ip), ap.rssi, imu_str, FW_FINGERPRINT);
    } else {
        // STA 未连接: 返回 AP 热点名, 网页端提示用户连热点配网
        // state: connecting=配网尝试中 / failed=最近一次配网失败 / idle=等待重连
        const char *state = s_manual_connect ? "connecting"
                          : (s_conn_err[0] ? "failed" : "idle");
        snprintf(json, sizeof(json),
                 "{\"ssid\":\"\",\"ip\":\"\",\"rssi\":0,\"state\":\"%s\",\"err\":\"%s\",\"ap\":\"%s\",\"imu\":\"%s\",\"fw\":\"%s\"}",
                 state, s_conn_err, g_ap_ssid, imu_str, FW_FINGERPRINT);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

static esp_err_t scan_handler(httpd_req_t *req)
{
    // 规则 (状态机):
    // - 已在线(ONLINE): 直接扫, 保证点右上角按钮看详情不打断当前连接。
    // - 未在线(CONNECTING/OFFLINE): 若扫描被占用, 允许断一次再扫 (为配网服务)。
    // 扫描期间暂停自动重连, 扫完按状态恢复。
    s_scan_busy = true;
    bool was_online = (s_sta == STA_ONLINE);

    wifi_scan_config_t sc = { .scan_type = WIFI_SCAN_TYPE_ACTIVE, .show_hidden = false };
    esp_err_t err = esp_wifi_scan_start(&sc, true);
    if (err != ESP_OK) {
        if (was_online) {
            // 在线却扫不动(被占用): 绝不为了扫网络而断开在线连接
            ESP_LOGW(TAG, "scan busy while online, keep connection");
            s_scan_busy = false;
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"aps\":[],\"err\":\"scan_busy\"}");
            return ESP_OK;
        }
        // 未在线: 断开重试一次 (配网场景)
        ESP_LOGW(TAG, "scan busy (%s), disconnect & retry", esp_err_to_name(err));
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(150));
        err = esp_wifi_scan_start(&sc, true);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "scan start failed after retry: %s", esp_err_to_name(err));
        }
    }

    uint16_t num = 0;
    esp_wifi_scan_get_ap_num(&num);
    httpd_resp_set_type(req, "application/json");
    if (num == 0) {
        httpd_resp_sendstr(req, "{\"aps\":[]}");
    } else {
        wifi_ap_record_t *aps = calloc(num, sizeof(wifi_ap_record_t));
        esp_wifi_scan_get_ap_records(&num, aps);
        char *json = malloc(num * 96 + 16);
        int off = sprintf(json, "{\"aps\":[");
        for (int i = 0; i < num && i < 15; i++) {
            if (i > 0) off += sprintf(json + off, ",");
            off += sprintf(json + off, "{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":%d}",
                           aps[i].ssid, aps[i].rssi, aps[i].authmode);
        }
        off += sprintf(json + off, "]}");
        free(aps);
        httpd_resp_send(req, json, off);
        free(json);
    }

    s_scan_busy = false;

    // 扫描期间若掉线, 且无手机在场/非手动配网, 立即回连
    if (s_sta != STA_ONLINE && !s_manual_connect && !s_ap_client) {
        s_sta = STA_CONNECTING;
        esp_wifi_connect();
    }
    return ESP_OK;
}

static esp_err_t connect_handler(httpd_req_t *req)
{
    char buf[128] = {0};
    int len = httpd_req_recv(req, buf, sizeof(buf)-1);
    if (len <= 0) { httpd_resp_send_500(req); return ESP_FAIL; }
    buf[len] = 0;
    char ssid[33] = "", pass[65] = "";
    char *p = strstr(buf, "ssid=");
    if (p) { p += 5; char *e = strchr(p, '&'); if (e) *e = 0; strncpy(ssid, p, 32); if (e) *e = '&'; }
    p = strstr(buf, "pass=");
    if (p) { p += 5; char *e = strchr(p, '&'); if (e) *e = 0; strncpy(pass, p, 64); if (e) *e = '&'; }
    if (!ssid[0]) { httpd_resp_sendstr(req, "SSID required"); return ESP_OK; }

    // 交给 wifi_connect_task 异步尝试 (HTTP 立即返回, 页面轮询 /status 看结果)
    if (s_connect_q == NULL || s_manual_connect) {
        httpd_resp_sendstr(req, "BUSY");
        return ESP_OK;
    }
    connect_req_t cr;
    strncpy(cr.ssid, ssid, sizeof(cr.ssid) - 1); cr.ssid[sizeof(cr.ssid) - 1] = 0;
    strncpy(cr.pass, pass, sizeof(cr.pass) - 1); cr.pass[sizeof(cr.pass) - 1] = 0;
    if (xQueueSend(s_connect_q, &cr, 0) == pdTRUE) {
        httpd_resp_sendstr(req, "OK");
    } else {
        httpd_resp_sendstr(req, "BUSY");
    }
    return ESP_OK;
}

/** httpd socket 回调: 开启 TCP_NODELAY, 消除小包 Nagle 延迟 (提升轮询刷新率) */
static esp_err_t httpd_open_fn(httpd_handle_t hd, int fd)
{
    int en = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &en, sizeof(en));
    return ESP_OK;
}

esp_err_t wifi_ctrl_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();   // AP 接口 (配网热点)
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_wifi_init(&(wifi_init_config_t)WIFI_INIT_CONFIG_DEFAULT()));

    wifi_evt = xEventGroupCreate();
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);

    char ssid[33], pass[65];
    wifi_load_saved_creds(ssid, sizeof(ssid), pass, sizeof(pass));

    wifi_config_t wc = { .sta = {{0}} };
    strncpy((char *)wc.sta.ssid, ssid, 32);
    strncpy((char *)wc.sta.password, pass, 64);

    // ---- AP 配网热点: Vineyard_XXXX (MAC 后4位), 开放网络 ----
    // 作用: STA 连不上 WiFi 时, 手机连该热点即可打开配网页配网
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(g_ap_ssid, sizeof(g_ap_ssid), "Vineyard_%02X%02X", mac[4], mac[5]);

    wifi_config_t ap_cfg = {0};
    strncpy((char *)ap_cfg.ap.ssid, g_ap_ssid, sizeof(ap_cfg.ap.ssid));
    ap_cfg.ap.ssid_len = strlen(g_ap_ssid);
    ap_cfg.ap.channel = 1;            // STA 未连接时用信道1, 连上路由器后自动跟随
    ap_cfg.ap.max_connection = 4;     // 最多 4 台设备同时连热点
    ap_cfg.ap.authmode = WIFI_AUTH_OPEN;  // 开放网络: 配网临时使用, 不设密码

    // APSTA 双模式: 热点常开(随时可配网) + STA 连接路由器
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    // 关闭 modem sleep: 消除 WiFi 唤醒延迟 (~40ms), 提升 HTTP 轮询/遥控响应
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    // STA 掉线低频重连 (3s 一次), 避免无缝重连干扰 AP 热点
    xTaskCreate(wifi_reconnect_task, "wifi_reconnect", 2048, NULL, 5, NULL);
    // 手动配网异步任务 (密码错误等原因会写入 s_conn_err 供页面提示)
    s_connect_q = xQueueCreate(1, sizeof(connect_req_t));
    xTaskCreate(wifi_connect_task, "wifi_connect", 3072, NULL, 6, NULL);

    // HTTP 立即启动, 不等 WiFi 连接
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.max_uri_handlers = 24;
    hc.open_fn = httpd_open_fn;   // 所有 socket 开 TCP_NODELAY
    httpd_handle_t srv = NULL;
    httpd_start(&srv, &hc);
    httpd_uri_t uris[] = {
        { .uri="/",        .method=HTTP_GET,  .handler=index_handler },
        { .uri="/cmd",     .method=HTTP_GET,  .handler=cmd_handler },
        { .uri="/stop",    .method=HTTP_GET,  .handler=stop_handler },
        { .uri="/status",  .method=HTTP_GET,  .handler=status_handler },
        { .uri="/scan",    .method=HTTP_GET,  .handler=scan_handler },
        { .uri="/connect", .method=HTTP_POST, .handler=connect_handler },
        { .uri="/imu",     .method=HTTP_GET,  .handler=imu_page_handler },
        { .uri="/imu/data", .method=HTTP_GET, .handler=imu_data_handler },
        { .uri="/imu/calib", .method=HTTP_GET,  .handler=imu_calib_handler },
        { .uri="/imu/calib", .method=HTTP_POST, .handler=imu_calib_handler },
        { .uri="/attitude", .method=HTTP_GET, .handler=attitude_handler },
        { .uri="/vel",    .method=HTTP_GET, .handler=vel_handler },
        { .uri="/pid",    .method=HTTP_GET, .handler=pid_handler },
        { .uri="/reboot", .method=HTTP_GET, .handler=reboot_handler },
        { .uri="/encoder", .method=HTTP_GET,  .handler=encoder_page_handler },
        { .uri="/encoder/data", .method=HTTP_GET, .handler=encoder_data_handler },
        { .uri="/encoder/reset",.method=HTTP_GET, .handler=encoder_reset_handler },
        { .uri="/encoder/ppr",  .method=HTTP_GET, .handler=encoder_ppr_handler },
    };
    const int uri_count = sizeof(uris) / sizeof(uris[0]);
    for (int i = 0; i < uri_count; i++) httpd_register_uri_handler(srv, &uris[i]);
    // 网络烧录: GET/POST /ota
    ESP_ERROR_CHECK(ota_register_uri(srv));
    ESP_LOGI(TAG, "HTTP server on port 80, WiFi SSID: %s", ssid);
    ESP_LOGI(TAG, "AP hotspot: %s (open) - setup page http://192.168.4.1", g_ap_ssid);

    motor_enable();
    return ESP_OK;
}
