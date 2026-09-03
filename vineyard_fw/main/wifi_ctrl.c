#include "wifi_ctrl.h"
#include "motor.h"
#include "i2c_scan.h"
#include "mpu6050.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "esp_mac.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "wifi";
static const char *NVS_NS = "vineyard";
static EventGroupHandle_t wifi_evt;
static char g_ap_ssid[16] = {0};   // AP 热点名 (配网用): Vineyard_XXXX
#define WIFI_CONNECTED BIT0

extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t imu_html_start[]   asm("_binary_imu_html_start");
extern const uint8_t imu_html_end[]     asm("_binary_imu_html_end");

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_evt, WIFI_CONNECTED);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *evt = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "WiFi connected, IP: " IPSTR, IP2STR(&evt->ip_info.ip));
        xEventGroupSetBits(wifi_evt, WIFI_CONNECTED);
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
    char act[16] = {0}, spd_str[8] = {0};
    char query[64]; httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "act", act, sizeof(act));
    httpd_query_key_value(query, "spd", spd_str, sizeof(spd_str));
    parse_cmd(act, atoi(spd_str));
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

static esp_err_t stop_handler(httpd_req_t *req) {
    motor_stop(); httpd_resp_sendstr(req, "OK"); return ESP_OK;
}

/** /imu: 返回 IMU 实时监控页面 (HTML) */
static esp_err_t imu_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)imu_html_start, imu_html_end - imu_html_start);
    return ESP_OK;
}

/** /imu/data: 返回 MPU-6050 六轴实时数据 (JSON, 车体坐标系) */
static esp_err_t imu_data_handler(httpd_req_t *req)
{
    mpu6050_data_t raw, d;
    if (mpu6050_read(&raw) != ESP_OK) {
        httpd_resp_sendstr(req, "{\"error\":\"imu_read_failed\"}");
        return ESP_OK;
    }
    d = mpu6050_to_body(&raw);   // 安装方向修正, 输出车体系 (x前 y左 z上)
    char json[192];
    snprintf(json, sizeof(json),
             "{\"ax\":%d,\"ay\":%d,\"az\":%d,\"gx\":%d,\"gy\":%d,\"gz\":%d,\"temp\":%.1f}",
             d.accel_x, d.accel_y, d.accel_z, d.gyro_x, d.gyro_y, d.gyro_z, d.temp_c);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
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
    char json[256];
    // IMU 检测结果: 找到返回地址+引脚, 未找到返回 "none"
    char imu_str[48];
    if (g_imu_addr != 0) {
        snprintf(imu_str, sizeof(imu_str), "0x%02X sda=%d scl=%d", g_imu_addr, g_imu_sda, g_imu_scl);
    } else {
        snprintf(imu_str, sizeof(imu_str), "none");
    }
    if (xEventGroupGetBits(wifi_evt) & WIFI_CONNECTED) {
        wifi_ap_record_t ap;
        esp_wifi_sta_get_ap_info(&ap);
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t ip;
        esp_netif_get_ip_info(netif, &ip);
        snprintf(json, sizeof(json), "{\"ssid\":\"%s\",\"ip\":\"" IPSTR "\",\"rssi\":%d,\"imu\":\"%s\"}",
                 (char *)ap.ssid, IP2STR(&ip.ip), ap.rssi, imu_str);
    } else {
        // STA 未连接: 返回 AP 热点名, 网页端提示用户连热点配网
        snprintf(json, sizeof(json), "{\"ssid\":\"\",\"ip\":\"\",\"rssi\":0,\"ap\":\"%s\",\"imu\":\"%s\"}", g_ap_ssid, imu_str);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    return ESP_OK;
}

static esp_err_t scan_handler(httpd_req_t *req)
{
    wifi_scan_config_t sc = { .scan_type = WIFI_SCAN_TYPE_ACTIVE, .show_hidden = false };
    esp_wifi_scan_start(&sc, true);
    uint16_t num = 0; esp_wifi_scan_get_ap_num(&num);
    if (num == 0) { httpd_resp_sendstr(req, "{\"aps\":[]}"); return ESP_OK; }
    wifi_ap_record_t *aps = calloc(num, sizeof(wifi_ap_record_t));
    esp_wifi_scan_get_ap_records(&num, aps);
    char *json = malloc(num * 96 + 16);
    int off = sprintf(json, "{\"aps\":[");
    for (int i = 0; i < num && i < 15; i++) {
        if (i > 0) off += sprintf(json + off, ",");
        off += sprintf(json + off, "{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":%d}", aps[i].ssid, aps[i].rssi, aps[i].authmode);
    }
    off += sprintf(json + off, "]}");
    free(aps); httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, off); free(json);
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
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid); nvs_set_str(h, "pass", pass);
        nvs_commit(h); nvs_close(h);
    }
    httpd_resp_sendstr(req, "OK");
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(500));
    wifi_config_t c = { .sta = {{0}} };
    strncpy((char *)c.sta.ssid, ssid, 32);
    strncpy((char *)c.sta.password, pass, 64);
    esp_wifi_set_config(WIFI_IF_STA, &c);
    esp_wifi_connect();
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

    char ssid[33]; strncpy(ssid, CONFIG_WIFI_SSID, 32);
    char pass[65]; strncpy(pass, CONFIG_WIFI_PASS, 64);
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(ssid); nvs_get_str(h, "ssid", ssid, &len);
        len = sizeof(pass); nvs_get_str(h, "pass", pass, &len);
        nvs_close(h);
    }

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

    // HTTP 立即启动, 不等 WiFi 连接
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.max_uri_handlers = 10;
    hc.open_fn = httpd_open_fn;   // 所有 socket 开 TCP_NODELAY
    httpd_handle_t srv = NULL;
    httpd_start(&srv, &hc);
    httpd_uri_t uris[] = {
        { .uri="/",       .method=HTTP_GET,  .handler=index_handler },
        { .uri="/cmd",    .method=HTTP_GET,  .handler=cmd_handler },
        { .uri="/stop",   .method=HTTP_GET,  .handler=stop_handler },
        { .uri="/status", .method=HTTP_GET,  .handler=status_handler },
        { .uri="/scan",   .method=HTTP_GET,  .handler=scan_handler },
        { .uri="/connect",.method=HTTP_POST, .handler=connect_handler },
        { .uri="/imu",    .method=HTTP_GET,  .handler=imu_page_handler },
        { .uri="/imu/data",.method=HTTP_GET, .handler=imu_data_handler },
    };
    for (int i = 0; i < 8; i++) httpd_register_uri_handler(srv, &uris[i]);
    ESP_LOGI(TAG, "HTTP server on port 80, WiFi SSID: %s", ssid);
    ESP_LOGI(TAG, "AP hotspot: %s (open) - setup page http://192.168.4.1", g_ap_ssid);

    motor_enable();
    return ESP_OK;
}