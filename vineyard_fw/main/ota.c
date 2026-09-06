/**
 * ota.c - 网络烧录 (OTA)
 *
 * POST /ota: 上传固件 bin (HTTP body 为原始二进制), 逐块写入空闲 OTA 分区,
 *            esp_ota_end 校验通过后设置下次启动分区并重启。
 * GET  /ota: 固件上传页面 (ota.html, 内嵌)。
 *
 * 安全设计:
 *   - 保留 factory 分区作为初始/兜底镜像
 *   - 开启 bootloader 回滚: 新固件若启动失败(未 mark valid), 重启后自动回退旧版
 */
#include "ota.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_ota_ops.h"

static const char *TAG = "ota";

#define OTA_RECV_BUF        2048
#define OTA_RECV_TIMEOUT_MAX 5   // 连续读超时上限, 防止对端断流后长时死等

extern const uint8_t ota_html_start[] asm("_binary_ota_html_start");
extern const uint8_t ota_html_end[]   asm("_binary_ota_html_end");

static bool s_busy = false;   // 一次只允许一个 OTA 上传

static esp_err_t ota_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)ota_html_start, ota_html_end - ota_html_start);
    return ESP_OK;
}

static esp_err_t ota_upload_handler(httpd_req_t *req)
{
    if (s_busy) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "OTA already running");
        return ESP_FAIL;
    }

    int total = req->content_len;
    if (total <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body (need Content-Length)");
        return ESP_FAIL;
    }

    // 找空闲 OTA 分区 (正在跑 factory -> ota_0; 跑 ota_x -> 另一个)
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        ESP_LOGE(TAG, "no OTA partition found");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no OTA partition");
        return ESP_FAIL;
    }
    if ((size_t)total > part->size) {
        ESP_LOGE(TAG, "firmware too large: %d > %u", total, (unsigned)part->size);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "firmware too large for OTA partition");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "OTA receive %d bytes -> %s @0x%X", total, part->label,
             (unsigned)part->address);

    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "esp_ota_begin failed");
        return ESP_FAIL;
    }
    s_busy = true;

    char *buf = malloc(OTA_RECV_BUF);
    if (buf == NULL) {
        esp_ota_abort(handle);
        s_busy = false;
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
        return ESP_FAIL;
    }

    int received = 0;
    int timeout_cnt = 0;
    while (received < total) {
        int want = (total - received) < OTA_RECV_BUF ? (total - received) : OTA_RECV_BUF;
        int r = httpd_req_recv(req, buf, want);
        if (r < 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && timeout_cnt++ < OTA_RECV_TIMEOUT_MAX) {
                continue;
            }
            ESP_LOGE(TAG, "recv error %d at %d/%d bytes", r, received, total);
            free(buf);
            esp_ota_abort(handle);
            s_busy = false;
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "upload interrupted");
            return ESP_FAIL;
        }
        if (r == 0) {
            ESP_LOGE(TAG, "connection closed early at %d/%d bytes", received, total);
            free(buf);
            esp_ota_abort(handle);
            s_busy = false;
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "connection closed early");
            return ESP_FAIL;
        }
        timeout_cnt = 0;

        err = esp_ota_write(handle, buf, r);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            free(buf);
            esp_ota_abort(handle);
            s_busy = false;
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "esp_ota_write failed");
            return ESP_FAIL;
        }
        received += r;

        if (received % (OTA_RECV_BUF * 64) == 0 || received == total) {
            ESP_LOGI(TAG, "OTA progress %d/%d bytes", received, total);
        }
    }
    free(buf);

    // esp_ota_end 会校验整个镜像 (魔数/头部/校验和等)
    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "image verify failed: %s", esp_err_to_name(err));
        s_busy = false;
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "image verify failed");
        return ESP_FAIL;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set boot partition failed: %s", esp_err_to_name(err));
        s_busy = false;
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "set boot partition failed");
        return ESP_FAIL;
    }
    s_busy = false;

    ESP_LOGI(TAG, "OTA success (%d bytes), reboot in 0.5s", received);
    httpd_resp_sendstr(req, "OK, rebooting...");
    vTaskDelay(pdMS_TO_TICKS(500));   // 留时间让响应发完
    esp_restart();
    return ESP_OK;   // 不会执行到这里
}

esp_err_t ota_register_uri(httpd_handle_t server)
{
    if (server == NULL) return ESP_ERR_INVALID_ARG;

    httpd_uri_t page = {
        .uri = "/ota", .method = HTTP_GET, .handler = ota_page_handler,
    };
    httpd_uri_t upload = {
        .uri = "/ota", .method = HTTP_POST, .handler = ota_upload_handler,
    };

    esp_err_t err = httpd_register_uri_handler(server, &page);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "register GET /ota failed: %s", esp_err_to_name(err));
        return err;
    }
    err = httpd_register_uri_handler(server, &upload);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "register POST /ota failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "OTA endpoint ready: POST /ota");
    return ESP_OK;
}

esp_err_t ota_mark_app_valid(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        ESP_LOGW(TAG, "cannot get running partition");
        return ESP_ERR_INVALID_STATE;
    }

    // 从 factory 启动时无需处理 (首次 USB 烧录场景)
    if (strncmp(running->label, "ota_", 4) != 0) {
        return ESP_OK;
    }

    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    if (esp_ota_get_state_partition(running, &state) != ESP_OK) {
        return ESP_ERR_INVALID_STATE;
    }
    if (state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        ESP_LOGI(TAG, "OTA app (%s) marked valid: %s", running->label,
                 esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}
