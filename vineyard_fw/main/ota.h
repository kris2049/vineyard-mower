#ifndef OTA_H
#define OTA_H

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 注册 OTA 相关 HTTP 路由
 *   GET  /ota  -> 固件上传页 (ota.html)
 *   POST /ota  -> 接收固件 bin (原始 body), 校验通过写入空闲 OTA 分区并重启
 * 在 httpd_start 之后调用。
 */
esp_err_t ota_register_uri(httpd_handle_t server);

/**
 * @brief OTA 启动成功后上报 bootloader: 当前固件可用, 取消回滚等待
 *
 * 仅在从 ota_0/ota_1 启动且状态为 PENDING_VERIFY 时有意义;
 * factory 首次启动或非 OTA 分区启动时直接返回 ESP_OK。
 * 应在关键初始化全部完成后调用。
 */
esp_err_t ota_mark_app_valid(void);

#ifdef __cplusplus
}
#endif

#endif // OTA_H
