#pragma once

#include <esp_http_server.h>
#include <esp_https_ota.h>
#include <esp_crt_bundle.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_http_client.h>
#include <cJSON.h>
#include <algorithm>
#include <cstring>
#include <functional>
#include <memory>
#include <string>

#include <after_reply.h>
#include <event_bus.h>
#include <ota_image.h>
#include <message_types.h>
#include <communication/webserver.h>
#include <power/supply_claim.h>
#include <platform_shared/message.pb.h>

/*
 * Firmware update over both paths the app offers:
 *   POST /api/firmware           raw .bin body, streamed straight into the inactive OTA slot
 *   POST /api/firmware/download  {"download_url": "..."} (the robot fetches it over HTTPS itself)
 *
 * Progress is published as socket_message_OtaStatusData on the EventBus, which transport_setup.cpp forwards
 * to every connected client, so the app's update dialog tracks a download it did not stream.
 *
 * The upload path takes the raw body rather than a multipart form: parsing multipart boundaries in
 * the request handler would buy nothing, and the app is the only client.
 */
namespace ota_service {

// An update holds the servos' supply too (supply_claim.h), since an overload alarm would cut it at any load while the
// flash is written: on a board that has one an update waits for the servos to be off, where any other switches them off
// itself.
inline bool inProgress() { return supplyClaim.heldBy(SupplyUser::UPDATE); }
inline void ended() { supplyClaim.giveBack(SupplyUser::UPDATE); }

// Frees internal RAM for the download task. Its 8 KB stack must be internal, as flash writes turn off
// the cache PSRAM is reached through, and once the camera is up the robot has about 5 KB left.
inline std::function<void()> freeInternalRam;

// httpd_req_recv times out after the server's recv_wait_timeout (5 s by default); a client that
// stalls for this many in a row is treated as gone instead of holding the update slot forever.
inline constexpr int MAX_CONSECUTIVE_RECV_TIMEOUTS = 3;

inline void publish(socket_message_OtaState state, uint32_t progress, const char *error = nullptr) {
    socket_message_OtaStatusData msg = socket_message_OtaStatusData_init_zero;
    msg.state = state;
    msg.progress = progress;
    if (error) strncpy(msg.error, error, sizeof(msg.error) - 1);
    EventBus<socket_message_OtaStatusData>::publish(msg);
}

// Deactivates the servos: walking while flashing risks a brownout mid-write.
inline void stopMotion() { EventBus<ModeMsg>::publish({MOTION_STATE::DEACTIVATED}); }

// Restarts the robot a moment after the reply has gone out.
inline void rebootSoon() { after_reply::schedule(AfterReply::RESTART); }

inline esp_err_t upload(httpd_req_t *req) {
    static const char *TAG = "ota";

    if (const char *refusal = supplyClaim.takeForUpdate()) return WebServer::sendError(req, 409, refusal);

    const int total = req->content_len;
    if (total <= 0) {
        ended();
        return WebServer::sendError(req, 400, "empty body");
    }

    const esp_partition_t *target = esp_ota_get_next_update_partition(nullptr);
    if (!target) {
        ended();
        return WebServer::sendError(req, 500, "no OTA partition");
    }
    if ((int)target->size < total) {
        ended();
        return WebServer::sendError(req, 400, "image larger than the OTA partition");
    }

    // Erases sector by sector as the image arrives; sizing the erase up front blocked the server's
    // task, and with it every WebSocket client, for the seconds a whole-image erase takes.
    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err != ESP_OK) {
        ended();
        publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
        return WebServer::sendError(req, 500, "esp_ota_begin failed");
    }

    ESP_LOGI(TAG, "upload -> %s, %d bytes", target->label, total);
    stopMotion();
    publish(socket_message_OtaState_OTA_PROGRESS, 0);

    char buf[1460]; // one TCP segment; larger buffers do not speed up a socket-bound write
    int held = 0;   // bytes of it not written yet: the image's head, until all of that is there to be checked
    bool checked = false;
    int received = 0;
    uint32_t lastPercent = 0;
    int timeouts = 0;

    while (received < total) {
        int chunk = httpd_req_recv(req, buf + held, std::min((int)sizeof(buf) - held, total - received));
        if (chunk == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < MAX_CONSECUTIVE_RECV_TIMEOUTS) continue;
        if (chunk == HTTPD_SOCK_ERR_TIMEOUT) {
            esp_ota_abort(handle);
            ended();
            publish(socket_message_OtaState_OTA_ERROR, 0, "upload timed out");
            return WebServer::sendError(req, 408, "upload timed out");
        }
        timeouts = 0;
        if (chunk <= 0) {
            esp_ota_abort(handle);
            ended();
            publish(socket_message_OtaState_OTA_ERROR, 0, "upload aborted");
            return WebServer::sendError(req, 400, "recv failed");
        }
        received += chunk;
        held += chunk;
        if (!checked) {
            if (held < (int)ota_image::HEAD_SIZE && received < total) continue;
            if (const char *refusal = ota_image::refusal((const uint8_t *)buf, held, board::BOARD)) {
                esp_ota_abort(handle);
                ended();
                publish(socket_message_OtaState_OTA_ERROR, 0, refusal);
                return WebServer::sendError(req, 400, refusal);
            }
            checked = true;
        }
        err = esp_ota_write(handle, buf, held);
        if (err != ESP_OK) {
            esp_ota_abort(handle);
            ended();
            publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
            return WebServer::sendError(req, 500, "flash write failed");
        }
        held = 0;

        const uint32_t percent = (uint32_t)((int64_t)received * 100 / total);
        if (percent != lastPercent) {
            lastPercent = percent;
            publish(socket_message_OtaState_OTA_PROGRESS, percent);
        }
    }

    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        ended();
        // ESP_ERR_OTA_VALIDATE_FAILED means the bytes arrived but are not a valid image for this chip.
        publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
        return WebServer::sendError(req, 400, "image validation failed");
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        ended();
        publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
        return WebServer::sendError(req, 500, "could not set boot partition");
    }

    ESP_LOGI(TAG, "upload complete, rebooting into %s", target->label);
    publish(socket_message_OtaState_OTA_FINISHED, 100);
    esp_err_t sent = WebServer::sendOk(req);
    rebootSoon();
    return sent;
}

struct DownloadTaskArgs {
    std::string url;
};

inline void downloadTask(void *arg) {
    static const char *TAG = "ota";
    std::unique_ptr<DownloadTaskArgs> args(static_cast<DownloadTaskArgs *>(arg));

    esp_http_client_config_t http = {};
    http.url = args->url.c_str();
    http.crt_bundle_attach = esp_crt_bundle_attach; // GitHub release assets redirect to a second host
    http.keep_alive_enable = true;
    http.timeout_ms = 15000;
    // GitHub answers a release asset with a redirect to a signed URL of several hundred characters,
    // which the default 512-byte buffers can neither receive in the Location header nor send back.
    http.buffer_size = 4096;
    http.buffer_size_tx = 2048;

    esp_https_ota_config_t cfg = {};
    cfg.http_config = &http;

    esp_https_ota_handle_t handle = nullptr;
    esp_err_t err = esp_https_ota_begin(&cfg, &handle);
    if (err != ESP_OK || handle == nullptr) {
        ESP_LOGE(TAG, "esp_https_ota_begin failed: %s", esp_err_to_name(err));
        publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
        ended();
        vTaskDelete(nullptr);
        return;
    }

    // esp_https_ota shows its caller no more of the image than esp_app_desc_t, so the first step's 1024 bytes are read
    // back from the slot it wrote them to.
    err = esp_https_ota_perform(handle);
    uint8_t head[ota_image::HEAD_SIZE] = {};
    if (err == ESP_ERR_HTTPS_OTA_IN_PROGRESS)
        err = esp_partition_read(esp_ota_get_next_update_partition(nullptr), 0, head, sizeof(head));
    const char *refusal = err != ESP_OK ? esp_err_to_name(err) : ota_image::refusal(head, sizeof(head), board::BOARD);
    if (refusal) {
        ESP_LOGE(TAG, "download refused: %s", refusal);
        esp_https_ota_abort(handle);
        publish(socket_message_OtaState_OTA_ERROR, 0, refusal);
        ended();
        vTaskDelete(nullptr);
        return;
    }

    const int imageSize = esp_https_ota_get_image_size(handle);
    publish(socket_message_OtaState_OTA_PROGRESS, 0);

    uint32_t lastPercent = 0;
    while ((err = esp_https_ota_perform(handle)) == ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
        if (imageSize > 0) {
            const uint32_t percent = (uint32_t)((int64_t)esp_https_ota_get_image_len_read(handle) * 100 / imageSize);
            if (percent != lastPercent) {
                lastPercent = percent;
                publish(socket_message_OtaState_OTA_PROGRESS, percent);
            }
        }
    }

    if (err != ESP_OK || !esp_https_ota_is_complete_data_received(handle)) {
        ESP_LOGE(TAG, "download failed: %s", esp_err_to_name(err));
        esp_https_ota_abort(handle);
        publish(socket_message_OtaState_OTA_ERROR, 0, err == ESP_OK ? "truncated download" : esp_err_to_name(err));
        ended();
        vTaskDelete(nullptr);
        return;
    }

    err = esp_https_ota_finish(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_finish failed: %s", esp_err_to_name(err));
        publish(socket_message_OtaState_OTA_ERROR, 0, esp_err_to_name(err));
        ended();
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "download complete, rebooting");
    publish(socket_message_OtaState_OTA_FINISHED, 100);
    rebootSoon();
    vTaskDelete(nullptr);
}

inline esp_err_t download(httpd_req_t *req) {
    const int len = req->content_len;
    if (len <= 0 || len > 1024) return WebServer::sendError(req, 400, "bad body");

    std::string raw(len, '\0');
    int got = 0;
    int timeouts = 0;
    while (got < len) {
        int r = httpd_req_recv(req, &raw[got], len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < MAX_CONSECUTIVE_RECV_TIMEOUTS) continue;
        if (r == HTTPD_SOCK_ERR_TIMEOUT) return WebServer::sendError(req, 408, "request timed out");
        if (r <= 0) return WebServer::sendError(req, 400, "recv failed");
        timeouts = 0;
        got += r;
    }

    cJSON *body = cJSON_Parse(raw.c_str());
    cJSON *url = body ? cJSON_GetObjectItem(body, "download_url") : nullptr;
    if (!cJSON_IsString(url) || strncmp(url->valuestring, "https://", 8) != 0) {
        if (body) cJSON_Delete(body);
        // Plain http is refused: an unauthenticated image over a hostile network is a flash-write primitive.
        return WebServer::sendError(req, 400, "download_url must be an https URL");
    }

    if (const char *refusal = supplyClaim.takeForUpdate()) {
        cJSON_Delete(body);
        return WebServer::sendError(req, 409, refusal);
    }

    stopMotion();
    auto *args = new DownloadTaskArgs {url->valuestring};
    cJSON_Delete(body);

    // TLS handshake plus the OTA buffers need a deep stack; 8 KB matches IDF's own OTA examples.
    if (freeInternalRam) freeInternalRam();
    if (xTaskCreate(downloadTask, "ota_download", 8192, args, 4, nullptr) != pdPASS) {
        delete args;
        ended();
        return WebServer::sendError(req, 500, "could not start update task");
    }

    return WebServer::sendOk(req);
}

// Marks the running image valid, so an update that crashes before this rolls back on reset.
inline void confirmRunningImage() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(running, &state) != ESP_OK) return;
    if (state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
        ESP_LOGI("ota", "running image marked valid (%s)", running->label);
    }
}

inline void registerRoutes(WebServer &server) {
    server.on("/api/firmware", HTTP_POST, upload);
    server.on("/api/firmware/download", HTTP_POST, download);
}

} // namespace ota_service
