#if CURRENT_LOG

#include <power/current_log.h>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <algorithm>
#include <string>
#include <string_view>

#include <power/servo_supply.h>
#include <power/supply_claim.h>

namespace {

constexpr const char *TAG = "CurrentLog";
// Some 70 s of a lasting alarm, at two sums every 0.54 ms.
constexpr size_t CAPACITY = 2 * 1024 * 1024 / sizeof(CurrentRecord::Entry);
constexpr size_t CHUNK_BYTES = 4096;

// A line of JSON, then the entries as they are.
esp_err_t sendRecord(httpd_req_t *req) {
    const CurrentRecord &record = current_log::record;
    std::string head = "{\"entries\":" + std::to_string(record.size()) + ",\"lost\":" + std::to_string(record.lost()) +
                       ",\"reasons\":[";
    for (int i = 0; i <= static_cast<int>(ServoBlock::LEG_OVERLOAD); i++)
        head += std::string(i ? "," : "") + "\"" + name(static_cast<ServoBlock>(i)) + "\"";
    head += "]}\n";
    httpd_resp_set_type(req, "application/octet-stream");
    esp_err_t sent = httpd_resp_send_chunk(req, head.data(), head.size());
    const char *bytes = reinterpret_cast<const char *>(record.entries());
    const size_t size = record.size() * sizeof(CurrentRecord::Entry);
    for (size_t at = 0; at < size && sent == ESP_OK; at += CHUNK_BYTES)
        sent = httpd_resp_send_chunk(req, bytes + at, std::min(CHUNK_BYTES, size - at));
    return sent == ESP_OK ? httpd_resp_send_chunk(req, nullptr, 0) : sent;
}

// With the servos' supply claimed, so they stay off and nothing is written meanwhile.
esp_err_t handle(httpd_req_t *req) {
    char query[32] = "", asked[8] = "";
    httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "do", asked, sizeof(asked));
    const std::string_view command = asked;
    if (command != "read" && command != "clear") return WebServer::sendError(req, 400, "no such command");
    if (supplyClaim.take(SupplyUser::BENCH) != SupplyUser::NOBODY) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "the servos have power, or an update is running: switch them off first");
    }
    if (command == "clear") current_log::record.clear();
    const esp_err_t result = command == "read" ? sendRecord(req) : httpd_resp_sendstr(req, "");
    supplyClaim.giveBack(SupplyUser::BENCH);
    return result;
}

} // namespace

namespace current_log {

void begin() {
    auto *entries = static_cast<CurrentRecord::Entry *>(
        heap_caps_malloc(CAPACITY * sizeof(CurrentRecord::Entry), MALLOC_CAP_SPIRAM));
    if (!entries) ESP_LOGE(TAG, "no memory for the currents' record");
    record.keepIn(entries, CAPACITY);
}

void registerRoutes(WebServer &server) { server.on("/api/currents", HTTP_POST, handle); }

} // namespace current_log

#endif
