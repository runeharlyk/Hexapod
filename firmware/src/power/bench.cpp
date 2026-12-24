#if BENCH_COMMANDS

#include <power/bench.h>

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/gpio_ll.h>
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <string_view>

#include <peripherals/i2c_scan.h>
#include <power/bench_supply.h>
#include <power/power_service.h>
#include <robot_services.h>

namespace {

constexpr const char *TAG = "Bench";
constexpr TickType_t REPLY_LEAVES = pdMS_TO_TICKS(300);
constexpr int NOTHING_ASKED = -1;
constexpr int SCAN_POLLS = 50; // of 10 ms

std::mutex lock; // of the supply's report and refusal, which the control task writes
BenchSupply supply(I2CBus::instance());
const char *refusal = nullptr;
std::atomic<int> askedSeconds {NOTHING_ASKED}; // 0 switches off
std::atomic<bool> hang {false};
I2CScan sensorBusScan(I2CBus::camera());

int64_t nowMs() { return esp_timer_get_time() / 1000; }

using Query = char[96];

int number(const Query &query, const char *key, int missing) {
    char value[8];
    return httpd_query_key_value(query, key, value, sizeof(value)) == ESP_OK ? std::atoi(value) : missing;
}

esp_err_t refuse(httpd_req_t *req, const char *why) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, why);
}

esp_err_t sendJson(httpd_req_t *req, const std::string &body) {
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body.c_str());
}

const char *word(bool value) { return value ? "true" : "false"; }

std::string six(const std::optional<LegSupplies::SixLegs> &values) {
    if (!values) return "null";
    std::string list = "[";
    for (const int value : *values) list += (list.size() > 1 ? "," : "") + std::to_string(value);
    return list + "]";
}

esp_err_t sendStatus(httpd_req_t *req) {
    BenchSupply::Report run;
    {
        std::lock_guard<std::mutex> held(lock);
        run = supply.report();
    }
    char head[400];
    snprintf(head, sizeof(head),
             "{\"battery_v\":%.2f,\"servos_blocked\":\"%s\",\"servos_powered\":%s,\"servos_last_off\":\"%s\","
             "\"alarm_line_low\":%s,\"v6\":%s,\"v6_ended\":\"%s\",\"v6_alarmed\":%s,",
             power_service::batteryVolts(), name(servo_supply::block.load()), word(robot.servos().powered()),
             name(servo_supply::lastOff.load()), word(gpio_ll_get_level(&GPIO, board::BOARD.power.overloadAlarm) == 0),
             word(run.on), run.ended, word(run.alarmed));
    const auto milliamps = robot.servos().powered() ? overload_alarm::milliamps() : run.milliamps;
    return sendJson(req, head + ("\"legs_ma\":" + six(milliamps)) + ",\"legs_mv\":" + six(run.millivolts) + "}");
}

// "null" for a bus that is down or was not to be had.
std::string addresses(I2CScan &scan) {
    I2CScan::Found found;
    if (scan.request(found, [] { vTaskDelay(pdMS_TO_TICKS(10)); }, SCAN_POLLS) != I2CScan::Outcome::DONE) return "null";
    std::string list = "[";
    for (size_t i = 0; i < found.count; i++) list += (i ? "," : "") + std::to_string(found.addresses[i]);
    return list + "]";
}

// Not while an alarm may need the bus.
esp_err_t sendScan(httpd_req_t *req) {
    if (supplyInUse()) return refuse(req, "the buses are scanned only while the 6 V is off");
    const std::string servoBus = addresses(i2cScan);
    return sendJson(req, "{\"servo_bus\":" + servoBus + ",\"sensor_bus\":" + addresses(sensorBusScan) + "}");
}

esp_err_t switchSupply(httpd_req_t *req, int seconds) {
    askedSeconds = seconds;
    while (askedSeconds != NOTHING_ASKED) vTaskDelay(1);
    const char *why;
    {
        std::lock_guard<std::mutex> held(lock);
        why = refusal;
    }
    return why ? refuse(req, why) : sendStatus(req);
}

esp_err_t handle(httpd_req_t *req) {
    Query query = "";
    httpd_req_get_url_query_str(req, query, sizeof(query));
    char asked[12] = "status";
    httpd_query_key_value(query, "do", asked, sizeof(asked));
    const std::string_view command = asked;

    if (command == "status") return sendStatus(req);
    if (command == "scan") return sendScan(req);
    if (command == "v6") return switchSupply(req, std::max(0, number(query, "seconds", 0)));
    if (command != "restart" && command != "crash" && command != "hang") return refuse(req, "no such command");
    httpd_resp_sendstr(req, "{}");
    vTaskDelay(REPLY_LEAVES);
    if (command == "restart") esp_restart();
    if (command == "crash") abort();
    hang = true;
    return ESP_OK;
}

} // namespace

namespace bench {

void controlTick() {
    // Blocked for good, as in a deadlock: only the task watchdog notices.
    if (hang) vTaskSuspend(nullptr);
    std::lock_guard<std::mutex> held(lock);
    const bool wasOn = supply.report().on;
    if (const int seconds = askedSeconds; seconds != NOTHING_ASKED) {
        refusal = nullptr;
        if (seconds == 0)
            supply.stop();
        else
            refusal = supply.raise(nowMs(), seconds);
        askedSeconds = NOTHING_ASKED;
    }
    supply.step(nowMs());
    if (wasOn && !supply.report().on) ESP_LOGW(TAG, "6 V off: %s", supply.report().ended);
}

void powerStep() { sensorBusScan.step(I2CScan::RANGE); }

void registerRoutes(WebServer &server) { server.on("/api/bench", HTTP_POST, handle); }

} // namespace bench

#endif
