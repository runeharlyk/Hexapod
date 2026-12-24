#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <cstdio>

#include <board.h>
#include <robot_services.h>
#include <communication/espnow_adapter.h>
#include <ota_service.h>
#include <ota_flash.h>
#include <telemetry/telemetry.h>
#include <filesystem.h>
#include <wifi/wifi_idf.h>
#include <communication/webserver.h>
#include <peripherals/status_led.h>
#include <power/bench.h>
#include <power/current_log.h>
#include <power/flash_writes.h>
#include <power/power_service.h>
#include <camera_service.h>
#include <after_reply.h>
#include <event_bus.h>
#include <message_types.h>
#include <utils/heap_log.h>
#include <utils/psram.h>
#include <utils/timing.h>
#if MAPPING_BENCH
#include <mapping/bench.h>
#endif
#if GROUND_BENCH
#include <ground/bench.h>
#endif

static const char *TAG = "main";

#if SWITCHED_SUPPLY
static_assert(board::BOARD.power.fitted());
#else
static_assert(!board::BOARD.power.fitted(), "a board that switches its servos' supply needs -D SWITCHED_SUPPLY=1");
#endif

WiFiService wifiService;
APService apService;
MDNSService mdnsService;
EspMdnsBrowser mdnsBrowser;
MdnsScan mdnsScan {mdnsBrowser};
ServoSettingsService servoSettingsService;
PeripheralSettingsService peripheralSettingsService;
CameraSettingsService cameraSettingsService;
ImuCalibrationService imuCalibrationService;
EspOtaFlash otaFlash;
// Some 24 KB: above CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL, so the allocation lands in PSRAM and the
// scarce internal RAM stays with WiFi, BLE and the camera.
Telemetry *telemetry = new Telemetry();
OtaSession otaSession {otaFlash, supplyClaim};
// The adapters hold the messages they decode and encode, some 6 KB each, which only tasks touch.
Websocket &wsSocket = inPsram<Websocket>(server, "/api/ws");
BLE &bleAdapter = inPsram<BLE>();
#if FT_ENABLED(USE_SERIAL_LINK)
SerialAdapter &serialAdapter = inPsram<SerialAdapter>();
#endif
Hexapod robot;
I2CScan i2cScan;
#if FT_ENABLED(USE_ESPNOW)
EspNowAdapter espNow;
#endif
LidarService lidar;
extern MappingService mappingService;
GroundService ground {[](const mapping::GroundLook &look) { mappingService.addLook(look); }};
MappingService mappingService {robot, lidar, ground};
MappingSettingsService mappingSettingsService {mappingService};
CpuMonitor cpuMonitor;
TaskStats taskStats;
EspCoreDumpStore coreDumpStore;
core_dump::Readout coreDump(coreDumpStore);

// The OTA image is only confirmed once its ticks show the loop has been running for a while, not merely that app_main
// was reached.
ControlTiming controlTiming;
static constexpr uint32_t TICKS_BEFORE_IMAGE_CONFIRM = 200; // 1 s of the 5 ms loop

// Before the transports and the control task start: the check reads the whole dump from flash, parking the other
// core for each read.
static void checkCoreDump() {
    char running[65];
    runningElfSha256(running);
    const int64_t startUs = esp_timer_get_time();
    coreDump.check(running);
    const int64_t tookUs = esp_timer_get_time() - startUs;
    socket_message_CoreDumpReport report;
    coreDump.report(report);
    ESP_LOGI(TAG, "Core dump: %lu bytes, %s, checked in %lld us", (unsigned long)report.size,
             report.readable ? "readable" : "unreadable", tookUs);
}

static StatusLed statusLed;

// Driven from the service task, whose stack is in internal RAM. The mode shown is the latest APPLIED, the
// mode the robot is in, as the app is shown it; a request is not the robot's mode until MotionService
// reports it applied.
static void showStatus() {
    static MOTION_STATE mode = MOTION_STATE::DEACTIVATED;
    ModeMsg latest;
    if (EventBus<ModeMsg>::peek(latest) && latest.kind == ModeMsgKind::APPLIED) mode = latest.mode;
    statusLed.show(status_led::colourAt({mode, anyClientConnected()}, esp_timer_get_time()));
}

static void initNvs() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static void setupServer() {
    server.config(16, 8192);
    server.listen(80);

    // Answer the browser's CORS preflight so the cross-origin dev app can reach the robot; the allowed
    // origin itself is named per request (WebServer::httpHandler, communication/origin_policy.h).
    server.addDefaultHeader("Access-Control-Allow-Methods", "GET, POST, PUT, DELETE, OPTIONS");
    server.addDefaultHeader("Access-Control-Allow-Headers", "Content-Type, Authorization");
    server.on("/*", HTTP_OPTIONS, [](httpd_req_t *r) {
        httpd_resp_set_status(r, "200 OK");
        return httpd_resp_send(r, nullptr, 0);
    });

    server.on("/api/features", HTTP_GET, [](httpd_req_t *r) {
        char sha[65];
        runningElfSha256(sha);
        bool servosCalibrated = false;
        servoSettingsService.read([&servosCalibrated](const ServoSettings &settings) {
            servosCalibrated = ServoSettings_calibrated(settings);
        });
        char id[13];
        robotId(id);
        char buf[512];
        snprintf(buf, sizeof(buf),
                 "{\"camera\":%s,\"imu\":%s,\"mag\":%s,\"bmp\":false,\"mdns\":%s,\"servo\":true,"
                 "\"analytics\":true,\"sleep\":true,\"ota\":true,\"download_firmware\":true,"
                 "\"upload_firmware\":true,\"firmware_version\":\"%s\",\"firmware_name\":\"%s\","
                 "\"firmware_built_target\":\"%s\",\"firmware_elf_sha256\":\"%s\","
                 "\"servos_calibrated\":%s,\"settings_topics\":true,\"robot_id\":\"%s\"}",
                 USE_CAMERA ? "true" : "false", robot.imuPresent() ? "true" : "false",
                 robot.magnetometerPresent() ? "true" : "false", USE_MDNS ? "true" : "false", APP_VERSION, APP_NAME,
                 board::BOARD.target, sha, servosCalibrated ? "true" : "false", id);
        httpd_resp_set_type(r, "application/json");
        return httpd_resp_sendstr(r, buf);
    });

    server.on("/api/coredump", HTTP_GET, [](httpd_req_t *r) { return core_dump::serveDownload(r, coreDumpStore); });

    ota_service::registerRoutes(server);
#if BENCH_COMMANDS
    bench::registerRoutes(server);
#endif
#if CURRENT_LOG
    current_log::registerRoutes(server);
#endif
#if USE_CAMERA
    camera_service::registerRoutes(server);
#endif
}

static constexpr size_t varintSize(uint64_t value) {
    size_t bytes = 1;
    for (; value >= 0x80; value >>= 7) bytes++;
    return bytes;
}

// A batch in the Message oneof: the field's tag (number and wire type 2) and its length, then the batch. A frame past
// PROTO_BUFFER_SIZE still goes out, on a heap buffer that can fail, so the worst batch is held to the stack one.
static_assert(varintSize((uint64_t(socket_message_Message_telemetry_batch_tag) << 3) | 2) +
                      varintSize(socket_message_TelemetryBatch_size) + socket_message_TelemetryBatch_size <=
                  PROTO_BUFFER_SIZE,
              "a full telemetry batch no longer fits the encode buffer");

// A full task table as a reply: the correlation id and the status (a tag and at most five bytes each), then the table
// in the response oneof, all in the Message oneof. A refusal carries its error message and no table.
static constexpr size_t TASK_STATS_RESPONSE_SIZE =
    2 * (1 + 5) + varintSize((uint64_t(socket_message_CorrelationResponse_task_stats_tag) << 3) | 2) +
    varintSize(socket_message_TaskStats_size) + socket_message_TaskStats_size;
static_assert(varintSize((uint64_t(socket_message_Message_correlation_response_tag) << 3) | 2) +
                      varintSize(TASK_STATS_RESPONSE_SIZE) + TASK_STATS_RESPONSE_SIZE <=
                  PROTO_BUFFER_SIZE,
              "a full task table no longer fits the encode buffer");

// Ships the ticks the control task recorded, whole batches at a time, while anyone subscribes; with
// nobody listening the control task stops recording and the leftovers are dropped.
static void sendTelemetry() {
    const bool listening = anyoneListening(MessageTraits<socket_message_TelemetryBatch>::tag);
    if (!listening) {
        if (telemetry->recording()) {
            telemetry->setRecording(false);
            telemetry->discardUnsent();
        }
        return;
    }
    telemetry->setRecording(true);
    static socket_message_TelemetryBatch &batch =
        inPsram<socket_message_TelemetryBatch>(); // about 1 KB, kept off the service task's stack
    while (telemetry->takeBatch(batch)) emitAll(batch);
}

static void controlLoop(void *) {
    robot.initialize();
    // A tick that does not end leaves the servos holding their last pulses, and a DEACTIVATED published meanwhile is
    // never applied. The task watchdog restarts the board instead, whose start puts both PCA9685 boards to sleep with
    // every channel off. Watched from here, after the IMU's start (about 0.5 s); a tick that is not hung stalls for
    // 2.2 s at the very worst (docs/firmware.md, Task watchdog).
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));
#if DEBUG_HANG_CONTROL_S
    ESP_LOGW(TAG, "debug build: the control task hangs %d s after boot", DEBUG_HANG_CONTROL_S);
#endif
    TickType_t last = xTaskGetTickCount();
    uint32_t seq = 0;
    int64_t previousStartUs = esp_timer_get_time();
    for (;;) {
        esp_task_wdt_reset();
        const int64_t startUs = esp_timer_get_time();
#if DEBUG_HANG_CONTROL_S
        // Blocked for good, as in a deadlock: the idle task goes on running, so only the subscription above notices.
        if (startUs >= DEBUG_HANG_CONTROL_S * 1000000LL) vTaskSuspend(nullptr);
#endif
#if BENCH_COMMANDS
        bench::controlTick();
#endif
        robot.readSensors();
        robot.planMotion();
        robot.updateActuators();
        mappingService.noteMotion(startUs);
        i2cScan.step();
        if (telemetry->recording()) {
            socket_message_TickSample tick = socket_message_TickSample_init_zero;
            tick.seq = seq;
            tick.t_us = static_cast<uint64_t>(startUs);
            tick.period_us = static_cast<uint32_t>(startUs - previousStartUs);
            tick.compute_us = static_cast<uint32_t>(esp_timer_get_time() - startUs);
            robot.fillTelemetry(tick);
            telemetry->record(tick);
        }
        seq++;
        previousStartUs = startUs;
        robot.emitTelemetry();
        const uint32_t workUs = static_cast<uint32_t>(esp_timer_get_time() - startUs);
        // After an overrun (each I2C transfer that times out stalls a tick by 20 ms) the schedule restarts from now
        // instead of replaying every missed tick back to back.
        const bool overran = xTaskDelayUntil(&last, pdMS_TO_TICKS(5)) == pdFALSE;
        if (overran) last = xTaskGetTickCount();
        controlTiming.record(workUs, overran);
    }
}

static void serviceLoop(void *) {
    // First, so the LED does not go on showing the colour it held before a reset through the bring-up.
    statusLed.begin(static_cast<gpio_num_t>(board::BOARD.statusLed));
    showStatus();
    logHeap("status led");
    WiFi.init();
    wifiService.begin();
    mdnsService.begin();
    apService.begin();

    // Claim the AP's internal DMA buffers before httpd/BLE/ESP-NOW/camera take theirs: those degrade
    // cleanly when starved, ieee80211_hostap_attach null-derefs.
    apService.loop();
    logHeap("softap");

    after_reply::prepare();
    setupServer();
    setupComm();

#if FT_ENABLED(USE_ESPNOW)
    espNow.begin(); // needs the radio started, so after wifiService/apService
#endif

    // After BLE so the controller claims its internal DMA first; camera init is non-fatal.
#if USE_CAMERA
    camera_service::init(cameraSettingsService);
    // A download restarts the robot when it succeeds; after a failed one the camera stays off until then.
    ota_service::freeInternalRam = camera_service::release;
    logHeap("camera");
#endif

    ESP_LOGI(TAG, "Networking up, free heap %lu bytes", (unsigned long)esp_get_free_heap_size());

    bool imageConfirmed = false;
    for (;;) {
        flash_writes::flush();
        // Rollback protection: only an image that brought up networking and kept the control loop
        // running is marked valid; one that crashes before this point reverts on the next reset.
        if (!imageConfirmed && flash_writes::mayWrite() &&
            controlTiming.ticks.load(std::memory_order_relaxed) >= TICKS_BEFORE_IMAGE_CONFIRM) {
            ota_service::confirmRunningImage();
            imageConfirmed = true;
        }
        wifiService.loop();
        apService.loop();
        // A client that left mid-update stops sending; its claim on the update slot ends here.
        EXECUTE_EVERY_N_MS(1000, otaSession.expire(esp_timer_get_time() / 1000));
        sendTelemetry();
        answerMdnsScan();
        mdnsService.applyPendingReconfigure(!mdnsScan.idle());
        resendDroppedState();
        EXECUTE_EVERY_N_MS(2000, {
            // sample() keeps running regardless: its uint32 idle-counter deltas only stay valid
            // over short windows. fillAnalytics() stats the filesystem, so that waits for a client.
            cpuMonitor.sample();
            if (anyoneListening(MessageTraits<socket_message_AnalyticsData>::tag)) {
                socket_message_AnalyticsData a = socket_message_AnalyticsData_init_zero;
                fillAnalytics(a);
                emitAll(a);
            }
        });
        showStatus();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

extern "C" void app_main() {
    if constexpr (board::BOARD.power.fitted()) {
        power_service::begin();
        flash_writes::allowed = [] { return robot.servos().still() && !supplyClaim.heldBy(SupplyUser::BENCH); };
    }
    ESP_LOGI(TAG, "Booting %s (ESP-IDF)", APP_NAME);
#if MAPPING_BENCH
    for (;;) {
        mapping::bench::run(esp_timer_get_time, [](auto... line) {
            std::printf(line...);
            std::printf("\n");
        });
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
#endif
#if GROUND_BENCH
    ground_bench::run();
#endif
    esp_log_level_set("NimBLE", ESP_LOG_WARN); // NimBLE logs every notify at INFO, a flood
    initNvs();

    if (!FileSystem::init()) {
        ESP_LOGE(TAG, "Filesystem mount failed");
    }
    feature_service::printFeatureConfiguration();
#if FT_ENABLED(USE_POLICY)
    PolicyRunner::verify();
#endif
    initCoreTempSensor();
    servoSettingsService.begin();
    peripheralSettingsService.begin();
    imuCalibrationService.begin(); // before the control task applies the offsets
    cameraSettingsService.begin(); // before the service task starts the camera with them
    mappingSettingsService.begin();
    checkCoreDump();
    if constexpr (board::BOARD.power.fitted()) power_service::start();

    xTaskCreate(serviceLoop, "service", 8192, nullptr, 2, nullptr);
    xTaskCreatePinnedToCore(controlLoop, "control", 8192, nullptr, 5, nullptr, 1);
}