#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <dirent.h>
#include <unistd.h>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <board.h>

#include <robot_services.h>
#include <controller_input.h>
#include <after_reply.h>
#include <ota_service.h>
#include <power/flash_writes.h>
#include <system_command.h>
#include <filesystem.h>
#include <file_transfer.h>
#include <camera_service.h>
#include <settings/settings_topics.h>
#include <event_bus.h>
#include <message_types.h>
#include <robot_gaits.h>
#include <motion_state_wire.h>
#include <animation/animation.h>
#include <animation/animation_store.h>

static const char *TAG = "main";

static uint32_t eraseCoreDump(socket_message_CoreDumpReport &report) {
    char running[65];
    runningElfSha256(running);
    return coreDump.erase(robot.resting() && flash_writes::mayWrite(), running, report);
}

// Answers a request that writes a file; false when it must not run now.
static bool mayWriteFiles(socket_message_CorrelationResponse &res) {
    if (flash_writes::mayWrite()) return true;
    res.status_code = 409;
    strncpy(res.error_message, "Files are written only while the robot stands still", sizeof(res.error_message) - 1);
    return false;
}

static void replyOta(socket_message_CorrelationResponse &res, const OtaReply &reply) {
    res.status_code = reply.status;
    strncpy(res.error_message, reply.reason, sizeof(res.error_message) - 1);
}

// A reason that fits the reply whole; a longer one does not compile.
struct Refusal {
    const char *text;
    template <size_t N>
    constexpr Refusal(const char (&reason)[N]) : text(reason) {
        static_assert(N <= sizeof(socket_message_CorrelationResponse::error_message));
    }
};

// Why a goal was refused, for the app and the facade to show (MotionService::startGoal).
static Refusal goalRefusal(uint32_t status) {
    switch (status) {
        case 400: return "A malformed goal or style";
        case 409: return "A goal needs a standing or walking robot, and no update";
        case 422:
            if (NEW_LEGS) return "This robot walks goals in the gait WALK only";
            return "No goal walks in this style: TUNED, or no speed at its posture";
        case 423: return "The handheld controller is driving";
        default: return "";
    }
}

static constexpr size_t WIFI_SCAN_RESULT_CAPACITY = 20;

// The sweep takes 14 control ticks, some 70 ms; the requesting transport task waits for it at most half a second.
static constexpr TickType_t I2C_SCAN_POLL = pdMS_TO_TICKS(5);
static constexpr int I2C_SCAN_POLLS = 100;
static_assert(sizeof(socket_message_I2CScanData::devices) / sizeof(socket_message_I2CDevice) >= I2CScan::RANGE,
              "an I2C scan reply holds every address");

static Refusal i2cScanRefusal(I2CScan::Outcome outcome) {
    switch (outcome) {
        case I2CScan::Outcome::ALREADY_RUNNING: return "An I2C scan is already running";
        case I2CScan::Outcome::BUS_BUSY: return "The I2C bus is busy";
        case I2CScan::Outcome::BUS_FAULT: return "The I2C bus is not running or failed a probe";
        case I2CScan::Outcome::TIMED_OUT: return "The control task did not finish the I2C scan";
        default: return "";
    }
}

// IMU calibration's 1-2 s of transfers run on core 1, where the bus's interrupt is bound, like every other transfer: a
// transfer from core 0 can take a stale completion for its own (I2C scan in docs/firmware.md). So a short-lived task
// below the control task's priority calibrates, and the transport task waits for it, at most 10 s, within the app's
// 15 s request timeout. A calibration that outlasts the wait is dropped when it ends.
static constexpr TickType_t IMU_CALIBRATION_WAIT = pdMS_TO_TICKS(10000);

enum class ImuCalibrationRun { DONE, NOT_STARTED, TIMED_OUT };

// Shared by the waiting transport task and the calibration task; the later of the two to let go frees it.
struct ImuCalibrationJob {
    SemaphoreHandle_t done = xSemaphoreCreateBinary();
    ImuCalibration result = ImuCalibration_defaults();
    imu_calibration::Check check = imu_calibration::Check::MOVING;
    ~ImuCalibrationJob() {
        if (done) vSemaphoreDelete(done);
    }
};

static void runImuCalibration(void *arg) {
    std::unique_ptr<std::shared_ptr<ImuCalibrationJob>> job(static_cast<std::shared_ptr<ImuCalibrationJob> *>(arg));
    (*job)->check = robot.calibrateIMU((*job)->result);
    xSemaphoreGive((*job)->done);
    job.reset();
    vTaskDelete(nullptr);
}

static ImuCalibrationRun calibrateImuOnCore1(ImuCalibration &result, imu_calibration::Check &check) {
    auto job = std::make_shared<ImuCalibrationJob>();
    if (!job->done) return ImuCalibrationRun::NOT_STARTED;
    auto *taskJob = new std::shared_ptr<ImuCalibrationJob>(job);
    if (xTaskCreatePinnedToCore(runImuCalibration, "imu_cal", 4096, taskJob, 4, nullptr, 1) != pdPASS) {
        delete taskJob;
        return ImuCalibrationRun::NOT_STARTED;
    }
    if (xSemaphoreTake(job->done, IMU_CALIBRATION_WAIT) != pdTRUE) return ImuCalibrationRun::TIMED_OUT;
    result = job->result;
    check = job->check;
    return ImuCalibrationRun::DONE;
}

// Settings are persisted as binary protobuf under FS_CONFIG_DIRECTORY (the files keep their
// .json names), so erasing NVS alone leaves WiFi credentials and servo calibration in place after a
// factory reset. True when no file is left; a missing directory holds none.
static bool eraseConfigDirectory() {
    flash_writes::drop();
    DIR *dir = opendir(FS_CONFIG_DIRECTORY);
    if (!dir) return true;
    bool erased = true;
    for (struct dirent *entry = readdir(dir); entry; entry = readdir(dir)) {
        if (entry->d_type == DT_DIR) continue;
        std::string path = std::string(FS_CONFIG_DIRECTORY "/") + entry->d_name;
        if (unlink(path.c_str()) == 0) continue;
        ESP_LOGW(TAG, "Failed to erase %s", path.c_str());
        erased = false;
    }
    closedir(dir);
    return erased;
}

// Drops the servos before the chip goes down: the PCA9685 keeps its last outputs across an ESP reset
// and deep sleep, so a restart would otherwise leave the legs energised while the firmware reports
// DEACTIVATED. The control task applies the mode at its next tick, so give it a moment to reach the driver.
static void deactivateServos() {
    EventBus<ModeMsg>::publish({MOTION_STATE::DEACTIVATED});
    vTaskDelay(pdMS_TO_TICKS(50));
}

// The robot a system command acts on (system_command.h).
struct SystemCommandTarget {
    void deactivateServos() { ::deactivateServos(); }
    bool eraseSettings() {
        const bool files = eraseConfigDirectory();
        const bool nvs = nvs_flash_erase() == ESP_OK;
        return files && nvs;
    }
};

void registerHandlers(CommAdapterBase &c) {
    c.on<socket_message_ControllerInputData>([](const socket_message_ControllerInputData &in, int) {
        CommandMsg cmd = commandFromInput(in);
        if (cmd.sanitize()) EventBus<CommandMsg>::publish(cmd);
    });
    c.on<socket_message_ModeData>([](const socket_message_ModeData &m, int) {
        const std::optional<MOTION_STATE> mode = motionStateFromWire(m.mode);
        if (!mode) return;
        // The robot stays deactivated while a new firmware is written (ota_service::stopMotion).
        if (ota_service::inProgress()) return;
        EventBus<ModeMsg>::publish({*mode});
    });
    c.on<socket_message_GaitData>([](const socket_message_GaitData &g, int) {
        if ((int)g.gait < 0 || (int)g.gait > (int)_socket_message_GaitEnum_MAX) return;
        robot.requestGait(static_cast<GaitType>(g.gait));
    });
    c.on<socket_message_StanceData>([](const socket_message_StanceData &s, int) {
        if ((int)s.stance < 0 || (int)s.stance > (int)socket_message_StanceEnum_STANCE_CRAB) return;
        robot.requestStance(static_cast<Stance>(s.stance));
    });
    c.on<socket_message_ServoPWMData>([](const socket_message_ServoPWMData &s, int) {
        EventBus<ServoSignalMsg>::publish({static_cast<int8_t>(s.servo_id), static_cast<uint16_t>(s.servo_pwm)});
    });
    c.on<socket_message_ServoStateData>(
        [](const socket_message_ServoStateData &s, int) { EventBus<ServoStateMsg>::publish({s.active}); });
    // A drag of the 3D model in IDLE; the motion ignores it in any other mode (MotionService::setJoint).
    c.on<socket_message_JointAngleData>([](const socket_message_JointAngleData &j, int) {
        if (j.servo < NUM_SERVO) robot.setJoint(static_cast<int>(j.servo), j.degrees);
    });
    c.on<socket_message_AnimationPlay>([](const socket_message_AnimationPlay &p, int) {
        if (!anim::validName(p.name)) return;
        AnimationCommandMsg cmd {};
        strncpy(cmd.name, p.name, sizeof(cmd.name) - 1);
        cmd.paramCount = p.params_count < 10 ? p.params_count : 10;
        for (int i = 0; i < cmd.paramCount; ++i) {
            if (!std::isfinite(p.params[i].value)) return;
            cmd.params[i] = {(int)p.params[i].id, p.params[i].value};
        }
        robot.animationPlay(cmd);
    });
    c.on<socket_message_AnimationStop>([](const socket_message_AnimationStop &, int) { robot.animationStop(); });
    c.on<socket_message_PoseData>([](const socket_message_PoseData &p, int) {
        if (p.legs_count != 0 && p.legs_count != 6) return;
        PoseMsg pose {};
        const float body[6] = {p.body.roll, p.body.pitch, p.body.yaw, p.body.x, p.body.y, p.body.z};
        for (int a = 0; a < 6; ++a) {
            if (!std::isfinite(body[a])) return;
            pose.body[a] = body[a];
        }
        for (int i = 0; i < (int)p.legs_count; ++i) {
            const animation_LegTarget &lt = p.legs[i];
            pose.joints[i] = lt.which_target == animation_LegTarget_joints_tag;
            const float *v = pose.joints[i] ? &lt.target.joints.coxa : &lt.target.foot.x;
            for (int k = 0; k < 3; ++k) {
                if (!std::isfinite(v[k])) return;
                pose.legs[i][k] = v[k];
            }
        }
        robot.animationPose(pose);
    });

    // Owned per adapter: the response holds a pointer into it until adapter->emit returns, and the
    // websocket and BLE decoders run on separate tasks, so a single shared buffer would tear.
    auto scanBuffer = std::make_shared<std::array<api_WifiNetworkScan, WIFI_SCAN_RESULT_CAPACITY>>();
    c.on<socket_message_CorrelationRequest>([adapter = &c, scanBuffer](const socket_message_CorrelationRequest &req,
                                                                       int clientId) {
        socket_message_CorrelationResponse res = socket_message_CorrelationResponse_init_zero;
        res.correlation_id = req.correlation_id;
        res.status_code = 200;
        switch (req.which_request) {
            case socket_message_CorrelationRequest_features_data_request_tag: {
                res.which_response = socket_message_CorrelationResponse_features_data_response_tag;
                auto &f = res.response.features_data_response;
                strncpy(f.firmware_name, APP_NAME, sizeof(f.firmware_name) - 1);
                strncpy(f.firmware_version, APP_VERSION, sizeof(f.firmware_version) - 1);
                runningElfSha256(f.firmware_elf_sha256);
                f.camera = USE_CAMERA;
                f.imu = robot.imuPresent();
                f.mag = robot.magnetometerPresent();
                f.servo = true;
                f.mdns = USE_MDNS;
                f.settings_topics = true;
                robotId(f.robot_id);
                static_assert(std::string_view(board::BOARD.target).size() < sizeof(f.built_target));
                strncpy(f.built_target, board::BOARD.target, sizeof(f.built_target) - 1);
                break;
            }
            case socket_message_CorrelationRequest_system_information_request_tag: {
                res.which_response = socket_message_CorrelationResponse_system_information_response_tag;
                auto &sys = res.response.system_information_response;
                sys.has_analytics_data = true;
                sys.has_static_system_information = true;
                fillAnalytics(sys.analytics_data);
                fillStaticInfo(sys.static_system_information);
                break;
            }
            case socket_message_CorrelationRequest_i2c_scan_data_request_tag: {
                res.which_response = socket_message_CorrelationResponse_i2c_scan_data_tag;
                auto &scan = res.response.i2c_scan_data;
                I2CScan::Found found;
                const I2CScan::Outcome outcome =
                    i2cScan.request(found, [] { vTaskDelay(I2C_SCAN_POLL); }, I2C_SCAN_POLLS);
                if (outcome != I2CScan::Outcome::DONE) {
                    res.status_code = 503;
                    strncpy(res.error_message, i2cScanRefusal(outcome).text, sizeof(res.error_message) - 1);
                }
                for (size_t i = 0; i < found.count; i++)
                    scan.devices[scan.devices_count++].address = found.addresses[i];
                break;
            }
            case socket_message_CorrelationRequest_wifi_settings_update_tag: {
                StateUpdateResult r = wifiService.update(
                    [&req](WiFiSettings &s) {
                        // The app never holds the merge fingerprint; keep it, or a network deleted in
                        // the app would come back from secrets.h at the next boot.
                        WiFiSettings incoming = req.request.wifi_settings_update;
                        incoming.applied_secret = s.applied_secret;
                        return WiFiSettings_update(incoming, s);
                    },
                    "correlation");
                if (r == StateUpdateResult::ERROR) res.status_code = 400;
                res.which_response = socket_message_CorrelationResponse_wifi_settings_tag;
                settings_topics::readRedacted(wifiService, res.response.wifi_settings);
                break;
            }
            case socket_message_CorrelationRequest_wifi_networks_get_tag: {
                api_WifiNetworkScan *scanBuf = scanBuffer->data();
                int count = WiFiService::networksProto(scanBuf, WIFI_SCAN_RESULT_CAPACITY);
                res.which_response = socket_message_CorrelationResponse_wifi_network_list_tag;
                res.response.wifi_network_list.networks = scanBuf;
                res.response.wifi_network_list.networks_count = count < 0 ? 0 : count;
                if (count == -1)
                    res.status_code = 202; // scan running; client polls again
                else if (count == -2)
                    res.status_code = 503; // radio busy (STA connecting); give up
                break;
            }
            case socket_message_CorrelationRequest_ap_settings_update_tag: {
                StateUpdateResult r = apService.update(
                    [&req](APSettings &s) { return APSettings_update(req.request.ap_settings_update, s); },
                    "correlation");
                if (r == StateUpdateResult::ERROR) res.status_code = 400;
                res.which_response = socket_message_CorrelationResponse_ap_settings_tag;
                settings_topics::readRedacted(apService, res.response.ap_settings);
                break;
            }
            case socket_message_CorrelationRequest_mdns_settings_update_tag: {
                const MDNSSettings &incoming = req.request.mdns_settings_update;
                if (MDNSSettings_validHostname(incoming.hostname)) {
                    // The new name is live from the service task's next pass (MDNSService::applyPendingReconfigure).
                    mdnsService.update([&incoming](MDNSSettings &s) { return MDNSSettings_update(incoming, s); },
                                       "correlation");
                } else {
                    res.status_code = 400;
                    strncpy(res.error_message, "the hostname must be one DNS label: a-z, 0-9 and -",
                            sizeof(res.error_message) - 1);
                }
                res.which_response = socket_message_CorrelationResponse_mdns_settings_tag;
                settings_topics::readRedacted(mdnsService, res.response.mdns_settings);
                break;
            }
            case socket_message_CorrelationRequest_mdns_query_tag: {
                const MdnsScan::Reply reply =
                    mdnsScan.start(req.request.mdns_query, {adapter, clientId}, req.correlation_id);
                // The answers follow from the service task once the query has collected them (answerMdnsScan).
                if (reply.status == 202) return;
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                res.status_code = reply.status;
                strncpy(res.error_message, reply.reason, sizeof(res.error_message) - 1);
                break;
            }
            case socket_message_CorrelationRequest_servo_settings_update_tag: {
                StateUpdateResult r = servoSettingsService.update(
                    [&req](ServoSettings &s) { return ServoSettings_update(req.request.servo_settings_update, s); },
                    "correlation");
                if (r == StateUpdateResult::ERROR) {
                    res.status_code = 400;
                    if (!ServoSettings_ofThisRobot(req.request.servo_settings_update))
                        strncpy(res.error_message, "This calibration belongs to another robot",
                                sizeof(res.error_message) - 1);
                }
                res.which_response = socket_message_CorrelationResponse_servo_settings_tag;
                settings_topics::readRedacted(servoSettingsService, res.response.servo_settings);
                break;
            }
            case socket_message_CorrelationRequest_servo_centre_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                res.status_code = robot.centreServos();
                if (res.status_code == 409)
                    strncpy(res.error_message, "Only an idle robot, with no mode on its way, centres its servos",
                            sizeof(res.error_message) - 1);
                break;
            }
            case socket_message_CorrelationRequest_peripheral_settings_update_tag: {
                StateUpdateResult r = peripheralSettingsService.update(
                    [&req](PeripheralSettings &s) {
                        return PeripheralSettings_update(req.request.peripheral_settings_update, s);
                    },
                    "correlation");
                if (r == StateUpdateResult::ERROR) res.status_code = 400;
                res.which_response = socket_message_CorrelationResponse_peripheral_settings_tag;
                settings_topics::readRedacted(peripheralSettingsService, res.response.peripheral_settings);
                break;
            }
            case socket_message_CorrelationRequest_camera_settings_update_tag: {
                const CameraSettings &incoming = req.request.camera_settings_update;
#if USE_CAMERA
                // A value in range that the sensor fitted still refuses is not stored as if it applied.
                const char *refusal = camera_service::refuses(incoming);
#else
                const char *refusal = nullptr;
#endif
                if (refusal) {
                    res.status_code = 400;
                    strncpy(res.error_message, refusal, sizeof(res.error_message) - 1);
                } else {
                    // Applied to the sensor by the service's update handler, once the update has released its lock.
                    StateUpdateResult r = cameraSettingsService.update(
                        [&incoming](CameraSettings &s) { return CameraSettings_update(incoming, s); }, "correlation");
                    if (r == StateUpdateResult::ERROR) {
                        res.status_code = 400;
                        strncpy(res.error_message, "a camera setting is out of the sensor's range",
                                sizeof(res.error_message) - 1);
                    }
                }
                res.which_response = socket_message_CorrelationResponse_camera_settings_tag;
                settings_topics::readRedacted(cameraSettingsService, res.response.camera_settings);
                break;
            }
            case socket_message_CorrelationRequest_imu_calibrate_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                if (!robot.imuPresent()) {
                    res.status_code = 503;
                } else if (!robot.resting()) {
                    res.status_code = 409;
                } else {
                    ImuCalibration calibration;
                    imu_calibration::Check check;
                    const ImuCalibrationRun run = calibrateImuOnCore1(calibration, check);
                    if (run != ImuCalibrationRun::DONE) {
                        const bool late = run == ImuCalibrationRun::TIMED_OUT;
                        res.status_code = late ? 504 : 500;
                        strncpy(res.error_message,
                                late ? "The IMU calibration did not finish in time" : "No memory for the calibration",
                                sizeof(res.error_message) - 1);
                        ESP_LOGW(TAG, "IMU calibration: %s", res.error_message);
                        break;
                    }
                    if (check == imu_calibration::Check::OK) {
                        imuCalibrationService.update(
                            [&](ImuCalibration &state) { return ImuCalibration_update(calibration, state); },
                            "correlation");
                    }
                    res.status_code = check == imu_calibration::Check::OK ? 200 : 422;
                    ESP_LOGI(TAG, "IMU calibration: %s",
                             check == imu_calibration::Check::OK       ? "done"
                             : check == imu_calibration::Check::MOVING ? "robot moving"
                                                                       : "robot tilted");
                }
                break;
            }
            case socket_message_CorrelationRequest_ota_start_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                const OtaReply reply =
                    otaSession.start(req.request.ota_start.size, {adapter, clientId}, esp_timer_get_time() / 1000);
                if (reply.status == 200) ota_service::stopMotion();
                replyOta(res, reply);
                break;
            }
            case socket_message_CorrelationRequest_ota_chunk_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                const auto &chunk = req.request.ota_chunk;
                replyOta(res, otaSession.chunk(chunk.index, chunk.data.bytes, chunk.data.size, {adapter, clientId},
                                               esp_timer_get_time() / 1000));
                break;
            }
            case socket_message_CorrelationRequest_ota_finish_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                const OtaReply reply = otaSession.finish({adapter, clientId});
                replyOta(res, reply);
                if (reply.status == 200) {
                    ota_service::publish(socket_message_OtaState_OTA_FINISHED, 100);
                    ota_service::rebootSoon();
                }
                break;
            }
            case socket_message_CorrelationRequest_file_write_chunk_tag: {
                const api_FileWriteChunk &w = req.request.file_write_chunk;
                std::string full;
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                if (!mayWriteFiles(res)) break;
                res.status_code =
                    file_transfer::resolve(w.path, full)
                        ? file_transfer::write(full.c_str(), w.offset, w.total_size, w.content.bytes, w.content.size)
                        : 400;
                break;
            }
            case socket_message_CorrelationRequest_file_read_chunk_tag: {
                const api_FileReadChunk &r = req.request.file_read_chunk;
                std::string full;
                auto &chunk = res.response.file_chunk;
                res.which_response = socket_message_CorrelationResponse_file_chunk_tag;
                size_t n = 0;
                res.status_code = file_transfer::resolve(r.path, full)
                                      ? file_transfer::read(full.c_str(), r.offset, r.length, chunk.content.bytes, n,
                                                            chunk.total_size)
                                      : 400;
                chunk.content.size = n;
                break;
            }
            case socket_message_CorrelationRequest_file_delete_tag: {
                std::string full;
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                if (!mayWriteFiles(res)) break;
                res.status_code =
                    file_transfer::resolve(req.request.file_delete.path, full) && unlink(full.c_str()) == 0 ? 200 : 400;
                break;
            }
            case socket_message_CorrelationRequest_file_list_tag: {
                const api_FileListRequest &l = req.request.file_list;
                res.which_response = socket_message_CorrelationResponse_file_list_tag;
                res.status_code = file_transfer::list(l.path, l.offset, res.response.file_list);
                // Firmware up to v0.1.1 answers this request, which it does not know, with a bare 400; this one gives
                // its reason, so the app tells the two apart (app/src/lib/transport/reply.ts).
                if (res.status_code == 400) strncpy(res.error_message, "bad path", sizeof(res.error_message) - 1);
                break;
            }
            case socket_message_CorrelationRequest_file_mkdir_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                if (!mayWriteFiles(res)) break;
                res.status_code = file_transfer::mkdir(req.request.file_mkdir.path);
                break;
            }
            case socket_message_CorrelationRequest_animation_validate_tag: {
                res.which_response = socket_message_CorrelationResponse_animation_report_tag;
                const auto &v = req.request.animation_validate;
                anim::ParamValue values[anim::PARAM_MAX];
                int count = 0;
                for (; count < v.params_count && std::isfinite(v.params[count].value); ++count)
                    values[count] = {(int)v.params[count].id, v.params[count].value};
                if (count < v.params_count) {
                    res.status_code = 400;
                    break;
                }
                robot.validateAnimation(v.name, values, count, res.response.animation_report);
                if (!res.response.animation_report.ok) res.status_code = 422;
                break;
            }
            case socket_message_CorrelationRequest_animation_list_request_tag: {
                res.which_response = socket_message_CorrelationResponse_animation_list_tag;
                auto &list = res.response.animation_list;
                list.entries_count = 0;
                AnimationStore::list([&list](const char *name, uint32_t size) {
                    if (list.entries_count >= sizeof(list.entries) / sizeof(list.entries[0])) return;
                    auto &e = list.entries[list.entries_count++];
                    strncpy(e.name, name, sizeof(e.name) - 1);
                    e.size = size;
                });
                break;
            }
            case socket_message_CorrelationRequest_odometry_get_tag: {
                res.which_response = socket_message_CorrelationResponse_odometry_tag;
                const OdometryEstimate e = robot.motion().odometry();
                res.response.odometry = {e.x, e.y, e.yaw, e.kinematicYaw, e.distance};
                if (req.request.odometry_get.reset && !robot.resetOdometry()) {
                    // A goal's origin is the pose. The refusal carries no pose, as a refused goal carries no status.
                    res.status_code = 409;
                    res.which_response = socket_message_CorrelationResponse_empty_tag;
                    strncpy(res.error_message, "No odometry reset while a goal runs", sizeof(res.error_message) - 1);
                }
                break;
            }
            case socket_message_CorrelationRequest_goal_move_tag: {
                const auto &m = req.request.goal_move;
                res.which_response = socket_message_CorrelationResponse_goal_status_tag;
                if ((unsigned)m.kind > (unsigned)socket_message_GoalKind_GOAL_ARC) {
                    res.status_code = 400;
                } else if (ota_service::inProgress()) {
                    // The robot stays deactivated while a new firmware is written.
                    res.status_code = 409;
                } else {
                    const Goal goal {static_cast<GoalKind>(m.kind), m.distance_m, m.angle_rad, m.radius_m, m.speed};
                    const CommandMsg style {0, 0, 0, 0, m.h, 0, m.s1, m.fd, m.stride};
                    res.status_code = robot.startGoal(goal, style, static_cast<GaitType>(m.gait), {adapter, clientId});
                }
                strncpy(res.error_message, goalRefusal(res.status_code).text, sizeof(res.error_message) - 1);
                // A refused request has no goal: the status of the one before is not its.
                if (res.status_code == 202) res.response.goal_status = robot.motion().goalStatus();
                break;
            }
            case socket_message_CorrelationRequest_goal_cancel_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                robot.cancelGoal();
                break;
            }
            case socket_message_CorrelationRequest_mapping_control_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                switch (req.request.mapping_control.command) {
                    case socket_message_MappingCommand_MAPPING_START:
                        if (mappingService.start()) break;
                        res.status_code = 503;
                        strncpy(res.error_message, "No memory for the map", sizeof(res.error_message) - 1);
                        break;
                    case socket_message_MappingCommand_MAPPING_STOP: mappingService.stop(); break;
                    case socket_message_MappingCommand_MAPPING_CLEAR: mappingService.clear(); break;
                    default: res.status_code = 400;
                }
                break;
            }
            case socket_message_CorrelationRequest_room_goal_tag: {
                const auto &goal = req.request.room_goal;
                res.which_response = socket_message_CorrelationResponse_mapping_status_tag;
                const auto [status, reason] =
                    ota_service::inProgress()
                        ? mapping::RoomWalk::Answer {409, "The robot is being updated"}
                        : mappingService.goTo({goal.x, goal.y}, {adapter, clientId, adapter->reportsLeaving()});
                res.status_code = status;
                strncpy(res.error_message, reason, sizeof(res.error_message) - 1);
                mappingService.status(res.response.mapping_status);
                break;
            }
            case socket_message_CorrelationRequest_map_tiles_get_tag: {
                res.which_response = socket_message_CorrelationResponse_map_tiles_tag;
                mappingService.tiles(req.request.map_tiles_get, res.response.map_tiles);
                break;
            }
            case socket_message_CorrelationRequest_mapping_settings_update_tag: {
                mappingSettingsService.update(
                    [&req](MappingSettings &s) {
                        return MappingSettings_update(req.request.mapping_settings_update, s);
                    },
                    "correlation");
                res.which_response = socket_message_CorrelationResponse_mapping_settings_tag;
                settings_topics::readRedacted(mappingSettingsService, res.response.mapping_settings);
                break;
            }
            case socket_message_CorrelationRequest_task_stats_request_tag: {
                res.which_response = socket_message_CorrelationResponse_task_stats_tag;
                // The snapshot masks interrupts for longer than the overload alarm can wait (power/overload_guard.h).
                if (supplyInUse()) {
                    res.status_code = 409;
                    strncpy(res.error_message, "The task table is not read while the servos have power",
                            sizeof(res.error_message) - 1);
                    break;
                }
                res.status_code = taskStats.fill(res.response.task_stats);
                if (res.status_code != 200)
                    strncpy(res.error_message, "No room for the task snapshot", sizeof(res.error_message) - 1);
                break;
            }
            case socket_message_CorrelationRequest_core_dump_get_tag: {
                res.which_response = socket_message_CorrelationResponse_core_dump_report_tag;
                coreDump.report(res.response.core_dump_report);
                break;
            }
            case socket_message_CorrelationRequest_core_dump_read_tag: {
                const auto &r = req.request.core_dump_read;
                res.which_response = socket_message_CorrelationResponse_file_chunk_tag;
                res.status_code = core_dump::readChunk(coreDumpStore, r.offset, r.length, res.response.file_chunk);
                break;
            }
            case socket_message_CorrelationRequest_core_dump_erase_tag: {
                res.which_response = socket_message_CorrelationResponse_core_dump_report_tag;
                res.status_code = eraseCoreDump(res.response.core_dump_report);
                if (res.status_code == 409)
                    strncpy(res.error_message, "Deactivate the robot or let it idle first",
                            sizeof(res.error_message) - 1);
                else if (res.status_code == 500)
                    strncpy(res.error_message, "Erasing the core dump failed", sizeof(res.error_message) - 1);
                break;
            }
            case socket_message_CorrelationRequest_system_command_tag: {
                res.which_response = socket_message_CorrelationResponse_empty_tag;
                SystemCommandTarget target;
                const SystemCommandOutcome outcome = runSystemCommand(req.request.system_command.command, target);
                res.status_code = outcome.status;
                strncpy(res.error_message, outcome.reason, sizeof(res.error_message) - 1);
                after_reply::schedule(outcome.after);
                break;
            }
            // A request this firmware does not know. No other reply is a 501, so the app reads it as firmware too old
            // for the request (app/src/lib/transport/reply.ts); firmware up to v0.1.1 answered a bare 400 here.
            default: res.status_code = 501; break;
        }
        adapter->emit(res, clientId);
    });
}
