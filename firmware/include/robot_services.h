#pragma once

#include <cstdint>

#include <feature_flags.h>
#include <wifi_service.h>
#include <ap_service.h>
#include <mdns_service.h>
#include <mdns_scan.h>
#include <servo_settings_service.h>
#include <peripherals_settings_service.h>
#include <settings/camera_settings_service.h>
#include <imu_calibration_service.h>
#include <ota_session.h>
#include <communication/comm_base.hpp>
#include <communication/websocket.h>
#include <communication/ble.h>
#include <communication/serial_adapter.h>
#include <hexapod.h>
#include <peripherals/i2c_scan.h>
#include <lidar/lidar_service.h>
#include <mapping/mapping_service.h>
#include <settings/mapping_settings_service.h>
#include <control_timing.h>
#include <cpu_stats.h>
#include <task_stats.h>
#include <power/supply_claim.h>
#include <core_dump_flash.h>
#include <platform_shared/message.pb.h>

// The services app_main owns (main.cpp) that its request handlers (request_handlers.cpp), its transports
// (transport_setup.cpp) and its system information (system_info.cpp) share.
extern WiFiService wifiService;
extern APService apService;
extern MDNSService mdnsService;
extern MdnsScan mdnsScan;
extern ServoSettingsService servoSettingsService;
extern PeripheralSettingsService peripheralSettingsService;
extern CameraSettingsService cameraSettingsService;
extern ImuCalibrationService imuCalibrationService;
extern OtaSession otaSession;
extern Websocket &wsSocket;
extern BLE &bleAdapter;
#if FT_ENABLED(USE_SERIAL_LINK)
extern SerialAdapter &serialAdapter;
#endif
extern Hexapod robot;
extern I2CScan i2cScan;
extern LidarService lidar;
extern MappingService mappingService;
extern MappingSettingsService mappingSettingsService;
extern ControlTiming controlTiming;
extern CpuMonitor cpuMonitor;
extern TaskStats taskStats;
extern EspCoreDumpStore coreDumpStore;
extern core_dump::Readout coreDump;

// Whether the servos' supply may be on, on a board that switches it: for the robot, or for a test command of the bench
// build.
inline bool supplyInUse() { return supplyClaim.heldBy(SupplyUser::ROBOT) || supplyClaim.heldBy(SupplyUser::BENCH); }

void registerHandlers(CommAdapterBase &c);

void setupComm();
void answerMdnsScan();
void resendDroppedState();
bool anyoneListening(int32_t tag);
bool anyClientConnected();

template <typename T>
void emitAll(const T &msg) {
    wsSocket.emit(msg);
    bleAdapter.emit(msg);
#if FT_ENABLED(USE_SERIAL_LINK)
    serialAdapter.emit(msg);
#endif
}

void initCoreTempSensor();
void runningElfSha256(char out[65]);
void robotId(char out[13]);
void fillAnalytics(socket_message_AnalyticsData &a);
void fillStaticInfo(socket_message_StaticSystemInformation &s);
