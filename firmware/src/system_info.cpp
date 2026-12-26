#include <esp_log.h>
#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_flash.h>
#include <esp_littlefs.h>
#include <esp_mac.h>
#include <esp_app_desc.h>
#include <esp_timer.h>
#include <driver/temperature_sensor.h>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <iterator>

#include <robot_services.h>
#include <filesystem.h>
#include <peripherals/i2c_bus.h>

static const char *TAG = "main";

static temperature_sensor_handle_t coreTempSensor = nullptr;

void initCoreTempSensor() {
    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&cfg, &coreTempSensor) != ESP_OK ||
        temperature_sensor_enable(coreTempSensor) != ESP_OK) {
        ESP_LOGW(TAG, "Core temperature sensor unavailable");
        coreTempSensor = nullptr;
    }
}

static const char *resetReasonName(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON: return "power-on";
        case ESP_RST_EXT: return "external pin";
        case ESP_RST_SW: return "software restart";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "interrupt watchdog";
        case ESP_RST_TASK_WDT: return "task watchdog";
        case ESP_RST_WDT: return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
        case ESP_RST_BROWNOUT: return "brownout";
        case ESP_RST_SDIO: return "SDIO";
        case ESP_RST_USB: return "USB peripheral";
        case ESP_RST_JTAG: return "JTAG";
        case ESP_RST_EFUSE: return "efuse error";
        case ESP_RST_PWR_GLITCH: return "power glitch";
        case ESP_RST_CPU_LOCKUP: return "CPU lockup";
        default: return "unknown";
    }
}

// The full 32-byte hash from the app descriptor; esp_app_get_elf_sha256() would cut it to
// CONFIG_APP_RETRIEVE_LEN_ELF_SHA digits. Writes 64 hex digits and a terminator.
void runningElfSha256(char out[65]) {
    const uint8_t *sha = esp_app_get_description()->app_elf_sha256;
    for (int i = 0; i < 32; i++) snprintf(out + 2 * i, 3, "%02x", sha[i]);
}

// The robot's identity, which no setting changes: the base MAC as 12 lowercase hex digits and a terminator. The app
// matches its saved robot by it, since every robot ships with the same mDNS name.
void robotId(char out[13]) {
    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_BASE);
    snprintf(out, 13, "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// The search walks the whole heap with interrupts masked, for a time nobody has measured and the overload alarm cannot
// spare (power/overload_guard.h): a board that has one keeps the last figure while its servos have power.
static size_t largestInternalBlock() {
    static std::atomic<size_t> last {0};
    if (!supplyInUse()) last = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    return last;
}

void fillAnalytics(socket_message_AnalyticsData &a) {
    // Internal RAM only, like total_heap: PSRAM would swamp the figure and hide internal exhaustion.
    a.free_heap = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    a.min_free_heap = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    a.total_heap = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
    a.max_alloc_heap = largestInternalBlock();
    a.psram_size = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    a.free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    a.uptime = esp_timer_get_time() / 1000000;
    size_t total = 0, used = 0;
    if (esp_littlefs_info(FS_PARTITION_LABEL, &total, &used) == ESP_OK) {
        a.fs_total = (int)total;
        a.fs_used = (int)used;
    }
    CpuMonitor::Usage cpu = cpuMonitor.latest();
    a.cpu0_usage = cpu.core0;
    a.cpu1_usage = cpu.core1;
    a.cpu_usage = cpu.total;
    float celsius = 0.0f;
    if (coreTempSensor && temperature_sensor_get_celsius(coreTempSensor, &celsius) == ESP_OK) a.core_temp = celsius;
    i2c_health::DeviceErrors devices[I2CBus::MAX_DEVICES];
    const size_t count = I2CBus::instance().errors(devices, std::size(a.i2c_errors));
    for (size_t i = 0; i < count; i++) a.i2c_errors[i] = {devices[i].address, devices[i].nacks, devices[i].timeouts};
    a.i2c_errors_count = count;
    a.i2c_bus_recoveries = I2CBus::instance().recoveries();
    a.free_dma = heap_caps_get_free_size(MALLOC_CAP_DMA);
    a.max_alloc_dma = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
    a.control_ticks = controlTiming.ticks;
    a.control_overruns = controlTiming.overruns;
    a.control_busy_us = controlTiming.busyUs;
}

void fillStaticInfo(socket_message_StaticSystemInformation &s) {
    strncpy(s.esp_platform, CONFIG_IDF_TARGET, sizeof(s.esp_platform) - 1);
    strncpy(s.cpu_type, CONFIG_IDF_TARGET, sizeof(s.cpu_type) - 1);
    strncpy(s.firmware_version, APP_VERSION, sizeof(s.firmware_version) - 1);
    strncpy(s.sdk_version, esp_get_idf_version(), sizeof(s.sdk_version) - 1);
    s.cpu_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    esp_chip_info_t info;
    esp_chip_info(&info);
    s.cpu_cores = info.cores;
    uint32_t flash_size = 0;
    esp_flash_get_size(nullptr, &flash_size);
    s.flash_chip_size = flash_size;
    strncpy(s.cpu_reset_reason, resetReasonName(esp_reset_reason()), sizeof(s.cpu_reset_reason) - 1);
}
