#if SWITCHED_SUPPLY

#include <power/power_service.h>

#include <driver/gpio.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <atomic>

#include <board.h>
#include <peripherals/drivers/bq25887.h>
#include <power/bench.h>
#include <power/overload_alarm.h>
#include <power/pack_check.h>
#include <power/power_policy.h>
#include <power/power_status.h>
#include <power/servo_supply.h>
#include <ota_service.h>
#include <robot_services.h>

namespace {

constexpr const char *TAG = "Power";
constexpr const board::PowerPins &PINS = board::BOARD.power;

constexpr int STEP_MS = 100;
constexpr int CHARGER_POLL_MS = 1000;
constexpr int PACK_RECHECK_MS = 10000;
constexpr int NEWS_LEAVES_MS = 500;
constexpr float BATTERY_DIVIDER = 3.0f; // 200k over 100k

void IRAM_ATTR cutServos() { servo_supply::cut(); }

void makeOutputs(uint64_t pins) {
    gpio_config_t config = {};
    config.pin_bit_mask = pins;
    config.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&config));
}

class BatterySense {
  public:
    bool begin() {
        adc_unit_t unit;
        if (adc_oneshot_io_to_channel(PINS.batterySense, &unit, &_channel) != ESP_OK) return false;
        adc_oneshot_unit_init_cfg_t init = {};
        init.unit_id = unit;
        adc_oneshot_chan_cfg_t channel = {};
        channel.atten = ADC_ATTEN_DB_12;
        channel.bitwidth = ADC_BITWIDTH_DEFAULT;
        adc_cali_curve_fitting_config_t curve = {};
        curve.unit_id = unit;
        curve.chan = _channel;
        curve.atten = channel.atten;
        curve.bitwidth = channel.bitwidth;
        return adc_oneshot_new_unit(&init, &_adc) == ESP_OK &&
               adc_oneshot_config_channel(_adc, _channel, &channel) == ESP_OK &&
               adc_cali_create_scheme_curve_fitting(&curve, &_calibration) == ESP_OK;
    }

    // 0 when the converter fails, which reads as an empty battery.
    float volts() const {
        int sum = 0;
        for (int i = 0; i < SAMPLES; i++) {
            int millivolts = 0;
            if (adc_oneshot_get_calibrated_result(_adc, _calibration, _channel, &millivolts) != ESP_OK) return 0.0f;
            sum += millivolts;
        }
        return sum * BATTERY_DIVIDER / (SAMPLES * 1000.0f);
    }

  private:
    static constexpr int SAMPLES = 16;
    adc_oneshot_unit_handle_t _adc = nullptr;
    adc_cali_handle_t _calibration = nullptr;
    adc_channel_t _channel = ADC_CHANNEL_0;
};

BatterySense battery;
std::atomic<float> lastVolts {0.0f};

// No wake-up source: a battery that recovers wakes nothing, the switch and the reset button do.
[[noreturn]] void sleepUntilReset() {
    gpio_set_level(static_cast<gpio_num_t>(PINS.fiveVolt), 0);
    esp_deep_sleep_start();
}

void tellApp(ServoBlock block, int64_t nowMs) {
    static PowerStatusPushes pushes;
    const uint32_t offs = servo_supply::offs;
    const socket_message_PowerStatus status =
        powerStatus(block, servo_supply::lastOff, offs, lastVolts, overload_alarm::milliamps());
    if (pushes.due(status, nowMs)) PowerStatusBus::publish(status);
}

// The servos stay off until the next start, and each refusal is still told.
void unwatchedLoop(void *) {
    servo_supply::block = ServoBlock::UNWATCHED;
    for (;;) {
        tellApp(ServoBlock::UNWATCHED, esp_timer_get_time() / 1000);
        vTaskDelay(pdMS_TO_TICKS(STEP_MS));
    }
}

void powerLoop(void *) {
    Bq25887 charger(I2CBus::camera(), PINS.charger);
    PackCheck check(charger);
    PowerPolicy policy;
    int64_t polledAt = -CHARGER_POLL_MS, checkedAt = 0;
    ServoBlock shown = ServoBlock::CHECKING;
    bool satDown = false;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        const int64_t now = esp_timer_get_time() / 1000;
        const float volts = battery.volts();
        lastVolts = volts;
        if (now - polledAt >= CHARGER_POLL_MS) {
            polledAt = now;
            if (policy.chargerPolled(charger.usbPresent())) {
                checkedAt = now;
                check.start(now);
            }
        }
        if (check.running()) {
            if (const auto result = check.step(volts, now)) policy.packChecked(*result);
        } else if (policy.packUnproven() && now - checkedAt >= PACK_RECHECK_MS) {
            checkedAt = now;
            check.start(now);
        } else {
            policy.batteryRead(volts, now);
        }

#if BENCH_COMMANDS
        bench::powerStep();
#endif
        const ServoBlock block = ota_service::inProgress() ? ServoBlock::UPDATING : policy.block();
        servo_supply::block = block;
        if (block != shown) {
            ESP_LOGW(TAG, "battery %.2f V, servos blocked: %s", volts, name(block));
            shown = block;
        }
        const bool powered = robot.servos().powered();
        if (block == ServoBlock::NONE || !powered) {
            satDown = false;
        } else if (!satDown) {
            robot.sitDown();
            servo_supply::noteOff(block);
            satDown = true;
        }
        const bool sleeps = policy.sleeps() && !powered;
        if (sleeps && servo_supply::lastOff != block) servo_supply::noteOff(block);
        tellApp(block, now);
        if (sleeps) {
            ESP_LOGW(TAG, "battery at %.2f V: sleeping until the switch or the reset button", volts);
            vTaskDelay(pdMS_TO_TICKS(NEWS_LEAVES_MS));
            sleepUntilReset();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(STEP_MS));
    }
}

} // namespace

namespace power_service {

void begin() {
    // The levels before the pins are made outputs, so none is driven the wrong way in between.
    servo_supply::cut();
    gpio_set_level(static_cast<gpio_num_t>(PINS.fiveVolt), 1);
    makeOutputs(1ULL << PINS.servoOutputsOff | 1ULL << PINS.servoSupply | 1ULL << PINS.fiveVolt);
    // A restart by software resets the processors and leaves the pins as they are.
    ESP_ERROR_CHECK(esp_register_shutdown_handler(cutServos));
    ESP_ERROR_CHECK(esp_deep_sleep_register_hook(cutServos));

    constexpr board::I2cPins bus = board::BOARD.cameraBus;
    I2CBus::camera().begin(static_cast<gpio_num_t>(bus.sda), static_cast<gpio_num_t>(bus.scl), 400000);
}

void start() {
    const bool measures = battery.begin(), watches = overload_alarm::begin();
    if (!measures) ESP_LOGE(TAG, "the battery's voltage cannot be read: servos stay off");
    if (!watches) ESP_LOGE(TAG, "the overload alarm did not start: servos stay off");
    const TaskFunction_t loop = measures && watches ? powerLoop : unwatchedLoop;
    if (xTaskCreatePinnedToCoreWithCaps(loop, "power", 4096, nullptr, 3, nullptr, 0, MALLOC_CAP_SPIRAM) != pdPASS)
        ESP_LOGE(TAG, "no memory for the power task: servos stay off");
}

float batteryVolts() { return lastVolts; }

} // namespace power_service

// The panic handler writes the core dump and then restarts the processors, which leaves the servos' pins as they are,
// so the robot would hold its last pulses, unwatched, until the next start.
extern "C" {
void __real_esp_panic_handler(void *info);
void IRAM_ATTR __wrap_esp_panic_handler(void *info) {
    servo_supply::cut();
    __real_esp_panic_handler(info);
}
}

#endif
