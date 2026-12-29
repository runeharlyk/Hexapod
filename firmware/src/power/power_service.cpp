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
#include <optional>

#include <board.h>
#include <peripherals/drivers/bq25887.h>
#include <power/bench.h>
#include <power/charge_control.h>
#include <power/charge_progress.h>
#include <power/overload_alarm.h>
#include <power/pack_check.h>
#include <power/power_policy.h>
#include <power/power_status.h>
#include <power/servo_supply.h>
#include <power/usb_port.h>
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

// The battery's and the USB port's sense pins, both on ADC1.
class PowerSense {
  public:
    // Whether the battery can be read. A port that cannot counts as the weakest.
    bool begin() {
        adc_oneshot_unit_init_cfg_t init = {};
        init.unit_id = ADC_UNIT_1;
        if (adc_oneshot_new_unit(&init, &_adc) != ESP_OK) return false;
        if (!open(_usb)) ESP_LOGE(TAG, "the USB port's current cannot be read: 500 mA");
        return open(_battery);
    }

    // 0 when the converter fails, which reads as an empty battery.
    float volts() const { return millivolts(_battery).value_or(0) * BATTERY_DIVIDER / 1000.0f; }

    std::optional<int> usbMillivolts() const { return millivolts(_usb); }

  private:
    static constexpr int SAMPLES = 16;

    struct Pin {
        int gpio;
        adc_atten_t atten;
        adc_channel_t channel = ADC_CHANNEL_0;
        adc_cali_handle_t calibration = nullptr; // none until it is open
    };

    bool open(Pin &pin) {
        adc_unit_t unit;
        if (adc_oneshot_io_to_channel(pin.gpio, &unit, &pin.channel) != ESP_OK || unit != ADC_UNIT_1) return false;
        adc_oneshot_chan_cfg_t channel = {};
        channel.atten = pin.atten;
        channel.bitwidth = ADC_BITWIDTH_DEFAULT;
        adc_cali_curve_fitting_config_t curve = {};
        curve.unit_id = unit;
        curve.chan = pin.channel;
        curve.atten = channel.atten;
        curve.bitwidth = channel.bitwidth;
        return adc_oneshot_config_channel(_adc, pin.channel, &channel) == ESP_OK &&
               adc_cali_create_scheme_curve_fitting(&curve, &pin.calibration) == ESP_OK;
    }

    std::optional<float> millivolts(const Pin &pin) const {
        if (!pin.calibration) return std::nullopt;
        int sum = 0;
        for (int i = 0; i < SAMPLES; i++) {
            int millivolts = 0;
            if (adc_oneshot_get_calibrated_result(_adc, pin.calibration, pin.channel, &millivolts) != ESP_OK)
                return std::nullopt;
            sum += millivolts;
        }
        return static_cast<float>(sum) / SAMPLES;
    }

    adc_oneshot_unit_handle_t _adc = nullptr;
    Pin _battery {.gpio = PINS.batterySense, .atten = ADC_ATTEN_DB_12};
    Pin _usb {.gpio = PINS.usbSense, .atten = ADC_ATTEN_DB_2_5}; // to 1250 mV; the strongest port gives 1020
};

PowerSense sense;

class Charge {
  public:
    void poll(Pack pack, float volts) {
        _port.read(sense.usbMillivolts());
        // A pack the protector has cut off shows itself only once it is charged, which a weak port cannot do beside
        // the logic it feeds.
        const bool allowed = pack == Pack::PROVEN || _port.milliamps() > UsbPort::LEAST_MA;
        const ChargeState state = _control.poll(_port.milliamps(), allowed, pack, volts, esp_timer_get_time() / 1000);
        if (state != _state)
            ESP_LOGW(TAG, "charge: %s, at most %d mA from USB, battery %.2f V", name(state), _port.milliamps(), volts);
        _state = state;
        _progress.poll(state, volts);
    }

    Bq25887 &charger() { return _charger; }
    ChargeReport report() const { return {_state, _port.milliamps(), _progress.stalled()}; }

  private:
    Bq25887 _charger {I2CBus::camera(), PINS.charger};
    ChargeControl<Bq25887> _control {_charger};
    UsbPort _port;
    ChargeProgress _progress;
    ChargeState _state = ChargeState::UNPLUGGED;
};

std::atomic<float> lastVolts {0.0f};

// No wake-up source: a battery that recovers wakes nothing, the switch and the reset button do.
[[noreturn]] void sleepUntilReset() {
    gpio_set_level(static_cast<gpio_num_t>(PINS.fiveVolt), 0);
    esp_deep_sleep_start();
}

void tellApp(ServoBlock block, const Charge &charge, int64_t nowMs) {
    static PowerStatusPushes pushes;
    const uint32_t offs = servo_supply::offs;
    const socket_message_PowerStatus status = powerStatus(robot.servos().powered(), block, servo_supply::lastOff, offs,
                                                          lastVolts, charge.report(), overload_alarm::milliamps());
    if (pushes.due(status, nowMs)) PowerStatusBus::publish(status);
}

// The servos stay off until the next start, and each refusal is still told.
void unwatchedLoop(void *) {
    servo_supply::block = ServoBlock::UNWATCHED;
    Charge charge;
    for (int step = 0;; step++) {
        lastVolts = sense.volts();
        if (step % (CHARGER_POLL_MS / STEP_MS) == 0) charge.poll(Pack::UNCHECKED, lastVolts);
        tellApp(ServoBlock::UNWATCHED, charge, esp_timer_get_time() / 1000);
        vTaskDelay(pdMS_TO_TICKS(STEP_MS));
    }
}

void powerLoop(void *) {
    Charge charge;
    PackCheck check(charge.charger());
    PowerPolicy policy;
    int64_t polledAt = -CHARGER_POLL_MS, checkedAt = 0;
    ServoBlock shown = ServoBlock::CHECKING;
    bool satDown = false;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        const int64_t now = esp_timer_get_time() / 1000;
        const float volts = sense.volts();
        lastVolts = volts;
        if (now - polledAt >= CHARGER_POLL_MS) {
            polledAt = now;
            if (policy.chargerPolled(charge.charger().usbPresent())) {
                checkedAt = now;
                check.start(now);
            }
            if (!check.loading()) charge.poll(policy.packUnproven() ? Pack::UNPROVEN : Pack::PROVEN, volts);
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
        tellApp(block, charge, now);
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
    const bool measures = sense.begin(), watches = overload_alarm::begin();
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
