#if SWITCHED_SUPPLY

#include <power/overload_alarm.h>

#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <esp_attr.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/gpio_ll.h>
#include <algorithm>

#include <board.h>
#include <peripherals/i2c_bus.h>
#include <power/current_log.h>
#include <power/leg_supplies.h>
#include <power/sensor_reader.h>

// A flash write stops every task on both cores, so only the two interrupts keep the supply's cut in time then: they,
// and all they touch, lie in internal RAM.
#if !CONFIG_GPTIMER_ISR_CACHE_SAFE || !CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM
#error "the overload timer must run while the flash is written: sdkconfig.defaults.main-board"
#endif

namespace {

constexpr gpio_num_t ALARM_PIN = static_cast<gpio_num_t>(board::BOARD.power.overloadAlarm);
constexpr uint32_t CLOCK_HZ = 1000000;
constexpr int INTERRUPT_LEVEL = 3;
// The control loop's core, where every transfer on its bus runs, above all but the WiFi's and the system's tasks.
constexpr BaseType_t CORE = 1;
constexpr UBaseType_t PRIORITY = 20;

DRAM_ATTR portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR OverloadWatch watched;
gptimer_handle_t timer = nullptr;
TaskHandle_t reader = nullptr;

int64_t IRAM_ATTR now() {
    unsigned long long count = 0;
    gptimer_get_raw_count(timer, &count);
    return static_cast<int64_t>(count);
}

// With the lock held. A time already past fires at once.
void IRAM_ATTR setTimer() {
    const int64_t next = watched.guard.nextTimer();
    if (next == OverloadGuard::NEVER) {
        gptimer_set_alarm_action(timer, nullptr);
        return;
    }
    gptimer_alarm_config_t alarm;
    alarm.alarm_count = static_cast<uint64_t>(next);
    alarm.reload_count = 0;
    alarm.flags.auto_reload_on_alarm = false;
    gptimer_set_alarm_action(timer, &alarm);
}

// With the lock held. The level and not the edge: of two edges close together only the last interrupt may be left.
void IRAM_ATTR followPin() {
    if (gpio_ll_get_level(&GPIO, ALARM_PIN)) {
        watched.guard.alarmEnded(now());
    } else {
        watched.guard.alarm(now());
    }
    setTimer();
}

void IRAM_ATTR onPin(void *) {
    portENTER_CRITICAL_ISR(&lock);
    followPin();
    const bool alarming = watched.guard.alarming();
    portEXIT_CRITICAL_ISR(&lock);
    BaseType_t woken = pdFALSE;
    if (alarming) vTaskNotifyGiveFromISR(reader, &woken);
    portYIELD_FROM_ISR(woken);
}

bool IRAM_ATTR onTimer(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *) {
    portENTER_CRITICAL_ISR(&lock);
    const OverloadGuard::Timer due = watched.guard.timer(now());
    if (due == OverloadGuard::Timer::CUT) servo_supply::cut();
    setTimer();
    portEXIT_CRITICAL_ISR(&lock);
    BaseType_t woken = pdFALSE;
    if (due == OverloadGuard::Timer::READ) vTaskNotifyGiveFromISR(reader, &woken);
    return woken == pdTRUE;
}

template <typename Do>
auto locked(Do &&act) {
    portENTER_CRITICAL(&lock);
    const auto result = act();
    portEXIT_CRITICAL(&lock);
    return result;
}

bool startTimer() {
    gptimer_config_t config = {};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = CLOCK_HZ;
    config.intr_priority = INTERRUPT_LEVEL;
    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = onTimer;
    return gptimer_new_timer(&config, &timer) == ESP_OK &&
           gptimer_register_event_callbacks(timer, &callbacks, nullptr) == ESP_OK && gptimer_enable(timer) == ESP_OK &&
           gptimer_start(timer) == ESP_OK;
}

bool startPin() {
    gpio_config_t config = {};
    config.pin_bit_mask = 1ULL << ALARM_PIN;
    config.mode = GPIO_MODE_INPUT;
    config.intr_type = GPIO_INTR_ANYEDGE;
    return gpio_config(&config) == ESP_OK &&
           gpio_install_isr_service(ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3) == ESP_OK &&
           gpio_isr_handler_add(ALARM_PIN, onPin, nullptr) == ESP_OK;
}

// The robot's own, for the task that reads the sensors (sensor_reader.h).
struct Machine {
    int64_t now() { return ::now(); }
    template <typename Do>
    void locked(Do &&act) {
        ::locked([&] {
            act(watched);
            setTimer();
            return true;
        });
    }
    void cut() { servo_supply::cut(); }
    void note(const OverloadGuard::Reading &reading, int64_t startedAt, std::optional<int> value) {
#if CURRENT_LOG
        current_log::record.reading(reading, startedAt, value);
#endif
    }
};

// Its own stack is internal, as a task's that must not wait for the PSRAM.
void readerLoop(void *starter) {
    reader = xTaskGetCurrentTaskHandle();
    // Here, since an interrupt runs on the core that installs it.
    const bool started = startTimer() && startPin();
    xTaskNotify(static_cast<TaskHandle_t>(starter), started, eSetValueWithOverwrite);
    if (!started) vTaskDelete(nullptr);

    LegSupplies legs(I2CBus::instance());
    Machine machine;
    SensorReader<Machine> sensors(machine, legs);
    for (;;) {
        const int64_t next = sensors.run();
        // A tick more, since the one under way counts as a whole one.
        const TickType_t ticks =
            next == OverloadGuard::NEVER ? portMAX_DELAY : pdMS_TO_TICKS(std::max<int64_t>(next - now(), 0) / 1000) + 1;
        ulTaskNotifyTake(pdTRUE, ticks);
    }
}

} // namespace

namespace overload_alarm {

bool begin() {
#if CURRENT_LOG
    current_log::begin();
#endif
    uint32_t started = 0;
    if (xTaskCreatePinnedToCore(readerLoop, "overload", 3072, xTaskGetCurrentTaskHandle(), PRIORITY, nullptr, CORE) !=
        pdPASS)
        return false;
    xTaskNotifyWait(0, UINT32_MAX, &started, portMAX_DELAY);
    return started;
}

void watch() {
    locked([] {
        watched.sensors.restart(now());
        watched.guard.watch(now());
        followPin(); // a pin that is low already has no edge to come
        return true;
    });
    xTaskNotifyGive(reader);
}

bool raise() {
#if CURRENT_LOG
    current_log::record.on(now());
#endif
    return locked([] {
        if (watched.guard.watching()) servo_supply::raise();
        return watched.guard.watching();
    });
}

void started() {
    locked([] {
        watched.guard.started();
        setTimer();
        return true;
    });
}

bool enableOutputs() {
    return locked([] {
        if (watched.guard.watching()) servo_supply::enableOutputs();
        return watched.guard.watching();
    });
}

void release() {
#if CURRENT_LOG
    current_log::record.ended(now(), cause());
#endif
    locked([] {
        watched.sensors.restart(now());
        watched.guard.release();
        setTimer();
        return true;
    });
}

ServoBlock cause() {
    return locked([] { return watched.guard.cause(); });
}

std::optional<LegSupplies::SixLegs> milliamps() {
    return locked([] { return watched.sensors.milliamps(now()); });
}

std::optional<ServoLoad> takeLoad() {
    return locked([] { return watched.sensors.takeLoad(); });
}

} // namespace overload_alarm

#endif
