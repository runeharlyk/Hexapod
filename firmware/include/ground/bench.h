#pragma once

// Prints what the VL53L5CX sees, once a second. Only the build made for it runs this (platformio.ini).

#include <ground/ground_service.h>
#include <cstdio>

namespace ground_bench {

inline void print(const mapping::GroundLook &look, float looksPerSecond) {
    std::printf("%.1f looks a second; mm straight ahead, seen from behind, status in brackets unless 5\n",
                looksPerSecond);
    for (int row = 0; row < mapping::GroundLook::SIDE; row++) {
        for (int column = 0; column < mapping::GroundLook::SIDE; column++) {
            const size_t zone = row * mapping::GroundLook::SIDE + column;
            const unsigned depth = look.depthMm[zone], status = look.status[zone];
            if (status == mapping::GroundLook::NO_TARGET)
                std::printf("     -     ");
            else if (status == 5)
                std::printf("%6u     ", depth);
            else
                std::printf("%6u(%3u)", depth, status);
        }
        std::printf("\n");
    }
}

[[noreturn]] inline void run() {
    static GroundSensor sensor;
    static LookStream<GroundSensor, int64_t (*)()> stream(sensor, esp_timer_get_time);
    using State = decltype(stream)::State;
    int looks = 0;
    int64_t sinceUs = esp_timer_get_time();
    for (;;) {
        const int64_t beforeUs = esp_timer_get_time();
        const State before = stream.state();
        const uint32_t restMs = stream.step(true, [&](const mapping::GroundLook &look) {
            looks++;
            const int64_t passedUs = esp_timer_get_time() - sinceUs;
            if (passedUs < 1000000) return;
            print(look, looks * 1e6f / passedUs);
            looks = 0;
            sinceUs = esp_timer_get_time();
        });
        if (before != State::LOOKING && stream.state() == State::LOOKING)
            std::printf("started in %d ms\n", static_cast<int>((esp_timer_get_time() - beforeUs) / 1000));
        if (stream.state() == State::FAILED)
            std::printf("no answer: SDA is to be on GPIO %d, SCL on %d, LPn on %d\n", board::BOARD.cameraBus.sda,
                        board::BOARD.cameraBus.scl, board::BOARD.tofEnable);
        vTaskDelay(pdMS_TO_TICKS(restMs));
    }
}

} // namespace ground_bench
