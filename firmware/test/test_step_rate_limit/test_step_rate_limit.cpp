// Host tests of the step rate the new robot's gaits may take under the currents measured (step_rate_limit.h), and of
// what the speed input slows (gait_speed.h).

#define HEXAPOD_BOARD MAIN_BOARD

#include <unity.h>
#include <gait_speed.h>
#include <power/step_rate_limit.h>

namespace {

constexpr float DT = 0.005f;
constexpr float HALF_CYCLES_A_TICK = 0.02f; // two cycles a second

void step(StepRateLimit &limit, float seconds, std::optional<ServoLoad> load) {
    for (int t = 0; t < std::lround(seconds / DT); ++t) limit.stepped(load, HALF_CYCLES_A_TICK, DT);
}
ServoLoad total(int milliamps) { return {milliamps, false}; }

StepRateLimit calmed() {
    StepRateLimit limit;
    step(limit, 10, total(5000));
    TEST_ASSERT_EQUAL_FLOAT(1, limit.share());
    return limit;
}

} // namespace

void setUp() {}
void tearDown() {}

void test_it_comes_from_below_and_slower_the_nearer_the_limit() {
    float reached[3];
    int i = 0;
    for (const int load : {6000, 12000, 16500}) {
        StepRateLimit limit;
        TEST_ASSERT_EQUAL_FLOAT(StepRateLimit::LEAST, limit.share());
        step(limit, 0.5f, total(load));
        reached[i++] = limit.share();
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(reached[1] + 0.05f, reached[0]);
    TEST_ASSERT_GREATER_THAN_FLOAT(reached[2] + 0.05f, reached[1]);
    TEST_ASSERT_GREATER_THAN_FLOAT(StepRateLimit::LEAST, reached[2]);
}

void test_the_highest_peak_of_a_half_cycle_counts_and_not_its_last_reading() {
    StepRateLimit peaks, calm;
    for (int t = 0; t < 200; ++t) {
        peaks.stepped(total(t % 25 == 0 ? 16500 : 6000), HALF_CYCLES_A_TICK, DT);
        calm.stepped(total(6000), HALF_CYCLES_A_TICK, DT);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(0.45f, peaks.share());
    TEST_ASSERT_GREATER_THAN_FLOAT(0.7f, calm.share());
}

void test_one_peak_over_the_limit_drops_it_once_and_holds_it_there() {
    StepRateLimit limit = calmed();
    step(limit, 0.05f, total(17001));
    const float dropped = limit.share();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.85f, dropped);
    step(limit, 19, total(5000));
    TEST_ASSERT_EQUAL_FLOAT(dropped, limit.share());
    step(limit, 4, total(5000));
    TEST_ASSERT_EQUAL_FLOAT(1, limit.share());
}

void test_lasting_peaks_or_a_leg_near_its_limit_bring_it_to_the_least_and_no_lower() {
    for (const ServoLoad load : {total(18000), ServoLoad {9000, true}}) {
        StepRateLimit limit = calmed();
        step(limit, 3, load);
        TEST_ASSERT_EQUAL_FLOAT(StepRateLimit::LEAST, limit.share());
    }
}

void test_without_readings_it_does_not_rise() {
    StepRateLimit limit;
    step(limit, 10, std::nullopt);
    TEST_ASSERT_EQUAL_FLOAT(StepRateLimit::LEAST, limit.share());
}

void test_the_speed_input_shortens_the_stroke_and_sets_the_step_rate_where_currents_are_measured() {
    const struct {
        float input, stroke, stroked, rate;
    } cases[] = {
        {1, 1, 1, 1}, {0.5f, 0.8f, 1, 0.8f}, {0, 0.6f, 1, 0.6f}, {-1.0f / 3, 0.4f, 1, 0.4f}, {-0.9f, 0.06f, 1, 0.4f}};
    for (const auto &c : cases) {
        const Slowing walking = slowing(c.input, 0.7f, false), measured = slowing(c.input, 1, true);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, c.stroke, walking.stroke);
        TEST_ASSERT_EQUAL_FLOAT(0.7f, walking.stepRate);
        TEST_ASSERT_EQUAL_FLOAT(c.stroked, measured.stroke);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, c.rate, measured.stepRate);
    }
    for (const bool sets : {false, true}) {
        const WalkTarget stopped = newLegWalkTarget(new_leg_gaits::SPRINT, 0, 1, 0, slowing(-1, 1, sets));
        TEST_ASSERT_EQUAL_FLOAT(0, stopped.stepY);
        TEST_ASSERT_EQUAL_FLOAT(0, stopped.phaseRate);
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_it_comes_from_below_and_slower_the_nearer_the_limit);
    RUN_TEST(test_the_highest_peak_of_a_half_cycle_counts_and_not_its_last_reading);
    RUN_TEST(test_one_peak_over_the_limit_drops_it_once_and_holds_it_there);
    RUN_TEST(test_lasting_peaks_or_a_leg_near_its_limit_bring_it_to_the_least_and_no_lower);
    RUN_TEST(test_without_readings_it_does_not_rise);
    RUN_TEST(test_the_speed_input_shortens_the_stroke_and_sets_the_step_rate_where_currents_are_measured);
    return UNITY_END();
}
