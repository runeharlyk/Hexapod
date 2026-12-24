// What becomes of the floor that the ground sensor has seen when the robot's place on the map jumps
// (mapping/room_navigation.h): floor seen from a wrong place would let a foot over a stair. Each test has the truth,
// and judges by where the floor truly ends.

#include <unity.h>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <ground_scene.h>
#include <lidar_room.h>
#include <mapping/room_navigation.h>

using namespace mapping;
using lidar_room::Body;

namespace {

constexpr float DEG = PI / 180;
constexpr LidarMount MOUNT {.y = -0.05f, .z = 0.08f};
constexpr int64_t TELL_US = 10000, LOOK_US = 66667;
constexpr float HOLE = -0.18f;     // a stair down
constexpr float HOLE_FROM = -2.1f; // along the corridor

/** A robot that stands or walks and does not know of being moved. The hole is there for its ground sensor alone. */
struct World {
    World(lidar_room::Room room, ground_scene::Ground on, unsigned seed)
        : ground(std::move(on)), lidar(std::move(room), MOUNT, lidar_room::NOISE_M, seed) {
        sensor.random.seed(seed);
    }

    ground_scene::Ground ground;
    ground_scene::Sensor sensor;
    lidar_room::Lidar lidar;
    std::unique_ptr<RoomNavigation> navigation =
        std::make_unique<RoomNavigation>(RobotShape {.lidar = MOUNT, .ground = GroundMount {}}, 1.0f);
    Pose truth, believed;
    float speed = 0; // m/s
    float slip = 0;  // share of the way that the feet do not make, and the robot does not know of
    bool groundRuns = true, lidarRuns = true;

    /** Until the next scan is taken in, or for a revolution's time without the lidar. */
    void scan() {
        for (;;) {
            const auto [packet, arrivalUs] = lidar.next([this](int64_t t) {
                step(t);
                return Body {.x = truth.x, .y = truth.y, .yaw = truth.yaw};
            });
            for (; _toldUs <= arrivalUs; _toldUs += TELL_US) navigation->addMotion(motion(_toldUs));
            if (arrivalUs - _lookedUs >= LOOK_US) look(arrivalUs);
            const bool turned = arrivalUs - _scannedUs >= 100000;
            if (lidarRuns ? navigation->addPacket(packet, arrivalUs) : turned) {
                _scannedUs = arrivalUs;
                if (lidarRuns) navigation->update(arrivalUs, speed != 0 ? GoalState::RUNNING : GoalState::IDLE);
                return;
            }
        }
    }
    void scans(int n) {
        for (int i = 0; i < n; i++) scan();
    }

    /** Moved by a hand or a foot by so much, from where it is and as it looks, over so many seconds. */
    void push(const Pose& by, float seconds) {
        _push = {by.x / seconds, by.y / seconds, by.yaw / seconds};
        _pushedUntilUs = _steppedUs + std::lround(seconds * 1e6f);
    }

    const Localizer& localizer() const { return navigation->localizer(); }
    float placeError() const {
        const Pose at = localizer().pose(believed);
        return std::hypot(at.x - truth.x, at.y - truth.y);
    }

    /** Cells that count as floor the robot has seen: in all, and those that truly lie in the hole all of them and 1 cm
     * more. */
    struct Seen {
        int all = 0, inHole = 0;
    };
    Seen seen() const {
        Seen n;
        for (int row = 0; row < Grid::SIZE; row++)
            for (int column = 0; column < Grid::SIZE; column++) {
                if (!navigation->low().floorSeen({column, row})) continue;
                const Point p = Grid::centre({column, row});
                bool wellInside = true;
                for (const float dx : {-MARGIN, MARGIN})
                    for (const float dy : {-MARGIN, MARGIN}) wellInside &= ground(p.x + dx, p.y + dy) < 0;
                n.all++, n.inHole += wellInside;
            }
        return n;
    }

    /** It is where it believes to be, stays there for a while and has seen floor; none of that is in the hole. */
    void assertNoFootOverTheHole(const char* what) {
        char text[120];
        snprintf(text, sizeof(text), "%s: %.3f m off", what, placeError());
        TEST_ASSERT_TRUE_MESSAGE(localizer().sure() && !localizer().unsure(), text);
        TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(Grid::CELL_M, placeError(), text);
        const Seen now = seen();
        snprintf(text, sizeof(text), "%s: %d of %d cells in the hole", what, now.inHole, now.all);
        TEST_ASSERT_GREATER_THAN_MESSAGE(0, now.all, text);
        TEST_ASSERT_EQUAL_MESSAGE(0, now.inHole, text);
    }

  private:
    static constexpr float MARGIN = 0.5f * Grid::CELL_M + 0.01f;

    MotionSample motion(int64_t t) const {
        return lidar_room::motionOf({.x = believed.x, .y = believed.y, .yaw = believed.yaw}, t);
    }

    void step(int64_t t) {
        for (; _steppedUs + 1000 <= t; _steppedUs += 1000) {
            truth = truth * Pose {0, speed * (1 - slip) * 1e-3f, 0};
            if (_steppedUs < _pushedUntilUs) truth = truth * Pose {_push.x * 1e-3f, _push.y * 1e-3f, _push.yaw * 1e-3f};
            believed = believed * Pose {0, speed * 1e-3f, 0};
        }
    }

    void look(int64_t nowUs) {
        _lookedUs = nowUs;
        if (!groundRuns) return;
        // One that the motion told so far does not reach yet would be refused.
        const int64_t at = _toldUs - TELL_US;
        navigation->addGround(sensor.look(ground, {.x = truth.x, .y = truth.y, .yaw = truth.yaw}, at));
    }

    int64_t _toldUs = 0, _lookedUs = 0, _scannedUs = 0, _steppedUs = 0, _pushedUntilUs = 0;
    Pose _push; // per second
};

constexpr unsigned SEEDS = 6;

/** There is floor to the left of what the robot looks at first, and none to the right. */
float holeAtTheRight(float x, float y) { return x > 0.05f && y > 0.3f ? HOLE : 0; }

struct Push {
    const char* what;
    Pose by;
    float seconds;
};

/**
 * Pushes the robot so that it sees floor before the scans have told it so, and takes it for the floor over the hole.
 * True when it did count such floor as seen; once its place is right it must not.
 */
bool pushedAtTheHole(const Push& push, unsigned seed) {
    World w(lidar_room::furnished(), holeAtTheRight, seed);
    w.groundRuns = false; // what it saw of the drop would speak against the floor
    w.scans(30);
    w.groundRuns = true;
    w.push(push.by, push.seconds);
    int most = 0;
    for (float t = 0; t < push.seconds + 3; t += 0.1f) {
        w.scan();
        most = std::max(most, w.seen().inHole);
    }
    w.assertNoFootOverTheHole(push.what);
    return most > 0;
}

} // namespace

void setUp() {}
void tearDown() {}

void test_a_place_found_by_the_search_forgets_the_floor() {
    for (const Push& push : {Push {"turned by 12 deg", {0, 0, 12 * DEG}, 0.2f},
                             {"by 30 deg", {0, 0, 30 * DEG}, 0.5f},
                             {"1 m aside", {-1, 0, 0}, 1},
                             {"aside and turned", {-1, -0.5f, 30 * DEG}, 1}})
        for (unsigned seed = 1; seed <= SEEDS; seed++)
            TEST_ASSERT_TRUE_MESSAGE(pushedAtTheHole(push, seed), "nothing to forget");
}

void test_a_fit_corrected_by_several_cm_forgets_the_floor() {
    int misled = 0;
    for (const Push& push : {Push {"12 cm in 0.2 s", {-0.12f, 0, 0}, 0.2f},
                             {"25 cm in 0.5 s", {-0.25f, 0, 0}, 0.5f},
                             {"60 cm in 1 s", {-0.6f, 0, 0}, 1},
                             {"turned by 6 deg", {0, 0, 6 * DEG}, 0.2f},
                             {"by 7 deg", {0, 0, 7 * DEG}, 0.2f}})
        for (unsigned seed = 1; seed <= 2 * SEEDS; seed++) misled += pushedAtTheHole(push, seed);
    TEST_ASSERT_GREATER_THAN(0, misled);
}

// It starts where the corridor is wider, and from nowhere else does it see that, as the far walls there are black. It
// goes back a tenth farther than it knows, so that on its return it takes the floor before it for one farther on.
void test_the_end_of_an_unsure_place_forgets_the_floor() {
    const lidar_room::Room corridor {{-0.8f, -30, -0.7f, -4},      {0.7f, -30, 0.8f, -4}, {-2, -4.1f, -0.7f, -4},
                                     {0.7f, -4.1f, 2, -4},         {-2.1f, -4.1f, -2, 3}, {2, -4.1f, 2.1f, 3},
                                     {-2, 3, 2, 3.1f, 2.5f, false}};
    const auto hole = [](float x, float y) { return x > 0.05f && y > HOLE_FROM && y < -0.8f ? HOLE : 0; };
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        World w(corridor, hole, seed);
        w.groundRuns = false;
        w.scans(5);
        w.speed = -0.2f, w.slip = -0.1f;
        while (w.truth.y > -9.5f) w.scan();
        w.speed = 0.2f, w.slip = 0, w.groundRuns = true;
        bool wasUnsure = false;
        int most = 0;
        while (w.truth.y < HOLE_FROM - 0.3f) {
            w.scan();
            wasUnsure |= w.localizer().unsure();
            most = std::max(most, w.seen().inHole);
        }
        w.speed = 0;
        w.scans(10);
        TEST_ASSERT_TRUE(wasUnsure);
        TEST_ASSERT_GREATER_THAN(0, most);
        w.assertNoFootOverTheHole("sure again");
    }
}

// Switched off and on again, it may have been carried anywhere.
void test_floor_seen_before_a_pause_is_forgotten() {
    for (const float aside : {0.0f, -0.12f, -1.0f})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            World w(lidar_room::furnished(), ground_scene::flat, seed);
            w.scans(30);
            const Cell seenBefore = Grid::cellAt({0, 0.5f});
            TEST_ASSERT_TRUE(w.navigation->low().floorSeen(seenBefore));
            w.lidarRuns = w.groundRuns = false;
            w.push({aside, 0, 0}, 0.5f);
            w.scans(20);
            w.ground = holeAtTheRight;
            w.navigation->doubtPlace();
            w.lidarRuns = true;
            w.scan();
            TEST_ASSERT_FALSE(w.navigation->low().floorSeen(seenBefore));
            w.groundRuns = true;
            w.scans(40);
            w.assertNoFootOverTheHole("after a pause");
        }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_place_found_by_the_search_forgets_the_floor);
    RUN_TEST(test_a_fit_corrected_by_several_cm_forgets_the_floor);
    RUN_TEST(test_the_end_of_an_unsure_place_forgets_the_floor);
    RUN_TEST(test_floor_seen_before_a_pause_is_forgotten);
    return UNITY_END();
}
