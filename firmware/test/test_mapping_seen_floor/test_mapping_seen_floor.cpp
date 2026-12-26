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

/**
 * A robot that stands or walks and does not know of being moved. It does what the navigation asks for once it has a
 * goal. The hole is there for its ground sensor alone.
 */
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
    float speed = 0;    // m/s
    float turning = 0;  // rad/s
    float slip = 0;     // share of the way that the feet do not make, and the robot does not know of
    float slide = 0;    // m to the side in a turn, for each rad of it, unknown to the robot as well
    float walks = 0.2f; // m/s, in the navigation's own moves
    float pane = 100;   // m along y, where something that no sensor shows holds it
    bool groundRuns = true, lidarRuns = true;
    GoalState move = GoalState::IDLE; // of the navigation's own
    int moves = 0;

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
                if (lidarRuns)
                    carryOut(navigation->update(arrivalUs, speed != 0 && moves == 0 ? GoalState::RUNNING : move));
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
            const bool held = truth.y > pane && speed > 0;
            truth = truth * Pose {slide * std::fabs(turning) * 1e-3f, (held ? 0 : speed * (1 - slip)) * 1e-3f, 0};
            if (_steppedUs < _pushedUntilUs) truth = truth * Pose {_push.x * 1e-3f, _push.y * 1e-3f, _push.yaw * 1e-3f};
            believed = believed * Pose {0, speed * 1e-3f, turning * 1e-3f};
            truth.yaw = wrapAngle(truth.yaw + turning * 1e-3f);
            if (move == GoalState::RUNNING && --_moveMs <= 0) end(GoalState::REACHED);
        }
    }

    void look(int64_t nowUs) {
        _lookedUs = nowUs;
        if (!groundRuns) return;
        // One that the motion told so far does not reach yet would be refused.
        const int64_t at = _toldUs - TELL_US;
        carryOut(navigation->addGround(sensor.look(ground, {.x = truth.x, .y = truth.y, .yaw = truth.yaw}, at)));
    }

    void carryOut(const MotionRequest& request) {
        if (request.cancel && move == GoalState::RUNNING) end(GoalState::CANCELLED);
        if (!request.start) return;
        const Goal& goal = *request.start;
        const bool turns = goal.kind == GoalKind::TURN;
        const float amount = turns ? goal.angle : goal.distance;
        speed = turns ? 0 : std::copysign(walks, amount);
        turning = turns ? std::copysign(TURNS, amount) : 0;
        _moveMs = std::lround(1000 * std::fabs(amount) / (turns ? TURNS : walks));
        move = GoalState::RUNNING;
        moves++;
    }

    void end(GoalState how) {
        speed = turning = 0;
        move = how;
    }

    static constexpr float TURNS = 0.5f; // rad/s

    int64_t _toldUs = 0, _lookedUs = 0, _scannedUs = 0, _steppedUs = 0, _pushedUntilUs = 0;
    Pose _push;       // per second
    long _moveMs = 0; // left of the move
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
    int misled = 0;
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
        misled += most > 0;
        w.assertNoFootOverTheHole("sure again");
    }
    TEST_ASSERT_GREATER_THAN(0, misled);
}

// The match takes two scans for it, each of them within what one scan may correct.
void test_corrections_that_add_up_forget_the_floor() {
    for (const Pose& by : {Pose {-0.05f, 0, 0}, Pose {0, -0.05f, 0}, Pose {0, 0, 1.8f * DEG}})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            World w(lidar_room::furnished(), ground_scene::flat, seed);
            w.scans(30);
            const Cell seenBefore = Grid::cellAt({0, 0.5f});
            TEST_ASSERT_TRUE(w.navigation->low().floorSeen(seenBefore));
            w.groundRuns = false;
            w.push(by, 0.2f);
            w.scans(6);
            TEST_ASSERT_FALSE(w.navigation->low().floorSeen(seenBefore));
        }
}

/** Cells of floor known on the line ahead, beyond what a robot stands on that comes 0.3 m along it. */
int seenAhead(const World& w) {
    int cells = 0;
    for (float y = 0.48f; y < 1.0f; y += Grid::CELL_M) cells += w.navigation->low().floorSeen(Grid::cellAt({0.01f, y}));
    return cells;
}

// The feet slip a little all the time, and every scan takes that back. Nor does a slow turn by hand show.
void test_feet_that_slip_as_they_do_forget_no_floor() {
    struct Slip {
        float speed, slip;    // backwards, as floor that it walks over is seen anew
        float turning, slide; // as on a rug
        float byHand;         // rad
    };
    for (const Slip& feet : {Slip {-0.2f, -0.05f, 0, 0, 0}, Slip {-0.2f, 0.05f, 0, 0, 0}, Slip {0, 0, 0.5f, 0.04f, 0},
                             Slip {0, 0, 0, 0, 4 * DEG}})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            World w(lidar_room::furnished(), ground_scene::flat, seed);
            w.groundRuns = false;
            w.scans(30);
            w.groundRuns = true;
            w.scans(10);
            const int before = seenAhead(w);
            TEST_ASSERT_GREATER_THAN(0, before);
            w.groundRuns = false;
            w.speed = feet.speed, w.slip = feet.slip;
            w.turning = feet.turning, w.slide = feet.slide;
            w.push({0, 0, feet.byHand}, 5);
            w.scans(50);
            TEST_ASSERT_EQUAL(before, seenAhead(w));
        }
}

// Each scan corrects the place by some mm: what the sensor saw before then lies wrong on the map, what it sees now
// right.
void test_small_corrections_forget_the_floor_seen_before_them() {
    struct Error {
        Pose push; // m, by a hand
        float seconds;
        float speed, slip;
    };
    for (const Error& error :
         {Error {{-0.06f, 0, 0}, 0.75f, 0, 0}, Error {{0.06f, 0, 0}, 0.75f, 0, 0}, Error {{0, 0.06f, 0}, 0.75f, 0, 0},
          Error {{0, -0.06f, 0}, 0.75f, 0, 0}, Error {{-0.1f, 0, 0}, 5, 0, 0}, Error {{0, 0, 0}, 0.7f, 0.2f, -0.4f},
          Error {{0, 0, 0}, 0.7f, 0.2f, 0.4f}, Error {{0, 0, 0}, 1, 0.2f, 1}})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            World w(lidar_room::furnished(), ground_scene::flat, seed);
            w.scans(30);
            TEST_ASSERT_GREATER_THAN(0, seenAhead(w));
            w.groundRuns = false;
            w.push(error.push, error.seconds);
            w.speed = error.speed, w.slip = error.slip;
            w.scans(std::lround(10 * error.seconds) + 2);
            TEST_ASSERT_EQUAL(0, seenAhead(w));
            w.speed = 0;
            w.groundRuns = true;
            w.scans(3);
            TEST_ASSERT_GREATER_THAN(0, w.seen().all);
        }
}

/** A robot on its first walk of a journey up the room, after it has looked round. */
std::unique_ptr<World> walking(ground_scene::Ground ground, unsigned seed, float speed = 0.2f) {
    auto w = std::make_unique<World>(lidar_room::furnished(), std::move(ground), seed);
    w->walks = speed;
    w->scans(30);
    w->navigation->goTo({0, 1.8f}, 0, true);
    for (int i = 0; i < 300 && !(w->speed > 0 && w->truth.y > 0.05f); i++) w->scan();
    TEST_ASSERT_TRUE(w->navigation->navigator().active());
    TEST_ASSERT_EQUAL(int(GoalState::RUNNING), int(w->move));
    return w;
}

// The sensor shows nothing new, so the floor that the walk began on is all there is.
void test_a_walk_stops_as_the_floor_ahead_of_it_is_forgotten() {
    for (const float slip : {-0.4f, 0.4f})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            const auto w = walking(ground_scene::flat, seed);
            w->groundRuns = false;
            w->slip = slip;
            while (w->move == GoalState::RUNNING) w->scan();
            TEST_ASSERT_EQUAL(int(GoalState::CANCELLED), int(w->move));
            TEST_ASSERT_TRUE(w->navigation->navigator().active());
        }
}

// It forgets the floor as it pushes, but gets nowhere on it, and stops for the pane alone.
void test_a_walk_against_a_pane_of_glass_still_counts_as_a_bump() {
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        const auto w = walking(ground_scene::flat, seed, 0.1f);
        w->pane = w->truth.y;
        while (w->move == GoalState::RUNNING) w->scan();
        TEST_ASSERT_EQUAL(int(GoalState::CANCELLED), int(w->move));
        const Cell there = Grid::cellAt(w->truth * Point {0, Footprint {}.front});
        bool closed = false;
        for (int row = there.row - 1; row <= there.row + 1; row++)
            closed |= w->navigation->low().closed({there.column, row});
        TEST_ASSERT_TRUE(closed);
    }
}

/** How far the robot goes back after it has walked into a pane of glass, which makes it forget the floor. */
float backFromThePane(World& w) {
    w.pane = w.truth.y + 0.08f;
    while (w.move == GoalState::RUNNING) w.scan();
    w.groundRuns = false;
    const float stopped = w.truth.y;
    const int moves = w.moves;
    for (int i = 0; i < 40 && w.moves == moves; i++) w.scan();
    while (w.moves == moves + 1 && w.move == GoalState::RUNNING) w.scan();
    return stopped - w.truth.y;
}

void test_from_a_pane_of_glass_it_goes_back_the_way_it_came() {
    for (unsigned seed = 1; seed <= SEEDS; seed++)
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.14f, backFromThePane(*walking(ground_scene::flat, seed)));
}

// It is taken past an edge that it saw right before its feet, to walk on from there.
void test_from_a_pane_of_glass_it_does_not_go_back_over_an_edge_that_it_saw() {
    for (const bool sawEdge : {true, false}) {
        World w(lidar_room::furnished(), [=](float, float y) { return sawEdge && y > 0.3f ? HOLE : 0; }, 1);
        w.scans(30);
        w.groundRuns = false;
        w.speed = 0.2f;
        while (w.truth.y < 0.5f) w.scan();
        w.speed = 0;
        w.scans(5);
        w.ground = ground_scene::flat;
        w.groundRuns = true;
        w.navigation->goTo({0, 1.8f}, 0, true);
        for (int i = 0; i < 300 && !(w.speed > 0); i++) w.scan();
        TEST_ASSERT_GREATER_THAN_FLOAT(0, w.speed);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, sawEdge ? 0 : 0.08f, backFromThePane(w));
    }
}

void test_a_robot_whose_place_is_corrected_all_the_way_gets_there() {
    for (const float slip : {-0.2f, -0.05f, 0.05f, 0.2f})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            const auto w = walking(ground_scene::flat, seed);
            w->slip = slip;
            for (int i = 0; i < 2000 && w->navigation->navigator().active(); i++) w->scan();
            TEST_ASSERT_EQUAL(int(JourneyEnd::REACHED), int(w->navigation->navigator().ended()));
            // One at most, for looks that brought it no nearer.
            TEST_ASSERT_LESS_OR_EQUAL(1, w->navigation->navigator().newWays());
        }
}

// It was judged on floor seen from another place, and the robot is not where it began.
void test_a_correction_ends_the_move_under_way_and_not_the_journey() {
    for (const Pose& by : {Pose {0, 0.06f, 0}, Pose {0, -0.1f, 0}, Pose {0, 0, 3 * DEG}})
        for (unsigned seed = 1; seed <= SEEDS; seed++) {
            const auto w = walking(ground_scene::flat, seed);
            w->push(by, 0.1f);
            for (int i = 0; i < 4 && w->move == GoalState::RUNNING; i++) w->scan();
            TEST_ASSERT_EQUAL(int(GoalState::CANCELLED), int(w->move));
            TEST_ASSERT_TRUE(w->navigation->navigator().active());
            for (int i = 0; i < 2000 && w->navigation->navigator().active(); i++) w->scan();
            TEST_ASSERT_EQUAL(int(JourneyEnd::REACHED), int(w->navigation->navigator().ended()));
        }
}

// Pushed towards an edge beside its way, which its sensor does not look at: what its feet reach there is no floor.
void test_floor_is_not_taken_for_granted_again_within_a_walk() {
    for (unsigned seed = 1; seed <= SEEDS; seed++) {
        const auto w = walking(ground_scene::flat, seed);
        w->ground = [edge = w->truth.x + 0.28f](float x, float) { return x > edge ? HOLE : 0; };
        const Point towards = Pose {0, 0, -w->truth.yaw} * Point {0.1f, 0};
        w->push({towards.x, towards.y, 0}, 0.1f);
        w->scans(15);
        const World::Seen seen = w->seen();
        TEST_ASSERT_GREATER_THAN(0, seen.all);
        TEST_ASSERT_EQUAL(0, seen.inHole);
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
    RUN_TEST(test_corrections_that_add_up_forget_the_floor);
    RUN_TEST(test_feet_that_slip_as_they_do_forget_no_floor);
    RUN_TEST(test_small_corrections_forget_the_floor_seen_before_them);
    RUN_TEST(test_a_walk_stops_as_the_floor_ahead_of_it_is_forgotten);
    RUN_TEST(test_a_walk_against_a_pane_of_glass_still_counts_as_a_bump);
    RUN_TEST(test_from_a_pane_of_glass_it_goes_back_the_way_it_came);
    RUN_TEST(test_from_a_pane_of_glass_it_does_not_go_back_over_an_edge_that_it_saw);
    RUN_TEST(test_a_robot_whose_place_is_corrected_all_the_way_gets_there);
    RUN_TEST(test_a_correction_ends_the_move_under_way_and_not_the_journey);
    RUN_TEST(test_floor_is_not_taken_for_granted_again_within_a_walk);
    RUN_TEST(test_floor_seen_before_a_pause_is_forgotten);
    return UNITY_END();
}
