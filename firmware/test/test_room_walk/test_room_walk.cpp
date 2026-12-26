// The native env compiles only the test directory, so the host sources are pulled in here.
#include <filesystem_host.cpp>
// The robot's own walks over the map (mapping/room_walk.h) on the virtual robot in a made-up room: nothing but a goal
// starts one, and each thing that is to end it stops the robot, for good.

#define USE_POLICY 1
#define USE_MPU6050 1

#include <unity.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <ground_scene.h>
#include <lidar_room.h>
#include <imu_frame.h>
#include <mapping/room_walk.h>
#include <settings/mapping_settings.h>
#include <virtual_robot.h>

using namespace mapping;

namespace {

constexpr float DEG = PI / 180;
constexpr LidarMount MOUNT {.x = 0, .y = -0.05f, .z = 0.08f};
constexpr int64_t STEP_US = 10000, LOOK_US = 66667;

const int transport = 0;
const GoalOwner APP {&transport, 1, true}, OTHER_CLIENT {&transport, 2, true};

/** What hides the room from the lidar, in deg clockwise from its front. It returns the beam, or swallows it. */
struct Cover {
    float from = 0, to = 0;
    uint16_t mm = 60; // within what counts as the robot itself
    bool hides(int angle100) const {
        const float past = std::fmod(angle100 / 100.0f - from + 720, 360.0f);
        return past < to - from;
    }
};
constexpr uint16_t NO_RETURN = 0;

/** The robot in the room, on feet that do not slip, and its mapping task beside the control loop. */
struct World {
    explicit World(std::optional<GroundMount> groundSensor)
        : walk(std::make_unique<RoomWalk>(robot.hexapod(), RobotShape {.lidar = MOUNT, .ground = groundSensor})),
          groundRuns(groundSensor.has_value()) {}

    VirtualRobot robot;
    std::unique_ptr<RoomWalk> walk;
    lidar_room::Lidar lidar {lidar_room::furnished(), MOUNT};
    std::vector<socket_message_MappingStatus> pushes;
    MappingStatusBus::Handle listener =
        MappingStatusBus::subscribe([this](const socket_message_MappingStatus& s) { pushes.push_back(s); });
    socket_message_MapPose pose = socket_message_MapPose_init_zero;
    MapPoseBus::Handle poseListener = MapPoseBus::subscribe([this](const socket_message_MapPose& p) { pose = p; });

    ground_scene::Ground ground = ground_scene::flat;
    ground_scene::Sensor groundSensor;
    bool groundRuns;
    bool lidarRuns = true, taskRuns = true, appSends = true;
    float stepTakes = 0; // s, of the mapping's task, while the robot and its lidar go on
    Cover cover {};
    float tilt = 0;      // of the gravity the IMU reads, forwards
    float aside = 0;     // m along x that the robot was carried, unseen by its odometry
    float appHeight = 0; // the app's slider, in each of its heartbeats
    float height = 0;    // m, of the body, at its last report
    unsigned goalMoves = 0;

    void tick() {
        Peripherals::Imu imu;
        imu.rpyRad[2] = imu_frame::YAW_SIGN * robot.odometry().kinematicYaw;
        imu.gravityUp[1] = std::sin(tilt);
        imu.gravityUp[2] = std::cos(tilt);
        robot.setImu(imu);
        const int64_t now = host_clock::nowUs();
        if (appSends && now / 200000 != (now + VirtualRobot::TICK_US) / 200000) {
            CommandMsg heartbeat {};
            heartbeat.h = appHeight;
            robot.command(heartbeat);
            walk->clientHeard(APP);
        }
        robot.tick();
        walk->noteMotion(host_clock::nowUs());
        if (const auto body = robot.hexapod().bodyMotion(now)) height = body->height;
        const OdometryEstimate at = robot.odometry();
        _been.push_back({host_clock::nowUs(), {at.x + aside, at.y, at.yaw}});
        turnLidar();
        if (groundRuns && now / LOOK_US != (now - VirtualRobot::TICK_US) / LOOK_US) {
            walk->addLook(
                groundSensor.look(ground, {.x = at.x + aside, .y = at.y, .yaw = at.yaw, .height = height}, now));
        }
        if (taskRuns && host_clock::nowUs() / STEP_US != (host_clock::nowUs() - VirtualRobot::TICK_US) / STEP_US)
            step();
        const uint32_t id = robot.goalStatus().id;
        goalMoves += id != _goalId;
        _goalId = id;
    }

    void run(float seconds) {
        for (int i = 0; i < std::lround(seconds * 200); i++) tick();
    }

    /** Runs until `done`, and says after how many seconds; fails after `limit`. */
    float until(const std::function<bool()>& done, float limit) {
        for (int i = 0; i < limit * 200; i++) {
            if (done()) return i / 200.0f;
            tick();
        }
        TEST_FAIL_MESSAGE("it never came to that");
        return limit;
    }

    void step() {
        // What the lidar sends meanwhile comes too late for this step.
        std::vector<std::pair<ld500::Packet, int64_t>> late;
        if (stepTakes > 0)
            host_clock::afterRead = [&] {
                _late = &late;
                taskRuns = false;
                run(stepTakes);
                taskRuns = true;
                _late = nullptr;
            };
        walk->step();
        for (const auto& [packet, arrival] : late) walk->addPacket(packet, arrival);
    }

    bool moving() const {
        const int state = robot.goalStatus().state;
        return state == socket_message_GoalState_GOAL_SETTLING || state == socket_message_GoalState_GOAL_RUNNING;
    }
    bool ended() const { return walk->status().walk == socket_message_RoomWalkState_ROOM_WALK_ENDED; }

    void standOnTheMap() {
        robot.setMode(MOTION_STATE::STAND);
        run(1);
        until([&] { return robot.hexapod().bodyMotion(host_clock::nowUs()).has_value(); }, 4); // the new legs' rise
        walk->setMapping(true);
        run(2);
        TEST_ASSERT_EQUAL(socket_message_MapState_MAP_TRACKING, walk->status().map);
    }

    /** On its way up the room, well within its first move: of 1 m, or as far as it saw the floor when it looked round.
     */
    void walkUp() {
        standOnTheMap();
        TEST_ASSERT_EQUAL(202, walk->goTo({0, 1.8f}, APP).status);
        until([&] { return robot.odometry().y > 0.15f; }, groundRuns ? 40 : 6);
        TEST_ASSERT_TRUE(moving());
        if (!groundRuns) TEST_ASSERT_EQUAL(1, goalMoves);
    }

    /** The walk is over for that reason, the robot stands, and neither starts again in what follows. */
    void assertOver(socket_message_RoomWalkEnd why) {
        run(1.5f);
        TEST_ASSERT_EQUAL(why, walk->status().end);
        TEST_ASSERT_TRUE(ended());
        TEST_ASSERT_FALSE(moving());
        lidarRuns = taskRuns = appSends = true;
        tilt = stepTakes = 0;
        cover = {};
        const unsigned moves = goalMoves;
        const float y = robot.odometry().y;
        run(8);
        TEST_ASSERT_EQUAL(moves, goalMoves);
        TEST_ASSERT_FLOAT_WITHIN(0.03f, y, robot.odometry().y);
        TEST_ASSERT_TRUE(ended());
    }

  private:
    struct Been {
        int64_t timeUs;
        lidar_room::Body body;
    };

    void turnLidar() {
        const auto truth = [this](int64_t t) {
            const auto after = std::find_if(_been.begin(), _been.end(), [&](const Been& b) { return b.timeUs >= t; });
            return after == _been.end() ? _been.back().body : after->body;
        };
        while (_lidarFromUs + lidar.timeUs() + 5000 <= host_clock::nowUs()) {
            auto [packet, arrival] = lidar.next([&](int64_t t) { return truth(_lidarFromUs + t); });
            for (size_t i = 0; i < ld500::POINTS; i++)
                if (cover.hides(packet.startAngle + 72 * i)) packet.distanceMm[i] = cover.mm;
            if (!lidarRuns) continue;
            if (_late)
                _late->push_back({packet, _lidarFromUs + arrival});
            else
                walk->addPacket(packet, _lidarFromUs + arrival);
        }
        if (_been.size() > 100) _been.erase(_been.begin(), _been.begin() + 50);
    }

    const int64_t _lidarFromUs = host_clock::nowUs();
    std::vector<Been> _been;
    std::vector<std::pair<ld500::Packet, int64_t>>* _late = nullptr;
    uint32_t _goalId = robot.goalStatus().id;
};

// One at a time, as one VirtualRobot exists at a time. A failed assertion leaves its test without unwinding.
std::unique_ptr<World> current;

World& newWorld(std::optional<GroundMount> groundSensor = std::nullopt) {
    current.reset();
    current = std::make_unique<World>(groundSensor);
    return *current;
}

} // namespace

void setUp() {}
void tearDown() {
    host_clock::afterRead = nullptr;
    current.reset();
}

void test_a_goal_from_the_app_is_walked_to_and_the_robot_then_stands() {
    World& w = newWorld();
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(202, w.walk->goTo({1.0f, 1.2f}, APP).status);
    w.until([&] { return w.ended(); }, 40);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, w.robot.odometry().x);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.2f, w.robot.odometry().y);
    const unsigned moves = w.goalMoves;
    w.run(5);
    TEST_ASSERT_EQUAL(moves, w.goalMoves);
    TEST_ASSERT_FALSE(w.moving());
}

// The scans and the ground's measurements are placed with it; a raised body has them farther below it.
void test_the_map_gets_the_height_of_the_body_above_the_floor() {
    World& w = newWorld();
    for (const float slider : {0.0f, -0.5f, 0.3f}) { // counts downwards
        w.appHeight = slider;
        w.robot.setMode(MOTION_STATE::STAND);
        w.run(5.5f);
        float lowest = 0;
        for (const auto& foot : w.robot.bodyState().feet) lowest = std::min(lowest, foot[2]);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, bodyHeightMm(slider), w.robot.bodyState().zm);
        constexpr float FOOT_BALL_MM = NEW_LEGS ? 8 : 6;
        TEST_ASSERT_FLOAT_WITHIN(0.001f, (FOOT_BALL_MM - lowest - bodyHeightMm(slider)) / 1000, w.height);
    }
}

void test_no_walk_starts_without_a_goal() {
    World& w = newWorld();
    w.standOnTheMap();
    w.run(3);
    w.lidarRuns = false; // the lidar, the app and the place go and come back
    w.appSends = false;
    w.run(3);
    w.lidarRuns = w.appSends = true;
    w.run(3);
    w.walk->setMapping(false);
    w.run(1);
    w.walk->setMapping(true);
    w.robot.setMode(MOTION_STATE::IDLE);
    w.run(1);
    w.robot.setMode(MOTION_STATE::STAND);
    w.run(5.5f);
    TEST_ASSERT_EQUAL(0, w.goalMoves);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkState_ROOM_WALK_IDLE, w.walk->status().walk);
}

// The control task stops the robot by itself: the mapping's task hangs from the moment each of these happens.
void test_whatever_takes_the_walk_over_stops_the_robot_and_ends_the_walk() {
    controller_packet_t sticks {};
    sticks.left_y = AXIS_FULL_SCALE / 2;
    CommandMsg stick {};
    stick.ly = 0.5f;
    const struct {
        const char* what;
        std::function<void(World&)> act;
        socket_message_RoomWalkEnd end;
    } CASES[] = {
        {"stop", [](World& w) { w.robot.goalCancel(); }, socket_message_RoomWalkEnd_ROOM_WALK_STOPPED},
        {"handheld", [&](World& w) { w.robot.handheld(sticks); }, socket_message_RoomWalkEnd_ROOM_WALK_HANDHELD},
        {"stick", [&](World& w) { w.robot.command(stick); }, socket_message_RoomWalkEnd_ROOM_WALK_STICK},
        {"stand", [](World& w) { w.robot.setMode(MOTION_STATE::STAND); }, socket_message_RoomWalkEnd_ROOM_WALK_MODE},
        {"off", [](World& w) { w.robot.setMode(MOTION_STATE::DEACTIVATED); },
         socket_message_RoomWalkEnd_ROOM_WALK_MODE},
        {"gait", [](World& w) { w.robot.setGait(NEW_LEGS ? GaitType::RUN : GaitType::RIPPLE); },
         socket_message_RoomWalkEnd_ROOM_WALK_GAIT},
        {"tilt", [](World& w) { w.tilt = 13 * DEG; }, socket_message_RoomWalkEnd_ROOM_WALK_TILTED},
        {"servo switch", [](World& w) { w.robot.servoSwitch(false); }, socket_message_RoomWalkEnd_ROOM_WALK_SERVOS},
        {"servo boards", [](World&) { ServoController::setAnswering(false); },
         socket_message_RoomWalkEnd_ROOM_WALK_SERVOS},
        {"supply lost", [](World&) { ServoController::losePower(); }, socket_message_RoomWalkEnd_ROOM_WALK_SERVOS},
        {"mapping off", [](World& w) { w.walk->setMapping(false); }, socket_message_RoomWalkEnd_ROOM_WALK_MAPPING_OFF},
        {"mapping off and on again",
         [](World& w) {
             w.walk->setMapping(false);
             w.walk->setMapping(true);
         },
         socket_message_RoomWalkEnd_ROOM_WALK_MAPPING_OFF},
        {"map cleared", [](World& w) { w.walk->clearMap(); }, socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST},
        {"supply about to go", [](World& w) { w.robot.sitDown(); }, socket_message_RoomWalkEnd_ROOM_WALK_SERVOS},
        // Not on the new legs, which refuse the crab.
        {"stance", [](World& w) { w.robot.setStance(Stance::CRAB); }, socket_message_RoomWalkEnd_ROOM_WALK_GAIT},
    };
    for (const auto& c : CASES) {
        if (NEW_LEGS && std::string(c.what) == "stance") continue;
        World& w = newWorld();
        w.walkUp();
        w.taskRuns = false;
        c.act(w);
        w.run(0.03f); // the IMU is read every 25 ms
        TEST_ASSERT_FALSE_MESSAGE(w.moving(), c.what);
        w.run(0.1f);
        ServoController::setAnswering(true);
        w.taskRuns = true;
        w.assertOver(c.end);
    }
}

// The new robot stands up again by itself then, and the present one goes on from the pose it had.
void test_servos_switched_off_and_on_again_do_not_take_the_walk_up_again() {
    for (const float seconds : {0.005f, 1.0f}) {
        World& w = newWorld();
        w.walkUp();
        w.robot.servoSwitch(false);
        w.run(seconds);
        w.robot.servoSwitch(true);
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_SERVOS);
        TEST_ASSERT_TRUE(w.robot.servosDriven());
    }
}

// Each tick of the rise with the map as the case leaves it: no walk begins, no move of one is taken, and none that was
// asked for before comes back once the robot is up. The first robot does not rise.
void test_no_walk_begins_while_the_new_robot_stands_up() {
    if (!NEW_LEGS) TEST_IGNORE_MESSAGE("the first robot stands at once");
    const struct {
        const char* what;
        float at; // s into the rise
        std::function<void(World&)> act;
        float seconds; // that it then takes to stand
    } CASES[] = {
        {"nothing", 0.5f, [](World&) {}, 4.1f},
        {"mapping off and on", 0.5f,
         [](World& w) {
             w.walk->setMapping(false);
             w.run(0.1f);
             w.walk->setMapping(true);
         },
         4.0f},
        {"mapping off and on at once", 3.8f,
         [](World& w) {
             w.walk->setMapping(false);
             w.walk->setMapping(true);
         },
         0.8f},
        {"servos off and on", 3.8f,
         [](World& w) {
             w.robot.servoSwitch(false);
             w.run(0.5f);
             TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1.8f}, APP).status);
             w.robot.servoSwitch(true);
         },
         4.6f},
    };
    for (const bool walking : {false, true}) {
        for (const auto& c : CASES) {
            World& w = newWorld();
            if (walking)
                w.walkUp();
            else
                w.standOnTheMap();
            w.robot.servoSwitch(false);
            w.tick();
            w.robot.servoSwitch(true);
            const unsigned moves = w.goalMoves;
            const auto refuses = [&](float seconds) {
                for (int t = 0; t < static_cast<int>(seconds * 200); t++) {
                    w.tick();
                    TEST_ASSERT_EQUAL_MESSAGE(409, w.walk->goTo({0, 1.8f}, APP).status, c.what);
                    const RoomMove move {w.robot.hexapod().motion().takeovers().count,
                                         static_cast<unsigned long>(host_clock::nowUs() / 1000)};
                    TEST_ASSERT_EQUAL_MESSAGE(409,
                                              w.robot.hexapod().startRoomMove(
                                                  {.kind = GoalKind::FORWARD, .distance = 0.3f, .speed = 1}, move),
                                              c.what);
                    TEST_ASSERT_FALSE_MESSAGE(w.moving(), c.what);
                }
            };
            refuses(c.at);
            c.act(w);
            refuses(c.seconds - 0.05f);
            w.run(5);
            TEST_ASSERT_EQUAL_MESSAGE(moves, w.goalMoves, c.what);
            TEST_ASSERT_FALSE_MESSAGE(w.moving(), c.what);
            if (walking)
                TEST_ASSERT_EQUAL_MESSAGE(socket_message_RoomWalkEnd_ROOM_WALK_SERVOS, w.walk->status().end, c.what);
            TEST_ASSERT_EQUAL_MESSAGE(socket_message_MapState_MAP_TRACKING, w.walk->status().map, c.what);
            TEST_ASSERT_EQUAL_MESSAGE(202, w.walk->goTo({0, 1.2f}, APP).status, c.what);
            w.until([&] { return w.moving(); }, 3);
        }
    }
}

// Else one judged in the moment before the rise would begin in it.
void test_a_rise_ends_what_was_asked_of_the_map_before_it() {
    if (!NEW_LEGS) TEST_IGNORE_MESSAGE("the first robot stands at once");
    World& w = newWorld();
    w.robot.setMode(MOTION_STATE::STAND);
    host_bus::drainAll();
    const uint32_t before = w.robot.hexapod().motion().takeovers().count;
    w.tick();
    TEST_ASSERT_GREATER_THAN_UINT32(before, w.robot.hexapod().motion().takeovers().count);
}

void test_a_tilt_within_the_limit_does_not_end_it() {
    World& w = newWorld();
    w.walkUp();
    w.tilt = 11 * DEG;
    w.run(0.05f);
    TEST_ASSERT_TRUE(w.moving());
}

// Another goal move is the client's own and goes on; the walk over the map is over.
void test_another_goal_move_replaces_the_walk() {
    World& w = newWorld();
    w.walkUp();
    const Goal other {.kind = GoalKind::FORWARD, .distance = 0.3f, .speed = 0.5f};
    TEST_ASSERT_EQUAL(202, w.robot.goalMove(other, {}, STARTING_GAIT));
    w.run(1);
    TEST_ASSERT_TRUE(w.ended());
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_OTHER_GOAL, w.walk->status().end);
    TEST_ASSERT_TRUE(w.moving());
    TEST_ASSERT_EQUAL(2, w.goalMoves);
}

void test_no_scan_for_300_ms_stops_the_robot() {
    for (const bool taskHangs : {false, true}) {
        World& w = newWorld();
        w.walkUp();
        if (taskHangs)
            w.taskRuns = false;
        else
            w.lidarRuns = false;
        // The last scan taken in ended up to one revolution earlier.
        const float after = w.until([&] { return !w.moving(); }, 1);
        TEST_ASSERT_FLOAT_WITHIN(0.06f, 0.25f, after);
        w.taskRuns = true;
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN);
    }
}

// A hand or a cloth over the lidar: it runs, and shows the robot itself, or a sliver of the room.
void test_a_covered_lidar_counts_as_none() {
    for (const float to : {360.0f, 300.0f}) {
        World& w = newWorld();
        w.walkUp();
        w.cover = {0, to};
        const float after = w.until([&] { return !w.moving(); }, 1);
        // The revolution under way as it was covered may still show enough of the room.
        TEST_ASSERT_FLOAT_WITHIN(0.12f, 0.27f, after);
        w.run(0.2f); // the walk ends on the way ahead, up to a revolution before all counts as covered
        TEST_ASSERT_EQUAL(socket_message_MapState_MAP_NO_SCANS, w.walk->status().map);
        TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN);
    }
}

// Covered as the goal is given, before anything moves: the scans that still come must not start the walk.
void test_no_walk_starts_with_a_covered_lidar() {
    World& w = newWorld();
    w.standOnTheMap();
    w.cover = {0, 360};
    w.run(0.25f);
    w.walk->goTo({0, 1.5f}, APP);
    w.run(0.3f);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN, w.walk->status().end);
}

// What crosses its view, or a leg beside it, hides a part of the room at any time.
void test_a_lidar_covered_at_the_side_and_behind_goes_on() {
    World& w = newWorld();
    w.walkUp();
    w.cover = {45, 315};
    w.run(1);
    TEST_ASSERT_TRUE(w.moving());
}

// A cable over it, or a hand before it. What stands in the gap would be met unseen.
void test_a_lidar_covered_ahead_stops_the_robot() {
    for (const Cover cover : {Cover {-8, 8}, Cover {-45, -20}, Cover {-90, 90}, Cover {-18, 18, NO_RETURN}}) {
        World& w = newWorld();
        w.walkUp();
        w.cover = cover;
        const float after = w.until([&] { return !w.moving(); }, 1);
        // The revolution under way as it was covered may still show the way.
        TEST_ASSERT_FLOAT_WITHIN(0.12f, 0.30f, after);
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN);
    }
}

// Dark things return nothing either, and now and then a packet of 9 deg is lost.
void test_a_gap_ahead_as_a_black_cupboard_leaves_goes_on() {
    for (const Cover cover : {Cover {-13, 13, NO_RETURN}, Cover {-4.5f, 4.5f}}) {
        World& w = newWorld();
        w.walkUp();
        w.cover = cover;
        w.run(1);
        TEST_ASSERT_TRUE(w.moving());
    }
}

void test_the_page_gets_the_widest_gaps_since_the_mapping_started() {
    World& w = newWorld();
    // Nothing covers it where a revolution begins, at the front, and still about every third scan has a hole of 6 deg.
    const auto shows = [&](unsigned ahead, unsigned selfAhead, unsigned behind, unsigned selfBehind) {
        TEST_ASSERT_UINT_WITHIN(8, ahead, w.pose.gap_ahead_deg);
        TEST_ASSERT_UINT_WITHIN(2, selfAhead, w.pose.self_ahead_deg);
        TEST_ASSERT_UINT_WITHIN(4, behind, w.pose.gap_behind_deg);
        TEST_ASSERT_UINT_WITHIN(2, selfBehind, w.pose.self_behind_deg);
    };
    const auto covered = [&](const Cover& cover, float seconds) {
        w.cover = cover;
        w.run(seconds);
        w.cover = {};
        w.run(0.5f);
    };
    w.standOnTheMap();
    covered({60, 110}, 0.5f);
    covered({-20, 20, NO_RETURN}, 0.1f); // parts of two scans, as a revolution begins at the front
    shows(0, 0, 0, 0);
    covered({-13, 13, NO_RETURN}, 0.5f);
    shows(26, 0, 0, 0);
    covered({170, 190}, 0.5f);
    covered({-5, 5, NO_RETURN}, 0.5f);
    shows(26, 0, 0, 20);
    w.walk->setMapping(false);
    w.run(0.1f);
    w.walk->setMapping(true);
    w.run(1);
    shows(0, 0, 0, 0);
}

// It may still turn, on what its scans show round it.
void test_a_robot_that_does_not_see_ahead_begins_no_walk() {
    for (const bool ahead : {true, false}) {
        World& w = newWorld();
        w.standOnTheMap();
        w.cover = ahead ? Cover {-20, 20} : Cover {160, 200};
        w.run(0.5f);
        TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.0f}, APP).status);
        w.until([&] { return w.ended(); }, 20);
        TEST_ASSERT_EQUAL(ahead ? 0 : 1, w.goalMoves);
        TEST_ASSERT_EQUAL(
            ahead ? socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN : socket_message_RoomWalkEnd_ROOM_WALK_REACHED,
            w.walk->status().end);
    }
}

// It backs off from a low thing that is put before it, and must see what stands behind it.
void test_a_robot_that_goes_back_must_see_behind_it() {
    for (const bool behind : {true, false}) {
        World& w = newWorld(GroundMount {});
        w.walk->setNoOpenStairs(true); // else it may turn away where it has seen too little floor behind it
        w.walkUp();
        const float at = w.robot.odometry().y + 0.40f;
        w.ground = [at](float, float y) { return y > at && y < at + 0.2f ? 0.08f : 0; };
        w.until([&] { return w.walk->navigation().navigator().walksBackwards() == std::optional(true) && w.moving(); },
                4);
        w.cover = behind ? Cover {160, 200} : Cover {-20, 20};
        w.run(0.5f);
        TEST_ASSERT_EQUAL(behind, w.ended());
        if (behind) w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_NO_SCAN);
    }
}

// The robot must not set off on what its scan showed so long ago. The walk is not over: it plans again.
void test_a_move_planned_too_long_is_not_begun() {
    World& w = newWorld();
    w.standOnTheMap();
    w.stepTakes = 0.35f;
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.0f}, APP).status);
    w.run(0.1f); // 10 of the mapping's steps, so 3.5 s
    TEST_ASSERT_EQUAL(0, w.goalMoves);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_UNDER_WAY, w.walk->status().end);
    w.stepTakes = 0;
    w.until([&] { return w.ended(); }, 20);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
    TEST_ASSERT_EQUAL(0, w.walk->status().new_ways);
}

void test_a_task_always_too_slow_gives_the_walk_up() {
    World& w = newWorld();
    w.standOnTheMap();
    w.stepTakes = 0.35f;
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.0f}, APP).status);
    w.until([&] { return w.ended(); }, 20);
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_REFUSED);
    TEST_ASSERT_EQUAL(0, w.goalMoves);
}

// The scan's age counts from its end, not from the move: a hung task is noticed as soon as in the middle of a walk.
void test_a_move_begun_on_an_old_scan_is_stopped_300_ms_after_that_scan() {
    World& w = newWorld();
    w.standOnTheMap();
    w.stepTakes = 0.15f;
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.0f}, APP).status);
    w.until([&] { return w.moving(); }, 2);
    w.taskRuns = false;
    TEST_ASSERT_LESS_THAN_FLOAT(0.16f, w.until([&] { return !w.moving(); }, 1));
}

// The next client gets the same id, as a WebSocket gets the socket of the one before.
void test_another_client_on_the_same_id_does_not_keep_the_walk() {
    for (const bool waiting : {false, true}) {
        World& w = newWorld();
        if (waiting) {
            w.standOnTheMap();
            w.taskRuns = false;
            TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.8f}, APP).status);
            w.walk->clientGone(APP);
            w.taskRuns = true;
        } else {
            w.walkUp();
            w.walk->clientGone(OTHER_CLIENT);
            w.run(0.1f);
            w.walk->clientGone(APP);
        }
        const float after = w.until([&] { return w.ended(); }, 3); // the app's heartbeats go on
        TEST_ASSERT_FLOAT_WITHIN(0.25f, 1.9f, after);
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_LINK_LOST);
    }
}

// Over USB nothing tells the robot that the app was closed: another program on the port would keep the walk going.
void test_a_goal_over_a_link_that_does_not_report_a_closed_app_is_refused() {
    const int usb = 0;
    const GoalOwner OVER_USB {.adapter = &usb, .id = 0};
    World& w = newWorld();
    w.standOnTheMap();
    w.walk->setWalksWithoutApp(true);
    const RoomWalk::Answer refused = w.walk->goTo({0, 1.2f}, OVER_USB);
    TEST_ASSERT_EQUAL(409, refused.status);
    TEST_ASSERT_EQUAL_STRING("Over USB a closed app goes unnoticed: use WiFi or Bluetooth", refused.reason);
    TEST_ASSERT_LESS_THAN(sizeof(socket_message_CorrelationResponse::error_message), std::strlen(refused.reason));
    w.run(1);
    TEST_ASSERT_EQUAL(0, w.goalMoves);
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.2f}, APP).status);
}

void test_a_client_silent_for_2_s_ends_the_walk_unless_it_is_set_to_go_on() {
    World& w = newWorld();
    w.walkUp();
    w.appSends = false;
    const float after = w.until(
        [&] {
            w.walk->clientHeard(OTHER_CLIENT);
            return w.ended();
        },
        3);
    TEST_ASSERT_FLOAT_WITHIN(0.25f, 1.9f, after);
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_LINK_LOST);

    World& alone = newWorld();
    alone.walk->setWalksWithoutApp(true);
    alone.walkUp();
    alone.appSends = false;
    alone.until([&] { return alone.ended(); }, 40);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, alone.walk->status().end);
}

// The mapping waits then until its scans have proved the place right. The robot waits with it, for a goal given anew.
void test_a_place_in_doubt_ends_the_walk() {
    World& w = newWorld();
    w.walkUp();
    for (int i = 0; i < 100; i++) w.aside += 0.007f, w.tick();
    w.until([&] { return w.walk->status().map == socket_message_MapState_MAP_PAUSED; }, 0.5f);
    w.run(0.3f);
    TEST_ASSERT_FALSE(w.moving());
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST);
    TEST_ASSERT_EQUAL(socket_message_MapState_MAP_TRACKING, w.walk->status().map);
}

// The room is another one from one moment to the next, as for a robot carried off.
void test_a_lost_place_ends_the_walk_and_finding_it_does_not_resume_it() {
    World& w = newWorld();
    w.walkUp();
    const lidar_room::Room home = w.lidar.room;
    for (lidar_room::Box& b : w.lidar.room) b.y0 += 1.1f, b.y1 += 1.1f, b.x0 -= 0.7f, b.x1 -= 0.7f;
    w.until([&] { return w.walk->status().map == socket_message_MapState_MAP_LOST; }, 3);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST, w.walk->status().end);
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
    w.lidar.room = home;
    w.until([&] { return w.walk->status().map == socket_message_MapState_MAP_TRACKING; }, 10);
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST);
}

// An end 11 m off lets it see that the middle is free, but not how far it has come.
void test_a_walk_along_a_bare_corridor_ends_once_the_place_is_unsure() {
    World& w = newWorld();
    w.lidar.room = {{-0.8f, -30, -0.7f, 11}, {0.7f, -30, 0.8f, 11}, {-0.8f, 11, 0.8f, 11.1f}};
    w.standOnTheMap();
    const auto ended = [&] { return w.ended(); };
    for (const float goal : {1.2f, 2.4f}) {
        TEST_ASSERT_EQUAL(202, w.walk->goTo({0, goal}, APP).status);
        w.until(ended, 40);
        TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
        TEST_ASSERT_EQUAL(socket_message_MapState_MAP_TRACKING, w.walk->status().map);
    }
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 3.6f}, APP).status);
    w.until(ended, 40);
    TEST_ASSERT_EQUAL(socket_message_MapState_MAP_UNSURE, w.walk->status().map);
    const float y = w.robot.odometry().y;
    TEST_ASSERT_FLOAT_WITHIN(0.4f, Localizer::UNSURE_M / Localizer::WALK_SLIP, y);
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_PLACE_UNSURE);
    const RoomWalk::Answer refused = w.walk->goTo({0, 1.5f}, APP);
    TEST_ASSERT_EQUAL(409, refused.status);
    TEST_ASSERT_EQUAL_STRING("The robot is unsure of its place along the walls", refused.reason);

    // Something it can place itself by, new to the map as it is, and it walks again.
    w.lidar.room.push_back({-0.7f, y + 1.5f, 0.7f, y + 1.6f});
    w.until([&] { return w.walk->status().map == socket_message_MapState_MAP_TRACKING; }, 3);
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.5f}, APP).status);
    w.until(ended, 40);
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
}

void test_switching_the_mapping_off_ends_the_walk() {
    World& w = newWorld();
    w.walkUp();
    w.walk->setMapping(false);
    w.run(0.1f);
    TEST_ASSERT_FALSE(w.moving());
    TEST_ASSERT_EQUAL(socket_message_MapState_MAP_OFF, w.walk->status().map);
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_MAPPING_OFF);
}

// Off before the mapping has looked at the goal, and on again, well within the time the app may be silent.
void test_a_goal_that_waits_as_the_mapping_is_switched_off_or_cleared_is_dropped() {
    for (const bool clears : {false, true})
        for (const float off : {0.0f, 1.0f}) {
            World& w = newWorld();
            w.standOnTheMap();
            w.taskRuns = false;
            TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.5f}, APP).status);
            if (clears)
                w.walk->clearMap();
            else
                w.walk->setMapping(false);
            w.taskRuns = off > 0;
            w.run(off);
            w.taskRuns = true;
            w.walk->setMapping(true);
            w.assertOver(clears ? socket_message_RoomWalkEnd_ROOM_WALK_PLACE_LOST
                                : socket_message_RoomWalkEnd_ROOM_WALK_MAPPING_OFF);
            TEST_ASSERT_EQUAL(0, w.goalMoves);
        }
}

// The last status said that the robot knew its place, and the task has not said otherwise yet.
void test_no_goal_is_taken_on_the_status_of_a_map_that_is_gone() {
    for (const bool clears : {false, true})
        for (const bool againOn : {false, true}) {
            World& w = newWorld();
            w.standOnTheMap();
            w.taskRuns = false;
            if (clears) w.walk->clearMap();
            if (!clears || !againOn) w.walk->setMapping(false);
            if (againOn) w.walk->setMapping(true);
            TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1.5f}, APP).status);
        }
}

// Switched while the task is in the middle of a step, which then says once more what it knew before.
void test_a_map_cleared_during_a_step_takes_no_goal_before_the_next() {
    World& w = newWorld();
    w.standOnTheMap();
    w.taskRuns = false;
    w.run(0.2f); // a step with a scan, which reads the timer once more at the end of its work
    bool cleared = false;
    host_clock::afterRead = [&] { host_clock::afterRead = [&] { w.walk->clearMap(), cleared = true; }; };
    w.walk->step();
    TEST_ASSERT_TRUE(cleared);
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1.5f}, APP).status);
}

void test_a_goal_is_refused_unless_the_robot_stands_on_its_map() {
    World& w = newWorld();
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
    w.robot.setMode(MOTION_STATE::STAND);
    w.run(1);
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(400, w.walk->goTo({0, 100}, APP).status);
    TEST_ASSERT_EQUAL(400, w.walk->goTo({NAN, 1}, APP).status);
    controller_packet_t sticks {};
    sticks.left_y = AXIS_FULL_SCALE / 2;
    w.robot.handheld(sticks);
    w.tick();
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
    w.robot.handheld({});
    w.run(1);
    w.robot.setMode(MOTION_STATE::IDLE);
    w.run(0.1f);
    TEST_ASSERT_EQUAL(409, w.walk->goTo({0, 1}, APP).status);
    TEST_ASSERT_EQUAL(0, w.walk->status().walk_id);
}

// Whoever takes the robot between the goal's answer and the mapping's next look keeps it.
void test_a_stop_right_after_the_goal_was_given_counts() {
    World& w = newWorld();
    w.standOnTheMap();
    w.taskRuns = false;
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.5f}, APP).status);
    w.robot.goalCancel();
    w.run(0.2f);
    w.taskRuns = true;
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_STOPPED);
    TEST_ASSERT_EQUAL(0, w.goalMoves);
}

// After the handheld has driven, a client's stick does not drive before one was centred. It is a hand on a stick still.
void test_a_stick_that_does_not_drive_yet_ends_the_walk() {
    World& w = newWorld();
    w.appSends = false; // its heartbeat is centred
    w.walk->setWalksWithoutApp(true);
    w.robot.setMode(MOTION_STATE::STAND);
    w.run(1);
    controller_packet_t sticks {};
    sticks.left_y = AXIS_FULL_SCALE / 2;
    w.robot.handheld(sticks);
    w.tick();
    w.robot.handheld({});
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.5f}, APP).status);
    w.until([&] { return w.robot.odometry().y > 0.15f; }, 6);
    CommandMsg stick {};
    stick.ly = -0.5f;
    w.taskRuns = false;
    for (int i = 0; i < 5; i++) {
        w.robot.command(stick);
        w.run(0.1f);
        TEST_ASSERT_FALSE(w.moving());
    }
    const float y = w.robot.odometry().y;
    w.robot.command(stick);
    w.run(0.3f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, y, w.robot.odometry().y);
    w.taskRuns = true;
    w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_STICK);
}

// Set down elsewhere while it saw nothing, it must not take a goal before its map has proved to fit again.
void test_a_robot_that_was_blind_takes_no_goal_until_its_place_is_sure() {
    for (int phase = 0; phase < 20; phase++) { // of the lidar's turn at which it sees again
        World& w = newWorld();
        w.standOnTheMap();
        w.robot.setMode(MOTION_STATE::IDLE);
        w.run(1 + phase * 0.005f);
        TEST_ASSERT_EQUAL(socket_message_MapState_MAP_PAUSED, w.walk->status().map);
        w.aside = 1.2f;
        w.robot.setMode(MOTION_STATE::STAND);
        w.until([&] { return w.walk->goTo({0, 1}, APP).status == 202; }, 10);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.2f, w.walk->navigation().localizer().atLastScan().pose.x);
    }
}

// The app sends its sliders with every heartbeat; while the robot stands before it looks for another way, they must
// not move the body.
void test_the_apps_sliders_do_not_change_the_walks_posture() {
    World& w = newWorld();
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.5f}, APP).status);
    w.run(0.1f);
    w.appHeight = 1;
    w.until([&] { return w.robot.odometry().y > 0.2f; }, 6);
    const float ahead = w.robot.odometry().y + 0.35f;
    w.lidar.room.push_back({-0.2f, ahead, 0.2f, ahead + 0.1f});
    w.until([&] { return !w.moving(); }, 1);
    w.lidar.room.pop_back();
    const float posture = NEW_LEGS ? bodyHeightMm(newLegBodyHeight(new_leg_gaits::WALK)) : 0;
    while (!w.ended()) {
        w.tick();
        TEST_ASSERT_FLOAT_WITHIN(0.5f, posture, w.robot.bodyCommand().zm);
    }
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
    TEST_ASSERT_EQUAL(1, w.walk->status().new_ways);
}

// As fast as the walks simulated in the rooms (simulation/room_run.py), and no faster.
void test_it_walks_no_faster_than_the_starting_gait_at_the_neutral_posture() {
    World& w = newWorld();
    w.robot.setGait(NEW_LEGS ? GaitType::RUN : GaitType::AUTO);
    w.walkUp();
    TEST_ASSERT_EQUAL(int(STARTING_GAIT), int(w.robot.gait()));
    const float from = w.robot.odometry().y;
    w.run(1);
    const float speed = w.robot.odometry().y - from;
    TEST_ASSERT_GREATER_THAN_FLOAT(0.05f, speed);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(1.02f * w.robot.goalTopSpeed(), speed);
}

void test_the_status_goes_out_on_a_change_alone() {
    World& w = newWorld();
    w.standOnTheMap();
    const size_t before = w.pushes.size();
    w.run(3);
    TEST_ASSERT_EQUAL(before, w.pushes.size());
    w.walk->goTo({0, 1.0f}, APP);
    w.until([&] { return w.ended(); }, 20);
    w.run(1);
    TEST_ASSERT_GREATER_THAN(before + 2, w.pushes.size());
    for (size_t i = 1; i < w.pushes.size(); i++) {
        const auto &a = w.pushes[i - 1], &b = w.pushes[i];
        TEST_ASSERT_TRUE(a.map != b.map || a.walk != b.walk || a.end != b.end || a.walk_id != b.walk_id ||
                         a.new_ways != b.new_ways || a.ground != b.ground || a.path_cm_count != b.path_cm_count ||
                         !std::equal(a.path_cm, a.path_cm + a.path_cm_count, b.path_cm));
    }
    TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.pushes.back().end);
}

/** Past the edge of a stair down that starts `EDGE` ahead of the robot and runs `slope` up for each metre right. */
struct Stair {
    static constexpr float EDGE = 1.0f;
    float slope;
    float past(const Point& p) const { return (p.y - EDGE - slope * p.x) / std::hypot(1.0f, slope); }
    float ground(float x, float y) const { return past({x, y}) > 0 ? -0.18f : 0; }
};

/** Sends the robot past the stair and returns how far a standing foot came past its edge, at most. */
float farthestFoot(World& w, const Stair& stair, const Point& goal) {
    w.ground = [stair](float x, float y) { return stair.ground(x, y); };
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(socket_message_GroundSensorState_GROUND_SEEN, w.walk->status().ground);
    TEST_ASSERT_EQUAL(202, w.walk->goTo(goal, APP).status);
    float farthest = -10;
    w.until(
        [&] {
            const OdometryEstimate at = w.robot.odometry();
            const auto& feet = w.robot.bodyState().feet;
            float ground = feet[0][2];
            for (const auto& foot : feet) ground = std::min(ground, foot[2]);
            for (const auto& foot : feet)
                if (foot[2] < ground + 1)
                    farthest = std::max(farthest,
                                        stair.past(Pose {at.x, at.y, at.yaw} * Point {foot[0] / 1000, foot[1] / 1000}));
            return w.ended();
        },
        700);
    return farthest;
}

// Straight ahead, and at 20 deg to the edge, where an outer foot reaches it long before the sensor's own strip does.
void test_a_stair_across_the_room_is_not_walked_down() {
    for (const float slope : {0.0f, 2.75f}) {
        World& w = newWorld(GroundMount {});
        const float farthest = farthestFoot(w, {slope}, {0, 1.8f});
        printf("a standing foot %.3f m before the stair, at a slope of %.2f\n", -farthest, slope);
        TEST_ASSERT_GREATER_THAN_FLOAT(-0.4f, farthest); // it did walk there
        TEST_ASSERT_LESS_THAN_FLOAT(0.0f, farthest);
        TEST_ASSERT_NOT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
    }
}

// It was set down with the edge between its front feet's circle and its body, and the goal lies behind it.
void test_a_robot_set_down_at_an_edge_does_not_turn_on_it() {
    World& w = newWorld(GroundMount {});
    w.ground = [](float, float y) { return y > 0.17f ? -0.18f : 0; };
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(202, w.walk->goTo({0, -1.5f}, APP).status);
    w.until([&] { return w.ended(); }, 60);
    TEST_ASSERT_EQUAL(0, w.goalMoves);
}

void test_with_the_users_word_that_there_is_no_stair_it_walks_without_looking_round() {
    for (const bool word : {false, true}) {
        World& w = newWorld(GroundMount {});
        w.walk->setNoOpenStairs(word);
        w.walkUp();
        if (word)
            TEST_ASSERT_EQUAL(1, w.goalMoves);
        else
            TEST_ASSERT_GREATER_THAN(3, w.goalMoves);
    }
}

void test_a_ground_sensor_that_falls_silent_ends_the_walk_and_the_next_goes_without_it() {
    for (const bool blind : {false, true}) {
        World& w = newWorld(GroundMount {});
        w.walkUp();
        if (blind)
            w.groundSensor.blind = true;
        else
            w.groundRuns = false;
        const float after = w.until([&] { return w.ended(); }, 2);
        TEST_ASSERT_FLOAT_WITHIN(0.12f, 0.5f, after);
        w.assertOver(socket_message_RoomWalkEnd_ROOM_WALK_GROUND_UNSEEN);
        TEST_ASSERT_EQUAL(socket_message_GroundSensorState_GROUND_UNSEEN, w.walk->status().ground);
        TEST_ASSERT_EQUAL(202, w.walk->goTo({0, 1.8f}, APP).status);
        w.until([&] { return w.ended(); }, 30);
        TEST_ASSERT_EQUAL(socket_message_RoomWalkEnd_ROOM_WALK_REACHED, w.walk->status().end);
    }
}

void test_a_change_of_either_switch_is_stored() {
    MappingSettings stored = MappingSettings_defaults();
    TEST_ASSERT_FALSE(stored.no_open_stairs);
    MappingSettings asked = stored;
    TEST_ASSERT_EQUAL(int(StateUpdateResult::UNCHANGED), int(MappingSettings_update(asked, stored)));
    asked.no_open_stairs = true;
    TEST_ASSERT_EQUAL(int(StateUpdateResult::CHANGED), int(MappingSettings_update(asked, stored)));
    TEST_ASSERT_TRUE(stored.no_open_stairs);
    asked.walk_without_app = true;
    TEST_ASSERT_EQUAL(int(StateUpdateResult::CHANGED), int(MappingSettings_update(asked, stored)));
    TEST_ASSERT_TRUE(stored.walk_without_app);
}

void test_a_robot_without_the_ground_sensor_says_so() {
    World& w = newWorld();
    w.standOnTheMap();
    TEST_ASSERT_EQUAL(socket_message_GroundSensorState_GROUND_NO_SENSOR, w.walk->status().ground);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_goal_from_the_app_is_walked_to_and_the_robot_then_stands);
    RUN_TEST(test_the_map_gets_the_height_of_the_body_above_the_floor);
    RUN_TEST(test_no_walk_starts_without_a_goal);
    RUN_TEST(test_whatever_takes_the_walk_over_stops_the_robot_and_ends_the_walk);
    RUN_TEST(test_servos_switched_off_and_on_again_do_not_take_the_walk_up_again);
    RUN_TEST(test_no_walk_begins_while_the_new_robot_stands_up);
    RUN_TEST(test_a_rise_ends_what_was_asked_of_the_map_before_it);
    RUN_TEST(test_a_tilt_within_the_limit_does_not_end_it);
    RUN_TEST(test_another_goal_move_replaces_the_walk);
    RUN_TEST(test_no_scan_for_300_ms_stops_the_robot);
    RUN_TEST(test_a_covered_lidar_counts_as_none);
    RUN_TEST(test_no_walk_starts_with_a_covered_lidar);
    RUN_TEST(test_a_lidar_covered_at_the_side_and_behind_goes_on);
    RUN_TEST(test_a_lidar_covered_ahead_stops_the_robot);
    RUN_TEST(test_a_gap_ahead_as_a_black_cupboard_leaves_goes_on);
    RUN_TEST(test_the_page_gets_the_widest_gaps_since_the_mapping_started);
    RUN_TEST(test_a_robot_that_does_not_see_ahead_begins_no_walk);
    RUN_TEST(test_a_robot_that_goes_back_must_see_behind_it);
    RUN_TEST(test_a_move_planned_too_long_is_not_begun);
    RUN_TEST(test_a_task_always_too_slow_gives_the_walk_up);
    RUN_TEST(test_a_move_begun_on_an_old_scan_is_stopped_300_ms_after_that_scan);
    RUN_TEST(test_another_client_on_the_same_id_does_not_keep_the_walk);
    RUN_TEST(test_a_goal_over_a_link_that_does_not_report_a_closed_app_is_refused);
    RUN_TEST(test_a_client_silent_for_2_s_ends_the_walk_unless_it_is_set_to_go_on);
    RUN_TEST(test_a_place_in_doubt_ends_the_walk);
    RUN_TEST(test_a_lost_place_ends_the_walk_and_finding_it_does_not_resume_it);
    RUN_TEST(test_a_walk_along_a_bare_corridor_ends_once_the_place_is_unsure);
    RUN_TEST(test_switching_the_mapping_off_ends_the_walk);
    RUN_TEST(test_a_goal_that_waits_as_the_mapping_is_switched_off_or_cleared_is_dropped);
    RUN_TEST(test_no_goal_is_taken_on_the_status_of_a_map_that_is_gone);
    RUN_TEST(test_a_map_cleared_during_a_step_takes_no_goal_before_the_next);
    RUN_TEST(test_a_goal_is_refused_unless_the_robot_stands_on_its_map);
    RUN_TEST(test_a_stop_right_after_the_goal_was_given_counts);
    RUN_TEST(test_a_stick_that_does_not_drive_yet_ends_the_walk);
    RUN_TEST(test_a_robot_that_was_blind_takes_no_goal_until_its_place_is_sure);
    RUN_TEST(test_the_apps_sliders_do_not_change_the_walks_posture);
    RUN_TEST(test_it_walks_no_faster_than_the_starting_gait_at_the_neutral_posture);
    RUN_TEST(test_the_status_goes_out_on_a_change_alone);
    RUN_TEST(test_a_stair_across_the_room_is_not_walked_down);
    RUN_TEST(test_a_robot_set_down_at_an_edge_does_not_turn_on_it);
    RUN_TEST(test_with_the_users_word_that_there_is_no_stair_it_walks_without_looking_round);
    RUN_TEST(test_a_ground_sensor_that_falls_silent_ends_the_walk_and_the_next_goes_without_it);
    RUN_TEST(test_a_change_of_either_switch_is_stored);
    RUN_TEST(test_a_robot_without_the_ground_sensor_says_so);
    return UNITY_END();
}
