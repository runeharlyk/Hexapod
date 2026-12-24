// The robot's walks over the map (firmware/include/mapping/room_walk.h) behind a C interface, on the virtual robot of
// virtual_robot_api.cpp, for the simulated rooms (simulation/src/sim/room_walk.py). Times are the host clock's, in us.

#include <host_api.h>
#include <mapping/room_walk.h>
#include <virtual_robot.h>
#include <algorithm>
#include <cstring>
#include <memory>

using namespace mapping;

namespace {

const int client = 0;
const GoalOwner APP {&client, 0};
std::unique_ptr<RoomWalk> walk;

} // namespace

extern "C" {

// Starts mapping, on the robot reset() made last. The lidar's place in the body frame and the radius of the robot's own
// returns; the needed and the wished clearance; the half width and the front of the footprint. In m.
API void mappingReset(float x, float y, float z, float selfRadius, float needed, float wished, float halfWidth,
                      float front) {
    RobotShape shape;
    shape.lidar = {.x = x, .y = y, .z = z, .selfRadius = selfRadius};
    shape.clearance = {.needed = needed, .wished = wished};
    shape.footprint = {.halfWidth = halfWidth, .front = front};
    walk = std::make_unique<RoomWalk>(hostRobot().hexapod(), shape);
    walk->setMapping(true);
}

API double mappingClock() { return static_cast<double>(esp_timer_get_time()); }

// The control task's part, after each tick().
API void mappingNoteMotion() { walk->noteMotion(esp_timer_get_time()); }

// A packet as the LD500 sends it.
API void mappingPacket(int startAngle, int endAngle, const uint16_t distanceMm[12], double arrivalUs) {
    ld500::Packet packet {};
    packet.startAngle = static_cast<uint16_t>(startAngle);
    packet.endAngle = static_cast<uint16_t>(endAngle);
    std::copy(distanceMm, distanceMm + ld500::POINTS, packet.distanceMm);
    walk->addPacket(packet, static_cast<int64_t>(arrivalUs));
}

// `count` points in the body frame, x, y and z each, of a sensor that looks at the ground.
API void mappingGround(const float* points, int count, double timeUs) {
    BodyPoint buffer[64];
    count = std::min(count, 64);
    for (int i = 0; i < count; i++) buffer[i] = {points[3 * i], points[3 * i + 1], points[3 * i + 2]};
    walk->addGround(buffer, count, static_cast<int64_t>(timeUs));
}

API void mappingStep() { walk->step(); }

// A RoomGoal from the app: the reply's status.
API int mappingGoTo(float x, float y) { return static_cast<int>(walk->goTo({x, y}, APP).status); }
API void mappingClientHeard() { walk->clientHeard(APP); }

// The robot on the map at the last scan (x, y, yaw), that scan's time, its returns on occupied and on free cells, then
// Tracking, and MapState, RoomWalkState, RoomWalkEnd and the new ways of MappingStatus.
API void mappingStatus(double out[11]) {
    const Localizer& l = walk->navigation().localizer();
    const Pose& pose = l.atLastScan().pose;
    const socket_message_MappingStatus status = walk->status();
    const double fields[11] = {pose.x,
                               pose.y,
                               pose.yaw,
                               double(walk->navigation().scan().timeUs),
                               double(l.fit().onOccupied),
                               double(l.fit().onFree),
                               double(l.tracking()),
                               double(status.map),
                               double(status.walk),
                               double(status.end),
                               double(status.new_ways)};
    std::copy(fields, fields + 11, out);
}

// Grid::SIZE rows of as many cells, and beside them 1 where the other sensor's layer is closed.
API int mappingSize() { return Grid::SIZE; }
API void mappingCells(int8_t* lidar, int8_t* low) {
    std::memcpy(lidar, walk->navigation().localizer().map().cells(), Grid::CELLS);
    for (int row = 0; row < Grid::SIZE; row++)
        for (int column = 0; column < Grid::SIZE; column++)
            low[Grid::index({column, row})] = walk->navigation().low().closed({column, row});
}
}
