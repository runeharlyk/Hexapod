// The firmware's mapping (firmware/include/mapping) behind a C interface, for the simulated rooms
// (simulation/src/sim/room_navigation.py). One mapping per process.

#include <host_api.h>
#include <mapping/room_navigation.h>
#include <algorithm>
#include <cstring>
#include <memory>

using namespace mapping;

namespace {

std::unique_ptr<RoomNavigation> room;

// 0 nothing, 1 the end of the move under way, 2 a goal move: then its kind, distance, angle and speed follow.
void write(const MotionRequest& request, float out[5]) {
    std::fill(out, out + 5, 0.0f);
    if (request.start) {
        const Goal& goal = *request.start;
        const float fields[5] = {2, static_cast<float>(goal.kind), goal.distance, goal.angle, goal.speed};
        std::copy(fields, fields + 5, out);
    } else if (request.cancel) {
        out[0] = 1;
    }
}

} // namespace

extern "C" {

// The lidar's place in the body frame and the radius of the robot's own returns; the needed and the wished clearance;
// the half width and the front of the footprint; the share of the gait's top speed. In m.
API void mappingReset(float x, float y, float z, float selfRadius, float needed, float wished, float halfWidth,
                      float front, float speed) {
    RobotShape shape;
    shape.lidar = {.x = x, .y = y, .z = z, .selfRadius = selfRadius};
    shape.clearance = {.needed = needed, .wished = wished};
    shape.footprint = {.halfWidth = halfWidth, .front = front};
    room = std::make_unique<RoomNavigation>(shape, speed);
}

API void mappingMotion(double timeUs, float x, float y, float yaw, const float up[3], float height) {
    room->addMotion({.timeUs = static_cast<int64_t>(timeUs),
                     .odometry = {x, y, yaw},
                     .up = {up[0], up[1], up[2]},
                     .height = height});
}

// A packet as the LD500 sends it; true when it completed a scan, for which mappingUpdate is then due.
API bool mappingPacket(int startAngle, int endAngle, const uint16_t distanceMm[12], double arrivalUs) {
    ld500::Packet packet {};
    packet.startAngle = static_cast<uint16_t>(startAngle);
    packet.endAngle = static_cast<uint16_t>(endAngle);
    std::copy(distanceMm, distanceMm + ld500::POINTS, packet.distanceMm);
    return room->addPacket(packet, static_cast<int64_t>(arrivalUs));
}

// `count` points in the body frame, x, y and z each, of a sensor that looks at the ground.
API void mappingGround(const float* points, int count, double timeUs, float out[5]) {
    BodyPoint buffer[64];
    count = std::min(count, 64);
    for (int i = 0; i < count; i++) buffer[i] = {points[3 * i], points[3 * i + 1], points[3 * i + 2]};
    write(room->addGround(buffer, count, static_cast<int64_t>(timeUs)), out);
}

API void mappingUpdate(double nowUs, int goalState, float out[5]) {
    write(room->update(static_cast<int64_t>(nowUs), static_cast<GoalState>(goalState)), out);
}

API void mappingGoTo(float x, float y, double nowUs) { room->goTo({x, y}, static_cast<int64_t>(nowUs)); }
API void mappingStop() { room->stop(); }

// The robot on the map at the last scan (x, y, yaw), the variances of these, the returns on occupied, free and unseen
// cells, then Tracking, NavigationState, PlanResult, the last PlaceSearch::Result and the scans written.
API void mappingStatus(float out[14]) {
    const Localizer& l = room->localizer();
    const PoseEstimate& e = l.atLastScan();
    const Fit& fit = l.fit();
    const float fields[14] = {e.pose.x,
                              e.pose.y,
                              e.pose.yaw,
                              e.covariance.xx,
                              e.covariance.yy,
                              e.covariance.tt,
                              float(fit.onOccupied),
                              float(fit.onFree),
                              float(fit.onUnseen),
                              float(l.tracking()),
                              float(room->navigator().state()),
                              float(room->navigator().lastPlan()),
                              float(room->lastSearch()),
                              float(l.map().writes())};
    std::copy(fields, fields + 14, out);
}

// Grid::SIZE rows of as many cells, and beside them 1 where the other sensor's layer is closed.
API int mappingSize() { return Grid::SIZE; }
API void mappingCells(int8_t* lidar, int8_t* low) {
    std::memcpy(lidar, room->localizer().map().cells(), Grid::CELLS);
    for (int row = 0; row < Grid::SIZE; row++)
        for (int column = 0; column < Grid::SIZE; column++)
            low[Grid::index({column, row})] = room->low().closed({column, row});
}

// The way being walked, as x and y of each corner; returns how many.
API int mappingPath(float out[2 * Path::MAX_CORNERS]) {
    const Path& path = room->navigator().path();
    for (size_t i = 0; i < path.count; i++) out[2 * i] = path.corners[i].x, out[2 * i + 1] = path.corners[i].y;
    return static_cast<int>(path.count);
}
}
