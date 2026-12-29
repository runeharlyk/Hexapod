#pragma once

#include <algorithm>
#include <board.h>

// What the legs of a robot fix: where the hips are, how long the links, how far and which way each joint turns. The
// robot in use has its own figures where they are used (kinematics.h, gait_speed.h, leg_clearance.h,
// settings/servo_factory.h); here are those of the new robot, drawn and not built, which replace them in its
// environment.

struct HexapodConfig {
    const float mountX[6];
    const float mountY[6];
    const float mountAngle[6];
    const float rootToJoint1;
    const float joint1ToJoint2;
    const float joint2ToJoint3;
    const float joint3ToTip;
};

struct JointTravel {
    float min, max; // degrees
};

constexpr bool NEW_LEGS = board::BOARD.newLegs;

// PROPOSAL: the CAD's figures of 2026-12-24, with the long tibia. Six legs alike, so what is given by joint
// serves them all: coxa, femur, tibia.
namespace new_legs {

constexpr HexapodConfig CONFIG = {
    {60, 80, 60, -60, -80, -60}, {115, 0, -115, 115, 0, -115}, {35, 0, -35, -215, -180, -145}, 0, 36, 85, 95};

// Free of contact between the solids. A coxa has room for 45 deg by itself, but a middle leg and a corner leg beside
// it meet when both turn 32 deg towards each other with their knees straight; how far one turns so depends on its
// knee as well (towardsNeighbour), which keeps the two 13.6 mm apart. The feet of the front two, and of the rear two,
// would meet under the body with both femurs below about -82, and above it with both near 90 and the knees 68 or more
// past straight; within these femurs and knees they stay 16 mm apart (cad/check_travel.py of the main-board record,
// 2026-12-25). How far a knee folds depends on its femur as well (foldLimit). A knee's servo at its factory
// centre reaches less of it, 13 deg past straight: ServoController holds every pulse within the safe span.
constexpr JointTravel COXA_TRAVEL[6] = {{-30, 35}, {-30, 30}, {-35, 30}, {-35, 30}, {-30, 30}, {-30, 35}};
constexpr float NEIGHBOUR_DEG = COXA_TRAVEL[1].max; // a middle leg has a neighbour on either side
constexpr JointTravel FEMUR_TRAVEL = {-80, 90};
constexpr JointTravel TIBIA_TRAVEL = {-155, 20};

// How far a knee folds, in deg, with its femur at `femur`, before the foot meets its own coxa or, under a femur far
// down, the tray: at least 3 deg short of either (cad/check_travel.py of the main-board record, 2026-12-25).
constexpr float foldLimit(float femur) {
    return std::min({-TIBIA_TRAVEL.min, 155 + 0.32f * (femur + 20), 139 + 0.8f * (femur + 70)});
}

// foldLimit the other way round: the lowest femur over a knee folded by `fold`.
constexpr float lowestFemur(float fold) { return std::max((fold - 155) / 0.32f - 20, (fold - 139) / 0.8f - 70); }

// How far a coxa turns towards the leg beside it, in deg, with its own knee folded by `fold`: a straight leg reaches
// far enough to come within 10 mm of the other's foot at 30. Three degrees of knee to one of coxa, so that a coxa can
// follow its limit while the knee stretches at the servo's full speed. No gait and no bundled clip needs more.
constexpr float STRAIGHT_NEIGHBOUR_DEG = 25, RAMP_FOLD_DEG = 60, FOLD_PER_COXA = 3;
constexpr float towardsNeighbour(float fold) {
    return std::clamp(STRAIGHT_NEIGHBOUR_DEG + (fold - RAMP_FOLD_DEG) / FOLD_PER_COXA, STRAIGHT_NEIGHBOUR_DEG,
                      NEIGHBOUR_DEG);
}

// towardsNeighbour the other way round: the least fold under a coxa turned `towards` deg to the leg beside it.
constexpr float leastFold(float towards) {
    return towards > STRAIGHT_NEIGHBOUR_DEG ? RAMP_FOLD_DEG + (towards - STRAIGHT_NEIGHBOUR_DEG) * FOLD_PER_COXA
                                            : -TIBIA_TRAVEL.max;
}

// Follows from the CAD's shaft directions if a rising pulse turns an MG92B counter-clockwise seen from its spline,
// which no document states: UNPROVEN until each joint has been moved.
constexpr float DIRECTION[3] = {1, -1, 1};

// At its calibrated centre pulse every joint looks straight, so that it can be calibrated by eye: the hip straight out,
// the femur level and the knee square. A femur's horn goes on level, or on the next tooth up (assembly guide, step 9).
constexpr float CENTRE_ANGLE[3] = {0, 0, 0};

// The feet of the CAD's standing pose, femurs 25 deg up and tibias upright.
constexpr float STANCE[6][4] = {{152.6f, 179.8f, -59.1f, 1},  {193, 0, -59.1f, 1},  {152.6f, -179.8f, -59.1f, 1},
                                {-152.6f, 179.8f, -59.1f, 1}, {-193, 0, -59.1f, 1}, {-152.6f, -179.8f, -59.1f, 1}};

// The hip axes above the floor while the robot lies on its skids.
constexpr float RESTING_HIP_HEIGHT_MM = 25.2f;

// Capsules around the links for leg_clearance.h: coxa and femur half a fork's width, the foot its TPU ball, and the
// shin as wide as the ball.
constexpr float RADIUS_MM[4] = {18.1f, 18.1f, 8, 8};

} // namespace new_legs
