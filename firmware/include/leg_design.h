#pragma once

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

// The walk's tables (gait_envelope.h, gait_climb.h, gait_tuned.h) and WALK_NN's policy were made for the legs in use,
// and their strides mean nothing to others: a robot without tables of its own stands, poses and animates, and refuses
// to walk.
constexpr bool GAITS_FIT_LEGS = !NEW_LEGS;

// PROPOSAL: the CAD's figures of 2026-12-24, with the long tibia. Six legs alike, so one row serves them all: coxa,
// femur, tibia.
namespace new_legs {

constexpr HexapodConfig CONFIG = {
    {60, 80, 60, -60, -80, -60}, {115, 0, -115, 115, 0, -115}, {35, 0, -35, -215, -180, -145}, 0, 36, 85, 95};

// Free of contact between the solids with the other joints as they stand, but two neighbouring coxas turned towards
// each other meet between 35 and 40 deg. A servo reaches less than some of it: ServoController holds every pulse within
// the safe span.
constexpr JointTravel TRAVEL[3] = {{-45, 45}, {-90, 90}, {-155, 90}};

// Follows from the CAD's shaft directions if a rising pulse turns an MG92B counter-clockwise seen from its spline,
// which no document states: UNPROVEN until each joint has been moved.
constexpr float DIRECTION[3] = {1, -1, 1};

// The horns go on with the servos at their centre pulse, the femur 25 deg up and the knee folded square, which
// ServoController counts from (assembly guide, step 9).
constexpr float CENTRE_ANGLE[3] = {0, -25, 0};

// The feet of the CAD's standing pose, femurs 25 deg up and tibias upright.
constexpr float STANCE[6][4] = {{152.6f, 179.8f, -59.1f, 1},  {193, 0, -59.1f, 1},  {152.6f, -179.8f, -59.1f, 1},
                                {-152.6f, 179.8f, -59.1f, 1}, {-193, 0, -59.1f, 1}, {-152.6f, -179.8f, -59.1f, 1}};

// Capsules around the links for leg_clearance.h: coxa and femur half a fork's width, the foot its TPU ball, and the
// shin as wide as the ball.
constexpr float RADIUS_MM[4] = {18.1f, 18.1f, 8, 8};

} // namespace new_legs
