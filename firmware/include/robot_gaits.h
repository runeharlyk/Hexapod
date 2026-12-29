#pragma once

#include <feature_flags.h>
#include <leg_design.h>
#include <message_types.h>

// Which gaits a robot walks. Each gait's tables and postures were made for one robot's legs and mean nothing to the
// other's, so whoever takes a gait from outside the motion asks here first (MotionInbox::gaitOffered).

// The sprint may draw more than the main board's supply gives, so no build for the robot offers it until a servo's
// stall current is measured; the simulation and the tests do.
#ifndef OFFER_SPRINT
#define OFFER_SPRINT 0
#endif

constexpr GaitType STARTING_GAIT = NEW_LEGS ? GaitType::WALK : GaitType::TRI_GATE;

constexpr bool gaitFitsLegs(GaitType gait) {
    if (gait < GaitType::TRI_GATE || gait > LAST_GAIT) return false;
    return (gait >= GaitType::WALK) == NEW_LEGS;
}

constexpr bool robotWalks(GaitType gait) { return gaitFitsLegs(gait) && (gait != GaitType::SPRINT || OFFER_SPRINT); }

// The new robot walks its goals in WALK alone, which its odometry measures well; the others slip and leave the floor.
// On the first robot the classic gaits and AUTO walk them, by their speed envelopes.
constexpr bool walksGoals(GaitType gait) { return robotWalks(gait) && (!NEW_LEGS || gait == GaitType::WALK); }

// WALK_NN's policy was trained on the first robot's legs.
constexpr bool WALKS_POLICY = FT_ENABLED(USE_POLICY) && !NEW_LEGS;

// Why a robot does not walk a gait, for its log.
inline const char *gaitRefusal(GaitType gait) {
    if (!gaitFitsLegs(gait)) return "it was made for another robot's legs";
    if (!robotWalks(gait)) return "the sprint waits for a servo's stall current to be measured";
    return "the crab walks the classic gaits alone";
}
