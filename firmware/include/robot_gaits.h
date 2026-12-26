#pragma once

#include <feature_flags.h>
#include <leg_design.h>
#include <message_types.h>

// Which gaits a robot walks. Each gait's tables and postures were made for one robot's legs and mean nothing to the
// other's, so whoever takes a gait from outside the motion asks here first (MotionInbox::gaitOffered).

// The sprint may draw more than the main board's supply gives, so only the build that measures it offers it
// (`pio run -e main-board-measure`), and the simulation.
#ifndef OFFER_SPRINT
#if CURRENT_LOG
#define OFFER_SPRINT 1
#else
#define OFFER_SPRINT 0
#endif
#endif

constexpr GaitType STARTING_GAIT = NEW_LEGS ? GaitType::WALK : GaitType::TRI_GATE;

constexpr bool gaitFitsLegs(GaitType gait) {
    if (gait < GaitType::TRI_GATE || gait > GaitType::SPRINT) return false;
    return (gait >= GaitType::WALK) == NEW_LEGS;
}

constexpr bool robotWalks(GaitType gait) { return gaitFitsLegs(gait) && (gait != GaitType::SPRINT || OFFER_SPRINT); }

// The new robot walks its goals in WALK alone, which its odometry measures well; the run and the sprint slip and leave
// the floor. On the first robot the classic gaits and AUTO walk them, by their speed envelopes.
constexpr bool walksGoals(GaitType gait) { return robotWalks(gait) && (!NEW_LEGS || gait == GaitType::WALK); }

// WALK_NN's policy was trained on the first robot's legs.
constexpr bool WALKS_POLICY = FT_ENABLED(USE_POLICY) && !NEW_LEGS;

// Why a robot does not walk a gait, for its log.
inline const char *gaitRefusal(GaitType gait) {
    if (!gaitFitsLegs(gait)) return "it was made for another robot's legs";
    if (!robotWalks(gait)) return "the sprint waits for its currents to be measured";
    return "the crab walks the classic gaits alone";
}
