// Declaration order is the wire contract: GaitData.gait carries the GaitEnum position from
// platform_shared/message.proto, which control.ts and robot/state.ts map by Object.values order.
// Append new gaits at the end and mirror them in the proto.
export enum GaitType {
  TRI_GATE = 'Tri Gate',
  BI_GATE = 'Bi Gate',
  WAVE = 'Wave',
  RIPPLE = 'Ripple',
  TUNED = 'Tuned',
  AUTO = 'Auto',
  WALK = 'Walk',
  RUN = 'Run',
  SPRINT = 'Sprint',
  STEADY_RUN = 'Steady run'
}

const MAIN_BOARD_GAITS = [GaitType.WALK, GaitType.RUN, GaitType.SPRINT, GaitType.STEADY_RUN]

/**
 * Whether a gait is one of the main board's robot, tuned for its legs on feet, a height and a step of its own
 * (firmware robot_gaits.h). Each robot refuses the other's gaits, so the gait it reports tells which robot it is.
 */
export const isMainBoardGait = (gait: GaitType) => MAIN_BOARD_GAITS.includes(gait)

/** Why a robot that walks the gait's neighbours refuses it, or undefined for a gait it takes. */
export const refusalReason = (gait: GaitType) =>
  gait === GaitType.SPRINT ?
    'its currents have not been measured, so only the measuring firmware takes it'
  : undefined

// TUNED replays a searched joint trajectory at a fixed stroke and the main board's gaits have their own, so the stride
// slider has no effect on them.
export const strideApplies = (gait: GaitType) => gait !== GaitType.TUNED && !isMainBoardGait(gait)

// TUNED takes its sticks as a velocity when they arrive, so the robot holds no heading on it (heading_hold.h).
export const headingHoldApplies = (gait: GaitType) => gait !== GaitType.TUNED
