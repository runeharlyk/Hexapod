import { type GaitType, isMainBoardGait } from '#lib/gait.ts'
import { MotionModes } from '#lib/motion.ts'

/**
 * The controls the controller page shows beside the mode buttons, which every mode shows:
 * - height: the body height;
 * - feetDistance: the feet distance;
 * - sticks: the two sticks and their keys, a body shift and tilt in STAND and the walk in the walking modes;
 * - stance: the stance choice, the feet the classic gaits stand and walk on;
 * - gait: the gait choice;
 * - walk: speed and the heading hold;
 * - step: step height, stride and the climb;
 * - joints: driving the servos by dragging the 3D model's joints, and the servo page;
 * - animation: playing and stopping the robot's animations.
 */
export interface ModeControls {
  height: boolean
  feetDistance: boolean
  sticks: boolean
  stance: boolean
  gait: boolean
  walk: boolean
  step: boolean
  joints: boolean
  animation: boolean
}

const NONE: ModeControls = {
  height: false,
  feetDistance: false,
  sticks: false,
  stance: false,
  gait: false,
  walk: false,
  step: false,
  joints: false,
  animation: false
}

const STANDING: ModeControls = {
  ...NONE,
  height: true,
  feetDistance: true,
  sticks: true,
  stance: true
}

// Each mode shows only what it reads. WALK_NN's policy rides at its own height, lift, stride and cadence, chooses its
// own gait and walks the stance it was trained on: it reads the sticks alone.
const CONTROLS: Record<MotionModes, ModeControls> = {
  [MotionModes.DEACTIVATED]: NONE,
  [MotionModes.IDLE]: { ...NONE, joints: true },
  [MotionModes.STAND]: STANDING,
  [MotionModes.WALK]: { ...STANDING, gait: true, walk: true, step: true },
  [MotionModes.WALK_NN]: { ...NONE, sticks: true },
  [MotionModes.ANIMATE]: { ...NONE, animation: true }
}

// The main board's robot stands on one stance, and each of its gaits walks on feet, a height and a step of its own.
const ofMainBoard = (mode: MotionModes): Partial<ModeControls> =>
  mode === MotionModes.WALK ?
    { stance: false, height: false, feetDistance: false, step: false }
  : { stance: false }

/** A mode this app does not know (null) shows nothing beside the mode buttons, since what it reads is unknown. */
export const controlsFor = (mode: MotionModes | null, gait: GaitType): ModeControls => {
  if (!mode) return NONE
  return isMainBoardGait(gait) ? { ...CONTROLS[mode], ...ofMainBoard(mode) } : CONTROLS[mode]
}
