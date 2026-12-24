import { StanceEnum } from '#lib/platform_shared/message.ts'
import { GaitType, isMainBoardGait } from '#lib/gait.ts'
import { MotionModes } from '#lib/motion.ts'

/**
 * The feet the classic gaits stand and walk on (platform_shared/message.proto StanceEnum): DEFAULT splays the legs about
 * the body, CRAB points every leg straight out to its side, to walk sideways.
 */
export enum Stance {
  DEFAULT = 'default',
  CRAB = 'crab'
}

const WIRE: Record<Stance, StanceEnum> = {
  [Stance.DEFAULT]: StanceEnum.STANCE_DEFAULT,
  [Stance.CRAB]: StanceEnum.STANCE_CRAB
}

/** The value a stance is sent and reported as. */
export const stanceToWire = (stance: Stance): StanceEnum => WIRE[stance]

/** The stance a reported value is, or undefined for one this app knows no stance for. */
export const stanceFromWire = (value: number): Stance | undefined =>
  Object.values(Stance).find(stance => WIRE[stance] === value)

// AUTO and TUNED walk the default stance alone (firmware message_types.h defaultStanceOnly), and WALK_NN's policy was
// trained on it: the robot refuses each of them in the crab.
const DEFAULT_STANCE_GAITS = [GaitType.AUTO, GaitType.TUNED]
const DEFAULT_STANCE_MODES = [MotionModes.WALK_NN]

/**
 * The gaits the gait selector offers a robot that reports `current` in a stance: those that robot walks it with. The
 * sprint is among them, though only the build that measures its currents takes it (firmware robot_gaits.h).
 */
export const gaitsOffered = (stance: Stance, current: GaitType): GaitType[] =>
  Object.values(GaitType).filter(
    gait =>
      isMainBoardGait(gait) === isMainBoardGait(current) &&
      (stance === Stance.DEFAULT || !DEFAULT_STANCE_GAITS.includes(gait))
  )

/**
 * Whether a walk climbs when asked: the classic gaits do in the default stance, in the climb's own posture (firmware
 * gait_climb.h); TUNED, the main board's gaits and the crab walk their own posture instead.
 */
export const climbApplies = (gait: GaitType, stance: Stance | null) =>
  gait !== GaitType.TUNED && !isMainBoardGait(gait) && stance === Stance.DEFAULT

/**
 * The modes the mode selector offers a robot that reports `gait` in a stance: those it takes there. WALK_NN's policy was
 * trained on the first robot's legs.
 */
export const modesOffered = (stance: Stance, gait: GaitType): MotionModes[] =>
  Object.values(MotionModes).filter(
    mode =>
      (stance === Stance.DEFAULT && !isMainBoardGait(gait)) || !DEFAULT_STANCE_MODES.includes(mode)
  )
