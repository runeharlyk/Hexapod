import { derived, type Readable } from 'svelte/store'
import type { HexapodConfig } from '#lib/kinematic.ts'
import { config } from '#lib/components/config.ts'
import { MM_PER_UNIT } from '#lib/animation/handles.ts'
import { currentFeatureFlags } from '#lib/stores/featureFlags.ts'

/** A joint's travel in degrees, from and to. */
export type Travel = readonly [number, number]

/** What the app needs to draw a robot and to hold a dragged joint as the robot does. */
export interface RobotDesign {
  /** The board its firmware is built for (Board::target in firmware/include/board.h). */
  name: string
  /** Under static/. Its joints are in urdfJointOrder, and its body is placed in it as in model.xacro (model-frame.ts). */
  model: string
  /** Scene units (stanceToScene) in one unit of the model. */
  modelScale: number
  /** From how near the 3D view looks, in scene units, so that the whole robot is in it. */
  nearestView: number
  legs: HexapodConfig
  /** Coxa, femur and tibia of each leg. */
  travel: readonly (readonly [Travel, Travel, Travel])[]
  /** What the end of a leg stands off the floor, in mm: the radius of its foot. */
  footRadius: number
  /**
   * Whether its firmware holds the servo page's pulses to every joint's travel and refuses any centre outside the
   * servo's safe pulses (ServoController::heldPulse, Servo_isValid), or a coxa's alone.
   */
  holdsEveryServo: boolean
  /**
   * The stand's joint angles in degrees, for a robot whose firmware the app has no build of
   * (simulation/virtual-robot.ts): the view then draws it still until it reports its angles.
   */
  stand?: readonly number[]
}

/**
 * Each leg's joint travel in degrees, coxa, femur and tibia per leg: a copy of the firmware's kinematics.h
 * JOINT_LIMIT_DEG, which tests/unit/joint-drive.spec.ts keeps equal to it. A corner coxa turns 90 degrees, its servo's
 * travel, a middle coxa 45, short of its servo connections meeting the body; the robot holds each coxa within its own
 * calibration's safe pulses as well. The URDF model's limits are this travel or wider, which the test checks for every
 * joint; the femur's reaches down to -152.8.
 */
export const JOINT_LIMIT_DEG = [
  [90, 90, 149],
  [45, 90, 149],
  [90, 90, 149],
  [90, 90, 149],
  [45, 90, 149],
  [90, 90, 149]
] as const

const eitherWay = (limit: number): Travel => [-limit, limit]
const sixLegs = <T>(leg: T): T[] => Array.from({ length: 6 }, () => leg)

export const FIRST_ROBOT: RobotDesign = {
  name: 'esp32-wroom-camera',
  model: 'model.xacro',
  modelScale: 10,
  nearestView: 20,
  legs: config,
  travel: JOINT_LIMIT_DEG.map(([coxa, femur, tibia]) => [
    eitherWay(coxa),
    eitherWay(femur),
    eitherWay(tibia)
  ]),
  footRadius: 0,
  holdsEveryServo: false
}

// The figures are firmware/include/leg_design.h's, which tests/unit/robot-design.spec.ts keeps equal; the model comes
// from scripts/take_robot_model.py.
export const MAIN_BOARD: RobotDesign = {
  name: 'main-board',
  model: 'main-board/model.urdf',
  modelScale: 1000 / MM_PER_UNIT,
  nearestView: 27,
  legs: {
    legMountX: [60, 80, 60, -60, -80, -60],
    legMountY: [115, 0, -115, 115, 0, -115],
    legMountAngle: [35, 0, -35, -215, -180, -145],
    legRootToJoint1: 0,
    legJoint1ToJoint2: 36,
    legJoint2ToJoint3: 85,
    legJoint3ToTip: 95
  },
  travel: (
    [
      [-30, 35],
      [-30, 30],
      [-35, 30],
      [-35, 30],
      [-30, 30],
      [-30, 35]
    ] as const
  ).map(coxa => [coxa, [-80, 90], [-155, 20]] as const),
  footRadius: 8,
  holdsEveryServo: true,
  stand: sixLegs([0, 25, -115]).flat()
}

/** The design of the robot last linked, by the board its firmware was built for; the first robot's until it is known. */
export const robotDesign: Readable<RobotDesign> = derived(currentFeatureFlags, flags =>
  flags.firmware_built_target === MAIN_BOARD.name ? MAIN_BOARD : FIRST_ROBOT
)
