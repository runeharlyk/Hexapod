// The firmware's Hexapod compiled to WebAssembly (firmware/host/virtual_robot.h, built by
// scripts/build_virtual_robot.js): the robot's own motion code, run on the simulation's clock.

import type { ParamId } from '#lib/platform_shared/animation.ts'
import { AnimationPlay, AnimationStatus } from '#lib/platform_shared/message.ts'

/** One pass of the firmware's control loop. */
export const TICK_SECONDS = 0.005

/** firmware/include/imu_frame.h: the MPU6050 DMP's roll, pitch and yaw against the body frame. */
export const DMP_ANGLE_SIGNS = [1, -1, -1] as const

/** The IMU as Peripherals reports it: roll, pitch and yaw in radians, gravity up and rates in the body frame. */
export interface SimImu {
  rpyRad: [number, number, number]
  gravityUp: [number, number, number]
  gyroRad: [number, number, number]
}

/**
 * The fields of a ControllerInputData message, in CommandMsg order: lx, ly, rx, ry, h, s, s1, fd, stride, whether a
 * classic walk holds its heading, and whether it climbs.
 */
export type Command = [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  boolean,
  boolean
]

export interface VirtualRobot {
  setMode(mode: number): void
  /** A gait by its GaitEnum value; false when the robot refuses it, as AUTO and TUNED in the crab. */
  setGait(gait: number): boolean
  /** The gait the robot reports, by its GaitEnum value: the last one it took. */
  gait(): number
  /** A stance by its StanceEnum value, which the robot takes on its next tick, or refuses. */
  setStance(stance: number): void
  /** The stance in force, by its StanceEnum value. */
  stance(): number
  playAnimation(name: string, values: ReadonlyMap<ParamId, number>): void
  stopAnimation(): void
  animationStatus(): AnimationStatus
  command(command: Command): void
  setImu(imu: SimImu): void
  tick(): void
  /** Whether the servos are driven: the boards are awake and a pose has been sent since boot. */
  servosDriven(): boolean
  /** The joint angles the servos are driven to in degrees, coxa, femur and tibia per leg in leg order. */
  servoAngles(): Float32Array
  /** The joint angles of the firmware's stand, for spawning; leaves the robot as new. */
  standPose(): Float32Array
  /**
   * Whether moving the legs from one pose to another, joint angles in degrees with coxa, femur and tibia per leg in leg
   * order, keeps them apart as the robot judges a dragged joint (leg_clearance.h keepsLegsApart): the pose moved to keeps
   * the firmware's clearance, or, from a pose already within it, brings no pair closer.
   */
  keepsLegsApart(fromDeg: readonly number[], toDeg: readonly number[]): boolean
}

const STAND = 3

export async function loadVirtualRobot(): Promise<VirtualRobot> {
  const { default: create } = await import('./virtual-robot/virtual_robot.mjs')
  const m = await create()
  m._reset()
  const servoAngles = () => m.HEAPF32.slice(m._servoAngles() / 4, m._servoAngles() / 4 + 18)
  return {
    setMode: mode => m._setMode(mode),
    setGait: gait => m._setGait(gait) !== 0,
    gait: () => m._gait(),
    setStance: stance => m._setStance(stance),
    stance: () => m._stance(),
    playAnimation: (name, values) => {
      const bytes = AnimationPlay.encode({
        name,
        params: [...values].map(([id, value]) => ({ id, value }))
      }).finish()
      const pointer = m._animationBuffer(bytes.length)
      m.HEAPU8.set(bytes, pointer)
      if (!m._playAnimation(bytes.length))
        throw new Error('The simulation could not start the animation')
    },
    stopAnimation: () => m._stopAnimation(),
    animationStatus: () => {
      const size = m._animationStatus()
      const pointer = m._animationBuffer(0)
      return AnimationStatus.decode(m.HEAPU8.subarray(pointer, pointer + size))
    },
    command: ([lx, ly, rx, ry, h, s, s1, fd, stride, holdHeading, climb]) =>
      m._command(lx, ly, rx, ry, h, s, s1, fd, stride, holdHeading ? 1 : 0, climb ? 1 : 0),
    setImu: ({ rpyRad, gravityUp, gyroRad }) => m._setImu(...rpyRad, ...gravityUp, ...gyroRad),
    tick: () => m._tick(),
    servosDriven: () => m._servosDriven() !== 0,
    servoAngles,
    standPose: () => {
      m._reset()
      m._setMode(STAND)
      m._tick()
      const pose = servoAngles()
      m._reset()
      return pose
    },
    keepsLegsApart: (fromDeg, toDeg) => {
      m.HEAPF32.set(fromDeg, m._clearanceAngles() / 4)
      m.HEAPF32.set(toDeg, m._clearanceAngles() / 4 + 18)
      return m._dragKeepsLegsApart() !== 0
    }
  }
}
