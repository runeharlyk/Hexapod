import { derived, writable, type Readable } from 'svelte/store'
import { MotionModes, urdfJointOrder } from '#lib/motion.ts'
import { JointAngleData } from '#lib/platform_shared/message.ts'
import { mode } from '#lib/robot/state.ts'
import { drivesSimulation } from '#lib/stores/drive.ts'
import type { RobotDesign } from '#lib/robot-design.ts'
import { isLinked } from '#lib/stores/link.ts'
import { dataBroker } from '#lib/transport/databroker.ts'

const URDF_SERVOS = urdfJointOrder(Array.from({ length: 18 }, (_, servo) => servo))

/** The firmware servo whose angle the 3D view draws on the URDF model's joint `index`: urdfJointOrder's inverse. */
export const servoOfUrdfJoint = (index: number) => URDF_SERVOS[index]

/** The URDF joint `index` at `radians`, held within the travel of the servo it drives, as the firmware holds it. */
export const withinTravel = (travel: RobotDesign['travel'], index: number, radians: number) => {
  const servo = servoOfUrdfJoint(index)
  const [from, to] = travel[Math.floor(servo / 3)][servo % 3]
  return Math.min((to * Math.PI) / 180, Math.max((from * Math.PI) / 180, radians))
}

/** Whether moving between two poses of 18 joint angles in degrees, in the firmware's order, keeps the legs apart. */
export type KeepsLegsApart = (fromDeg: readonly number[], toDeg: readonly number[]) => boolean

/**
 * The pose, in degrees in the firmware's order, that dragging the URDF joint `index` to `radians` makes of `drawnDeg`,
 * the joint held within its travel; null when the move does not keep the legs apart as the robot judges a dragged joint
 * (VirtualRobot.keepsLegsApart: into the firmware's clearance, or closer from within it), which the robot refuses too,
 * so the model keeps the joint where it is and nothing is sent.
 */
export const draggedPose = (
  travel: RobotDesign['travel'],
  drawnDeg: readonly number[],
  index: number,
  radians: number,
  keepsLegsApart: KeepsLegsApart
): number[] | null => {
  const pose = [...drawnDeg]
  pose[servoOfUrdfJoint(index)] = (withinTravel(travel, index, radians) * 180) / Math.PI
  return keepsLegsApart(drawnDeg, pose) ? pose : null
}

/**
 * Whether dragging a 3D view's joints drives the robot's servos: from the controller page's view alone, in IDLE, over
 * a link, and not while the controls drive the simulation view's robot. Every other 3D view poses the drawn model only.
 */
export const drivesJoints = ({
  controllerView,
  mode,
  linked,
  simulation
}: {
  controllerView: boolean
  mode: MotionModes | null
  linked: boolean
  simulation: boolean
}) => controllerView && mode === MotionModes.IDLE && linked && !simulation

/** Whether the controller page drives the robot's joints now, which its badge shows and its 3D views follow. */
export const drivingJoints: Readable<boolean> = derived(
  [mode, isLinked, drivesSimulation],
  ([current, linked, simulation]) =>
    drivesJoints({ controllerView: true, mode: current, linked, simulation })
)

/**
 * The servos the robot reports limp (limpOf), as the controller page's 3D view last heard them: a drag of one starts from
 * the angle the model draws, since the robot knows none.
 */
export const limpServos = writable(0)

/**
 * A joint as the robot takes it: the newest angle of each servo goes out, and while a write is under way only that
 * waits (DataBroker.emitVolatile), so a drag sends no backlog and its last angle always arrives while the link is up.
 */
const sendJoint = (joint: JointAngleData) =>
  dataBroker.emitVolatile(JointAngleData, joint, joint.servo)

/** Sends the joints a 3D view's drag moves, for as long as `driving` holds and no longer. */
export class JointDrive {
  private driving = false
  private readonly unsubscribe: () => void

  constructor(
    driving: Readable<boolean>,
    private readonly send: (joint: JointAngleData) => boolean = sendJoint
  ) {
    this.unsubscribe = driving.subscribe(value => (this.driving = value))
  }

  /** The URDF joint `index` dragged to `radians`; false, and nothing sent, while not driving. */
  drag(index: number, radians: number): boolean {
    if (!this.driving) return false
    return this.send({ servo: servoOfUrdfJoint(index), degrees: (radians * 180) / Math.PI })
  }

  dispose() {
    this.unsubscribe()
    this.driving = false
  }
}
