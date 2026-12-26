import { GaitType, refusalReason } from '#lib/gait.ts'
import { Stance, stanceToWire } from '#lib/stance.ts'
import { MotionModes, UNKNOWN_MODE_HINT, modeToWire } from '#lib/motion.ts'
import { mode as modeStore } from '#lib/robot/state.ts'
import { MAIN_BOARD, robotDesign } from '#lib/robot-design.ts'
import { dataBroker } from '#lib/transport/databroker.ts'
import { ask, describeFailure } from '#lib/transport/reply.ts'
import { notifications } from '#lib/components/toasts/notifications.ts'
import { get } from 'svelte/store'
import { throttler } from '#lib/utilities/index.ts'
import type { ParamId, LegTarget } from '#lib/platform_shared/animation.ts'
import type { Pose } from '#lib/animation/model.ts'
import {
  AnimationPlay,
  AnimationStop,
  ModeData,
  GaitData,
  PoseData,
  StanceData,
  type MessageFns
} from '#lib/platform_shared/message.ts'

// An action that moves the robot fails at once while no link is up, and says so, rather than wait for a link and move a
// robot whose state may have changed meanwhile (transport/request-kinds.ts).
const act = <T>(fns: MessageFns<T>, data: T, failed: string) => {
  const sent = dataBroker.emit(fns, data)
  if (!sent) notifications.error(`${failed}: ${describeFailure({ kind: 'disconnected' }, '')}`)
  return sent
}

// The mode, the gait and the stance shown are the robot's, from its pushes, never the request's: a mode, gait or stance
// it refuses is answered with the one in force.
export const requestMode = (nextMode: MotionModes) => {
  // The robot reads the mode alone; whether the handheld drives is its own to report.
  const mode = { mode: modeToWire(nextMode), handheld: false }
  act(ModeData, mode, 'Mode not changed')
}

export const requestGait = (nextGait: GaitType) => {
  const gait = Object.values(GaitType).indexOf(nextGait)
  const reason = refusalReason(nextGait)
  if (!act(GaitData, { gait }, 'Gait not changed') || !reason) return
  const answered = dataBroker.on(GaitData, inForce => {
    answered()
    if (inForce.gait !== gait) notifications.error(`${nextGait} refused: ${reason}`)
  })
}

export const requestStance = (nextStance: Stance) => {
  act(StanceData, { stance: stanceToWire(nextStance) }, 'Stance not changed')
}

export const playAnimation = (name: string, values: Map<ParamId, number>) => {
  const play = { name, params: [...values].map(([id, value]) => ({ id, value })) }
  if (act(AnimationPlay, play, `${name} not played`) && get(robotDesign) === MAIN_BOARD)
    void sayWhyRefused(play)
}

// The new robot refuses a play that its validation refuses, with the same parameters on the same stance, and does not
// answer the play itself. A validation that gets no answer says nothing of the play.
const sayWhyRefused = (play: AnimationPlay) =>
  ask(dataBroker, { animationValidate: play }, `the validation of ${play.name}`, {
    accept: [422]
  }).then(
    ({ animationReport: report }) => {
      if (report && !report.ok) notifications.error(`${play.name} not played: ${report.error}`)
    },
    error => console.warn(error)
  )

export const stopAnimation = () => dataBroker.emit(AnimationStop, {})

// The robot ignores a play from DEACTIVATED or IDLE. The mode shown may be a stale one kept from a link that dropped, so
// this is a warning and the play is still sent.
export const inactiveModeWarning = (): string | null => {
  const current = get(modeStore)
  if (current === null) return UNKNOWN_MODE_HINT
  return current === MotionModes.DEACTIVATED || current === MotionModes.IDLE ?
      `Robot is ${current.toUpperCase()}; pick STAND on the controller page`
    : null
}

const POSE_INTERVAL_MS = 50

export class PoseSender {
  private readonly limiter = new throttler()
  private last: PoseData | undefined

  send(pose: Pose) {
    const [roll, pitch, yaw, x, y, z] = pose.body
    const legs = pose.legs.map((leg): LegTarget =>
      leg.joints ?
        { joints: { coxa: leg.v[0], femur: leg.v[1], tibia: leg.v[2] } }
      : { foot: { x: leg.v[0], y: leg.v[1], z: leg.v[2] } }
    )
    this.last = { body: { roll, pitch, yaw, x, y, z }, legs }
    this.emitLast()
  }

  // The robot drops a pose that arrives before it is in ANIMATE or while a play runs, and nothing
  // follows until the pose changes; this sends the last one again.
  resend() {
    this.emitLast()
  }

  private emitLast() {
    const data = this.last
    if (!data) return
    this.limiter.throttle(() => dataBroker.emitVolatile(PoseData, data), POSE_INTERVAL_MS)
  }

  cancel() {
    this.limiter.cancel()
  }
}
