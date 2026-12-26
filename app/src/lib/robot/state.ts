import { derived, readable, type Readable } from 'svelte/store'
import {
  AnimationStatus,
  GaitData,
  GoalState,
  GoalStatus,
  MappingStatus,
  ModeData,
  OtaState,
  OtaStatusData,
  PowerStatus,
  StanceData
} from '#lib/platform_shared/message.ts'
import { GaitType } from '#lib/gait.ts'
import { Stance, stanceFromWire } from '#lib/stance.ts'
import { MotionModes, modeFromWire } from '#lib/motion.ts'
import { GOAL_END_HOLD_MS, isGoalActive } from '#lib/stores/goal.ts'
import { dataBroker, type DataBroker } from '#lib/transport/databroker.ts'
import { describeFailure } from '#lib/transport/reply.ts'
import type { Watched } from '#lib/transport/topics.ts'
import { watch } from './watch'
import { robotData } from './data'

/**
 * The goal to show: a running one, and an ended one for GOAL_END_HOLD_MS after it ended. An ended goal in the snapshot
 * that a subscribe is answered with, before the ack, is history rather than an event, so it is not shown; nor is a
 * goal while the link is down.
 */
const shownGoal = (goal: Readable<Watched<GoalStatus>>): Readable<GoalStatus | null> =>
  readable<GoalStatus | null>(null, set => {
    let seen: GoalStatus | undefined
    let hold: ReturnType<typeof setTimeout> | undefined
    const stop = goal.subscribe(({ value, status, stale }) => {
      if (stale || value === undefined) {
        seen = undefined
        clearTimeout(hold)
        return set(null)
      }
      if (value === seen) return
      seen = value
      clearTimeout(hold)
      if (isGoalActive(value)) return set(value)
      if (value.state === GoalState.GOAL_IDLE || status !== 'live') return set(null)
      set(value)
      hold = setTimeout(() => set(null), GOAL_END_HOLD_MS)
    })
    return () => {
      clearTimeout(hold)
      stop()
    }
  })

/**
 * The update to show. The robot keeps a failed update's error, and a finished one's end, as its status until it
 * restarts, so an end in the snapshot a subscribe is answered with, before the ack, is an earlier update's and is not
 * shown, unless this update was seen under way: one that ended while the link was down ends in the reconnect's
 * snapshot. An update under way is shown.
 */
const shownOta = (ota: Readable<Watched<OtaStatusData>>): Readable<OtaStatusData | null> =>
  readable<OtaStatusData | null>(null, set => {
    let seen: OtaStatusData | undefined
    let underWay = false
    return ota.subscribe(({ value, status }) => {
      if (value === undefined || value === seen) return
      seen = value
      const ended = value.state === OtaState.OTA_ERROR || value.state === OtaState.OTA_FINISHED
      if (ended && status !== 'live' && !underWay) return
      underWay = value.state === OtaState.OTA_PROGRESS
      set(value)
    })
  })

/**
 * The robot's state topics the layout follows, as watches, and the stores the pages read from them. The mode keeps its
 * last value while the link is down; whether the handheld drives, the animation and the goal are cleared then.
 */
export const robotState = (broker: DataBroker) => {
  const modeState = watch(ModeData, broker)
  const gaitState = watch(GaitData, broker)
  const stanceState = watch(StanceData, broker)
  const goalState = watch(GoalStatus, broker)
  const animationState = watch(AnimationStatus, broker)
  const otaState = watch(OtaStatusData, broker)
  const powerState = watch(PowerStatus, broker)
  const mappingState = watch(MappingStatus, broker)
  return {
    modeState,
    gaitState,
    stanceState,
    goalState,
    animationState,
    powerState,
    mappingState,
    /** The robot's mode, DEACTIVATED until it reports one, and null for one this app does not know (UNKNOWN_MODE_HINT). */
    mode: derived(modeState, ({ value }): MotionModes | null =>
      value === undefined ? MotionModes.DEACTIVATED : (modeFromWire(value.mode) ?? null)
    ),
    /** Whether the ESP-NOW handheld drives the robot, which then drops this app's sticks and refuses its goals. */
    handheldDriving: derived(modeState, ({ value, stale }) => !stale && (value?.handheld ?? false)),
    gait: derived(gaitState, ({ value }): GaitType =>
      value === undefined ?
        GaitType.TRI_GATE
      : (Object.values(GaitType)[value.gait] ?? GaitType.TRI_GATE)
    ),
    /** The robot's stance, the default one, which it boots in, until it reports one. */
    stance: derived(stanceState, ({ value }): Stance =>
      value === undefined ? Stance.DEFAULT : (stanceFromWire(value.stance) ?? Stance.DEFAULT)
    ),
    goalStatus: shownGoal(goalState),
    otaStatus: shownOta(otaState),
    animationStatus: derived(animationState, ({ value, stale }) => (stale ? null : (value ?? null)))
  }
}

export const {
  modeState,
  gaitState,
  stanceState,
  goalState,
  animationState,
  powerState,
  mappingState,
  mode,
  handheldDriving,
  gait,
  stance,
  goalStatus,
  otaStatus,
  animationStatus
} = robotState(dataBroker)

robotData.register(() => dataBroker.resetStates())

/**
 * Says once, each time a watch fails, why: a firmware from before the snapshots never acks a subscribe, and every watch
 * would otherwise end in an error that nothing on the page shows. Returns the function that stops listening.
 */
export const reportFailure = (
  state: Readable<Watched<unknown>>,
  feature: string,
  report: (message: string) => void
) => {
  let failed = false
  return state.subscribe(({ status, failure }) => {
    if (status === 'error' && failure && !failed) report(describeFailure(failure, feature))
    failed = status === 'error'
  })
}
