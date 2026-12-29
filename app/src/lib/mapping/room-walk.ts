import type { Readable } from 'svelte/store'
import {
  GroundSensorState,
  MapState,
  MappingCommand,
  RoomWalkEnd,
  RoomWalkState,
  type CorrelationResponse,
  type MappingStatus
} from '#lib/platform_shared/message.ts'
import { mappingState } from '#lib/robot/state.ts'
import { dataBroker } from '#lib/transport/databroker.ts'
import { ask, type RequestLink, type RequestPayload } from '#lib/transport/reply.ts'
import type { Watched } from '#lib/transport/topics.ts'
import type { Place } from './room-map'

/** Well inside the 2 s after which the robot stops for a client that fell silent (firmware/include/mapping/room_walk.h). */
export const WALK_HEARTBEAT_MS = 500

export const MAP_STATES: Record<MapState, string> = {
  [MapState.MAP_OFF]: 'The mapping is off.',
  [MapState.MAP_NO_SCANS]: 'Nothing comes from the lidar, or something covers it.',
  [MapState.MAP_PAUSED]:
    'The mapping waits until the robot stands or walks and has found its place on the map again.',
  [MapState.MAP_TRACKING]: 'The robot knows its place.',
  [MapState.MAP_LOST]: 'The robot does not know its place, and looks for it while it stands.',
  [MapState.MAP_UNSURE]:
    'The robot is unsure how far it has come: it sees only walls along its way. Steer it to within 3 m of a wall across the way, such as the end of a corridor.',
  [MapState.UNRECOGNIZED]: 'The mapping is in a state this app does not know.'
}

export const WALK_ENDS: Record<RoomWalkEnd, string> = {
  [RoomWalkEnd.ROOM_WALK_UNDER_WAY]: '',
  [RoomWalkEnd.ROOM_WALK_REACHED]: 'The robot reached the goal.',
  [RoomWalkEnd.ROOM_WALK_STOPPED]: 'Stopped from an app.',
  [RoomWalkEnd.ROOM_WALK_HANDHELD]: 'Stopped: the handheld controller moved.',
  [RoomWalkEnd.ROOM_WALK_STICK]: 'Stopped: a stick was moved in an app.',
  [RoomWalkEnd.ROOM_WALK_MODE]: 'Stopped: another mode was asked for.',
  [RoomWalkEnd.ROOM_WALK_GAIT]: 'Stopped: another gait or stance was asked for.',
  [RoomWalkEnd.ROOM_WALK_OTHER_GOAL]: 'Stopped: another move was asked for.',
  [RoomWalkEnd.ROOM_WALK_TILTED]: 'Stopped: the robot tilted too far.',
  [RoomWalkEnd.ROOM_WALK_SERVOS]:
    'Stopped: the servos were switched, or a servo board does not answer.',
  [RoomWalkEnd.ROOM_WALK_NO_SCAN]:
    'Stopped: the last scan of the lidar was too old, or showed nothing where the robot was to walk.',
  [RoomWalkEnd.ROOM_WALK_PLACE_LOST]: 'Stopped: the robot lost its place on the map, or doubts it.',
  [RoomWalkEnd.ROOM_WALK_PLACE_UNSURE]:
    'Stopped: the robot saw only walls along its way, and is unsure how far it has come.',
  [RoomWalkEnd.ROOM_WALK_LINK_LOST]: 'Stopped: the robot heard nothing from the app for 2 s.',
  [RoomWalkEnd.ROOM_WALK_GOAL_CLOSED]:
    'No walk: the goal is too near something, or was never seen free.',
  [RoomWalkEnd.ROOM_WALK_NO_WAY]: 'Stopped: no way leads to the goal.',
  [RoomWalkEnd.ROOM_WALK_TOO_MANY_WAYS]:
    'Stopped: one way after the other turned out not to lead to the goal.',
  [RoomWalkEnd.ROOM_WALK_REFUSED]: 'Stopped: the robot refused a move.',
  [RoomWalkEnd.ROOM_WALK_MAPPING_OFF]: 'Stopped: the mapping was switched off.',
  [RoomWalkEnd.ROOM_WALK_GROUND_UNSEEN]:
    'Stopped: the sensor that looks at the ground ahead fell silent.',
  [RoomWalkEnd.UNRECOGNIZED]: 'Stopped, for a reason this app does not know.'
}

const BLIND_TO_GROUND =
  'The robot does not see glass, nor what is lower than its lidar, nor a drop such as a stair, so stay near the switch.'

/** What a walk may run into or down, to be read before one starts. */
export const WALK_RISKS: Record<GroundSensorState, string> = {
  [GroundSensorState.GROUND_NO_SENSOR]: BLIND_TO_GROUND,
  [GroundSensorState.GROUND_SEEN]:
    'The robot sees low things and drops ahead of it, but not glass. When a walk starts, it takes everything within 30 cm of its middle for floor, unchecked: start none beside a stair or an edge. That it stops at every stair is tried in simulation only, so close off stairs, and stay near the switch.',
  [GroundSensorState.GROUND_UNSEEN]: `The sensor that looks at the ground ahead sees nothing now. ${BLIND_TO_GROUND}`,
  [GroundSensorState.UNRECOGNIZED]: BLIND_TO_GROUND
}

const UNDER_WAY: Partial<Record<RoomWalkState, string>> = {
  [RoomWalkState.ROOM_WALK_WAITING]: 'Looking for a way',
  [RoomWalkState.ROOM_WALK_TURNING]: 'Turning',
  [RoomWalkState.ROOM_WALK_WALKING]: 'Walking'
}

export const isWalking = (status: MappingStatus) => UNDER_WAY[status.walk] !== undefined

/** What became of the last goal, or null before the first. */
export const walkLine = (status: MappingStatus): string | null => {
  const doing = UNDER_WAY[status.walk]
  if (!doing) return status.walk === RoomWalkState.ROOM_WALK_IDLE ? null : WALK_ENDS[status.end]
  const others = status.newWays
  return `${doing}${others ? `, on way ${others + 1}` : ''}.`
}

export interface WalkLink extends RequestLink<RequestPayload, CorrelationResponse> {
  keepAlive(): void
}

/** The mapping's requests; each rejects as `ask` does. */
export const roomWalk = (
  link: WalkLink = dataBroker,
  state: Readable<Watched<MappingStatus>> = mappingState
) => {
  let stopHeartbeat = () => {}

  // For as long as this app's walk is under way, on whatever page the user is. A link that drops ends it: the robot
  // knows the next one as another client.
  const accompany = (walkId: number) => {
    stopHeartbeat()
    const timer = setInterval(() => link.keepAlive(), WALK_HEARTBEAT_MS)
    let unfollow = () => {}
    let over = false
    stopHeartbeat = () => {
      over = true
      clearInterval(timer)
      unfollow()
    }
    unfollow = state.subscribe(({ value, stale }) => {
      const ended =
        value && value.walkId >= walkId && !(value.walkId === walkId && isWalking(value))
      if (stale || ended) stopHeartbeat()
    })
    if (over) unfollow()
  }

  const control = (command: MappingCommand, feature: string) =>
    ask(link, { mappingControl: { command } }, feature)

  return {
    start: () => control(MappingCommand.MAPPING_START, 'starting the mapping'),
    stop: () => control(MappingCommand.MAPPING_STOP, 'stopping the mapping'),
    clear: () => control(MappingCommand.MAPPING_CLEAR, 'clearing the map'),
    goTo: async ({ x, y }: Place) => {
      const { mappingStatus } = await ask(link, { roomGoal: { x, y } }, 'a goal on the map')
      if (mappingStatus) accompany(mappingStatus.walkId)
    },
    halt: () => ask(link, { goalCancel: {} }, 'the stop')
  }
}
