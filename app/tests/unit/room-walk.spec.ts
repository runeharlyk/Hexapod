// The walk to a goal over the real DataBroker and the fake robot's room. The robot stops for an app it has not heard for
// 2 s, so what counts here is what the app sends while its walk is under way, and that it sends nothing more after.
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { roomWalk, WALK_ENDS, walkLine } from '#lib/mapping/room-walk.ts'
import {
  MappingCommand,
  MappingStatus,
  ModeData,
  ModesEnum,
  RoomWalkEnd,
  RoomWalkState
} from '#lib/platform_shared/message.ts'
import { watch } from '#lib/robot/watch.ts'
import { DataBroker } from '#lib/transport/databroker.ts'
import { FakeRoom } from '../fake-robot/room'
import { FakeRobot, fakeLink } from '../fake-robot/transport'

const LINK_SILENCE_MS = 2000

describe('a walk to a goal', () => {
  let robot: FakeRobot
  let room: FakeRoom
  let link: ReturnType<typeof fakeLink>
  let walk: ReturnType<typeof roomWalk>

  // The longest the robot heard nothing within `ms`, in steps of 100 ms.
  const longestSilence = async (ms: number) => {
    let [silent, longest, heard] = [0, 0, robot.received.length]
    for (let t = 0; t < ms; t += 100) {
      await vi.advanceTimersByTimeAsync(100)
      silent = robot.received.length > heard ? 0 : silent + 100
      heard = robot.received.length
      longest = Math.max(longest, silent)
    }
    return longest
  }

  beforeEach(async () => {
    vi.useFakeTimers()
    robot = new FakeRobot()
    robot.set(ModeData, { mode: ModesEnum.STAND, handheld: false })
    room = new FakeRoom(robot)
    link = fakeLink(robot)
    const broker = new DataBroker()
    broker.addTransport(link)
    walk = roomWalk(broker, watch(MappingStatus, broker))
    await link.connect()
    await walk.start()
  })

  afterEach(() => vi.useRealTimers())

  it('lets the robot hear the app well within its limit until the walk ends', async () => {
    await walk.goTo({ x: 1, y: 0.5 })
    room.walk([0, 0, 100, 50])
    expect(await longestSilence(10_000)).toBeLessThan(LINK_SILENCE_MS / 2)

    room.end(RoomWalkEnd.ROOM_WALK_REACHED)
    expect(await longestSilence(10_000)).toBeGreaterThan(LINK_SILENCE_MS)
  })

  it('sends nothing more after a refused goal', async () => {
    await walk.stop()
    await expect(walk.goTo({ x: 1, y: 0.5 })).rejects.toThrow(
      'The robot does not know its place on a map'
    )
    expect(await longestSilence(10_000)).toBeGreaterThan(LINK_SILENCE_MS)
  })

  it('does not take up a walk again after a link that dropped', async () => {
    await walk.goTo({ x: 1, y: 0.5 })
    await link.disconnect()
    await link.connect()
    expect(await longestSilence(10_000)).toBeGreaterThan(LINK_SILENCE_MS)
  })

  it('leaves another app its walk', async () => {
    await walk.goTo({ x: 1, y: 0.5 })
    room.end(RoomWalkEnd.ROOM_WALK_STOPPED)
    robot.set(MappingStatus, {
      ...room.status,
      walk: RoomWalkState.ROOM_WALK_WALKING,
      end: RoomWalkEnd.ROOM_WALK_UNDER_WAY,
      walkId: 2
    })
    expect(await longestSilence(10_000)).toBeGreaterThan(LINK_SILENCE_MS)
  })

  it('stops the robot with the cancel that every goal takes', async () => {
    await walk.goTo({ x: 1, y: 0.5 })
    await walk.halt()
    expect(room.status).toMatchObject({
      walk: RoomWalkState.ROOM_WALK_ENDED,
      end: RoomWalkEnd.ROOM_WALK_STOPPED
    })
  })

  it('starts nothing but by a goal', async () => {
    await walk.stop()
    await walk.start()
    await walk.clear()
    expect(robot.requests('roomGoal')).toHaveLength(0)
    expect(robot.requests('mappingControl').map(r => r.mappingControl!.command)).toEqual([
      MappingCommand.MAPPING_START,
      MappingCommand.MAPPING_STOP,
      MappingCommand.MAPPING_START,
      MappingCommand.MAPPING_CLEAR
    ])
  })
})

describe('walkLine', () => {
  it('gives a reason for every way a walk can end', () => {
    const ends = Object.values(RoomWalkEnd).filter(end => typeof end === 'number' && end !== 0)
    const lines = ends.map(end =>
      walkLine(
        MappingStatus.create({ walk: RoomWalkState.ROOM_WALK_ENDED, end: end as RoomWalkEnd })
      )
    )
    expect(lines.every(line => line)).toBe(true)
    expect(new Set(lines).size).toBe(ends.length)
    expect(WALK_ENDS[RoomWalkEnd.ROOM_WALK_LINK_LOST]).toContain('2 s')
  })

  it('counts the ways tried', () => {
    const walking = { walk: RoomWalkState.ROOM_WALK_WALKING }
    expect(walkLine(MappingStatus.create(walking))).toBe('Walking.')
    expect(walkLine(MappingStatus.create({ ...walking, newWays: 2 }))).toBe('Walking, on way 3.')
    expect(walkLine(MappingStatus.create())).toBeNull()
  })
})
