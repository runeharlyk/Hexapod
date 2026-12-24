// followMap() over the real DataBroker and a fake robot that answers MapTilesGet as the firmware does
// (tests/fake-robot/room.ts): the copy must end up as the robot's map whatever changes or drops meanwhile.
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { FETCH_MS, followMap } from '#lib/mapping/map-feed.ts'
import { RoomMap, Shown } from '#lib/mapping/room-map.ts'
import { MappingStatus } from '#lib/platform_shared/message.ts'
import { watch } from '#lib/robot/watch.ts'
import { DataBroker } from '#lib/transport/databroker.ts'
import { FakeRoom } from '../fake-robot/room'
import { FakeRobot, fakeLink } from '../fake-robot/transport'

const settle = () => vi.advanceTimersByTimeAsync(0)

describe('followMap', () => {
  let robot: FakeRobot
  let room: FakeRoom
  let link: ReturnType<typeof fakeLink>
  let feed: ReturnType<typeof followMap>
  let map: RoomMap
  let failure: string | null

  const asked = () => robot.requests('mapTilesGet').map(({ mapTilesGet }) => mapTilesGet!)

  const boot = () => {
    robot = new FakeRobot()
    room = new FakeRoom(robot)
  }

  beforeEach(async () => {
    vi.useFakeTimers()
    boot()
    room.draw(Shown.FREE, -3, -3, 3, 3)
    link = fakeLink(() => robot)
    const broker = new DataBroker()
    broker.addTransport(link)
    feed = followMap(broker, watch(MappingStatus, broker), (now, why) => {
      map = now
      failure = why
    })
    await link.connect()
    await settle()
  })

  afterEach(() => {
    feed.stop()
    vi.useRealTimers()
  })

  it('fetches the whole map in as many replies as it takes', () => {
    expect(asked().map(({ since }) => since)).toEqual([0, 0, 0])
    expect(map.at({ x: -2.9, y: -2.9 })).toBe(Shown.FREE)
    expect(map.at({ x: 2.9, y: 2.9 })).toBe(Shown.FREE)
    expect(map.at({ x: 3.1, y: 0 })).toBe(Shown.UNSEEN)
  })

  it('fetches only what changed, and nothing for a version it has', async () => {
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    feed.heard(1)
    await settle()
    expect(asked()).toHaveLength(3)

    room.draw(Shown.OCCUPIED, 1, 1, 1.5, 1.5)
    feed.heard(2)
    await settle()
    expect(asked().at(-1)).toEqual({ since: 1, from: 0 })
    expect(asked()).toHaveLength(4)
    expect(map.at({ x: 1.2, y: 1.2 })).toBe(Shown.OCCUPIED)
  })

  it('fetches once for the many versions of a while, and then the newest', async () => {
    for (let version = 2; version < 12; version++) {
      room.draw(version % 2 ? Shown.OCCUPIED : Shown.FREE, 1, 1, 1.5, 1.5)
      feed.heard(version)
    }
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    expect(asked()).toHaveLength(4)
    expect(map.at({ x: 1.2, y: 1.2 })).toBe(Shown.OCCUPIED)
  })

  it('misses no change to a tile it already has while it fetches the rest', async () => {
    room.draw(Shown.FREE, -3, -3, 3, 3)
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    robot.respond('mapTilesGet', ({ mapTilesGet }) => {
      const reply = { mapTiles: room.tiles(mapTilesGet!.since, mapTilesGet!.from) }
      if (mapTilesGet!.since === 1 && mapTilesGet!.from === 0)
        room.draw(Shown.OCCUPIED, -2.9, -2.9, -2.5, -2.5)
      return reply
    })
    feed.heard(2)
    await settle()
    expect(map.at({ x: -2.7, y: -2.7 })).toBe(Shown.FREE)

    feed.heard(3)
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    expect(map.at({ x: -2.7, y: -2.7 })).toBe(Shown.OCCUPIED)
  })

  it('starts anew after a link that dropped, as the robot may have restarted', async () => {
    await link.disconnect()
    boot()
    room.draw(Shown.OCCUPIED, 0, 0, 0.5, 0.5)
    await link.connect()
    await settle()

    expect(asked()).toEqual([{ since: 0, from: 0 }])
    expect(map.at({ x: 0.2, y: 0.2 })).toBe(Shown.OCCUPIED)
    expect(map.at({ x: -2.9, y: -2.9 })).toBe(Shown.UNSEEN)
  })

  it('says why a fetch failed, and gets the change with the next', async () => {
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    room.draw(Shown.OCCUPIED, 1, 1, 1.5, 1.5)
    robot.refuse('mapTilesGet', 503, 'Busy')
    feed.heard(2)
    await settle()
    expect(failure).toBe('Busy')

    robot.respond('mapTilesGet', ({ mapTilesGet }) => ({
      mapTiles: room.tiles(mapTilesGet!.since, mapTilesGet!.from)
    }))
    feed.heard(2)
    await vi.advanceTimersByTimeAsync(FETCH_MS)
    expect(failure).toBeNull()
    expect(map.at({ x: 1.2, y: 1.2 })).toBe(Shown.OCCUPIED)
  })
})
