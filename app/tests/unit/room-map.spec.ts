import { describe, expect, it } from 'vitest'
import { RoomMap, Shown } from '#lib/mapping/room-map.ts'

// A tile as platform_shared/message.proto lays it out: 20 x 20 cells of 5 cm, 2 bits each from the lowest, rows from the
// lowest y; the map is 20 x 20 tiles with its origin in the middle.
const tile = (index: number, cells: Record<number, Shown>) => {
  const bytes = new Uint8Array(100)
  for (const [cell, shown] of Object.entries(cells))
    bytes[Math.floor(Number(cell) / 4)] |= shown << ((Number(cell) % 4) * 2)
  return { index, cells: bytes }
}

// The tile whose lowest corner is the map's origin.
const MIDDLE = 10 * 20 + 10

describe('RoomMap', () => {
  it('puts a tile, and each of its cells, where the robot drew them', () => {
    const map = new RoomMap()
    map.take(tile(MIDDLE, { 0: Shown.OCCUPIED, 1: Shown.FREE, 20: Shown.LOW }))

    expect(map.at({ x: 0.01, y: 0.01 })).toBe(Shown.OCCUPIED)
    expect(map.at({ x: 0.06, y: 0.01 })).toBe(Shown.FREE)
    expect(map.at({ x: 0.01, y: 0.06 })).toBe(Shown.LOW)
    expect(map.at({ x: -0.01, y: 0.01 })).toBe(Shown.UNSEEN)
  })

  it('counts tiles as cells, along x first', () => {
    const map = new RoomMap()
    map.take(tile(MIDDLE + 1, { 0: Shown.FREE }))
    map.take(tile(MIDDLE - 20, { 0: Shown.OCCUPIED }))

    expect(map.at({ x: 1.01, y: 0.01 })).toBe(Shown.FREE)
    expect(map.at({ x: 0.01, y: -0.99 })).toBe(Shown.OCCUPIED)
  })

  it('replaces a tile it had, unseen cells included', () => {
    const map = new RoomMap()
    map.take(tile(MIDDLE, { 5: Shown.OCCUPIED }))
    map.take(tile(MIDDLE, {}))
    expect(map.seen()).toBeNull()
  })

  it('tells the rectangle seen', () => {
    const map = new RoomMap()
    expect(map.seen()).toBeNull()
    map.take(tile(MIDDLE, { 0: Shown.FREE }))
    map.take(tile(MIDDLE + 21, { 399: Shown.OCCUPIED }))

    const seen = map.seen()!
    expect(seen.left).toBeCloseTo(0)
    expect(seen.bottom).toBeCloseTo(0)
    expect(seen.right).toBeCloseTo(2)
    expect(seen.top).toBeCloseTo(2)
  })

  it('knows nothing beyond its edges', () => {
    const map = new RoomMap()
    map.cells.fill(Shown.FREE)
    expect(map.at({ x: 9.99, y: -9.99 })).toBe(Shown.FREE)
    expect(map.at({ x: 10.01, y: 0 })).toBe(Shown.UNSEEN)
  })
})
