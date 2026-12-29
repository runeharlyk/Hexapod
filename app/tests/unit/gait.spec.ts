import { GaitEnum } from '#lib/platform_shared/message.ts'
import { describe, expect, it } from 'vitest'
import {
  GaitType,
  headingHoldApplies,
  isMainBoardGait,
  refusalReason,
  strideApplies
} from '../../src/lib/gait'

describe('stride slider', () => {
  it("is off for TUNED and the main board's gaits, whose stroke the slider does not pick", () => {
    const off = Object.values(GaitType).filter(gait => !strideApplies(gait))
    expect(off).toEqual([
      GaitType.TUNED,
      GaitType.WALK,
      GaitType.RUN,
      GaitType.SPRINT,
      GaitType.STEADY_RUN
    ])
  })
})

describe('the gaits on the wire', () => {
  it("are sent and read by position, which is the proto's value", () => {
    const names = ['TRI_GATE', 'BI_GATE', 'WAVE', 'RIPPLE', 'TUNED', 'AUTO'] as const
    const mainBoard = ['WALK', 'RUN', 'SPRINT', 'STEADY_RUN'] as const
    const wire = Object.values(GaitType)
    for (const name of names) expect(wire.indexOf(GaitType[name])).toBe(GaitEnum[name])
    for (const name of mainBoard)
      expect(wire.indexOf(GaitType[name])).toBe(GaitEnum[`GAIT_${name}`])
    expect(wire).toHaveLength(names.length + mainBoard.length)
    expect(wire.filter(isMainBoardGait)).toEqual(mainBoard.map(name => GaitType[name]))
  })
})

describe('a gait refused for now', () => {
  it('is the sprint alone', () =>
    expect(Object.values(GaitType).filter(refusalReason)).toEqual([GaitType.SPRINT]))
})

describe('the heading hold', () => {
  it('is off for TUNED alone', () =>
    expect(Object.values(GaitType).filter(gait => !headingHoldApplies(gait))).toEqual([
      GaitType.TUNED
    ]))
})
