// The stance as the app sends and shows it (src/lib/stance.ts), and what the selectors offer in each stance: the robot
// refuses AUTO, TUNED and WALK_NN in the crab (firmware test_stance), so the app does not offer them there.
import { describe, expect, it } from 'vitest'
import { StanceEnum } from '#lib/platform_shared/message.ts'
import { GaitType } from '#lib/gait.ts'
import { MotionModes } from '#lib/motion.ts'
import {
  Stance,
  climbApplies,
  gaitsOffered,
  modesOffered,
  stanceFromWire,
  stanceToWire
} from '#lib/stance.ts'

describe('the stance', () => {
  it("crosses the wire as the proto's StanceEnum value", () => {
    expect(stanceToWire(Stance.DEFAULT)).toBe(StanceEnum.STANCE_DEFAULT)
    expect(stanceToWire(Stance.CRAB)).toBe(StanceEnum.STANCE_CRAB)
    expect(stanceFromWire(StanceEnum.STANCE_DEFAULT)).toBe(Stance.DEFAULT)
    expect(stanceFromWire(StanceEnum.STANCE_CRAB)).toBe(Stance.CRAB)
  })

  it('reads a value this app knows no stance for as none', () =>
    expect(stanceFromWire(2)).toBeUndefined())

  it('offers each robot its own gaits on the default stance, told by the gait it reports', () => {
    const mainBoard = [GaitType.WALK, GaitType.RUN, GaitType.SPRINT, GaitType.STEADY_RUN]
    const first = Object.values(GaitType).filter(gait => !mainBoard.includes(gait))
    for (const gait of first) expect(gaitsOffered(Stance.DEFAULT, gait)).toEqual(first)
    for (const gait of mainBoard) expect(gaitsOffered(Stance.DEFAULT, gait)).toEqual(mainBoard)
  })

  it("offers the main board's robot every mode but WALK_NN, and no climb", () => {
    expect(modesOffered(Stance.DEFAULT, GaitType.WALK)).toEqual(
      Object.values(MotionModes).filter(mode => mode !== MotionModes.WALK_NN)
    )
    expect(climbApplies(GaitType.RUN, Stance.DEFAULT)).toBe(false)
    expect(climbApplies(GaitType.WAVE, Stance.DEFAULT)).toBe(true)
  })

  it('offers the classic gaits alone in the crab, which the robot walks it with', () =>
    expect(gaitsOffered(Stance.CRAB, GaitType.WAVE)).toEqual([
      GaitType.TRI_GATE,
      GaitType.BI_GATE,
      GaitType.WAVE,
      GaitType.RIPPLE
    ]))

  it('offers every mode on the default stance, and every mode but WALK_NN in the crab', () => {
    expect(modesOffered(Stance.DEFAULT, GaitType.WAVE)).toEqual(Object.values(MotionModes))
    expect(modesOffered(Stance.CRAB, GaitType.WAVE)).toEqual(
      Object.values(MotionModes).filter(mode => mode !== MotionModes.WALK_NN)
    )
  })
})
