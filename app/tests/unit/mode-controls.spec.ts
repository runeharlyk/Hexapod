// What the controller shows in each mode (src/lib/mode-controls.ts, rendered by routes/controller/Controls.svelte): the
// mode buttons always, and beside them only the controls the mode reads, as the firmware reads them.
import { describe, expect, it } from 'vitest'
import { GaitType } from '#lib/gait.ts'
import { MotionModes } from '#lib/motion.ts'
import { controlsFor, type ModeControls } from '#lib/mode-controls.ts'

const MODES = Object.values(MotionModes)

const shown = (mode: MotionModes | null, gait = GaitType.TRI_GATE) =>
  (Object.entries(controlsFor(mode, gait)) as [keyof ModeControls, boolean][])
    .filter(([, on]) => on)
    .map(([control]) => control)
    .sort()

const modesShowing = (control: keyof ModeControls) =>
  MODES.filter(mode => controlsFor(mode, GaitType.TRI_GATE)[control])

describe('controlsFor', () => {
  it('shows nothing beside the mode buttons in DEACTIVATED, whose servos are asleep', () =>
    expect(shown(MotionModes.DEACTIVATED)).toEqual([]))

  it('drives the joints in IDLE alone, the only mode the firmware takes a joint in', () =>
    expect(modesShowing('joints')).toEqual([MotionModes.IDLE]))

  it('shows the posture where the classic gait stands on it, STAND and WALK', () => {
    expect(modesShowing('height')).toEqual([MotionModes.STAND, MotionModes.WALK])
    expect(modesShowing('feetDistance')).toEqual([MotionModes.STAND, MotionModes.WALK])
  })

  // The stance is the feet the classic gaits stand and walk on; WALK_NN walks the stance it was trained on.
  it('shows the stance where the classic gait stands or walks, STAND and WALK', () =>
    expect(modesShowing('stance')).toEqual([MotionModes.STAND, MotionModes.WALK]))

  it('shows the gait, speed, step height and stride in WALK alone', () => {
    expect(modesShowing('gait')).toEqual([MotionModes.WALK])
    expect(modesShowing('walk')).toEqual([MotionModes.WALK])
    expect(modesShowing('step')).toEqual([MotionModes.WALK])
  })

  it("shows the main board's gaits no posture, stance or step, which each has of its own", () => {
    expect(shown(MotionModes.WALK, GaitType.RUN)).toEqual(['gait', 'sticks', 'walk'])
    expect(shown(MotionModes.STAND, GaitType.RUN)).toEqual(['feetDistance', 'height', 'sticks'])
  })

  // The firmware's test_walk_nn_reads_the_sticks_alone: the policy walks the trained stance at its own height.
  it('gives WALK_NN the sticks alone', () => expect(shown(MotionModes.WALK_NN)).toEqual(['sticks']))

  it('gives ANIMATE the animation controls alone, and no sticks the firmware ignores there', () =>
    expect(shown(MotionModes.ANIMATE)).toEqual(['animation']))

  it('shows nothing beside the mode buttons in a mode this app does not know', () =>
    expect(shown(null)).toEqual([]))
})
