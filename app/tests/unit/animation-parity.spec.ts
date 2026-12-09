// The app previews animations with the firmware's evaluator and player compiled to WebAssembly; these fixtures, from
// the Python reference, check that build and its wrapper. Needs the virtual robot built (scripts/build_virtual_robot.js).
import { readFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { beforeAll, describe, expect, it } from 'vitest'
import { ParamId } from '#lib/platform_shared/animation.ts'
import type { body_state_t } from '#lib/kinematic.ts'
import {
  DEFAULT_FEET,
  loadAnimationJson,
  type Pose,
  type Stance,
  type Vec3
} from '#lib/animation/model.ts'
import {
  LEGS_TOUCH,
  State,
  loadAnimationEngine,
  type AnimationEngine
} from '#lib/animation/engine.ts'

const FIXTURES = resolve(__dirname, '../../../animations/fixtures')
const expected = JSON.parse(readFileSync(resolve(FIXTURES, 'expected.json'), 'utf8'))
const clip = (name: string) => {
  const r = loadAnimationJson(readFileSync(resolve(FIXTURES, `${name}.json`), 'utf8'))
  if ('error' in r) throw new Error(r.error)
  return r.animation
}
const params = (values: Record<string, number>) =>
  new Map(Object.entries(values).map(([k, v]) => [ParamId[k as keyof typeof ParamId], v]))
let engine: AnimationEngine

// A live body state as offsets from the stance, the pose the player enters from.
const capturePose = (body: body_state_t, stance: Stance): Pose => ({
  body: [body.omega, body.phi, body.psi, body.xm, body.ym, body.zm],
  legs: stance.map((f, i) => ({
    joints: false,
    v: [body.feet[i][0] - f[0], body.feet[i][1] - f[1], body.feet[i][2] - f[2]] as Vec3
  }))
})

describe('parity with the reference fixtures', () => {
  beforeAll(async () => {
    engine = await loadAnimationEngine()
  })

  it('matches every evaluate sample', () => {
    let checked = 0
    for (const c of expected.evaluate) {
      const a = clip(c.animation)
      for (const s of c.samples) {
        const pose = engine.evaluate(a, params(c.params), s.t, DEFAULT_FEET)!
        const { angles, mask } = engine.poseToAngles(pose, DEFAULT_FEET)
        expect(mask, `${c.animation} t=${s.t}`).toBe(s.mask)
        angles.forEach((v, j) =>
          expect(v, `${c.animation} t=${s.t} joint ${j}`).toBeCloseTo(s.angles[j], 3)
        )
        checked++
      }
    }
    expect(checked).toBe(59)
  })
  it('flags a pose that brings two legs together, and only that, with LEGS_TOUCH', () => {
    // Legs 0 and 1 meet with both coxas turned about 38.7 deg toward each other (leg_clearance_fixtures.txt).
    const stance = engine.poseToAngles(
      {
        body: [0, 0, 0, 0, 0, 0],
        legs: DEFAULT_FEET.map(() => ({ joints: false, v: [0, 0, 0] as Vec3 }))
      },
      DEFAULT_FEET
    ).angles
    const turned = (coxa: number[]): Pose => ({
      body: [0, 0, 0, 0, 0, 0],
      legs: coxa.map((c, leg) => ({
        joints: true,
        v: [c, stance[leg * 3 + 1], stance[leg * 3 + 2]] as Vec3
      }))
    })
    expect(engine.poseToAngles(turned([-40, 40, 0, 0, 0, 0]), DEFAULT_FEET).mask).toBe(LEGS_TOUCH)
    expect(engine.poseToAngles(turned([0, 40, 0, 0, 0, 0]), DEFAULT_FEET).mask).toBe(0)
  })

  it('matches every player trace step', () => {
    let steps = 0
    for (const [ci, c] of expected.player.entries()) {
      const player = engine.player(DEFAULT_FEET)
      const live = {
        omega: c.live.body[0],
        phi: c.live.body[1],
        psi: c.live.body[2],
        xm: c.live.body[3],
        ym: c.live.body[4],
        zm: c.live.body[5],
        feet: DEFAULT_FEET.map((f, i) => [
          f[0] + c.live.feet[i][0],
          f[1] + c.live.feet[i][1],
          f[2] + c.live.feet[i][2],
          1
        ]),
        cumulative_x: 0,
        cumulative_y: 0,
        cumulative_z: 0,
        cumulative_roll: 0,
        cumulative_pitch: 0,
        cumulative_yaw: 0
      }
      player.play(clip(c.animation), params(c.params), capturePose(live, DEFAULT_FEET))
      for (const [step, row] of c.trace.entries()) {
        for (const e of c.events) {
          if (e.step !== step) continue
          if (e.action === 'play') player.play(clip(e.animation), params(e.params), undefined)
          else player.stop()
        }
        const pose = player.update(c.dt)
        const { angles, mask } = engine.poseToAngles(pose, DEFAULT_FEET)
        const where = `case ${ci} step ${step}`
        expect(State[player.state], where).toBe(row.state)
        expect(mask, where).toBe(row.mask)
        angles.forEach((v, j) => expect(v, `${where} joint ${j}`).toBeCloseTo(row.angles[j], 3))
        steps++
      }
      player.dispose()
    }
    expect(steps).toBe(819)
  })
})
