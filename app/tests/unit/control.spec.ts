// A mode, a gait or an animation play moves the robot, so while no link is up it fails at once and says so, and nothing
// reaches the robot when a link comes later (src/lib/control.ts).
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { get } from 'svelte/store'
import { dataBroker } from '#lib/transport/databroker.ts'
import { notifications } from '#lib/components/toasts/notifications.ts'
import { inactiveModeWarning, playAnimation, requestGait, requestMode } from '#lib/control.ts'
import { MotionModes, UNKNOWN_MODE_HINT } from '#lib/motion.ts'
import { gaitState, mode } from '#lib/robot/state.ts'
import { GaitData, GaitEnum, ModeData, ModesEnum } from '#lib/platform_shared/message.ts'
import { GaitType } from '#lib/gait.ts'
import { refreshFeatureFlags } from '#lib/stores/featureFlags.ts'
import { ParamId } from '#lib/platform_shared/animation.ts'
import { STOCK } from '../fake-robot/stock'
import { FakeRobot, fakeLink } from '../fake-robot/transport'

const robot = new FakeRobot()
const link = fakeLink(robot)
dataBroker.addTransport(link)

const moves = () => robot.received.filter(m => m.mode || m.gait || m.animationPlay)

describe('the actions that move the robot', () => {
  let errors: string[]

  beforeEach(() => {
    errors = []
    vi.spyOn(notifications, 'error').mockImplementation(message => {
      errors.push(message)
      return ''
    })
    robot.received.length = 0
  })

  afterEach(async () => {
    vi.restoreAllMocks()
    await link.disconnect()
  })

  it('fail at once while no link is up, say so, and are not sent later', async () => {
    requestMode(MotionModes.WALK)
    requestGait(GaitType.WAVE)
    playAnimation('wave', new Map())

    expect(errors).toEqual([
      'Mode not changed: the robot is not connected',
      'Gait not changed: the robot is not connected',
      'wave not played: the robot is not connected'
    ])
    await link.connect()
    expect(moves()).toHaveLength(0)
  })

  it('name the reason the new robot refuses a play for, and none for one it plays', async () => {
    robot.respond('featuresDataRequest', () => ({
      featuresDataResponse: { ...STOCK.features, builtTarget: 'main-board' }
    }))
    robot.respond('animationValidate', ({ animationValidate: play }) =>
      play!.params.some(({ id, value }) => id === ParamId.BODY_YAW && value > 1) ?
        {
          statusCode: 422,
          animationReport: { ok: false, error: 'RF coxa out of its travel', clampedMask: 1 }
        }
      : { animationReport: { ok: true, error: '', clampedMask: 0 } }
    )
    await link.connect()
    await refreshFeatureFlags()

    playAnimation('roll', new Map([[ParamId.BODY_YAW, 0.5]]))
    playAnimation('roll', new Map([[ParamId.BODY_YAW, 1.09]]))

    await vi.waitFor(() => expect(errors).toEqual(['roll not played: RF coxa out of its travel']))
    expect(moves()).toHaveLength(2)
  })

  it('go out at once while a link is up', async () => {
    await link.connect()

    requestMode(MotionModes.WALK)
    playAnimation('wave', new Map())

    expect(errors).toEqual([])
    expect(moves()).toHaveLength(2)
  })

  it('say why the robot answered a sprint with the gait it keeps, once, and nothing when it takes it', async () => {
    await link.connect()
    const settle = () => new Promise(resolve => setTimeout(resolve, 20))
    robot.set(GaitData, { gait: GaitEnum.GAIT_WALK })
    // The layout follows the gait on every page.
    const stop = gaitState.subscribe(() => {})
    await settle()

    requestGait(GaitType.SPRINT)
    robot.set(GaitData, { gait: GaitEnum.GAIT_WALK })
    await settle()
    expect(errors).toEqual([
      'Sprint refused: its currents have not been measured, so only the measuring firmware takes it'
    ])
    robot.set(GaitData, { gait: GaitEnum.GAIT_RUN })
    await settle()
    expect(errors).toHaveLength(1)

    requestGait(GaitType.SPRINT)
    robot.set(GaitData, { gait: GaitEnum.GAIT_SPRINT })
    await settle()
    expect(errors).toHaveLength(1)
    stop()
  })
})

// A play from a mode the robot cannot play in is still sent, with a warning; a mode this app does not know, as an older
// firmware's POSE, is named as such rather than as DEACTIVATED.
describe('the warning before a play', () => {
  afterEach(async () => {
    robot.set(ModeData, ModeData.create())
    await link.disconnect()
  })

  const warningIn = async (reported: number) => {
    robot.set(ModeData, { mode: reported as ModesEnum, handheld: false })
    const stop = mode.subscribe(() => {})
    await link.connect()
    await vi.waitFor(() => expect(get(mode)).not.toBe(MotionModes.DEACTIVATED))
    const warning = inactiveModeWarning()
    stop()
    return warning
  }

  it('names IDLE, where the robot plays nothing', async () =>
    expect(await warningIn(ModesEnum.IDLE)).toBe(
      'Robot is IDLE; pick STAND on the controller page'
    ))

  it('says the firmware is too old for a mode this app does not know', async () =>
    expect(await warningIn(2)).toBe(UNKNOWN_MODE_HINT))
})
