// The notice that the robot refused its servos power or took it (src/lib/robot/power.ts), over the real DataBroker and
// the fake robot.
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { writable } from 'svelte/store'
import type { Watched } from '#lib/transport/topics.ts'
import { DataBroker } from '#lib/transport/databroker.ts'
import {
  chargeAlarm,
  describeBlock,
  describeCharge,
  onServosOff,
  onServosSwitched,
  onSwitchOffToCharge
} from '#lib/robot/power.ts'
import { robotState } from '#lib/robot/state.ts'
import { ChargeState, PowerStatus, ServoBlock } from '#lib/platform_shared/message.ts'
import { FakeRobot, fakeLink } from '../fake-robot/transport'

const settle = () => vi.advanceTimersByTimeAsync(0)

describe('the notice that the servos are off', () => {
  let robot: FakeRobot
  let link: ReturnType<typeof fakeLink>
  let broker: DataBroker
  let told: string[]
  let stop: () => void

  const report = (offs: number, lastOff: ServoBlock, batteryVolts = 7.4) =>
    robot.set(PowerStatus, PowerStatus.create({ switched: true, offs, lastOff, batteryVolts }))

  beforeEach(() => {
    vi.useFakeTimers()
    robot = new FakeRobot()
    link = fakeLink(robot)
    broker = new DataBroker()
    broker.addTransport(link)
    told = []
    stop = onServosOff(robotState(broker).powerState, reason => told.push(reason))
  })

  afterEach(() => {
    stop()
    vi.useRealTimers()
  })

  it('comes each time, the same reason twice included, and not with a new figure', async () => {
    await link.connect()
    await settle()
    report(1, ServoBlock.SERVO_BLOCK_OVERLOAD)
    report(1, ServoBlock.SERVO_BLOCK_OVERLOAD, 7.1)
    report(2, ServoBlock.SERVO_BLOCK_OVERLOAD)
    report(3, ServoBlock.SERVO_BLOCK_BATTERY_LOW)
    await settle()
    expect(told).toEqual([
      'the servos drew too much current',
      'the servos drew too much current',
      'the battery is low; charge it and restart the robot'
    ])
  })

  it('leaves out what happened before the robot was first heard', async () => {
    report(4, ServoBlock.SERVO_BLOCK_USB)
    await link.connect()
    await settle()
    expect(told).toEqual([])
  })

  it('comes on the reconnect for a cut while the link was down, and not for a robot that restarted', async () => {
    report(4, ServoBlock.SERVO_BLOCK_USB)
    await link.connect()
    await settle()
    await link.disconnect()
    report(5, ServoBlock.SERVO_BLOCK_OVERLOAD)
    await link.connect()
    await settle()
    expect(told).toEqual(['the servos drew too much current'])

    await link.disconnect()
    report(1, ServoBlock.SERVO_BLOCK_SUPPLY)
    await link.connect()
    await settle()
    expect(told).toHaveLength(1)
  })

  it('has words for every reason the robot knows', () => {
    const reasons = Object.values(ServoBlock).filter(
      (block): block is ServoBlock =>
        typeof block === 'number' && block > ServoBlock.SERVO_BLOCK_NONE
    )
    expect(reasons).toHaveLength(14)
    for (const block of reasons) expect(describeBlock(block)).not.toContain('does not know')
  })
})

describe("the servos' power", () => {
  it('is told anew on every link, a restarted robot that never reported them on included', async () => {
    vi.useFakeTimers()
    const robot = new FakeRobot()
    const link = fakeLink(robot)
    const broker = new DataBroker()
    broker.addTransport(link)
    const told: boolean[] = []
    const stop = onServosSwitched(robotState(broker).powerState, on => told.push(on))
    await link.connect()
    await settle()
    expect(told).toEqual([])

    robot.set(PowerStatus, PowerStatus.create({ switched: true }))
    robot.set(PowerStatus, PowerStatus.create({ switched: true, batteryVolts: 7.1 }))
    await settle()
    expect(told).toEqual([false])

    await link.disconnect()
    await link.connect()
    await settle()
    expect(told).toEqual([false, false])

    robot.set(PowerStatus, PowerStatus.create({ switched: true, servosOn: true }))
    await settle()
    expect(told).toEqual([false, false, true])
    stop()
    vi.useRealTimers()
  })
})

describe('the charge', () => {
  it('has words for every state the robot knows', () => {
    const states = Object.values(ChargeState).filter(
      (state): state is ChargeState => typeof state === 'number' && state >= 0
    )
    expect(states).toHaveLength(10)
    for (const state of states) expect(describeCharge(state)).not.toContain('does not know')
  })

  it('is an alarm in the states only the plug surely ends', () => {
    const alarms = Object.values(ChargeState).filter(
      charge =>
        typeof charge === 'number' &&
        chargeAlarm(PowerStatus.create({ switched: true, charge })) !== undefined
    )
    expect(alarms).toEqual([
      ChargeState.CHARGE_STATE_TEMPERATURE,
      ChargeState.CHARGE_STATE_FAULT,
      ChargeState.CHARGE_STATE_SETTINGS
    ])
    expect(chargeAlarm(undefined)).toBeUndefined()
  })

  it('asks for the switch each time that begins, and when it already lasts as the robot is first heard', () => {
    const none = { value: undefined, failure: null, pending: false, stale: false }
    const power = writable<Watched<PowerStatus>>({ ...none, status: 'subscribing' })
    let told = 0
    onSwitchOffToCharge(power, () => told++)
    const hear = (switchOffToCharge: boolean, batteryVolts = 7.4) =>
      power.set({
        ...none,
        status: 'live',
        value: PowerStatus.create({ switched: true, switchOffToCharge, batteryVolts })
      })
    hear(true)
    hear(true, 7.3)
    expect(told).toBe(1)
    hear(false)
    hear(true)
    expect(told).toBe(2)
  })
})
