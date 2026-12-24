// The stock fake robot serves the six settings topics as the firmware does (firmware/test/test_settings_topics): the
// stored group, redacted, as the snapshot; a push to every subscribed client when an update changes what is stored;
// none for an update that leaves it as it was or one the robot refuses.
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import type { MessageFns } from '#lib/platform_shared/message.ts'
import { DataBroker } from '#lib/transport/databroker.ts'
import { RequestFailed } from '#lib/transport/reply.ts'
import { snapshotOnce } from '#lib/robot/snapshot-once.ts'
import { writeSettings } from '#lib/robot/settings-write.ts'
import {
  APSettings,
  CameraSettings,
  MDNSSettings,
  ServoSettings,
  WifiSettings
} from '#lib/platform_shared/api.ts'
import { fakeLink } from '../fake-robot/transport'
import { stockRobot, type StockRobot } from '../fake-robot/stock'

const settle = () => vi.advanceTimersByTimeAsync(0)

describe('the stock robot', () => {
  let robot: StockRobot
  let brokers: DataBroker[]

  const join = async () => {
    const link = fakeLink(robot)
    const broker = new DataBroker()
    broker.addTransport(link)
    await link.connect()
    brokers.push(broker)
    return broker
  }

  // The frames of a topic a client hears after its snapshot.
  const hear = async <T>(broker: DataBroker, topic: MessageFns<T>) => {
    const frames: T[] = []
    broker.on(topic, frame => frames.push(frame))
    await settle()
    frames.length = 0
    return frames
  }

  beforeEach(() => {
    vi.useFakeTimers()
    robot = stockRobot()
    brokers = []
  })

  afterEach(() => vi.useRealTimers())

  it('snapshots the stored settings without the passwords or the applied secret', async () => {
    const broker = await join()
    robot.hold('wifiSettings', { ...robot.held.wifiSettings, appliedSecret: 7 })

    const wifi = snapshotOnce(WifiSettings, broker)
    const ap = snapshotOnce(APSettings, broker)
    await settle()

    expect((await wifi).appliedSecret).toBe(0)
    expect((await wifi).wifiNetworks.map(n => n.password)).toEqual(['', ''])
    expect((await ap).password).toBe('')
    expect(robot.held.apSettings.password).not.toBe('')
  })

  it('pushes a stored change to every subscribed client, redacted, and answers with the same group', async () => {
    const [writer, reader] = [await join(), await join()]
    const written = await hear(writer, WifiSettings)
    const read = await hear(reader, WifiSettings)

    const reply = await writeSettings(
      WifiSettings,
      { wifiSettingsUpdate: { ...robot.shown('wifiSettings'), hostname: 'hexapod-lab' } },
      'the Wi-Fi settings',
      writer
    )

    expect(written).toHaveLength(1)
    expect(read).toHaveLength(1)
    expect(read[0].hostname).toBe('hexapod-lab')
    expect(read[0].wifiNetworks.map(n => n.password)).toEqual(['', ''])
    expect(reply.wifiSettings).toEqual(read[0])
    expect(robot.held.wifiSettings.wifiNetworks[0].password).toBe('kitchen-table-42')
  })

  it('pushes nothing for an update that leaves the stored settings as they were', async () => {
    const broker = await join()
    const frames = await hear(broker, WifiSettings)

    await writeSettings(
      WifiSettings,
      { wifiSettingsUpdate: robot.shown('wifiSettings') },
      'the Wi-Fi settings',
      broker
    )

    expect(frames).toHaveLength(0)
  })

  it('pushes nothing for an update it refuses, and says why', async () => {
    const broker = await join()
    const servos = await hear(broker, ServoSettings)
    const mdns = await hear(broker, MDNSSettings)

    const badServo = robot.shown('servoSettings').servos.map(s => ({ ...s, conversion: 0 }))
    await expect(
      writeSettings(
        ServoSettings,
        { servoSettingsUpdate: { servos: badServo, robot: '' } },
        'the servo settings',
        broker
      )
    ).rejects.toBeInstanceOf(RequestFailed)
    await expect(
      writeSettings(
        MDNSSettings,
        { mdnsSettingsUpdate: { ...robot.shown('mdnsSettings'), hostname: 'Not A Label' } },
        'the mDNS settings',
        broker
      )
    ).rejects.toThrow('the hostname must be one DNS label: a-z, 0-9 and -')

    expect(servos).toHaveLength(0)
    expect(mdns).toHaveLength(0)
    expect(robot.held.mdnsSettings.hostname).toBe('hexapod')
  })

  // firmware/include/settings/servo_settings.h: a coxa's centre within the servo's safe 103 to 512 counts.
  it("refuses a coxa centre outside the servo's safe pulses and takes a femur's", async () => {
    const broker = await join()
    const servos = await hear(broker, ServoSettings)
    const centred = (servo: number, centerPwm: number) =>
      robot.shown('servoSettings').servos.map((s, id) => (id === servo ? { ...s, centerPwm } : s))

    await expect(
      writeSettings(
        ServoSettings,
        { servoSettingsUpdate: { servos: centred(9, 520), robot: '' } },
        'the servo settings',
        broker
      )
    ).rejects.toBeInstanceOf(RequestFailed)
    expect(servos).toHaveLength(0)

    await writeSettings(
      ServoSettings,
      { servoSettingsUpdate: { servos: centred(10, 410), robot: '' } },
      'the servo settings',
      broker
    )
    expect(robot.held.servoSettings.servos[10].centerPwm).toBe(410)
  })

  it('refuses a calibration made on another robot, and says why', async () => {
    const broker = await join()
    const { servos } = robot.shown('servoSettings')
    await expect(
      writeSettings(
        ServoSettings,
        { servoSettingsUpdate: { servos, robot: 'main-board' } },
        'the servo settings',
        broker
      )
    ).rejects.toThrow('This calibration belongs to another robot')
  })

  // Servo_isValid as well: a coxa's travel at its calibration holds angle 0, so a centre angle that drives angle 0 past
  // the safe pulses, servo 9 at 311 + 2.2 x 95 = 520 counts, is refused, and one that keeps it within them, 509, is
  // taken.
  it('refuses a coxa calibration that drives angle 0 outside the safe pulses', async () => {
    const broker = await join()
    const servos = await hear(broker, ServoSettings)
    const angled = (centerAngle: number) =>
      robot.shown('servoSettings').servos.map((s, id) => (id === 9 ? { ...s, centerAngle } : s))

    await expect(
      writeSettings(
        ServoSettings,
        { servoSettingsUpdate: { servos: angled(95), robot: '' } },
        'the servo settings',
        broker
      )
    ).rejects.toBeInstanceOf(RequestFailed)
    expect(servos).toHaveLength(0)

    await writeSettings(
      ServoSettings,
      { servoSettingsUpdate: { servos: angled(90), robot: '' } },
      'the servo settings',
      broker
    )
    expect(robot.held.servoSettings.servos[9].centerAngle).toBe(90)
  })

  // firmware/src/request_handlers.cpp asks the fitted sensor first and the range second, and gives each refusal its
  // reason.
  it('refuses a camera value the sensor lacks before one out of range, and says why for either', async () => {
    const broker = await join()
    const stored = robot.held.cameraSettings
    const update = (change: Partial<CameraSettings>) =>
      writeSettings(
        CameraSettings,
        { cameraSettingsUpdate: { ...robot.shown('cameraSettings'), ...change } },
        'the camera settings',
        broker
      )

    await expect(update({ quality: 64 })).rejects.toThrow(
      "a camera setting is out of the sensor's range"
    )
    await expect(update({ sharpness: 4 })).rejects.toThrow(
      'this camera has no sharpness setting; leave it at 0'
    )
    expect(robot.held.cameraSettings).toBe(stored)
  })

  it('refuses an mDNS host name longer than the 32 characters the wire carries', async () => {
    const broker = await join()
    const update = (hostname: string) =>
      writeSettings(
        MDNSSettings,
        { mdnsSettingsUpdate: { ...robot.shown('mdnsSettings'), hostname } },
        'the mDNS settings',
        broker
      )

    await expect(update('a'.repeat(33))).rejects.toThrow('the hostname must be one DNS label')
    await expect(update('a'.repeat(32))).resolves.toBeDefined()
    expect(robot.held.mdnsSettings.hostname).toBe('a'.repeat(32))
  })

  it('starts with the mDNS names of the factory and the 18 servos', async () => {
    const broker = await join()
    const mdns = snapshotOnce(MDNSSettings, broker)
    const servos = snapshotOnce(ServoSettings, broker)
    await settle()

    expect(await mdns).toMatchObject({ hostname: 'hexapod', instance: 'Hexapod' })
    expect((await servos).servos).toHaveLength(18)
  })
})
