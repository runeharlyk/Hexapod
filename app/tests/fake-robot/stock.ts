import type { Page } from '@playwright/test'
import {
  AnalyticsData,
  AnglesData,
  AnimationStatus,
  CoreDumpReport,
  CorrelationRequest,
  FeaturesDataResponse,
  GaitData,
  GaitEnum,
  GoalStatus,
  IMUData,
  MappingStatus,
  Message,
  ModeData,
  ModesEnum,
  OtaStatusData,
  PowerStatus,
  StanceData,
  StanceEnum,
  StaticSystemInformation,
  TaskState,
  type MessageFns
} from '../../src/lib/platform_shared/message'
import {
  APProvisionMode,
  APSettings,
  APStatus,
  CameraSettings,
  MappingSettings,
  MDNSSettings,
  PeripheralSettings,
  Servo,
  ServoSettings,
  WifiSettings,
  WifiStatus
} from '../../src/lib/platform_shared/api'
import type { StateTopic } from '../../src/lib/transport/topics'
import { COXA_SAFE_PULSE, coxaHoldsZero } from '../../src/lib/calibration/leg-pose'
import { FakeRobot, serveRobot } from './playwright'
import { FakeRoom } from './room'
import { FileTree } from './file-tree'
import { FACTORY_MDNS_SETTINGS, type RequestKey } from './robot'

// The firmware's IPAddress packing, as proto-api's ipToU32, which cannot load outside the app for its store imports.
const ip = (dotted: string) =>
  dotted.split('.').reduceRight((packed, octet) => packed * 256 + Number(octet), 0)

/** A robot on its home network, idle, with the parts the firmware's single build carries. */
export const STOCK = {
  features: FeaturesDataResponse.create({
    firmwareName: 'hexapod',
    firmwareVersion: '0.1.1',
    camera: true,
    imu: true,
    mag: true,
    servo: true,
    mdns: true,
    settingsTopics: true,
    robotId: '240ac4129f3c',
    builtTarget: 'esp32-wroom-camera',
    firmwareElfSha256: '3f1c9a0d'.repeat(8)
  }),
  wifiStatus: WifiStatus.create({
    status: 3,
    localIp: ip('192.168.1.42'),
    macAddress: '24:0A:C4:12:9F:3C',
    rssi: -58,
    ssid: 'home-network',
    bssid: 'A0:63:91:5E:22:10',
    channel: 6,
    subnetMask: ip('255.255.255.0'),
    gatewayIp: ip('192.168.1.1'),
    dnsIp1: ip('192.168.1.1'),
    dnsIp2: ip('1.1.1.1')
  }),
  wifiSettings: WifiSettings.create({
    hostname: 'hexapod',
    priorityRssi: true,
    selectedNetwork: 0,
    wifiNetworks: [
      { ssid: 'home-network', password: 'kitchen-table-42', staticIpConfig: false },
      // As long as an SSID gets, to show how the pages fit one.
      {
        ssid: 'Workshop-Extender-5GHz-Upstairs1',
        password: 'upstairs-relay-7',
        staticIpConfig: false
      }
    ].map(network => ({
      ...network,
      localIp: 0,
      gatewayIp: 0,
      subnetMask: 0,
      dnsIp1: 0,
      dnsIp2: 0
    }))
  }),
  apStatus: APStatus.create({
    status: 1,
    ipAddress: ip('192.168.4.1'),
    macAddress: '24:0A:C4:12:9F:3D',
    stationNum: 0
  }),
  apSettings: APSettings.create({
    provisionMode: APProvisionMode.AP_MODE_DISCONNECTED,
    ssid: 'hexapod-setup',
    password: 'hexapod-setup-key',
    channel: 1,
    ssidHidden: false,
    maxClients: 4,
    localIp: ip('192.168.4.1'),
    gatewayIp: ip('192.168.4.1'),
    subnetMask: ip('255.255.255.0')
  }),
  peripheralSettings: PeripheralSettings.create({ sda: 8, scl: 9, frequency: 400000 }),
  cameraSettings: CameraSettings.create({
    framesize: 8,
    quality: 12,
    brightness: 1,
    contrast: -1,
    vflip: true
  }),
  i2cAddresses: [0x1e, 0x40, 0x41, 0x68],
  servos: Array.from({ length: 18 }, (_, id) =>
    Servo.create({
      centerPwm: 306 + ((id * 7) % 13) - 6,
      direction: id % 3 === 2 ? -1 : 1,
      centerAngle: 0,
      conversion: 2.2,
      name: ''
    })
  ),
  staticInfo: StaticSystemInformation.create({
    espPlatform: 'ESP32-S3',
    firmwareVersion: '0.1.1',
    cpuFreqMhz: 240,
    cpuType: 'ESP32-S3',
    cpuCores: 2,
    sdkVersion: 'v5.4.1',
    flashChipSize: 16000000,
    cpuResetReason: 'Power on'
  }),
  coreDump: CoreDumpReport.create({ stored: false })
}

/** The analytics frame `tick` seconds after boot: slow drifts, so a chart of a few frames has a shape. */
export const analyticsAt = (tick: number) =>
  AnalyticsData.create({
    maxAllocHeap: 110000,
    psramSize: 8386295,
    freePsram: 6100000 - tick * 900,
    freeHeap: 142000 - (tick % 7) * 1500,
    totalHeap: 297000,
    minFreeHeap: 120000,
    coreTemp: 41 + Math.sin(tick / 5) * 1.5,
    fsTotal: 1441792,
    fsUsed: 389120,
    uptime: 3600 + tick,
    cpu0Usage: 22 + Math.sin(tick / 3) * 8,
    cpu1Usage: 48 + Math.cos(tick / 4) * 10,
    cpuUsage: 35 + Math.sin(tick / 4) * 9,
    i2cErrors: [{ address: 0x40, nacks: 0, timeouts: 0 }],
    i2cBusRecoveries: 0
  })

/** The IMU frame of `tick`: a robot rocking gently on its feet. */
export const imuAt = (tick: number) =>
  IMUData.create({
    x: Math.sin(tick / 6) * 2.5,
    y: Math.cos(tick / 8) * 1.8,
    z: 0.3 * Math.sin(tick / 4),
    heading: 92 + Math.sin(tick / 10) * 4
  })

interface Held {
  wifiSettings: WifiSettings
  apSettings: APSettings
  servoSettings: ServoSettings
  peripheralSettings: PeripheralSettings
  mdnsSettings: MDNSSettings
  cameraSettings: CameraSettings
  mappingSettings: MappingSettings
}

const HELD_KEYS = [
  'wifiSettings',
  'apSettings',
  'servoSettings',
  'peripheralSettings',
  'mdnsSettings',
  'cameraSettings',
  'mappingSettings'
] as const satisfies readonly (keyof Held)[]

const SETTINGS_TYPES = {
  wifiSettings: WifiSettings,
  apSettings: APSettings,
  servoSettings: ServoSettings,
  peripheralSettings: PeripheralSettings,
  mdnsSettings: MDNSSettings,
  cameraSettings: CameraSettings,
  mappingSettings: MappingSettings
} as const satisfies Record<keyof Held, MessageFns<unknown>>

// Each settings update, by the settings it replaces.
const UPDATES = {
  wifiSettingsUpdate: 'wifiSettings',
  apSettingsUpdate: 'apSettings',
  servoSettingsUpdate: 'servoSettings',
  peripheralSettingsUpdate: 'peripheralSettings',
  mdnsSettingsUpdate: 'mdnsSettings',
  cameraSettingsUpdate: 'cameraSettings',
  mappingSettingsUpdate: 'mappingSettings'
} as const satisfies Partial<Record<RequestKey, keyof Held>>

export type SettingsUpdate = keyof typeof UPDATES

// The firmware's reply to an mDNS update that names no valid host name (firmware/src/request_handlers.cpp).
const MDNS_HOSTNAME_REFUSAL = 'the hostname must be one DNS label: a-z, 0-9 and -'

// firmware/include/settings/servo_settings.h, Servo_isValid: a coxa's centre within the servo's safe 500 to 2500 us,
// 103 to 512 counts (firmware/include/servo_travel.h), and its travel holding angle 0 (coxaHoldsZero).
const servoIsValid = (servo: Servo, id: number) => {
  const coxa = id % 3 === 0
  return (
    servo.centerPwm >= (coxa ? COXA_SAFE_PULSE[0] : 0) &&
    servo.centerPwm <= (coxa ? COXA_SAFE_PULSE[1] : 4095) &&
    servo.conversion > 0 &&
    servo.conversion <= 100 &&
    (servo.direction === 1 || servo.direction === -1) &&
    servo.centerAngle >= -180 &&
    servo.centerAngle <= 180 &&
    (!coxa || coxaHoldsZero(servo))
  )
}

// firmware/src/request_handlers.cpp, the servo settings update.
const ANOTHER_ROBOT_REFUSAL = 'This calibration belongs to another robot'

// firmware/src/request_handlers.cpp, the camera settings update.
const CAMERA_RANGE_REFUSAL = "a camera setting is out of the sensor's range"

// firmware/include/settings/camera_settings.h, CameraSettings_valid.
const cameraIsValid = (camera: CameraSettings) => {
  const within = (value: number, min: number, max: number) => value >= min && value <= max
  return (
    camera.framesize <= 10 &&
    within(camera.quality, 0, 63) &&
    within(camera.brightness, -2, 2) &&
    within(camera.contrast, -2, 2) &&
    within(camera.saturation, -2, 2) &&
    within(camera.sharpness, -3, 3) &&
    within(camera.denoise, 0, 8) &&
    within(camera.specialEffect, 0, 6) &&
    within(camera.wbMode, 0, 4)
  )
}

// firmware/include/settings/camera_settings.h, CameraSettings_refusalBy: the stock robot's sensor is an OV2640.
const cameraRefusal = (camera: CameraSettings) =>
  camera.sharpness !== 0 ? 'this camera has no sharpness setting; leave it at 0'
  : camera.denoise !== 0 ? 'this camera has no denoise setting; leave it at 0'
  : ''

// firmware/include/settings/mdns_settings.h, MDNSSettings_validHostname: one DNS label of at most the 32 characters the
// wire carries (platform_shared/api.options).
const hostnameIsValid = (hostname: string) => /^[a-z0-9]([a-z0-9-]{0,30}[a-z0-9])?$/.test(hostname)

const withUnderscore = (label: string) =>
  label === '' || label.startsWith('_') ? label : `_${label}`

// firmware/include/settings/mdns_settings.h, MDNSSettings_update: what is stored of a valid update.
const mdnsStored = (update: MDNSSettings): MDNSSettings => ({
  hostname: update.hostname === 'esp32' ? FACTORY_MDNS_SETTINGS.hostname : update.hostname,
  instance: update.instance === 'ESP32 Device' ? FACTORY_MDNS_SETTINGS.instance : update.instance,
  services: update.services
    .map(service => ({
      ...service,
      service: withUnderscore(service.service),
      protocol: withUnderscore(service.protocol)
    }))
    .filter(
      service =>
        service.service !== '' &&
        service.protocol !== '' &&
        service.port > 0 &&
        service.port <= 65535
    ),
  globalTxtRecords: update.globalTxtRecords.filter(record => record.key !== 'Firmware Version')
})

/** The settings as a read, a snapshot, a push or an update's reply carries them: passwords and the secret left out. */
const redacted = <K extends keyof Held>(key: K, value: Held[K]): Held[K] => {
  switch (key) {
    case 'wifiSettings': {
      const wifi = value as WifiSettings
      return {
        ...wifi,
        appliedSecret: 0,
        wifiNetworks: wifi.wifiNetworks.map(network => ({ ...network, password: '' }))
      } as Held[K]
    }
    case 'apSettings':
      return { ...(value as APSettings), password: '' } as Held[K]
    default:
      return value
  }
}

const encoded = <K extends keyof Held>(key: K, value: Held[K]) =>
  Buffer.from((SETTINGS_TYPES[key] as MessageFns<Held[K]>).encode(value).finish()).toString('hex')

const STOCK_HELD: Held = {
  wifiSettings: STOCK.wifiSettings,
  apSettings: STOCK.apSettings,
  servoSettings: ServoSettings.create({ servos: STOCK.servos }),
  peripheralSettings: STOCK.peripheralSettings,
  mdnsSettings: FACTORY_MDNS_SETTINGS,
  cameraSettings: STOCK.cameraSettings,
  mappingSettings: MappingSettings.create()
}

/**
 * The stock robot's stored settings, kept and served as the firmware does (firmware/src/request_handlers.cpp,
 * firmware/include/settings/settings_topics.h). Each group is a state topic: a subscribe is answered with the stored
 * group and then the ack, and a stored change is pushed to every subscribed client, never an update that leaves the
 * stored value as it was or one that is refused. A read, a snapshot, a push and an update's reply leave the passwords
 * out (`shown`); an update with an empty password keeps the one stored for that SSID; a refused update is a 400 that
 * carries the settings kept.
 */
export class StockRobot extends FakeRobot {
  held: Held
  /** The files the robot's LittleFS holds, which the file requests read and change. */
  readonly files = new FileTree(STOCK_FILES)
  /** Its mapping of a room, which begins off. */
  readonly room = new FakeRoom(this)
  // Whether the feet still stand on the crab after the default stance was asked for outside STAND and WALK.
  private crabFeet = false

  constructor(boot: Record<string, unknown>, held: Held = STOCK_HELD) {
    super({
      ...boot,
      ...Object.fromEntries(HELD_KEYS.map(key => [key, redacted(key, held[key])]))
    })
    this.held = held
    this.takeCommands(message => this.take(message))
  }

  /**
   * Takes a mode, a gait or a stance as the firmware does (firmware/test/test_stance), as simulation/tests/test_real_backend.py's
   * fake robot does: the crab, or feet that still stand on it, refuses AUTO and TUNED, answered with the gait in force,
   * and WALK_NN, the mode in force restated; WALK_NN refuses the crab, answered with the stance in force; the crab asked
   * for in AUTO or TUNED switches the gait to TRI_GATE first, pushed. The default stance asked for outside STAND and WALK
   * leaves the feet on the crab until a stand or a walk steps them off, which here is at once. Any other command is
   * ignored.
   */
  take(message: Message) {
    if (message.mode) this.takeMode(message.mode.mode)
    else if (message.gait) this.takeGait(message.gait.gait)
    else if (message.stance) this.takeStance(message.stance.stance)
  }

  private crab() {
    return this.value(StanceData).stance === StanceEnum.STANCE_CRAB || this.crabFeet
  }

  // A robot walks the gaits made for its legs alone (firmware robot_gaits.h), so its gait tells which it is.
  private mainBoard() {
    return this.value(GaitData).gait >= GaitEnum.GAIT_WALK
  }

  private takeMode(asked: ModesEnum) {
    const current = this.value(ModeData)
    const refused = asked === ModesEnum.WALK_NN && (this.crab() || this.mainBoard())
    const mode = refused ? current.mode : asked
    if (
      STEPPING_MODES.includes(mode) &&
      this.value(StanceData).stance === StanceEnum.STANCE_DEFAULT
    )
      this.crabFeet = false
    this.set(ModeData, { ...current, mode })
  }

  private takeGait(asked: GaitEnum) {
    const refused =
      (this.crab() && DEFAULT_STANCE_GAITS.includes(asked)) ||
      asked >= GaitEnum.GAIT_WALK !== this.mainBoard() ||
      asked === GaitEnum.GAIT_SPRINT
    this.set(GaitData, { gait: refused ? this.value(GaitData).gait : asked })
  }

  private takeStance(asked: StanceEnum) {
    const current = this.value(StanceData).stance
    const mode = this.value(ModeData).mode
    if (asked === StanceEnum.STANCE_CRAB && (mode === ModesEnum.WALK_NN || this.mainBoard()))
      return this.set(StanceData, { stance: current })
    if (asked === current) return
    if (
      asked === StanceEnum.STANCE_CRAB &&
      DEFAULT_STANCE_GAITS.includes(this.value(GaitData).gait)
    )
      this.set(GaitData, { gait: GaitEnum.TRI_GATE })
    this.crabFeet = asked === StanceEnum.STANCE_CRAB || !STEPPING_MODES.includes(mode)
    this.set(StanceData, { stance: asked })
  }

  /** The settings as a read, a snapshot or an update's reply carries them. */
  shown<K extends keyof Held>(key: K): Held[K] {
    return redacted(key, this.held[key])
  }

  /** The robot's own change, or another client's: stored, and pushed to the subscribers when the value differs. */
  hold<K extends keyof Held>(key: K, value: Held[K]) {
    if (encoded(key, value) === encoded(key, this.held[key])) return
    this.held = { ...this.held, [key]: value }
    this.set(SETTINGS_TYPES[key] as StateTopic, this.shown(key) as never)
  }

  /** Refuses the update as the firmware refuses one it cannot store. */
  refuseUpdate(update: SettingsUpdate) {
    const key = UPDATES[update]
    this.respond(update, () => ({ statusCode: 400, [key]: this.shown(key) }))
  }

  /** Stores an update as the firmware does, and answers with what it kept. */
  store(update: SettingsUpdate, request: CorrelationRequest) {
    const key = UPDATES[update]
    const held = this.held
    switch (key) {
      case 'servoSettings': {
        const servos = request.servoSettingsUpdate!
        if (servos.robot !== held.servoSettings.robot)
          return { statusCode: 400, errorMessage: ANOTHER_ROBOT_REFUSAL, [key]: this.shown(key) }
        if (!servos.servos.every(servoIsValid)) return { statusCode: 400, [key]: this.shown(key) }
        this.hold(key, servos)
        break
      }
      case 'wifiSettings': {
        const wifi = request.wifiSettingsUpdate!
        const stored = held.wifiSettings.wifiNetworks
        this.hold(key, {
          ...wifi,
          appliedSecret: held.wifiSettings.appliedSecret,
          wifiNetworks: wifi.wifiNetworks.map(network => ({
            ...network,
            password: network.password || stored.find(s => s.ssid === network.ssid)?.password || ''
          }))
        })
        break
      }
      case 'apSettings': {
        const ap = request.apSettingsUpdate!
        this.hold(key, { ...ap, password: ap.password || held.apSettings.password })
        break
      }
      case 'peripheralSettings':
        this.hold(key, request.peripheralSettingsUpdate!)
        break
      case 'mdnsSettings': {
        const mdns = request.mdnsSettingsUpdate!
        if (!hostnameIsValid(mdns.hostname))
          return { statusCode: 400, errorMessage: MDNS_HOSTNAME_REFUSAL, [key]: this.shown(key) }
        this.hold(key, mdnsStored(mdns))
        break
      }
      case 'cameraSettings': {
        const camera = request.cameraSettingsUpdate!
        const refusal = cameraRefusal(camera) || (cameraIsValid(camera) ? '' : CAMERA_RANGE_REFUSAL)
        if (refusal) return { statusCode: 400, errorMessage: refusal, [key]: this.shown(key) }
        this.hold(key, camera)
        break
      }
      case 'mappingSettings':
        this.hold(key, request.mappingSettingsUpdate!)
        break
    }
    return { [key]: this.shown(key) }
  }
}

// The gaits the firmware walks on the default stance alone (message_types.h defaultStanceOnly), and the modes in which it
// steps the feet onto the stance asked for.
const DEFAULT_STANCE_GAITS = [GaitEnum.AUTO, GaitEnum.TUNED]
const STEPPING_MODES = [ModesEnum.STAND, ModesEnum.WALK]

/**
 * The fake robot answering every request the settings, status and peripheral pages make with the STOCK values, the
 * state topics holding them from the start, and taking a mode, a gait or a stance as the firmware does. A test
 * overrides any answer with `respond` before or after.
 */
export const stockRobot = () => {
  const robot = new StockRobot({
    mode: ModeData.create({ mode: ModesEnum.IDLE }),
    angles: AnglesData.create(),
    gait: GaitData.create(),
    stance: StanceData.create(),
    wifiStatus: STOCK.wifiStatus,
    apStatus: STOCK.apStatus,
    otaStatus: OtaStatusData.create(),
    animationStatus: AnimationStatus.create(),
    goalStatus: GoalStatus.create(),
    powerStatus: PowerStatus.create(),
    mappingStatus: MappingStatus.create()
  })
  robot.respond('featuresDataRequest', () => ({ featuresDataResponse: STOCK.features }))
  robot.respond('i2cScanDataRequest', () => ({
    i2cScanData: { devices: STOCK.i2cAddresses.map(address => ({ address })) }
  }))
  for (const update of Object.keys(UPDATES) as SettingsUpdate[])
    robot.respond(update, request => robot.store(update, request))
  robot.respond('fileList', ({ fileList }) => robot.files.list(fileList!.path, fileList!.offset))
  robot.respond('fileMkdir', ({ fileMkdir }) => robot.files.mkdir(fileMkdir!.path))
  robot.respond('fileReadChunk', ({ fileReadChunk: r }) =>
    robot.files.read(r!.path, r!.offset, r!.length)
  )
  robot.respond('fileWriteChunk', ({ fileWriteChunk: w }) =>
    robot.files.write(w!.path, w!.offset, w!.totalSize, w!.content)
  )
  robot.respond('fileDelete', ({ fileDelete }) => robot.files.delete(fileDelete!.path))
  robot.respond('mdnsQuery', () => ({
    mdnsQueryResponse: {
      services: [
        { name: 'hexapod', ip: '192.168.1.42', port: 80 },
        { name: 'office-colour-laserprinter-second-floor', ip: '192.168.1.17', port: 631 }
      ]
    }
  }))
  robot.respond('systemInformationRequest', () => ({
    systemInformationResponse: {
      staticSystemInformation: STOCK.staticInfo,
      analyticsData: analyticsAt(0)
    }
  }))
  robot.respond('coreDumpGet', () => ({ coreDumpReport: STOCK.coreDump }))
  // Answered as the firmware does, before it would act on the command; this one never goes down.
  robot.respond('systemCommand', () => ({ empty: {} }))
  robot.respond('taskStatsRequest', () => ({
    taskStats: {
      windowUs: 2000000,
      snapshotUs: 180,
      taskCount: 4,
      tasks: [
        ['control', 1, 22, 0, 2100, 31.5],
        ['comm', 0, 12, 1, 2900, 6.2],
        ['IDLE0', 1, 0, 0, 1200, 58.1],
        ['IDLE1', 1, 0, 1, 1250, 61.7]
      ].map(([name, state, priority, core, stack, cpu], number) => ({
        name: name as string,
        number,
        state: state as TaskState,
        priority: priority as number,
        basePriority: priority as number,
        core: core as number,
        stackFreeMin: stack as number,
        cpuPercent: cpu as number
      }))
    }
  }))
  return robot
}

// The sizes of the files the robot's LittleFS holds at boot; the animations are named for the library's.
const STOCK_FILES = Object.fromEntries(
  Object.entries({
    '/config/wifiSettings.pb': 112,
    '/config/servoSettings.pb': 540,
    '/config/peripheralSettings.pb': 24,
    '/animations/wave.pb': 2210,
    '/animations/stretch.pb': 1830
  }).map(([path, size]) => [path, new Uint8Array(size)])
)

// A 1x1 grey PNG for the camera stream, which a real robot serves as MJPEG.
const GREY_PIXEL = Buffer.from(
  'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNkaGj4DwAEhgJAr0E6NQAAAABJRU5ErkJggg==',
  'base64'
)

/**
 * Serves the stock robot to the page: the protobuf link through the WebSocket the layout opens on an http origin, and
 * the robot's HTTP camera endpoint and GitHub's release list through routes, so no page reaches the network.
 */
export const serveStockRobot = async (page: Page, robot = stockRobot()) => {
  await page.route('**/api/camera/stream', route =>
    route.fulfill({ body: GREY_PIXEL, contentType: 'image/png' })
  )
  await page.route('https://api.github.com/**', route =>
    route.fulfill({
      json: [
        {
          name: 'v0.1.1',
          tag_name: 'v0.1.1',
          html_url: 'https://github.com/runeharlyk/Hexapod/releases/tag/v0.1.1',
          published_at: '2026-10-01T12:00:00Z',
          prerelease: false,
          assets: []
        },
        {
          name: 'v0.1.0',
          tag_name: 'v0.1.0',
          html_url: 'https://github.com/runeharlyk/Hexapod/releases/tag/v0.1.0',
          published_at: '2026-08-14T12:00:00Z',
          prerelease: false,
          assets: []
        }
      ]
    })
  )
  const link = await serveRobot(page, robot)
  return { robot, ...link }
}
