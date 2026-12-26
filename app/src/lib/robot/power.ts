import type { Readable } from 'svelte/store'
import { ChargeState, ServoBlock, type PowerStatus } from '#lib/platform_shared/message.ts'
import type { Watched } from '#lib/transport/topics.ts'

const REASONS: Partial<Record<ServoBlock, string>> = {
  [ServoBlock.SERVO_BLOCK_CHECKING]: 'the robot is still checking its battery',
  [ServoBlock.SERVO_BLOCK_NO_PACK]: 'the robot finds no battery pack',
  [ServoBlock.SERVO_BLOCK_USB]: 'USB is plugged in',
  [ServoBlock.SERVO_BLOCK_CHARGER]: 'the charger chip does not answer',
  [ServoBlock.SERVO_BLOCK_BATTERY_LOW]: 'the battery is low; charge it and restart the robot',
  [ServoBlock.SERVO_BLOCK_UPDATING]: 'new firmware is being written',
  [ServoBlock.SERVO_BLOCK_SERVO_BOARD]: 'a servo board does not answer',
  [ServoBlock.SERVO_BLOCK_SUPPLY]: "a leg's 6 V supply did not come up",
  [ServoBlock.SERVO_BLOCK_CURRENT_SENSOR]: 'a current sensor does not answer',
  [ServoBlock.SERVO_BLOCK_OVERLOAD]: 'the servos drew too much current',
  [ServoBlock.SERVO_BLOCK_BENCH]: 'a test command holds the 6 V',
  [ServoBlock.SERVO_BLOCK_UNWATCHED]: 'the battery or the overload alarm cannot be watched',
  [ServoBlock.SERVO_BLOCK_LEG_LOAD]:
    'a leg draws current with its servos at rest; look for a short or a faulty servo',
  [ServoBlock.SERVO_BLOCK_LEG_OVERLOAD]:
    'a leg drew more current than its servos can; look for a short or a faulty servo'
}

export const describeBlock = (block: ServoBlock): string =>
  REASONS[block] ?? 'a reason this app does not know; update the app'

const CHARGES: Partial<Record<ChargeState, string>> = {
  [ChargeState.CHARGE_STATE_UNPLUGGED]: 'USB is not plugged in',
  [ChargeState.CHARGE_STATE_CHARGING]: 'Charging',
  [ChargeState.CHARGE_STATE_TOPPING_UP]: 'Nearly full',
  [ChargeState.CHARGE_STATE_NOT_NOW]:
    'Not charging: the supply is too weak, or has only just been plugged in',
  [ChargeState.CHARGE_STATE_NO_PACK]:
    'Not charging: the robot finds no battery pack, and the port is too weak to wake an empty one',
  [ChargeState.CHARGE_STATE_TEMPERATURE]:
    'Paused: the cells are too cold or too hot, or their temperature sensor is off',
  [ChargeState.CHARGE_STATE_TIMER]:
    'Stopped after 12 hours; a pack that is not full by then may be faulty and charges again only after the plug was pulled',
  [ChargeState.CHARGE_STATE_FAULT]:
    "Stopped: the supply's voltage or the charger's temperature is too high",
  [ChargeState.CHARGE_STATE_SETTINGS]:
    'Fault: the charger does not hold its settings or does not answer',
  [ChargeState.CHARGE_STATE_PACK_TIMER]:
    'Stopped: the robot charged for 2 hours and could not confirm a battery pack; check the pack, then pull the plug and put it back to try again'
}

export const describeCharge = (state: ChargeState): string =>
  CHARGES[state] ?? 'In a state this app does not know; update the app'

const PULL_THE_PLUG = new Set([
  ChargeState.CHARGE_STATE_TEMPERATURE,
  ChargeState.CHARGE_STATE_FAULT,
  ChargeState.CHARGE_STATE_SETTINGS
])

/** What to do at once about a charge that is not safe to leave alone; nothing for any other. */
export const chargeAlarm = (power: PowerStatus | undefined): string | undefined =>
  power?.switched && PULL_THE_PLUG.has(power.charge) ?
    `Pull the USB plug; only that surely stops a charge. ${describeCharge(power.charge)}.`
  : undefined

export const SWITCH_OFF_TO_CHARGE =
  'Switch the robot off to charge: while it runs, it takes all the charger gives'

/**
 * Tells each time the robot begins to ask to be switched off to charge, and when it already does as it is first heard.
 * Returns the function that stops listening.
 */
export const onSwitchOffToCharge = (power: Readable<Watched<PowerStatus>>, tell: () => void) => {
  let asked = false
  return power.subscribe(({ value }) => {
    const asks = value?.switchOffToCharge ?? false
    if (asks && !asked) tell()
    asked = asks
  })
}

/**
 * Tells each time the robot refuses its servos power or takes it from them, with the reason. What happened before the
 * robot was first heard is history and not told; what happened while the link was down is. A lower count is a robot that
 * has restarted. Returns the function that stops listening.
 */
export const onServosOff = (
  power: Readable<Watched<PowerStatus>>,
  tell: (reason: string) => void
) => {
  let seen: number | undefined
  return power.subscribe(({ value }) => {
    if (seen !== undefined && value && value.offs > seen) tell(describeBlock(value.lastOff))
    seen = value?.offs
  })
}

/**
 * Tells whether the servos have power, as a link's first word and each time it changes; a robot that does not switch
 * their supply never says. Returns the function that stops listening.
 */
export const onServosSwitched = (
  power: Readable<Watched<PowerStatus>>,
  tell: (on: boolean) => void
) => {
  let seen: boolean | undefined
  return power.subscribe(({ value, stale }) => {
    const on = !stale && value?.switched ? value.servosOn : undefined
    if (on !== undefined && on !== seen) tell(on)
    seen = on
  })
}
