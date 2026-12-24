import type { Readable } from 'svelte/store'
import { ServoBlock, type PowerStatus } from '#lib/platform_shared/message.ts'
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
