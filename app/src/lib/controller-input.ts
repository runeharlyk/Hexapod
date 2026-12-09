import type { ControllerInputData } from '#lib/platform_shared/message.ts'
import type { Command } from '#lib/simulation/virtual-robot.ts'
import type { ControllerInput } from '#lib/types/models.ts'

/** The controller's sticks, sliders, heading hold and climb as the firmware's command. */
export const commandOf = (i: ControllerInput): Command => [
  i.left.x,
  i.left.y,
  i.right.x,
  i.right.y,
  i.height,
  i.speed,
  i.s1,
  i.feetDistance,
  i.stride,
  i.holdHeading,
  i.climb
]

/** The message a command is sent to the robot as. */
export const toControllerInput = (c: Command): ControllerInputData => ({
  left: { x: c[0], y: c[1] },
  right: { x: c[2], y: c[3] },
  height: c[4],
  speed: c[5],
  s1: c[6],
  feetDistance: c[7],
  stride: c[8],
  holdHeading: c[9],
  climb: c[10]
})
