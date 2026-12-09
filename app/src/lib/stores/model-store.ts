import type { ControllerInput } from '#lib/types/models.ts'
import type { Command } from '#lib/simulation/virtual-robot.ts'
import type { URDFRobot } from 'urdf-loader'
import { persistentStore } from '#lib/utilities/svelte-utilities.ts'
import { writable, type Writable } from 'svelte/store'

export const jointNames = persistentStore('joint_names', <string[]>[])

export const model = writable<URDFRobot>()

export const outControllerData = writable<Command>([0, 0, 0, 0, 0, 0, 0, 0, 0, false, false])

export const input: Writable<ControllerInput> = writable({
  left: { x: 0, y: 0 },
  right: { x: 0, y: 0 },
  height: 0,
  speed: 0,
  s1: 0,
  feetDistance: 0,
  stride: 0,
  holdHeading: false,
  climb: false
})
