import { DEFAULT_FEET, type Vec3 } from './model'

// A body-frame point (x, y, z) is drawn at scene (y, z, x), as model-frame.ts orients the URDF model. The scene
// origin is the body origin of a zero pose, lowered to the ground plane by the stance height, so a default stance
// foot rests on the ground as the rendered robot does.
export const MM_PER_UNIT = 12
const GROUND_Z = DEFAULT_FEET[0][2]

export const HANDLE_NEUTRAL = 0xffcc00
export const HANDLE_RED = 0xff0000

export const stanceToScene = ([x, y, z]: readonly number[]): Vec3 => [
  y / MM_PER_UNIT,
  (z - GROUND_Z) / MM_PER_UNIT,
  x / MM_PER_UNIT
]

export const sceneToOffset = (scenePos: readonly number[], stanceMm: readonly number[]): Vec3 => {
  const [sx, sy, sz] = stanceToScene(stanceMm)
  return [
    (scenePos[2] - sz) * MM_PER_UNIT,
    (scenePos[0] - sx) * MM_PER_UNIT,
    (scenePos[1] - sy) * MM_PER_UNIT
  ]
}

export const legMask = (mask: number, leg: number): number => (mask >>> (leg * 3)) & 0b111

export const handleColor = (clampedMaskForLeg: number): number =>
  clampedMaskForLeg === 0 ? HANDLE_NEUTRAL : HANDLE_RED
