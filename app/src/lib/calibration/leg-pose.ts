import type { HexapodConfig } from '#lib/kinematic.ts'
import type { Servo } from '#lib/platform_shared/api.ts'
import type { RobotDesign } from '#lib/robot-design.ts'

/** Joint angles in degrees, in the firmware's inverse-kinematics terms: coxa, femur, tibia. */
export type LegAngles = [number, number, number]
/** A point in the body frame, in mm: x lateral (right), y forward, z up. */
export type BodyPoint = [number, number, number]
/** A point in a leg's vertical plane, in mm: r outwards from the coxa axis, z up. */
export type PlanePoint = [number, number]

/** Leg order of Kinematics::inverseKinematics: right legs first (positive mountX), front to rear. */
export const LEG_NAMES = [
  'Right front',
  'Right middle',
  'Right rear',
  'Left front',
  'Left middle',
  'Left rear'
] as const
export const JOINT_NAMES = ['Coxa', 'Femur', 'Tibia'] as const

/**
 * The pulses a coxa, and any servo of the main board's robot, may be driven to and centred on, in PCA9685 counts: the
 * MG92B's safe 500 to 2500 us at 50 Hz, the full range of a 180 degree hobby servo,
 * firmware/include/servo_travel.h's SERVO_SAFE_PULSE_MIN and MAX, which tests/unit/leg-pose.spec.ts keeps equal.
 */
export const COXA_SAFE_PULSE = [103, 512] as const

/** The app's own guard for a servo whose pulses the robot does not hold. */
const UNHELD_PULSE = [80, 600] as const

/** The pulse ServoController::toPwm drives a coxa to at angle 0, its angle in the stand. */
export const coxaPulseAtZero = (servo: Servo) =>
  servo.centerAngle * servo.direction * servo.conversion + servo.centerPwm

/**
 * Whether a coxa's travel at its calibration holds angle 0, its pulse there within COXA_SAFE_PULSE, as
 * firmware/include/settings/servo_settings.h's Servo_isValid requires of a coxa before it takes a calibration.
 */
export const coxaHoldsZero = (servo: Servo) => {
  const pulse = coxaPulseAtZero(servo)
  return pulse >= COXA_SAFE_PULSE[0] && pulse <= COXA_SAFE_PULSE[1]
}

/** The servo order of ServoController::setAngles: three joints per leg. */
export const servoJoint = (servoId: number) => ({
  leg: Math.floor(servoId / 3),
  joint: servoId % 3
})

/** What ServoController::setAngles adds to each joint's angle before toPwm: the tibia's square knee. */
export const SERVO_ANGLE_OFFSET: LegAngles = [0, 0, 90]

/** The joint angle the firmware drives a servo to with this PWM: ServoController::toPwm, inverted. */
export const jointAngleFromPwm = (servo: Servo, joint: number, pwm: number) =>
  (pwm - servo.centerPwm) / (servo.direction * servo.conversion) -
  servo.centerAngle -
  SERVO_ANGLE_OFFSET[joint]

/** The pulses a servo may be centred on. */
export const centrePulseRange = (joint: number, design: RobotDesign) =>
  joint === 0 || design.holdsEveryServo ? COXA_SAFE_PULSE : UNHELD_PULSE

/**
 * The pulses the servo page drives a servo to, within those ServoController::heldPulse lets pass: a femur or tibia of
 * a robot that holds them keeps to its joint's travel at its calibration.
 */
export const drivenPulseRange = (
  servo: Servo | undefined,
  servoId: number,
  design: RobotDesign
): readonly [number, number] => {
  const { leg, joint } = servoJoint(servoId)
  const range = centrePulseRange(joint, design)
  if (joint === 0 || !design.holdsEveryServo || !servo) return range
  const ends = design.travel[leg][joint].map(
    angle =>
      (angle + SERVO_ANGLE_OFFSET[joint] + servo.centerAngle) * servo.direction * servo.conversion +
      servo.centerPwm
  )
  return [
    Math.max(range[0], Math.ceil(Math.min(...ends))),
    Math.min(range[1], Math.floor(Math.max(...ends)))
  ]
}

/** What a joint looks like at angle 0 of its servo, and which way each pair of step buttons turns it. */
export interface JointByEye {
  straight: string
  /** The motion of a growing joint angle, and of a falling one. */
  up: string
  down: string
}

export const jointByEye = (servoId: number): JointByEye => {
  const { leg, joint } = servoJoint(servoId)
  if (joint === 1) return { straight: 'the femur level with the coxa', up: 'Raise', down: 'Lower' }
  if (joint === 2)
    return { straight: 'the knee square, 90 degrees', up: 'Straighten', down: 'Fold' }
  // A coxa's angle grows counter-clockwise from above, which swings a right leg forward and a left leg back.
  const [up, down] = leg < 3 ? ['Forward', 'Back'] : ['Back', 'Forward']
  return { straight: 'the hip straight out from the body', up, down }
}

/** The joint angle at the servo's centre PWM: the pose to line the real joint up with. */
export const referenceAngle = (servo: Servo, joint: number) =>
  -servo.centerAngle - SERVO_ANGLE_OFFSET[joint]

/**
 * Every joint of a leg at its centre PWM, as the servo page's "Centre all servos"
 * (ServoController::setCenterPwm) holds them.
 */
export const referenceLeg = (servos: Servo[], leg: number): LegAngles => [
  referenceAngle(servos[leg * 3], 0),
  referenceAngle(servos[leg * 3 + 1], 1),
  referenceAngle(servos[leg * 3 + 2], 2)
]

/** A leg at its reference pose, except the calibrated joint, which sits where the PWM drives it. */
export function calibrationLeg(servos: Servo[], servoId: number, pwm: number): LegAngles {
  const { leg, joint } = servoJoint(servoId)
  const angles = referenceLeg(servos, leg)
  angles[joint] = jointAngleFromPwm(servos[servoId], joint, pwm)
  return angles
}

/** The angle between femur and tibia: 180 when the leg is straight, 90 when square. */
export const kneeAngle = (tibia: number) => 180 + tibia

const DEG = Math.PI / 180

/**
 * A leg's joints in its own vertical plane, the inverse of Kinematics::inverseKinematics: the coxa link runs
 * level from the coxa axis, the femur pitches up from level, the tibia turns from the femur.
 */
export function legPlanePoints(cfg: HexapodConfig, [, femur, tibia]: LegAngles) {
  const femurPitch = femur * DEG
  const tibiaPitch = (femur + tibia) * DEG
  const femurAxis: PlanePoint = [cfg.legJoint1ToJoint2, 0]
  const knee: PlanePoint = [
    femurAxis[0] + cfg.legJoint2ToJoint3 * Math.cos(femurPitch),
    cfg.legJoint2ToJoint3 * Math.sin(femurPitch)
  ]
  const foot: PlanePoint = [
    knee[0] + cfg.legJoint3ToTip * Math.cos(tibiaPitch),
    knee[1] + cfg.legJoint3ToTip * Math.sin(tibiaPitch)
  ]
  return { coxaAxis: [0, 0] as PlanePoint, femurAxis, knee, foot }
}

/** A leg's joints in the body frame; a positive coxa angle turns the leg counter-clockwise seen from above. */
export function legPoints(cfg: HexapodConfig, leg: number, angles: LegAngles) {
  const mountAngle = cfg.legMountAngle[leg] * DEG
  const heading = mountAngle + angles[0] * DEG
  const mount: BodyPoint = [cfg.legMountX[leg], cfg.legMountY[leg], 0]
  const coxaAxis: BodyPoint = [
    mount[0] + cfg.legRootToJoint1 * Math.cos(mountAngle),
    mount[1] + cfg.legRootToJoint1 * Math.sin(mountAngle),
    0
  ]
  const place = ([r, z]: PlanePoint): BodyPoint => [
    coxaAxis[0] + r * Math.cos(heading),
    coxaAxis[1] + r * Math.sin(heading),
    z
  ]
  const plane = legPlanePoints(cfg, angles)
  return {
    mount,
    coxaAxis,
    femurAxis: place(plane.femurAxis),
    knee: place(plane.knee),
    foot: place(plane.foot)
  }
}

/**
 * Which way a leg's outward direction points when its plane is seen from behind the robot: +1 to the right, -1 to
 * the left. The side view is mirrored by this so that it shows a left leg as it looks from behind, too.
 */
export const outwardSide = (cfg: HexapodConfig, leg: number) =>
  Math.cos(cfg.legMountAngle[leg] * DEG) >= 0 ? 1 : -1
