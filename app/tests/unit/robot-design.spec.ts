// The new robot as the app draws it (src/lib/robot-design.ts, static/main-board): its figures are the firmware's, its
// drawn feet are where the kinematics put them, and its files stay small enough to load over a robot's link.
import { existsSync, readFileSync, readdirSync, statSync } from 'node:fs'
import path from 'node:path'
import { gzipSync } from 'node:zlib'
import { beforeAll, describe, expect, it } from 'vitest'
import { Mesh, Vector3, type Object3D } from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'
import URDFLoader, { type URDFRobot } from 'urdf-loader'
import { stanceToScene } from '#lib/animation/handles.ts'
import { ShownRobot } from '#lib/ground-placement.ts'
import Kinematics, { levelBody } from '#lib/kinematic.ts'
import { LEVEL } from '#lib/model-frame.ts'
import { urdfJointOrder } from '#lib/motion.ts'
import { MAIN_BOARD } from '#lib/robot-design.ts'

const repo = path.resolve(__dirname, '../../..')
const folder = path.join(repo, 'app/static/main-board')
const header = readFileSync(path.join(repo, 'firmware/include/leg_design.h'), 'utf8')
const urdf = readFileSync(path.join(repo, 'app/static', MAIN_BOARD.model), 'utf8')
const meshes = [
  ...new Set([...urdf.matchAll(/package:\/\/main-board\/([^"]+)"/g)].map(([, name]) => name))
]

const LEGS = [0, 1, 2, 3, 4, 5]
const rad = (deg: number) => (deg * Math.PI) / 180
const MM_PER_UNIT = 12

type LegRad = [number, number, number]

const headerNumbers = (declaration: string) => {
  const at = header.indexOf(declaration)
  if (at < 0) throw new Error(`leg_design.h has no ${declaration}`)
  const value = header.slice(header.indexOf('=', at), header.indexOf(';', at))
  return [...value.matchAll(/-?\d+(\.\d+)?/g)].map(([number]) => Number(number))
}

describe("the new robot's figures", () => {
  it("are the firmware's, leg_design.h", () => {
    const { legs, travel, footRadius } = MAIN_BOARD
    expect([
      ...legs.legMountX,
      ...legs.legMountY,
      ...legs.legMountAngle,
      legs.legRootToJoint1,
      legs.legJoint1ToJoint2,
      legs.legJoint2ToJoint3,
      legs.legJoint3ToTip
    ]).toEqual(headerNumbers('HexapodConfig CONFIG'))
    const coxas = headerNumbers('COXA_TRAVEL[6]')
    for (const leg of LEGS)
      expect(travel[leg]).toEqual([
        coxas.slice(2 * leg, 2 * leg + 2),
        headerNumbers('FEMUR_TRAVEL'),
        headerNumbers('TIBIA_TRAVEL')
      ])
    expect(footRadius).toBe(headerNumbers('RADIUS_MM[4]')[3])
  })

  it('stand it on the feet of the stance, leg_design.h STANCE', () => {
    const stance = headerNumbers('STANCE[6][4]')
    const stand = LEGS.map(leg => MAIN_BOARD.stand!.slice(3 * leg, 3 * leg + 3).map(rad) as LegRad)
    const feet = new Kinematics(MAIN_BOARD.legs).forwardKinematics(levelBody(), stand)
    feet.forEach((foot, leg) =>
      foot
        .slice(0, 3)
        .forEach((mm, axis) => expect(Math.abs(mm - stance[4 * leg + axis])).toBeLessThan(0.15))
    )
  })
})

describe("the new robot's model", () => {
  let robot: URDFRobot

  beforeAll(() => {
    const loader = new URDFLoader()
    loader.packages = { 'main-board': folder }
    const stl = new STLLoader()
    loader.loadMeshCb = (file, _manager, material, done) =>
      done(new Mesh(stl.parse(new Uint8Array(readFileSync(file)).buffer), material))
    robot = loader.parse(urdf)
    robot.scale.setScalar(MAIN_BOARD.modelScale)
  })

  const pose = (angles: LegRad[]) => {
    const shown = new ShownRobot(MAIN_BOARD)
    shown.show(angles)
    const { orientation, position } = shown.placement(null)
    robot.quaternion.copy(orientation)
    robot.position.copy(position)
    const names = Object.keys(robot.joints).filter(name => robot.joints[name].jointType !== 'fixed')
    urdfJointOrder(angles.flat()).forEach((angle, i) => robot.joints[names[i]].setJointValue(angle))
    robot.updateMatrixWorld(true)
  }

  const footCentre = (leg: number) =>
    robot.visual[`foot_${leg}`].children[0].getWorldPosition(new Vector3())

  const lowestPoint = (part: Object3D) => {
    let lowest = Infinity
    part.traverse(mesh => {
      if (!(mesh instanceof Mesh)) return
      const vertices = mesh.geometry.attributes.position
      for (let i = 0; i < vertices.count; i++)
        lowest = Math.min(
          lowest,
          mesh.localToWorld(new Vector3().fromBufferAttribute(vertices, i)).y
        )
    })
    return lowest
  }

  it('is as large as the app allows: 1.25 MB, 250 KB compressed, and nothing the model does not name', () => {
    for (const mesh of meshes) expect(existsSync(path.join(folder, mesh)), mesh).toBe(true)
    const files = readdirSync(folder)
    expect(files.sort()).toEqual([...meshes, 'model.urdf'].sort())
    const sizes = files.map(file => statSync(path.join(folder, file)).size)
    const compressed = files.map(file => gzipSync(readFileSync(path.join(folder, file))).length)
    const sum = (values: number[]) => values.reduce((a, b) => a + b, 0)
    expect(sum(sizes)).toBeLessThanOrEqual(1_250_000)
    expect(sum(compressed)).toBeLessThanOrEqual(250_000)
  })

  it("lets every joint reach the firmware's travel", () => {
    for (const leg of LEGS)
      ['coxa', 'femur', 'tibia'].forEach((part, joint) => {
        const { lower, upper } = robot.joints[`${part}_${leg}`].limit
        const [from, to] = MAIN_BOARD.travel[leg][joint]
        expect(lower, `${part}_${leg}`).toBeLessThanOrEqual(rad(from) + 1e-4)
        expect(upper, `${part}_${leg}`).toBeGreaterThanOrEqual(rad(to) - 1e-4)
      })
  })

  it('draws each foot where the kinematics put it, whatever the joints', () => {
    const kinematics = new Kinematics(MAIN_BOARD.legs)
    for (let round = 0; round < 20; round++) {
      // Spread over the travel, each joint of each leg at its own place.
      const angles = LEGS.map(leg =>
        MAIN_BOARD.travel[leg].map(([from, to], joint) => {
          const share = ((round + 1) * (3 * leg + joint + 1) * 0.618034) % 1
          return rad(from + share * (to - from))
        })
      ) as LegRad[]
      pose(angles)
      robot.quaternion.copy(LEVEL)
      robot.position.set(0, 0, 0)
      robot.updateMatrixWorld(true)
      kinematics.forwardKinematics(levelBody(), angles).forEach((foot, leg) => {
        const apart = footCentre(leg).distanceTo(new Vector3(...stanceToScene(foot)))
        expect(apart * MM_PER_UNIT, `leg ${leg}`).toBeLessThan(0.05)
      })
    }
  })

  it('stands with all six feet on the floor', () => {
    pose(LEGS.map(leg => MAIN_BOARD.stand!.slice(3 * leg, 3 * leg + 3).map(rad) as LegRad))
    for (const leg of LEGS)
      expect(
        Math.abs(lowestPoint(robot.visual[`foot_${leg}`]) * MM_PER_UNIT),
        `leg ${leg}`
      ).toBeLessThan(0.1)
    expect(lowestPoint(robot) * MM_PER_UNIT).toBeGreaterThan(-0.1)
  })
})
