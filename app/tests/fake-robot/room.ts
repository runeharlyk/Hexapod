import {
  MapPose,
  MappingCommand,
  MappingStatus,
  MapState,
  ModeData,
  ModesEnum,
  RoomWalkEnd,
  RoomWalkState,
  type MapTile
} from '../../src/lib/platform_shared/message'
import type { FakeRobot } from './robot'

const CELLS = 400
const TILE = 20
const TILES_A_REPLY = 12
const [FREE, OCCUPIED, LOW] = [1, 2, 3]

const cellOf = (m: number) => Math.floor(m / 0.05) + CELLS / 2

/**
 * The robot's mapping as the firmware answers for it (firmware/include/mapping/room_walk.h and map_tiles.h), with the
 * map of a room of 5 x 4 m drawn at the start and a robot that walks only as far as a test says.
 */
export class FakeRoom {
  private readonly cells = new Uint8Array(CELLS * CELLS)
  private readonly changed = new Uint32Array((CELLS / TILE) ** 2)
  private version = 0

  constructor(private readonly robot: FakeRobot) {
    robot.respond('mappingControl', ({ mappingControl }) => {
      this.control(mappingControl!.command)
      return { empty: {} }
    })
    robot.respond('roomGoal', ({ roomGoal }) => this.goTo(roomGoal!.x, roomGoal!.y))
    robot.respond('goalCancel', () => {
      this.end(RoomWalkEnd.ROOM_WALK_STOPPED)
      return {}
    })
    robot.respond('mapTilesGet', ({ mapTilesGet }) => ({
      mapTiles: this.tiles(mapTilesGet!.since, mapTilesGet!.from)
    }))
  }

  get status() {
    return this.robot.value(MappingStatus)
  }

  /** Draws a filled rectangle, with its corners in m, and counts the change. */
  draw(cell: number, left: number, bottom: number, right: number, top: number) {
    this.version++
    for (let row = cellOf(bottom); row < cellOf(top); row++)
      for (let column = cellOf(left); column < cellOf(right); column++) {
        this.cells[row * CELLS + column] = cell
        this.changed[Math.floor(row / TILE) * (CELLS / TILE) + Math.floor(column / TILE)] =
          this.version
      }
  }

  /** The mapping on and a walk under way, for a picture of the page. */
  show() {
    this.robot.set(ModeData, ModeData.create({ mode: ModesEnum.WALK }))
    this.control(MappingCommand.MAPPING_START)
    this.goTo(2.4, 1.9)
    this.walk([40, -30, 90, 40, 95, 180, 240, 190])
  }

  /** A scan taken in at a place. */
  scan(x: number, y: number, yaw = 0) {
    this.robot.push(
      MapPose,
      MapPose.create({
        x,
        y,
        yaw,
        mapVersion: this.version,
        fitPercent: 94,
        scanUs: 14200,
        worstScanUs: 23900,
        planUs: 61000,
        scansMissed: 2,
        gapAheadDeg: 8,
        selfAheadDeg: 0,
        gapBehindDeg: 10,
        selfBehindDeg: 4
      })
    )
  }

  /** The walk goes on, along a way in cm. */
  walk(pathCm: number[]) {
    this.update({ walk: RoomWalkState.ROOM_WALK_WALKING, pathCm })
  }

  end(end: RoomWalkEnd) {
    if (this.status.end !== RoomWalkEnd.ROOM_WALK_UNDER_WAY || this.status.walkId === 0) return
    this.update({ walk: RoomWalkState.ROOM_WALK_ENDED, end, pathCm: [] })
  }

  /** It walks along bare walls, or comes to where it can place itself again. */
  unsure(is: boolean) {
    if (is) this.end(RoomWalkEnd.ROOM_WALK_PLACE_UNSURE)
    this.update({ map: is ? MapState.MAP_UNSURE : MapState.MAP_TRACKING })
  }

  private update(change: Partial<MappingStatus>) {
    this.robot.set(MappingStatus, { ...this.status, ...change })
  }

  private control(command: MappingCommand) {
    if (command === MappingCommand.MAPPING_CLEAR) {
      this.end(RoomWalkEnd.ROOM_WALK_PLACE_LOST)
      this.cells.fill(0)
      this.changed.fill(++this.version)
    } else if (command === MappingCommand.MAPPING_STOP) {
      this.end(RoomWalkEnd.ROOM_WALK_MAPPING_OFF)
      this.update({ map: MapState.MAP_OFF })
    } else {
      if (this.version === 0) this.furnish()
      this.update({ map: this.steps() ? MapState.MAP_TRACKING : MapState.MAP_PAUSED })
    }
  }

  private steps() {
    return [ModesEnum.STAND, ModesEnum.WALK].includes(this.robot.value(ModeData).mode)
  }

  private furnish() {
    this.draw(OCCUPIED, -2, -1.5, 3, 2.5)
    this.draw(FREE, -1.9, -1.4, 2.9, 2.4)
    this.draw(OCCUPIED, 1.2, 0.8, 2, 1.6)
    this.draw(LOW, -1, 1.5, -0.8, 1.7)
  }

  private goTo(x: number, y: number) {
    const refuse = (statusCode: number, errorMessage: string) => ({
      statusCode,
      errorMessage,
      mappingStatus: this.status
    })
    if (Math.abs(x) >= 10 || Math.abs(y) >= 10) return refuse(400, 'The goal is off the map')
    if (!this.steps()) return refuse(409, 'Only a standing or walking robot takes a goal')
    if (this.status.map === MapState.MAP_UNSURE)
      return refuse(409, 'The robot is unsure of its place along the walls')
    if (this.status.map !== MapState.MAP_TRACKING)
      return refuse(409, 'The robot does not know its place on a map')
    this.update({
      walk: RoomWalkState.ROOM_WALK_WAITING,
      end: RoomWalkEnd.ROOM_WALK_UNDER_WAY,
      walkId: this.status.walkId + 1,
      goalX: x,
      goalY: y,
      newWays: 0,
      pathCm: []
    })
    return { statusCode: 202, mappingStatus: this.status }
  }

  tiles(since: number, from: number) {
    const tiles: MapTile[] = []
    for (let index = from; index < this.changed.length; index++) {
      if (this.changed[index] <= since) continue
      if (tiles.length === TILES_A_REPLY) return { version: this.version, tiles, next: index }
      const across = CELLS / TILE
      const cells = new Uint8Array((TILE * TILE) / 4)
      for (let i = 0; i < TILE * TILE; i++) {
        const row = Math.floor(index / across) * TILE + Math.floor(i / TILE)
        const column = (index % across) * TILE + (i % TILE)
        cells[i >> 2] |= this.cells[row * CELLS + column] << ((i % 4) * 2)
      }
      tiles.push({ index, cells })
    }
    return { version: this.version, tiles, next: 0 }
  }
}
