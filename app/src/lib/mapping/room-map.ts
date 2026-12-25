import type { MapTile } from '#lib/platform_shared/message.ts'

/** What the robot knows of a cell, by the 2 bits it has in MapTile.cells. */
export enum Shown {
  UNSEEN,
  FREE,
  OCCUPIED,
  /** Something the lidar does not see. */
  LOW
}

/** A place in the map's frame, in m: x to the right and y ahead of where the robot stood at the first scan. */
export interface Place {
  x: number
  y: number
}

/** A rectangle of the map's frame, in m. */
export interface Extent {
  left: number
  right: number
  bottom: number
  top: number
}

// firmware/include/mapping/grid.h and map_tiles.h; the origin is the corner the four middle cells share.
export const CELL_M = 0.05
export const CELLS_ACROSS = 400
const TILE = 20
const TILES_ACROSS = CELLS_ACROSS / TILE
const HALF_M = (CELLS_ACROSS * CELL_M) / 2

const cellOf = (m: number) => Math.floor((m + HALF_M) / CELL_M)
const inside = (cell: number) => cell >= 0 && cell < CELLS_ACROSS

/** The robot's map as this app holds it, row by row from the lowest y, each from the lowest x. */
export class RoomMap {
  readonly cells = new Uint8Array(CELLS_ACROSS * CELLS_ACROSS)

  take({ index, cells }: MapTile) {
    const left = (index % TILES_ACROSS) * TILE
    const bottom = Math.floor(index / TILES_ACROSS) * TILE
    for (let i = 0; i < TILE * TILE; i++)
      this.cells[(bottom + Math.floor(i / TILE)) * CELLS_ACROSS + left + (i % TILE)] =
        (cells[i >> 2] >> ((i % 4) * 2)) & 3
  }

  clear() {
    this.cells.fill(Shown.UNSEEN)
  }

  at({ x, y }: Place): Shown {
    const [column, row] = [cellOf(x), cellOf(y)]
    return inside(column) && inside(row) ? this.cells[row * CELLS_ACROSS + column] : Shown.UNSEEN
  }

  /** The smallest rectangle around every cell seen; null while none is. */
  seen(): Extent | null {
    let [left, right, bottom, top] = [CELLS_ACROSS, -1, CELLS_ACROSS, -1]
    for (let row = 0; row < CELLS_ACROSS; row++)
      for (let column = 0; column < CELLS_ACROSS; column++) {
        if (this.cells[row * CELLS_ACROSS + column] === Shown.UNSEEN) continue
        left = Math.min(left, column)
        right = Math.max(right, column)
        bottom = Math.min(bottom, row)
        top = row
      }
    if (right < 0) return null
    return {
      left: left * CELL_M - HALF_M,
      right: (right + 1) * CELL_M - HALF_M,
      bottom: bottom * CELL_M - HALF_M,
      top: (top + 1) * CELL_M - HALF_M
    }
  }
}
