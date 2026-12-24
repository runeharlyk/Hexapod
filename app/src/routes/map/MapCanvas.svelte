<script lang="ts">
  import { on } from 'svelte/events'
  import type { MapPose } from '#lib/platform_shared/message.ts'
  import {
    CELL_M,
    CELLS_ACROSS,
    Shown,
    type Extent,
    type Place,
    type RoomMap
  } from '#lib/mapping/room-map.ts'
  import { daisyColor } from '#lib/utilities/index.ts'

  interface Props {
    map: RoomMap
    /** Counts the changes to the map, which is changed in place. */
    drawn: number
    pose: MapPose | null
    /** Whether the pose is where the robot is now, rather than where it was last known to be. */
    placed: boolean
    /** The corners of the way, from the robot to the goal. */
    path: Place[]
    goal: Place | null
    pick: (place: Place) => void
  }

  const { map, drawn, pose, placed, path, goal, pick }: Props = $props()

  const MARGIN_M = 0.5
  const LEAST_M = 4
  const HALF_M = (CELLS_ACROSS * CELL_M) / 2
  const ROBOT_M = 0.18

  let canvas: HTMLCanvasElement
  let width = $state(0)
  let themes = $state(0)

  const seen = $derived.by(() => {
    void drawn
    return map.seen()
  })

  // A square around all there is to show, so that nothing is stretched.
  const view = $derived.by((): Extent => {
    const shown = [...path, ...(goal ? [goal] : []), ...(pose ? [pose] : [])]
    const xs = [...shown.map(p => p.x), ...(seen ? [seen.left, seen.right] : [])]
    const ys = [...shown.map(p => p.y), ...(seen ? [seen.bottom, seen.top] : [])]
    const [left, right] = xs.length ? [Math.min(...xs), Math.max(...xs)] : [0, 0]
    const [bottom, top] = ys.length ? [Math.min(...ys), Math.max(...ys)] : [0, 0]
    const half = Math.max(LEAST_M, right - left + 2 * MARGIN_M, top - bottom + 2 * MARGIN_M) / 2
    const [x, y] = [(left + right) / 2, (bottom + top) / 2]
    return { left: x - half, right: x + half, bottom: y - half, top: y + half }
  })

  // The menu's theme switch is a daisyUI theme-controller checkbox; without it the theme follows the system.
  $effect(() => {
    const scheme = window.matchMedia('(prefers-color-scheme: dark)')
    const stopScheme = on(scheme, 'change', () => themes++)
    const stopSwitch = on(document, 'change', event => {
      if ((event.target as Element).matches('.theme-controller')) themes++
    })
    return () => {
      stopScheme()
      stopSwitch()
    }
  })

  // One pixel a cell, with the highest y first as on the screen; the canvas scales it.
  const image = document.createElement('canvas')
  image.width = image.height = CELLS_ACROSS

  // A colour of the theme, in whatever notation, as the four bytes of a pixel.
  const bytesOf = (pen: CanvasRenderingContext2D, colour: string) => {
    pen.clearRect(0, 0, 1, 1)
    pen.fillStyle = colour
    pen.fillRect(0, 0, 1, 1)
    return pen.getImageData(0, 0, 1, 1).data
  }

  $effect(() => {
    void [drawn, themes]
    const pen = image.getContext('2d', { willReadFrequently: true })!
    const colours: Partial<Record<Shown, Uint8ClampedArray>> = {
      [Shown.FREE]: bytesOf(pen, daisyColor('base-100')),
      [Shown.OCCUPIED]: bytesOf(pen, daisyColor('base-content')),
      [Shown.LOW]: bytesOf(pen, daisyColor('warning'))
    }
    const pixels = pen.createImageData(CELLS_ACROSS, CELLS_ACROSS)
    map.cells.forEach((cell, i) => {
      const colour = colours[cell as Shown]
      if (!colour) return
      const row = CELLS_ACROSS - 1 - Math.floor(i / CELLS_ACROSS)
      pixels.data.set(colour, (row * CELLS_ACROSS + (i % CELLS_ACROSS)) * 4)
    })
    pen.putImageData(pixels, 0, 0)
  })

  $effect(() => {
    void [drawn, themes]
    const side = Math.round(width * window.devicePixelRatio)
    if (!side) return
    if (canvas.width !== side) canvas.width = canvas.height = side
    const pen = canvas.getContext('2d')!
    const scale = side / (view.right - view.left)
    const x = (m: number) => (m - view.left) * scale
    const y = (m: number) => (view.top - m) * scale
    const line = Math.max(2, side / 250)
    pen.clearRect(0, 0, side, side)
    pen.imageSmoothingEnabled = false
    pen.drawImage(image, x(-HALF_M), y(HALF_M), 2 * HALF_M * scale, 2 * HALF_M * scale)

    pen.strokeStyle = pen.fillStyle = daisyColor('primary')
    pen.lineWidth = line
    pen.beginPath()
    path.forEach(corner => pen.lineTo(x(corner.x), y(corner.y)))
    pen.stroke()
    if (goal) {
      pen.beginPath()
      pen.arc(x(goal.x), y(goal.y), 3 * line, 0, 2 * Math.PI)
      pen.stroke()
      pen.beginPath()
      pen.arc(x(goal.x), y(goal.y), line, 0, 2 * Math.PI)
      pen.fill()
    }
    if (pose) {
      // An arrow head pointing ahead: +y of the body, turned counter-clockwise by the yaw.
      pen.save()
      pen.translate(x(pose.x), y(pose.y))
      pen.rotate(-pose.yaw)
      pen.scale(ROBOT_M * scale, -ROBOT_M * scale)
      pen.globalAlpha = placed ? 1 : 0.4
      pen.fillStyle = daisyColor('error')
      pen.beginPath()
      pen.moveTo(0, 1)
      pen.lineTo(0.75, -0.8)
      pen.lineTo(0, -0.4)
      pen.lineTo(-0.75, -0.8)
      pen.closePath()
      pen.fill()
      pen.restore()
    }
  })

  const picked = (event: MouseEvent) => {
    const box = canvas.getBoundingClientRect()
    const metres = (view.right - view.left) / box.width
    pick({
      x: view.left + (event.clientX - box.left) * metres,
      y: view.top - (event.clientY - box.top) * metres
    })
  }
</script>

<!-- The goal's two fields do what a click does, for whoever cannot click a place. -->
<canvas
  bind:this={canvas}
  bind:clientWidth={width}
  class="border-base-300 bg-base-300 rounded-box aspect-square w-full cursor-crosshair border"
  aria-label="Map of the room"
  onclick={picked}
></canvas>
