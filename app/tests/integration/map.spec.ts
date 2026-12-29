// The map page against the stock robot, whose room (tests/fake-robot/room.ts) answers as the firmware does.
import { expect, test, type Page } from '@playwright/test'
import {
  GroundSensorState,
  MapState,
  MappingStatus,
  ModeData,
  ModesEnum,
  RoomWalkEnd
} from '../../src/lib/platform_shared/message'
import { serveStockRobot, stockRobot } from '../fake-robot/stock'

const base = process.env.BASE_PATH ?? ''

const mapPage = async (page: Page, mode = ModesEnum.STAND) => {
  const robot = stockRobot()
  robot.set(ModeData, ModeData.create({ mode }))
  const link = await serveStockRobot(page, robot)
  await page.goto(`${base}/map`)
  await expect(mapping(page)).toBeVisible()
  return { room: robot.room, ...link }
}

const mapping = (page: Page) => page.getByRole('status', { name: 'Mapping', exact: true })
const walk = (page: Page) => page.getByRole('status', { name: 'Walk', exact: true })
const button = (page: Page, name: string) => page.getByRole('button', { name, exact: true })
const canvas = (page: Page) => page.getByLabel('Map of the room')

// The colour drawn at a share of the canvas's width and height.
const colourAt = (page: Page, across: number, down: number) =>
  canvas(page).evaluate(
    (element, [x, y]) => {
      const map = element as HTMLCanvasElement
      const pen = map.getContext('2d')!
      return [...pen.getImageData(Math.floor(map.width * x), Math.floor(map.height * y), 1, 1).data]
    },
    [across, down]
  )

// The room of 5 x 4 m has its middle at (0.5, 0.5), and half a metre is kept around it: the page shows 6 x 6 m.
const VIEW = { left: -2.5, top: 3.5, side: 6 }
const shareOf = (x: number, y: number): [number, number] => [
  (x - VIEW.left) / VIEW.side,
  (VIEW.top - y) / VIEW.side
]

test('opening the page starts neither the mapping nor a walk', async ({ page }) => {
  const { robot } = await mapPage(page)
  await expect(mapping(page)).toHaveText('The mapping is off.')
  await expect(button(page, 'Walk there')).toBeDisabled()
  await expect.poll(() => robot.requests('mapTilesGet').length).toBeGreaterThan(0)
  expect(robot.requests('mappingControl')).toHaveLength(0)
  expect(robot.requests('roomGoal')).toHaveLength(0)
})

test('draws the map the right way round, and what changes on it', async ({ page }) => {
  const { room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await expect(mapping(page)).toHaveText('The robot knows its place.')
  room.scan(0, 0)

  // The table stands ahead and to the right, so in the upper right of the page.
  const free = () => colourAt(page, ...shareOf(1.6, -0.8))
  await expect.poll(async () => (await free())[3]).toBe(255)
  const table = await colourAt(page, ...shareOf(1.6, 1.2))
  expect(table).not.toEqual(await free())
  expect(await colourAt(page, ...shareOf(-1.6, 1.2))).toEqual(await free())

  room.draw(2, 1.4, -1, 1.8, -0.6)
  room.scan(0, 0)
  await expect.poll(free).toEqual(table)
})

test('walks to the place clicked on, and says how it ended', async ({ page }) => {
  const { robot, room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  room.scan(0, 0)
  await expect.poll(async () => (await colourAt(page, ...shareOf(1, -0.5)))[3]).toBe(255)

  const box = (await canvas(page).boundingBox())!
  const [across, down] = shareOf(1.5, -0.5)
  await canvas(page).click({ position: { x: across * box.width, y: down * box.height } })
  expect(robot.requests('roomGoal')).toHaveLength(0)
  await button(page, 'Walk there').click()
  await expect.poll(() => robot.requests('roomGoal').length).toBe(1)
  const { x, y } = robot.requests('roomGoal')[0].roomGoal!
  expect(x).toBeCloseTo(1.5, 1)
  expect(y).toBeCloseTo(-0.5, 1)

  await expect(walk(page)).toHaveText('Looking for a way.')
  room.walk([0, 0, 80, -20, 150, -50])
  await expect(walk(page)).toHaveText('Walking.')
  room.end(RoomWalkEnd.ROOM_WALK_TOO_MANY_WAYS)
  await expect(walk(page)).toHaveText(
    'Stopped: one way after the other turned out not to lead to the goal.'
  )
  await expect(button(page, 'Stop walk')).toHaveCount(0)
})

test('the robot can be stopped from every page while it walks', async ({ page }) => {
  const { robot, room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await page.getByLabel('x [m]').fill('1')
  await page.getByLabel('y [m]').fill('0.5')
  await button(page, 'Walk there').click()
  await expect(walk(page)).toHaveText('Looking for a way.')
  room.walk([0, 0, 100, 50])

  await page.getByLabel('Open menu').click()
  await page.getByRole('link', { name: 'Controller', exact: true }).click()
  await expect(page).toHaveTitle('Controller')
  await button(page, 'Stop walk').click()
  await expect(button(page, 'Stop walk')).toHaveCount(0)
  expect(robot.requests('goalCancel')).toHaveLength(1)
  expect(room.status.end).toBe(RoomWalkEnd.ROOM_WALK_STOPPED)
})

test('a goal the robot refuses is shown with its reason', async ({ page }) => {
  const { robot, room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await expect(mapping(page)).toHaveText('The robot knows its place.')
  await page.getByLabel('x [m]').fill('1')
  await page.getByLabel('y [m]').fill('0.5')
  robot.set(ModeData, ModeData.create({ mode: ModesEnum.IDLE }))
  await button(page, 'Walk there').click()
  await expect(page.getByText('Only a standing or walking robot takes a goal')).toBeVisible()
  expect(room.status.walkId).toBe(0)
})

test('says before a walk whether low things and drops are seen, and when a walk ended for it', async ({
  page
}) => {
  const { robot, room } = await mapPage(page)
  const risks = page.getByRole('note', { name: 'Risks', exact: true })
  await expect(risks).toContainText('nor a drop such as a stair')
  await expect(risks).not.toContainText('sensor')

  await button(page, 'Start mapping').click()
  const ground = (state: GroundSensorState) =>
    robot.set(MappingStatus, { ...room.status, ground: state })
  ground(GroundSensorState.GROUND_SEEN)
  await expect(risks).toContainText('sees low things and drops')
  await expect(risks).toContainText('within 30 cm of its middle for floor, unchecked')
  await page.getByLabel('x [m]').fill('1')
  await page.getByLabel('y [m]').fill('0.5')
  await button(page, 'Walk there').click()
  room.walk([0, 0, 100, 50])

  ground(GroundSensorState.GROUND_UNSEEN)
  room.end(RoomWalkEnd.ROOM_WALK_GROUND_UNSEEN)
  await expect(walk(page)).toHaveText(
    'Stopped: the sensor that looks at the ground ahead fell silent.'
  )
  await expect(risks).toContainText('sees nothing now')
  await expect(risks).toContainText('nor a drop such as a stair')
  await expect(button(page, 'Walk there')).toBeEnabled()
})

test('takes no goal while the robot does not know its place', async ({ page }) => {
  const { robot } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await page.getByLabel('x [m]').fill('1')
  await page.getByLabel('y [m]').fill('0.5')
  await expect(button(page, 'Walk there')).toBeEnabled()
  robot.set(MappingStatus, MappingStatus.create({ map: MapState.MAP_LOST }))
  await expect(mapping(page)).toContainText('does not know its place')
  await expect(button(page, 'Walk there')).toBeDisabled()
})

test('a walk ends along bare walls, and the page takes the next goal once the robot is sure again', async ({
  page
}) => {
  const { robot, room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await page.getByLabel('x [m]').fill('1')
  await page.getByLabel('y [m]').fill('0.5')
  await button(page, 'Walk there').click()
  await expect(walk(page)).toHaveText('Looking for a way.')
  room.unsure(true)
  await expect(walk(page)).toContainText('unsure how far it has come')
  await expect(mapping(page)).toContainText('within 3 m of a wall across the way')
  await expect(button(page, 'Walk there')).toBeDisabled()

  room.unsure(false)
  await expect(mapping(page)).toHaveText('The robot knows its place.')
  await button(page, 'Walk there').click()
  await expect.poll(() => robot.requests('roomGoal').length).toBe(2)
})

test('Timing shows the widest gaps in the view of the lidar', async ({ page }) => {
  const { room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  await page.getByText('Timing', { exact: true }).click()
  room.scan(0, 0)
  await expect(
    page.getByText(
      'ahead 8 deg, 0 deg with the robot itself in it; behind 10 deg, 4 deg with the robot itself in it',
      { exact: true }
    )
  ).toBeVisible()
})

test('clearing the map empties the page, also while the mapping is off', async ({ page }) => {
  const { room } = await mapPage(page)
  await button(page, 'Start mapping').click()
  room.scan(0, 0)
  await expect.poll(async () => (await colourAt(page, 0.5, 0.5))[3]).toBe(255)
  await button(page, 'Stop mapping').click()
  await expect(mapping(page)).toHaveText('The mapping is off.')
  await button(page, 'Clear map').click()
  await expect.poll(async () => (await colourAt(page, 0.5, 0.5))[3]).toBe(0)
})

test('the walk without the app is off until it is switched on', async ({ page }) => {
  const { robot } = await mapPage(page)
  const alone = page.getByLabel('Walk without the app')
  await expect(alone).not.toBeChecked()
  await alone.check()
  await button(page, 'Save').click()
  await expect(page.getByText('Mapping settings updated.')).toBeVisible()
  expect(robot.held.mappingSettings).toEqual({ walkWithoutApp: true, noOpenStairs: false })
})

test('the robot is told that there are no open stairs only by the user', async ({ page }) => {
  const { robot } = await mapPage(page)
  const none = page.getByLabel('No open stairs here')
  await expect(none).not.toBeChecked()
  await none.check()
  await button(page, 'Save').click()
  await expect(page.getByText('Mapping settings updated.')).toBeVisible()
  expect(robot.held.mappingSettings).toEqual({ walkWithoutApp: false, noOpenStairs: true })
})
