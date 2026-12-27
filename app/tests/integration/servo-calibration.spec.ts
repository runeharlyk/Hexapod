import { expect, test, type Page } from '@playwright/test'
import { ServoSettings, type Servo } from '../../src/lib/platform_shared/api'
import { STOCK, serveStockRobot, stockRobot, type StockRobot } from '../fake-robot/stock'

const base = process.env.BASE_PATH ?? ''

const pulses = (robot: StockRobot) =>
  robot.received.flatMap(({ servoPwm }) =>
    servoPwm ? [[servoPwm.servoId, servoPwm.servoPwm]] : []
  )
const saves = (robot: StockRobot) =>
  robot.requests('servoSettingsUpdate').map(r => r.servoSettingsUpdate!.servos)
const saveCentre = (page: Page) => page.getByRole('button', { name: /^Save \d+ as servo/ })

const open = async (page: Page, servoId: number, robot = stockRobot()) => {
  await serveStockRobot(page, robot)
  await page.goto(`${base}/peripherals/servo`)
  await expect(page.getByLabel('Servo 3 centre PWM')).toHaveValue('308')
  await page.locator('#servo-id').fill(String(servoId))
  return robot
}

const withServo = (id: number, change: Partial<Servo>) => {
  const robot = stockRobot()
  const servos = robot.held.servoSettings.servos.map((servo, i) =>
    i === id ? { ...servo, ...change } : servo
  )
  robot.hold('servoSettings', ServoSettings.create({ ...robot.held.servoSettings, servos }))
  return robot
}

test('a joint is stepped straight by eye and its pulse saved as the centre of that servo alone', async ({
  page
}) => {
  const robot = await open(page, 4)
  await expect(page.getByText('Line up by eye: the femur level with the coxa.')).toBeVisible()
  await expect(saveCentre(page)).toBeDisabled()

  await page.getByLabel('Powered').check()
  await expect(saveCentre(page)).toBeDisabled()
  await page.getByRole('button', { name: 'Raise 10', exact: true }).click()
  await expect.poll(() => pulses(robot)).toEqual([[4, 312]])
  await page.getByRole('button', { name: 'Lower 1', exact: true }).click()
  await expect.poll(() => pulses(robot).at(-1)).toEqual([4, 311])

  // An unsaved edit of the table is neither sent nor lost.
  await page.getByLabel('Servo 7 centre PWM').fill('333')
  const before = robot.held.servoSettings.servos
  await saveCentre(page).click()
  await expect(page.getByText('Servo centre saved: servo 4 at 311')).toBeVisible()
  expect(saves(robot)).toEqual([
    before.map((servo, id) => ({
      ...servo,
      conversion: Math.fround(servo.conversion),
      centerPwm: id === 4 ? 311 : servo.centerPwm
    }))
  ])
  await expect(page.getByLabel('Servo 4 centre PWM')).toHaveValue('311')
  await expect(page.getByLabel('Servo 7 centre PWM')).toHaveValue('333')
  expect(pulses(robot)).toHaveLength(2)

  // The next servo starts at its own centre and has to be moved before it can be saved.
  await page.locator('#servo-id').fill('3')
  await expect(page.locator('#servo-pwm')).toHaveValue('308')
  await expect(page.getByText('the hip straight out from the body')).toBeVisible()
  await expect(saveCentre(page)).toBeDisabled()
})

test('a step turns the joint the way it says through a reversed servo', async ({ page }) => {
  const robot = await open(page, 4, withServo(4, { direction: -1 }))
  await page.getByRole('button', { name: 'Raise 10', exact: true }).click()
  await expect.poll(() => pulses(robot)).toEqual([[4, 292]])
})

test('a centre that stands for another pose than straight is not calibrated by eye', async ({
  page
}) => {
  const robot = await open(page, 4, withServo(4, { centerAngle: -25 }))
  await page.getByLabel('Powered').check()
  await page.getByRole('button', { name: 'Raise 1', exact: true }).click()
  await expect.poll(() => pulses(robot)).toHaveLength(1)
  await expect(
    page.getByText('Its centre stands for another pose than straight (centre angle -25)')
  ).toBeVisible()
  await expect(saveCentre(page)).toBeDisabled()
})

test('a centre the robot refuses is reported, and not said to be saved', async ({ page }) => {
  const robot = stockRobot()
  await open(page, 4, robot)
  robot.refuse('servoSettingsUpdate', 400, 'no')
  await page.getByLabel('Powered').check()
  await page.getByRole('button', { name: 'Raise 1', exact: true }).click()
  await saveCentre(page).click()
  await expect(page.getByText('Centre not saved:')).toBeVisible()
  await expect(page.getByText('Servo centre saved')).toHaveCount(0)
})

test("the main board's femur is driven within its travel and centred on safe pulses", async ({
  page
}) => {
  const robot = withServo(4, { centerPwm: 306, direction: -1, conversion: 2 })
  robot.respond('featuresDataRequest', () => ({
    featuresDataResponse: { ...STOCK.features, builtTarget: 'main-board' }
  }))
  await open(page, 4, robot)
  const pulse = page.locator('#servo-pwm')
  await expect(pulse).toHaveAttribute('min', '126')
  await expect(pulse).toHaveAttribute('max', '466')
  await expect(page.getByLabel('Servo 4 centre PWM')).toHaveAttribute('max', '512')

  await page.getByLabel('Powered').check()
  await pulse.fill('462')
  await expect.poll(() => pulses(robot)).toEqual([[4, 462]])
  await page.getByRole('button', { name: 'Lower 10', exact: true }).click()
  await expect.poll(() => pulses(robot).at(-1)).toEqual([4, 466])
  await expect(saveCentre(page)).toBeEnabled()

  // Another client moves the centre and the travel with it: the page shows the travel's end, where nobody drove the servo.
  const servos = robot.held.servoSettings.servos.map((servo, id) =>
    id === 4 ? { ...servo, centerPwm: 280 } : servo
  )
  robot.hold('servoSettings', { ...robot.held.servoSettings, servos })
  await expect(pulse).toHaveAttribute('max', '440')
  await expect(pulse).toHaveValue('440')
  await expect(saveCentre(page)).toBeDisabled()
})
