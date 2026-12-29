import { expect, test } from '@playwright/test'
import {
  ChargeState,
  ModeData,
  ModesEnum,
  PowerStatus,
  ServoBlock
} from '../../src/lib/platform_shared/message'
import { serveStockRobot, stockRobot } from '../fake-robot/stock'

const base = process.env.BASE_PATH ?? ''

const POWERED = PowerStatus.create({
  switched: true,
  batteryVolts: 7.41,
  legMilliamps: [1190, 0, 0, 1210, 0, 0]
})

test('the controller says why the robot sat down', async ({ page }) => {
  const robot = stockRobot()
  robot.set(ModeData, ModeData.create({ mode: ModesEnum.STAND }))
  robot.set(PowerStatus, POWERED)
  await serveStockRobot(page, robot)
  await page.goto(`${base}/controller`)
  await expect(page.getByRole('combobox', { name: 'Stance', exact: true })).toBeVisible()
  await expect.poll(() => robot.received.some(({ subNotif }) => subNotif?.tag === 322)).toBe(true)

  robot.set(PowerStatus, {
    ...POWERED,
    offs: 1,
    blocked: ServoBlock.SERVO_BLOCK_BATTERY_LOW,
    lastOff: ServoBlock.SERVO_BLOCK_BATTERY_LOW
  })
  await expect(page.getByText('Servos off: the battery is low')).toBeVisible()
})

test('the servo page shows the power, and turns its switch back when the robot refuses', async ({
  page
}) => {
  const robot = stockRobot()
  robot.set(PowerStatus, POWERED)
  await serveStockRobot(page, robot)
  await page.goto(`${base}/peripherals/servo`)
  const power = page.getByLabel('Servo power')
  await expect(power).toContainText('7.41 V')
  await expect(power).toContainText('sum 2.40 A')

  const powered = page.getByLabel('Powered')
  await powered.check()
  robot.set(PowerStatus, {
    ...POWERED,
    offs: 1,
    blocked: ServoBlock.SERVO_BLOCK_USB,
    lastOff: ServoBlock.SERVO_BLOCK_USB,
    legMilliamps: []
  })
  await expect(powered).not.toBeChecked()
  await expect(power).toContainText('No: USB is plugged in')
  await expect(power).toContainText('Not measured')
})

test('the switch of the servo page follows the robot through a restart', async ({ page }) => {
  const robot = stockRobot()
  robot.set(PowerStatus, POWERED)
  const link = await serveStockRobot(page, robot)
  await page.goto(`${base}/peripherals/servo`)
  await expect(page.getByLabel('Servo power')).toContainText('7.41 V')

  const powered = page.getByLabel('Powered')
  await powered.check()
  robot.set(PowerStatus, { ...POWERED, batteryVolts: 7.2 })
  await expect(page.getByLabel('Servo power')).toContainText('7.20 V')
  await expect(powered).toBeChecked()
  robot.set(PowerStatus, { ...POWERED, servosOn: true })
  await expect(powered).toBeChecked()

  link.cut()
  robot.set(PowerStatus, { ...POWERED, batteryVolts: 7.35 })
  await expect(page.getByLabel('Servo power')).toContainText('7.35 V')
  await expect(powered).not.toBeChecked()

  robot.set(PowerStatus, { ...POWERED, servosOn: true })
  await expect(powered).toBeChecked()
})

test('the servo page shows the charge, and what to do when it cannot work', async ({ page }) => {
  const robot = stockRobot()
  const plugged = {
    ...POWERED,
    blocked: ServoBlock.SERVO_BLOCK_USB,
    charge: ChargeState.CHARGE_STATE_CHARGING,
    inputMilliamps: 2500
  }
  robot.set(PowerStatus, plugged)
  await serveStockRobot(page, robot)
  await page.goto(`${base}/peripherals/servo`)
  const power = page.getByLabel('Servo power')
  await expect(power).toContainText('Charging')
  await expect(power).toContainText('At most 2.50 A from USB')
  await expect(power).not.toContainText('Switch the robot off')

  robot.set(PowerStatus, { ...plugged, inputMilliamps: 500, switchOffToCharge: true })
  await expect(power).toContainText('Switch the robot off to charge')

  robot.set(PowerStatus, { ...plugged, charge: ChargeState.CHARGE_STATE_SETTINGS })
  await expect(power).toContainText('does not hold its settings')

  robot.set(PowerStatus, POWERED)
  await expect(power).toContainText('USB is not plugged in')
  await expect(power).not.toContainText('from USB')
})

test('every page says to pull the plug for as long as the charge is not safe', async ({ page }) => {
  const robot = stockRobot()
  robot.set(PowerStatus, { ...POWERED, charge: ChargeState.CHARGE_STATE_SETTINGS })
  await serveStockRobot(page, robot)
  const alarm = page.getByRole('alert').filter({ hasText: 'Pull the USB plug' })
  for (const path of ['/controller', '/system/status', '/']) {
    await page.goto(`${base}${path}`)
    await expect(alarm).toBeVisible()
  }
  robot.set(PowerStatus, { ...POWERED, charge: ChargeState.CHARGE_STATE_CHARGING })
  await expect(alarm).toHaveCount(0)
})

test('any page says once to switch the robot off to charge', async ({ page }) => {
  const robot = stockRobot()
  robot.set(PowerStatus, { ...POWERED, charge: ChargeState.CHARGE_STATE_CHARGING })
  await serveStockRobot(page, robot)
  await page.goto(`${base}/system/status`)
  await expect.poll(() => robot.received.some(({ subNotif }) => subNotif?.tag === 322)).toBe(true)
  const advice = page.getByText('Switch the robot off to charge')
  await expect(advice).toHaveCount(0)
  for (const batteryVolts of [7.4, 7.3])
    robot.set(PowerStatus, {
      ...POWERED,
      charge: ChargeState.CHARGE_STATE_CHARGING,
      switchOffToCharge: true,
      batteryVolts
    })
  await expect(advice).toHaveCount(1)
})

test('a robot that does not switch its supply shows no power', async ({ page }) => {
  await serveStockRobot(page, stockRobot())
  await page.goto(`${base}/peripherals/servo`)
  await expect(page.getByLabel('Powered')).toBeVisible()
  await expect(page.getByLabel('Servo power')).toHaveCount(0)
})
