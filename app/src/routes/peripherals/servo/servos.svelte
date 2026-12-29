<script lang="ts">
  import { MotorOutline } from '#lib/components/icons/index.ts'
  import Field from '#lib/components/layout/Field.svelte'
  import Section from '#lib/components/layout/Section.svelte'
  import { onServosOff, onServosSwitched } from '#lib/robot/power.ts'
  import { powerState } from '#lib/robot/state.ts'
  import { throttler as Throttler } from '#lib/utilities/index.ts'
  import { dataBroker } from '#lib/transport/databroker.ts'
  import { ServoPWMData, ServoStateData } from '#lib/platform_shared/message.ts'
  import {
    JOINT_NAMES,
    LEG_NAMES,
    drivenPulseRange,
    jointByEye,
    servoJoint
  } from '#lib/calibration/leg-pose.ts'
  import { ServoSettings } from '#lib/platform_shared/api.ts'
  import { robotDesign } from '#lib/robot-design.ts'
  import { topicSource } from '#lib/robot/settings-sources.ts'
  import ServoPower from './ServoPower.svelte'
  import { centreServos } from '#lib/servo-centre.ts'
  import { notifications } from '#lib/components/toasts/notifications.ts'

  let active = $state(false)
  $effect(() => onServosSwitched(powerState, on => (active = on)))
  $effect(() => onServosOff(powerState, () => (active = false)))
  $effect(() => {
    if (!active) driven = false
  })

  let { pwm = $bindable(), servoId = $bindable() } = $props()

  const throttler = new Throttler()

  const calibration = topicSource(ServoSettings, {
    what: 'the servo calibration',
    saved: 'Servo centre saved',
    update: value => ({ servoSettingsUpdate: value }),
    together: []
  })
  const { watched } = calibration
  const servo = $derived($watched.value?.servos[servoId])

  // Whether the powered servo was sent the pulse shown, so that it is the servo's own and may be saved as its centre.
  let driven = $state(false)

  // A chosen servo starts at its stored centre, not at the pulse of the servo before it.
  let shownServo = -1
  $effect(() => {
    if (!servo || shownServo === servoId) return
    shownServo = servoId
    showCentre()
  })
  const showCentre = () => {
    driven = false
    if (servo) pwm = Math.round(servo.centerPwm)
  }

  const activateServo = () => dataBroker.emit(ServoStateData, { active: true })
  const deactivateServo = () => dataBroker.emit(ServoStateData, { active: false })

  const selected = $derived(servoJoint(servoId))

  const byEye = $derived(jointByEye(servoId))

  // A pulse beyond the chosen servo's is pulled in, so the page never shows one the robot would not drive.
  const pulseRange = $derived(drivenPulseRange(servo, servoId, $robotDesign))
  $effect(() => {
    const [low, high] = pulseRange
    if (pwm >= low && pwm <= high) return
    pwm = Math.min(high, Math.max(low, pwm))
    driven = false
  })

  // Every servo to its calibrated centre, the pose to line the joints up in; the robot does it only while it idles.
  let centring = $state(false)
  const centreAll = async () => {
    centring = true
    const result = await centreServos()
    centring = false
    if (result.ok) {
      showCentre()
      notifications.success('Every servo turns to its centre pulse', 3000)
    } else notifications.error(`Servos not centred: ${result.error}`, 5000)
  }

  const updatePWM = () => {
    const pulse = { servoId, servoPwm: pwm }
    shownServo = servoId
    driven = active
    throttler.throttle(() => dataBroker.emit(ServoPWMData, pulse), 10)
  }

  const step = (pulses: number) => {
    const [low, high] = pulseRange
    pwm = Math.min(high, Math.max(low, pwm + pulses))
    updatePWM()
  }

  // Named for the motion, so pressing one also shows whether the servo's direction is right.
  const steps = $derived.by(() => {
    const direction = servo?.direction ?? 1
    return [
      { motion: byEye.up, pulses: 10 * direction },
      { motion: byEye.up, pulses: direction },
      { motion: byEye.down, pulses: -direction },
      { motion: byEye.down, pulses: -10 * direction }
    ]
  })

  const saveLabel = $derived(`Save ${pwm} as servo ${servoId}'s centre`)

  // Why the pulse may not become the centre. Straight is what the page asks for, so a servo whose centre means another
  // angle would be calibrated wrong by it.
  const hindrance = $derived(
    !servo ? 'The calibration has not been read yet.'
    : servo.centerAngle !== 0 ?
      `Its centre stands for another pose than straight (centre angle ${Number(servo.centerAngle.toFixed(2))}): use the table below.`
    : !active ? 'Switch Powered on first.'
    : !driven ? 'Move the servo first; one that is straight at its stored centre needs no saving.'
    : ''
  )

  // Only this servo's centre changes: the table's unsaved edits are neither sent nor lost.
  const saveCentre = async () => {
    const stored = $watched.value
    if (!stored) return
    const saved = { servoId, pwm }
    const servos = stored.servos.map((servo, id) =>
      id === saved.servoId ? { ...servo, centerPwm: saved.pwm } : servo
    )
    try {
      await calibration.write({ ...stored, servos })
      notifications.success(`${calibration.saved}: servo ${saved.servoId} at ${saved.pwm}`, 5000)
    } catch (error) {
      notifications.error(
        `Centre not saved: ${error instanceof Error ? error.message : String(error)}`,
        5000
      )
    }
  }
</script>

<Section
  title="Drive a servo"
  description="Moves one servo to a pulse while it is powered, to find its centre."
  icon={MotorOutline}
>
  {#snippet footer()}
    <span class="text-base-content/70 self-center text-xs">
      In IDLE: every servo to its calibrated centre pulse
    </span>
    <button class="btn" disabled={centring} onclick={centreAll}>Centre all servos</button>
  {/snippet}
  <div class="grid gap-4 text-sm">
    <Field label="Servo" for="servo-id">
      <input
        id="servo-id"
        class="range range-sm w-full"
        type="range"
        min="0"
        max="17"
        step="1"
        bind:value={servoId}
      />
      <p class="mt-1 text-xs">
        {servoId}: {LEG_NAMES[selected.leg]}
        {JOINT_NAMES[selected.joint].toLowerCase()}
      </p>
    </Field>
    <Field label="Pulse" for="servo-pwm">
      <input
        id="servo-pwm"
        class="range range-sm w-full"
        type="range"
        min={pulseRange[0]}
        max={pulseRange[1]}
        bind:value={pwm}
        oninput={updatePWM}
      />
      <p class="mt-1 font-mono text-xs">{pwm}</p>
      <div class="mt-2 flex flex-wrap gap-2">
        {#each steps as { motion, pulses } (pulses)}
          <button type="button" class="btn btn-sm" onclick={() => step(pulses)}>
            {motion}
            {Math.abs(pulses)}
          </button>
        {/each}
      </div>
      <p class="mt-1 text-xs opacity-70">
        In pulses. If the joint moves the other way than a button says, toggle its direction in the
        table below and save it.
      </p>
    </Field>
    <Field label="Powered" for="servo-active">
      <input
        id="servo-active"
        type="checkbox"
        class="toggle"
        bind:checked={active}
        onchange={e => (e.currentTarget.checked ? activateServo() : deactivateServo())}
      />
    </Field>
    <Field label="Centre" for="servo-centre">
      <p class="mb-2">Line up by eye: {byEye.straight}.</p>
      <button
        id="servo-centre"
        type="button"
        class="btn btn-sm btn-primary"
        aria-label={saveLabel}
        disabled={hindrance !== '' || $watched.pending}
        onclick={saveCentre}
      >
        {saveLabel}
      </button>
      <p class="mt-1 text-xs opacity-70">
        {#if servo}Stored centre {Math.round(servo.centerPwm)}.{/if}
        {hindrance}
      </p>
    </Field>
    <ServoPower />
  </div>
</Section>
