<script lang="ts">
  import { ChargeState, ServoBlock } from '#lib/platform_shared/message.ts'
  import {
    SWITCH_OFF_TO_CHARGE,
    chargeAlarm,
    describeBlock,
    describeCharge
  } from '#lib/robot/power.ts'
  import { powerState } from '#lib/robot/state.ts'

  // Only a robot that switches its servos' supply has any of this to show.
  const power = $derived($powerState.stale ? undefined : $powerState.value)
  const amps = (milliamps: number) => (milliamps / 1000).toFixed(2)
</script>

{#if power?.switched}
  <dl class="grid grid-cols-[auto_1fr] gap-x-4 gap-y-1" aria-label="Servo power">
    <dt class="text-base-content/70">Servos may have power</dt>
    <dd>
      {power.blocked === ServoBlock.SERVO_BLOCK_NONE ?
        'Yes'
      : `No: ${describeBlock(power.blocked)}`}
    </dd>
    {#if power.lastOff !== ServoBlock.SERVO_BLOCK_NONE}
      <dt class="text-base-content/70">Last switched off</dt>
      <dd>{describeBlock(power.lastOff)}</dd>
    {/if}
    <dt class="text-base-content/70">Battery</dt>
    <dd>{power.batteryVolts.toFixed(2)} V</dd>
    <dt class="text-base-content/70">Charge</dt>
    <dd class={{ 'text-error': chargeAlarm(power) }}>
      {describeCharge(power.charge)}
      {#if power.charge !== ChargeState.CHARGE_STATE_UNPLUGGED}
        <p class="text-xs">At most {amps(power.inputMilliamps)} A from USB</p>
      {/if}
      {#if power.switchOffToCharge}
        <p class="text-xs">{SWITCH_OFF_TO_CHARGE}.</p>
      {/if}
    </dd>
    <dt class="text-base-content/70">Leg currents</dt>
    <dd>
      {#if power.legMilliamps.length}
        {power.legMilliamps.map(amps).join(', ')} A (legs 0 to 5), sum
        {amps(power.legMilliamps.reduce((sum, leg) => sum + leg, 0))} A
      {:else}
        Not measured now
      {/if}
    </dd>
  </dl>
{/if}
