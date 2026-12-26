<script lang="ts">
  import { Warning } from '#lib/components/icons/index.ts'
  import { chargeAlarm } from '#lib/robot/power.ts'
  import { powerState } from '#lib/robot/state.ts'

  const alarm = $derived($powerState.stale ? undefined : chargeAlarm($powerState.value))
</script>

{#if alarm}
  <div role="alert" class="alert alert-error sticky top-12 z-20 rounded-none py-2 lg:top-16">
    <Warning class="h-6 w-6 shrink-0" />
    <span>{alarm}</span>
  </div>
{/if}
