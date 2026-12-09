<script lang="ts">
  import { onMount } from 'svelte'
  import PageShell from '#lib/components/layout/PageShell.svelte'
  import UploadFirmware from './UploadFirmware.svelte'
  import GithubFirmwareManager from './GithubFirmwareManager.svelte'
  import { useFeatureFlags } from '#lib/stores/index.ts'
  import { telemetry } from '#lib/stores/telemetry.ts'
  import { OtaState } from '#lib/platform_shared/message.ts'
  import { otaStatus } from '#lib/robot/state.ts'

  const features = useFeatureFlags()

  const OTA_STATE_NAMES: Record<number, string> = {
    [OtaState.OTA_IDLE]: 'idle',
    [OtaState.OTA_PROGRESS]: 'progress',
    [OtaState.OTA_FINISHED]: 'finished',
    [OtaState.OTA_ERROR]: 'error'
  }

  // An earlier update's end is not shown (robot/state.ts).
  onMount(() =>
    otaStatus.subscribe(value => {
      if (value)
        telemetry.setDownloadOTA({
          status: OTA_STATE_NAMES[value.state] ?? 'idle',
          progress: value.progress,
          error: value.error
        })
    })
  )
</script>

<PageShell>
  {#if $features.download_firmware}
    <GithubFirmwareManager />
  {/if}

  {#if $features.upload_firmware}
    <UploadFirmware />
  {/if}
</PageShell>
