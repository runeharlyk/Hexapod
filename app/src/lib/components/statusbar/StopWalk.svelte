<script lang="ts">
  import { Stop } from '#lib/components/icons/index.ts'
  import { notifications } from '#lib/components/toasts/notifications.ts'
  import { isWalking, roomWalk } from '#lib/mapping/room-walk.ts'
  import { mappingState } from '#lib/robot/state.ts'

  // On every page, as the robot walks on while the user looks at another.
  const walk = roomWalk()

  const walking = $derived($mappingState.value !== undefined && isWalking($mappingState.value))

  const stop = async () => {
    try {
      await walk.halt()
    } catch (error) {
      notifications.error(error instanceof Error ? error.message : String(error), 6000)
    }
  }
</script>

{#if walking && !$mappingState.stale}
  <button class="btn btn-error btn-sm whitespace-nowrap" onclick={stop}>
    <Stop class="size-4" />
    Stop walk
  </button>
{/if}
