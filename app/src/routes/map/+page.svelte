<script lang="ts">
  import RequiresRobot from '#lib/components/RequiresRobot.svelte'
  import PageShell from '#lib/components/layout/PageShell.svelte'
  import MappingSetting from './MappingSetting.svelte'
  import Room from './Room.svelte'
</script>

<PageShell>
  <RequiresRobot>
    <Room />
    <MappingSetting />
  </RequiresRobot>
</PageShell>
