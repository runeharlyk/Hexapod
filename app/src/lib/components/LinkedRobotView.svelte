<script lang="ts">
  import type { ComponentProps } from 'svelte'
  import { robotDesign } from '#lib/robot-design.ts'
  import Visualization from './Visualization.svelte'

  // The robot linked, drawn anew when the link turns out to reach another design than the one shown.
  let props: Omit<ComponentProps<typeof Visualization>, 'design' | 'handles'> = $props()
</script>

{#key $robotDesign.name}
  <Visualization {...props} design={$robotDesign} />
{/key}
