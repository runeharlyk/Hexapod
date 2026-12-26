<script lang="ts">
  import { onMount } from 'svelte'
  import { Delete, Map as MapIcon, MdiController, Stop } from '#lib/components/icons/index.ts'
  import Advanced from '#lib/components/layout/Advanced.svelte'
  import Field from '#lib/components/layout/Field.svelte'
  import LoadFailure from '#lib/components/layout/LoadFailure.svelte'
  import Section from '#lib/components/layout/Section.svelte'
  import WatchedStatus from '#lib/components/layout/WatchedStatus.svelte'
  import StatusItem from '#lib/components/StatusItem.svelte'
  import { notifications } from '#lib/components/toasts/notifications.ts'
  import { followMap } from '#lib/mapping/map-feed.ts'
  import { CELL_M, CELLS_ACROSS, RoomMap, type Place } from '#lib/mapping/room-map.ts'
  import { isWalking, MAP_STATES, roomWalk, WALK_RISKS, walkLine } from '#lib/mapping/room-walk.ts'
  import { GroundSensorState, MapPose, MapState } from '#lib/platform_shared/message.ts'
  import { mappingState } from '#lib/robot/state.ts'
  import { dataBroker } from '#lib/transport/databroker.ts'
  import MapCanvas from './MapCanvas.svelte'

  const REACH_M = (CELLS_ACROSS * CELL_M) / 2

  const walk = roomWalk()

  let map = $state.raw(new RoomMap())
  let drawn = $state(0)
  let failure = $state<string | null>(null)
  let pose = $state.raw<MapPose | null>(null)
  let x = $state<number | null>(null)
  let y = $state<number | null>(null)
  let busy = $state(false)
  let feed: ReturnType<typeof followMap> | undefined

  const status = $derived($mappingState.value)
  const live = $derived($mappingState.status === 'live')
  const mapping = $derived(status !== undefined && status.map !== MapState.MAP_OFF)
  const placed = $derived(live && status?.map === MapState.MAP_TRACKING)
  const walking = $derived(status !== undefined && isWalking(status))
  const ground = $derived(status?.ground ?? GroundSensorState.GROUND_NO_SENSOR)
  const chosen = $derived(x === null || y === null ? null : { x, y })
  const path = $derived.by((): Place[] => {
    const corners = status?.pathCm ?? []
    return Array.from({ length: corners.length / 2 }, (_, i) => ({
      x: corners[2 * i] / 100,
      y: corners[2 * i + 1] / 100
    }))
  })
  const goal = $derived(walking && status ? { x: status.goalX, y: status.goalY } : chosen)

  onMount(() => {
    const following = followMap(dataBroker, mappingState, (now, why) => {
      map = now
      failure = why
      drawn++
    })
    feed = following
    const unsubscribe = dataBroker.on(MapPose, now => {
      pose = now
      following.heard(now.mapVersion)
    })
    return () => {
      unsubscribe()
      following.stop()
    }
  })

  // Another link may lead to a robot that has started its map anew, on which the last place means nothing.
  $effect(() => {
    if (!live) pose = null
  })

  const run = async (action: () => Promise<unknown>) => {
    busy = true
    try {
      await action()
    } catch (error) {
      notifications.error(error instanceof Error ? error.message : String(error), 6000)
    } finally {
      busy = false
    }
  }

  const clear = () =>
    run(async () => {
      await walk.clear()
      pose = null
      feed?.refresh()
    })

  const pick = (place: Place) => {
    if (walking) return
    x = Number(place.x.toFixed(2))
    y = Number(place.y.toFixed(2))
  }

  const go = (event: SubmitEvent) => {
    event.preventDefault()
    if (chosen) void run(() => walk.goTo(chosen))
  }

  const ms = (us: number) => (us ? `${(us / 1000).toFixed(1)} ms` : 'none yet')
</script>

<Section
  title="Map"
  description="What the robot has drawn of the room from its lidar. It is gone after a restart."
  icon={MapIcon}
>
  {#snippet actions()}
    {#if mapping}
      <button class="btn btn-sm" disabled={busy || !live} onclick={() => run(walk.stop)}>
        Stop mapping
      </button>
    {:else}
      <button
        class="btn btn-primary btn-sm"
        disabled={busy || !live}
        onclick={() => run(walk.start)}
      >
        Start mapping
      </button>
    {/if}
    <button class="btn btn-sm" disabled={busy || !live} onclick={clear}>
      <Delete class="size-4" />
      Clear map
    </button>
  {/snippet}
  <WatchedStatus watched={$mappingState} what="the mapping" rows={1}>
    {#snippet children(value)}
      <p class="text-sm" role="status" aria-label="Mapping">{MAP_STATES[value.map]}</p>
    {/snippet}
  </WatchedStatus>
  {#if failure && live}
    <LoadFailure message="Could not read the map: {failure}" retry={() => feed?.refresh()} />
  {/if}
  <MapCanvas {map} {drawn} {pose} {placed} {path} {goal} {pick} />
  <ul class="text-base-content/70 flex flex-wrap gap-x-4 gap-y-1 text-xs">
    {#each [['bg-base-100', 'free'], ['bg-base-content', 'something stands there'], ['bg-warning', 'low, or bumped into'], ['bg-base-300', 'never seen']] as [colour, meaning] (meaning)}
      <li class="flex items-center gap-1.5">
        <span class="border-base-content/30 size-3 border {colour}"></span>
        {meaning}
      </li>
    {/each}
  </ul>
  <Advanced title="Timing">
    {#if pose}
      <ul class="list">
        <StatusItem
          title="Place"
          description="{pose.x.toFixed(2)} m, {pose.y.toFixed(2)} m, {(
            (pose.yaw * 180) /
            Math.PI
          ).toFixed(0)} deg; {pose.fitPercent} % of the scan fits the map"
        />
        <StatusItem
          title="Last scan"
          description="{ms(pose.scanUs)}, at most {ms(pose.worstScanUs)}; {pose.scansMissed} missed"
        />
        <StatusItem
          title="Widest gap in its view"
          description="ahead {pose.gapAheadDeg} deg, {pose.selfAheadDeg} deg with the robot itself in it; behind {pose.gapBehindDeg} deg, {pose.selfBehindDeg} deg with the robot itself in it"
        />
        <StatusItem title="Last search for a way" description={ms(pose.planUs)} />
        <StatusItem title="Last search for its place" description={ms(pose.searchUs)} />
      </ul>
    {:else}
      <p class="text-base-content/70 text-sm">No scan taken in yet.</p>
    {/if}
  </Advanced>
</Section>

<Section
  title="Walk to a goal"
  description="Click a place on the map, or give it in metres from where the robot stood at the first scan: x to its right, y ahead. The robot must stand or walk."
  icon={MdiController}
>
  {@const line = status && walkLine(status)}
  {#if line}
    <p class="text-sm" role="status" aria-label="Walk">{line}</p>
  {/if}
  <p
    class="text-sm {ground === GroundSensorState.GROUND_UNSEEN ?
      'text-warning'
    : 'text-base-content/70'}"
    role="note"
    aria-label="Risks"
  >
    {WALK_RISKS[ground]}
  </p>
  <form class="grid gap-4" onsubmit={go}>
    <Field label="x [m]" for="goal-x">
      <input
        id="goal-x"
        type="number"
        class="input w-full"
        min={-REACH_M}
        max={REACH_M}
        step="any"
        required
        disabled={walking}
        bind:value={x}
      />
    </Field>
    <Field label="y [m]" for="goal-y">
      <input
        id="goal-y"
        type="number"
        class="input w-full"
        min={-REACH_M}
        max={REACH_M}
        step="any"
        required
        disabled={walking}
        bind:value={y}
      />
    </Field>
    <div class="flex justify-end gap-2">
      {#if walking}
        <button type="button" class="btn btn-error" onclick={() => run(walk.halt)}>
          <Stop class="size-5" />
          Stop
        </button>
      {:else}
        <button type="submit" class="btn btn-primary" disabled={busy || !placed || !chosen}>
          Walk there
        </button>
      {/if}
    </div>
  </form>
</Section>
