import type { Readable } from 'svelte/store'
import type { MapTiles, MapTilesGet, MappingStatus } from '#lib/platform_shared/message.ts'
import { ask, type Reply, type RequestLink } from '#lib/transport/reply.ts'
import type { Watched } from '#lib/transport/topics.ts'
import { RoomMap } from './room-map'

export type MapLink = RequestLink<{ mapTilesGet: MapTilesGet }, Reply & { mapTiles?: MapTiles }>

/** The least time between two fetches: the robot draws up to ten times a second, more than is worth sending. */
export const FETCH_MS = 500

/**
 * Keeps a copy of the robot's map: fetches it whole once the mapping's status is live, which is also after a link that
 * dropped, as the robot may have restarted meanwhile, and then the tiles that changed whenever `heard` tells of another
 * version. `show` gets the map after each change and why the last fetch failed, if it did.
 */
export const followMap = (
  link: MapLink,
  status: Readable<Watched<MappingStatus>>,
  show: (map: RoomMap, failure: string | null) => void
) => {
  const map = new RoomMap()
  let known = 0
  let wanted = false
  let live = false
  let fetching: AbortController | undefined
  let pause: ReturnType<typeof setTimeout> | undefined

  const fetchNow = async () => {
    if (!live || fetching || pause) return
    wanted = false
    const aborter = (fetching = new AbortController())
    let failure: string | null = null
    try {
      let from = 0
      let version = known
      do {
        const { mapTiles } = await ask(link, { mapTilesGet: { since: known, from } }, 'the map', {
          signal: aborter.signal
        })
        if (aborter.signal.aborted) return
        if (!mapTiles) throw new Error('the robot answered without a map')
        mapTiles.tiles.forEach(tile => map.take(tile))
        // Of the first reply: a tile that changed while the rest was fetched is newer than it, and comes again.
        if (from === 0) version = mapTiles.version
        from = mapTiles.next
      } while (from !== 0)
      known = version
    } catch (error) {
      if (aborter.signal.aborted) return
      failure = error instanceof Error ? error.message : String(error)
    }
    fetching = undefined
    show(map, failure)
    pause = setTimeout(() => {
      pause = undefined
      if (wanted) void fetchNow()
    }, FETCH_MS)
  }

  const refresh = () => {
    wanted = true
    void fetchNow()
  }

  const drop = () => {
    fetching?.abort()
    fetching = undefined
    clearTimeout(pause)
    pause = undefined
  }

  const unfollow = status.subscribe(watched => {
    const now = watched.status === 'live'
    if (now === live) return
    live = now
    drop()
    if (!live) return
    known = 0
    map.clear()
    refresh()
  })

  return {
    /** The robot's map is at `version`. */
    heard: (version: number) => {
      if (version !== known) refresh()
    },
    /** Something was done to the map that no version may tell of, as while the mapping is off. */
    refresh,
    stop: () => {
      unfollow()
      live = false
      drop()
    }
  }
}
