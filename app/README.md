# Hexapod controller

SvelteKit web controller for the hexapod robot.
It drives the robot and shows its telemetry over Web Bluetooth, WebSocket or Web Serial, all carrying the protobuf messages defined in `../platform_shared/*.proto`.

## Commands

Run from this directory with pnpm.

```sh
pnpm install
pnpm dev                # vite dev server, reachable on the LAN (--host)
pnpm build              # static build into build/ (GitHub Pages)
pnpm build:embedded     # build for embedding into the firmware (VITE_USE_HOST_NAME=true)
pnpm check              # svelte-check type checking
pnpm lint               # prettier --check and eslint
pnpm format             # prettier --write
pnpm test:unit          # vitest, single run
pnpm test:integration   # playwright against a production preview
```

`pnpm dev` and both builds first run `pnpm proto`, which regenerates `src/lib/platform_shared/` from the proto files.
It needs a python with `grpcio-tools` on PATH.

## The robots' models

`static/model.xacro` with `static/hex/` is the first robot's model, and `static/main-board/` the new robot's.
The latter is taken over from its CAD's URDF and never edited by hand:

```sh
uv run --no-project python scripts/take_robot_model.py <directory of hexapod.urdf>
```

`src/lib/robot-design.ts` holds each robot's leg figures, a copy of the firmware's, and `tests/unit/robot-design.spec.ts` checks the copy, where the feet are drawn, and that the new robot's files stay within 1.25 MB, 250 KB compressed.

## Build variables

- `BASE_PATH` sets the path the app is served under, for example `/Hexapod` for GitHub Pages.
  Leave it unset when the app is served from the root.
- `VITE_USE_HOST_NAME=true` makes the app talk to the host that served it instead of a saved robot address.
  Use it for the build that the robot hosts itself.

## Transports

Which transport a page can use depends on its origin: an https page gets Bluetooth and USB but no WebSocket or camera, while the robot-hosted http page gets WebSocket and camera but neither Bluetooth nor USB, since both need a secure context.
Chromium 147 and later lift this for a saved robot address: after the local network permission, the https page gets WebSocket and camera too.
See `../docs/connectivity.md` for the full matrix and the reasoning behind it.
