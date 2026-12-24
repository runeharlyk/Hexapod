# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

A 6-legged (18-servo) hexapod robot built on an ESP32-S3. The repo has three independent but related parts:

- **`firmware/`** — ESP32 firmware (C++ on ESP-IDF 6.1, built with PlatformIO via the pioarduino platform fork). Runs the gait engine, kinematics, sensor reading, and the WiFi/BLE/WebSocket communication stack. This is the source of truth for gait and mode.
- **`app/`** — SvelteKit web controller (TypeScript). Deployed to GitHub Pages, also embeddable into the firmware. Talks to the robot over BLE or WebSocket using protobuf messages generated from `platform_shared/*.proto`.
- **`simulation/`** — Python MuJoCo simulation + RL training (`train_mj.py`) for sim-to-real transfer to the robot; managed with `uv`. A trained policy is exported to a dependency-free C++ header (`export_policy.py`) and embedded in the firmware (`WALK_NN` mode).

The root `animations/` directory is the bundled animation library (JSON in the `platform_shared/animation.proto` schema) shared by all three platforms.

The NumPy kinematics/gait (`simulation/src/robot/firmware_gait.py`) is a faithful port of the firmware kinematics/gait (`firmware/include/kinematics.h`, `gait.h`) that the research training modes run on — when changing motion math, keep both in sync.
The deployed modes (`residual_pure`, `residual_gait`) train on the firmware's own WALK_NN path instead, through the native library (`simulation/src/sim/firmware_policy.py`, `firmware/host/policy_api.cpp`).
Replay, the speed model and the Python `Robot`'s simulation run no port: `src/sim/firmware_loop.py` drives MuJoCo with the firmware's own code, built as a native library by `src/sim/virtual_robot.py` on first use (a C++20 compiler as `$CXX`, else `g++`).

## Commands

### Firmware (run from repo root)
```sh
pio run                         # build the default env, esp32-wroom-camera (ESP32-S3 WROOM cam)
pio run -e main-board           # build for the new robot's board, which exists only as a drawing
pio run -e main-board-bench     # the same with the commands of its first power-on (simulation/main_board_bench.py)
pio run -e main-board-measure   # the same with a record of the servos' currents (simulation/main_board_currents.py)
pio run -t upload               # build + flash firmware
pio run -t uploadfs             # build + flash the LittleFS filesystem image (firmware/data -> /config etc.)
pio test -e native              # host unit tests for the gait/kinematics math (firmware/test/)
pio device monitor              # serial monitor @ 115200 with esp32 exception decoder
```
`pio` on PATH may be an older PlatformIO core that the pioarduino platform rejects; use `~/.platformio/penv/Scripts/pio` (>= 6.2.0). After switching platform versions, clear `.pio/build/<env>` — a stale `CMakeCache.txt` points at tool paths that no longer exist.

The `native` test env needs a C++20 host compiler on PATH (`g++` >= 10, or set `CXX`); `utils/math_utils.h` falls back to a portable matrix multiply when ESP-DSP is absent.

Three pre-scripts run on every firmware build.
`firmware/scripts/pre_build.py` regenerates the nanopb sources from `platform_shared/*.proto` (needs python with `grpcio-tools`), and `firmware/scripts/pack_animations.py` packs the root `animations/*.json` into `firmware/data/animations/*.pb` for the LittleFS image.
`firmware/scripts/build_app.py` bakes the Svelte app into `firmware/include/WWWData.h` when `EMBED_WEBAPP=1`.
By default `EMBED_WEBAPP=0` (see `firmware/features.ini`), so the app is served separately and the firmware build does not require Node.

### Web app (run from `app/`)
```sh
pnpm install
pnpm dev                # vite dev server (--host)
pnpm build              # production build -> app/build (used for GitHub Pages deploy)
pnpm build:embedded     # build with VITE_USE_HOST_NAME=true (for embedding into firmware)
pnpm virtual-robot      # compile the firmware's motion code to WebAssembly for the simulation view (needs Emscripten; also run by dev/build, and by test:unit when its inputs changed)
pnpm check              # svelte-check type checking
pnpm lint               # prettier --check + eslint
pnpm format             # prettier --write
pnpm test               # integration (playwright) + unit (vitest)
pnpm test:unit          # vitest only, after rebuilding a virtual robot older than its firmware sources (without Emscripten only the suites that load it fail, naming the changed sources)
pnpm test:unit <file>   # run a single test file, e.g. tests/unit/throttler.spec.ts
pnpm test:integration   # playwright only
pnpm screenshots        # capture the settings-style pages against the stock fake robot (tests/screenshots; SHOT_DIR, SHOT_LABEL, SHOT_PAGES, SHOT_THEMES)
```

### Simulation (run from `simulation/`, managed with `uv`)
```sh
uv sync                                      # install deps (MuJoCo + Stable-Baselines3 + torch)
uv run python src/resources/build_model.py   # regenerate MuJoCo model.xml from firmware geometry
uv run python replay_gait.py                 # replay the classical firmware gait in MuJoCo (no RL)
uv run python train_mj.py --smoke            # RL training (SB3 PPO); drop --smoke for a full run
uv run python eval_policy.py --run <name>    # evaluate / visualize a trained policy
uv run python export_policy.py --run <name>  # export trained actor as a C++ header for the firmware
uv run python optimize_gait.py               # retune analytic command->gait coefficients
uv run pytest -q                             # firmware/sim gait parity tests (tests/test_firmware_gait_parity.py)
uv run python check_animation.py             # run every bundled animation through the servo model
uv run python gen_animation_fixtures.py      # regenerate the animation parity fixtures
uv run python scripts/compile_protos.py      # regenerate src/platform_shared/animation_pb2.py (also runs on first import)
uv run python lidar_load_test.py --robot <ip> # what the lidar costs the robot: RAM and control overruns, PASS or FAIL
uv run python robot_animate.py --port <COMx> <command>  # upload/validate/play/stop/watch animations over native USB
```
See `simulation/README.md` for the full control-mode and training-flag reference.

## Firmware architecture

`docs/firmware.md` is the firmware architecture: tasks, EventBus, motion pipeline, transports, persistence, OTA, RAM budget and core-dump decoding, with the file for each component.
Read it before changing the firmware; what follows is only what an agent needs on top of it.

- Discarding the `Handle` that `EventBus<T>::subscribe()` returns unsubscribes on that line, silently; store it in a member, or use `consume()` for a program-lifetime subscription.
- EventBus workers run on PSRAM stacks, so a subscriber must never touch flash (no LittleFS or NVS read or write); hand such work to another task.
- New dynamic state for the app follows the observable-state pattern: the producer publishes on change, `observeStatus<T>()` in `firmware/src/transport_setup.cpp` bridges it, its entry in its `TOPICS` (and in `platform_shared/topics.json`) answers a subscribe with the current value and an ack, and the app follows that snapshot and the pushes.
  An owner never pushes while holding a lock its snapshot reads under.
  Never a timer push.
  The six settings groups are state topics too, written by their update request; a push replaces the whole group (`firmware/include/settings/settings_topics.h`).
- `MOTION_STATE` crosses the wire as its `ModesEnum` value and `GaitType` as its position, so firmware and app must be deployed together when those enums change.
  `MOTION_STATE`'s values are explicit because the proto reserves POSE's 2 (`firmware/include/motion_state_wire.h`, the app's `modeToWire`/`modeFromWire` in `app/src/lib/motion.ts`); never reuse 2 or close the gap.
  `simulation/tests/test_wire_golden.py` fails on any renumbered enum value or field until `simulation/gen_wire_golden.py` regenerates `platform_shared/wire_golden.json`.
- The new robot's legs (`-e main-board`) are in `firmware/include/leg_design.h`; take a joint's travel, sign and centre angle through `jointTravel()`, `factoryDirection()` and `factoryCentreAngle()`, never from the first robot's constants.
- Never hand-edit `firmware/include/gait_tuned.h` (from `simulation/export_gait.py`), `firmware/include/gait_envelope.h` (from `simulation/export_envelope.py`) or `firmware/include/policy/hexapod_policy.h` (from `simulation/export_policy.py`); regenerate them.
  The same holds for `firmware/include/gait_climb.h` (from `simulation/export_climb.py`) and `firmware/include/gait_new_legs.h` (from `simulation/export_new_gaits.py`).
- Internal DMA RAM is the binding limit: measure with `logHeap()`, not `esp_get_free_heap_size()`, and delete the generated `sdkconfig.esp32-wroom-camera` after editing `sdkconfig.defaults`, or the change is silently ignored.
- The Arduino-only classic-ESP32 envs were removed with the IDF port; recover them from the `main` branch if a classic ESP32 is needed again.
  No TensorFlow Lite or ESP-DL component is part of the build (a local `firmware/components/esp-dl/` clone is gitignored and unreferenced).

## Web app architecture

SvelteKit (Svelte 5) + Tailwind/daisyUI, static-adapter SPA. Routes under `app/src/routes/` map to controller, `animations` (library and editor), `map` (the robot's map and a walk to a goal on it, `app/src/lib/mapping/`), connection, bluetooth, per-peripheral settings (servo/imu/camera/i2c), `wifi/*` (sta/ap/mdns) and `system/*` (status/filesystem/metrics/update) pages. `app/src/lib/` holds the shared logic: `transport/` (BLE, WebSocket and Web Serial byte-pipe implementations of `ITransport`, plus `databroker.ts` for tag-based pub/sub over the one active transport (serial > websocket > ble), `request()` correlation RPC and ping/pong, and `reply.ts`, whose `ask()` is the one reading of a reply: an answer, firmware too old for the request (a 501, which the firmware answers only to a request it does not know; up to v0.1.1 a bare 400 to a request without fields), a refusal, a timeout or a dropped link), `proto-api.ts` (`resolveUrl` and IP helpers for the HTTP endpoints), `kinematic.ts` (the forward kinematics, which the firmware has none of, for drawing the robot from joint angles; tests check it against the firmware's inverse kinematics; the 3D view and the simulation view animate the robot with the firmware's own code, `simulation/virtual-robot.ts`), `sceneBuilder.ts` + `Visualization.svelte` (three.js URDF rendering; its panel poses only the drawn model and only the controller changes the mode; the controller page's view alone, while the robot idles over a link, sends a joint dragged with the pointer to its servo, `joint-drive.ts` and `joint-drag.ts`; `LinkedRobotView.svelte` draws the robot linked, by the board its firmware names in the feature list, from `robot-design.ts`, while the simulation view and the animation editor always show the first robot, the only one whose firmware the app is built with), and `stores/` for app state. The controller sends `Command` messages and subscribes to telemetry by message tag, and shows each mode's own controls only (`mode-controls.ts`).
Every settings-style page is built from `app/src/lib/components/layout/`: `PageShell` lays out a page of `Section`s or of `Card`s, `SettingsForm` with `settings.svelte.ts` reads a group of settings once, edits it as a draft, saves it through the browser's checks of each `Field` and asks before a dirty draft is left, and `Advanced` folds the rarer fields; charts are `lib/components/LineChart.svelte`.
The Playwright tests and `pnpm screenshots` run these pages against the stock fake robot (`app/tests/fake-robot/stock.ts`), which stores, redacts and refuses settings as the firmware does.
The app's protobuf types are generated by ts-proto (`app/scripts/compile_protos.js`, output in `app/src/lib/platform_shared/`, gitignored) as a build pre-step; `request()` correlation calls time out after 15 s.
A state topic (`platform_shared/topics.json`) is followed with `watch()` (`app/src/lib/robot/watch.ts`): its value from the robot's snapshot and pushes, with a status (`subscribing`, `live`, `error`) and `stale` after a drop; `robot/state.ts` holds the layout's, and `robotData.reset()` (`robot/data.ts`) forgets them, the feature flags and the scans when the user chooses a robot.
While no link is up an action fails at once, a settings write waits 3 s and a read waits out its timeout (`transport/request-kinds.ts`); motion (sticks, heartbeat, preview poses, dragged joints) goes out through `emitVolatile`: while a write is under way only the newest frame of each kind, each servo's for the joints, waits for it (`transport/latest-frames.ts`), and nothing waits for a link that is down.
`app/src/lib/animation/` holds the animation document model (a TS port of `simulation/src/robot/animation.py`'s validator) and `engine.ts`, which runs the firmware's evaluator and player compiled to WebAssembly; it is tested against the shared fixtures in `animations/fixtures/` and backs the `/animations` route's library and editor.

## Further documentation

- `docs/connectivity.md` — how the app reaches the robot: the browser origin constraints that gate every transport, provisioning options, the `NET_STATUS`/`NET_COMMAND` topics, and the ranked plan. **Read before proposing any connection flow.**
- `docs/animation.md` — the animation system as implemented (file format, evaluator rules, firmware mode, messages); kept current.
- `docs/conventions.md` - the body frame, leg numbering and command signs, asserted on all three platforms through `platform_shared/sign_convention.json`.

## Connection constraint (summary)

Two browser rules collide and decide the whole transport story: Web Bluetooth needs a **secure context** (https/localhost), while mixed-content blocking forbids an https page from opening `ws://` or loading `http://` images.
So in Firefox and Safari an https origin gets BLE but no WebSocket or camera, and the robot-hosted http origin gets WebSocket and camera but no BLE.
Chromium's Local Network Access lifts the mixed-content block for a robot addressed by private IP or `.local` behind a permission prompt: the camera image since Chrome 142, the WebSocket since 147, so GitHub Pages in Chrome gets BLE, WebSocket and camera.
Elsewhere an in-place BLE→WebSocket upgrade only works from `http://localhost`.

Provisioning APIs (DPP, SmartConfig, Unified Provisioning, NAN) address only *how the robot joins WiFi* — none of them change the above.
See `docs/connectivity.md` for the full matrix, options and decisions.

## Conventions

- **C++ formatting**: `firmware/.clang-format` (Google base, 4-space indent, 120 col, left pointer alignment). `SortIncludes: false` — include order is intentional.
  CI checks every tracked firmware source with clang-format 18.1.8, whose output differs from other releases; format with `uvx --from clang-format==18.1.8 clang-format -i <files>`, and `firmware/.clang-format-ignore` skips the generated headers.
- **TS/Svelte formatting**: Prettier + ESLint (run `pnpm lint` / `pnpm format` from `app/`).
- Commit messages use a leading emoji (✨ feature, ⚡ perf, 🎨 format, etc.).
</content>
