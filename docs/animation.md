# Animation system

Named full-body animations (wave, crouch, play dead, ...) that pose the body and feet over time.
The firmware evaluates an animation every control tick into a body pose and foot targets, then runs the same inverse kinematics as the gait.
Animations are offsets from the standing pose at the current feet distance; the runner adds a base ride height to the body `z` before IK (see [Ride height](#ride-height)).
This document describes what is built.

## The animation file

The schema is `platform_shared/animation.proto` (package `animation`).
An `Animation` holds a name (at most 32 characters of `[a-z0-9_-]`, equal to the file stem), a description, `schema = 1`, `loop`, `hold_end`, `entry_time`, `exit_time`, up to 32 keyframes, up to 8 overlays, up to 10 declared parameters and an optional `ride_height` (mm, finite).
A keyframe has a time in seconds (strictly increasing, the first at 0), an ease, a body pose and 0 or 6 leg targets.
The ease shapes the segment that ends at that keyframe.
A leg target is either a foot offset (mm from the standing foot) or three joint angles (degrees, IK output convention: coxa yaw, absolute femur, tibia relative to femur).
An overlay is an additive sine on one body axis or one foot channel (`leg * 3 + axis`) inside a time window.
Parameters are a fixed set of multipliers: `SPEED`, `BODY_X` to `BODY_YAW`, `FOOT_LIFT`, `OVERLAY_AMPLITUDE`, `REPEAT`.
An animation exposes only the ids it declares, with a minimum, default and maximum.

Bundled animations are proto3 JSON in `animations/<name>.json` at the repository root: `wave`, `crouch`, `wiggle`, `stretch`, `spooked`, `play_dead`, `body_roll_test`.
The robot stores the binary encoding in `/littlefs/animations/<name>.pb`.
`firmware/scripts/pack_animations.py` converts the JSON into `firmware/data/animations/*.pb` on every firmware build, and `pio run -t uploadfs` ships them.

## Sign and coordinate conventions

- Positive body `z` crouches the robot; negative body `z` raises it (the firmware `zm` convention).
- Positive body `x` and `y` move the body toward negative `x` and `y`, because the feet are what the IK places.
- Positive foot `z` lifts a foot.
  Never push a foot below the ground: a negative foot `z` inflates the ground-contact term and launches the robot.
- Body axes follow the gait: X lateral, Y forward, Z up, and the robot faces +Y.
- Body angles are radians, lengths millimetres, joint angles degrees, time seconds.

## Evaluator and player rules

The reference is `simulation/src/robot/animation.py`; the firmware (`firmware/include/animation/`) and the app mirror it line for line.
A port must honour these rules.
The one exception is the firmware's `anim::ClearPose`, which keeps the angles the robot drives apart from a pose that brings two legs within the leg clearance (below): the reference player has no counterpart, since the animation checker refuses such a clip instead.
The editor's preview runs the firmware's evaluator and player but not the runner, so it shows such a pose as evaluated, not as the robot holds it.

- File values are float32.
  A port that parses JSON rounds every number to float32 before use.
- The evaluate order is: body interpolation, then body overlays and per-leg foot overlay accumulation, then the body multipliers, then the legs.
  A leg whose endpoints are both feet interpolates offsets, both joints interpolates angles, and mixed runs IK against the output body on the foot endpoint (with its overlay and lift applied) and interpolates in joint space with the raw joint endpoint.
- An overlay on a joint leg is ignored, and so are the multipliers.
- The joint clamp is symmetric `+-JOINT_LIMIT_DEG` in IK-output space.
  An unreachable foot sets that leg's femur and tibia bits in the clamp mask.
  The mask has bit `leg * 3 + joint`.
- Bit 18 of the mask, `LEGS_TOUCH`, is set when the angles within travel bring two legs within `LEG_CLEARANCE_MM`, 5 mm (`firmware/include/leg_clearance.h`, the port of `simulation/src/robot/clearance.py`, both checked against `platform_shared/leg_clearance_fixtures.txt`).
- `REPEAT` is `max(1, floor(x + 0.5))`.
  It is ignored when `loop` is set.
- Entry and exit default to 0.5 s and run on wall time; `SPEED` scales only the playing clock.
- The step arc is `45 mm * min(1, travel / 40 mm) * sin(pi * u)`, applied to foot legs whose horizontal travel exceeds 2 mm.
- `play` records the live pose as `lastPose`, and Exit starts from the final keyframe.
- Stance feet are an input (`default_feet_pos`), never a constant.
- The player runs Entry, Playing, then Hold (when `hold_end`) or Exit, then Done.
  Stop in any state enters Exit from the current pose; play in any state skips Exit and enters the new animation's Entry from the current pose.
- Structural validation is identical on every platform; the rules are listed in the spec section 1 and implemented by the validator in `animation.py` and in `firmware/include/animation/animation.h`.

## Firmware

### Mode, borrow and hand-back

`MOTION_STATE::ANIMATE` is mode 6 (`ModesEnum.ANIMATE`).
The `MotionService` ANIMATE branch advances the player with the measured `dt`, runs IK with the joint-leg overrides and clamps, and publishes the angles like any other mode.
IMU self-levelling is off in ANIMATE.
The player never drives a pose whose mask has `LEGS_TOUCH` (`anim::ClearPose`): from such a pose on, the angles step toward the pose at most 3.75 deg a joint a tick, the servo's top speed, and only by steps that keep the legs apart (`keepsLegsApart`, pair by pair: no pair into the margin, and a pair within it no closer), holding short of the touch, until they have caught up with a clear pose.
A step of every joint at once that would not keep them apart falls back to each joint's own step, so the legs go around a touch to a clear pose when the joints allow it, and legs taken over inside the margin step apart.
While the angles are held or catching up, the status reports `LEGS_TOUCH` and the runner is busy, so a borrowed mode is handed back, and a graceful leave ends, only once they have caught up; the status is pushed when `LEGS_TOUCH` comes or goes, also for a puppeteer's pose.
While the angles are held short of the pose or catch up with it, the body state ANIMATE leaves has the feet of the angles driven, which the IK solves back to them for a leg its IK can reach (not a tibia folded up past square); no mode starts from those feet, since a STAND or walking mode taken then is a graceful leave that eases from the joints and IDLE takes the angles themselves.
While the player is not idle, `AnimationRunner` logs at INFO, at most every 5 s, the worst tick cost (evaluation, IK and status) in microseconds: `tick max <n> us over the last 5 s of playing`.
An idle player restarts the window, so a play shorter than 5 s logs nothing; `wiggle` loops and is the one to read it with.
The command timeout that zeroes WALK does not apply, and it does not zero the ride-height slider while in ANIMATE: its window restarts every tick, so after a hand-back the app has a full window to resume its heartbeat.

There are two ways in.

- A play from an active mode (STAND, a walking mode, or ANIMATE) borrows ANIMATE.
  The clip is loaded before the mode changes, so a play naming a missing or invalid file leaves the robot in its mode and pose.
  When the runner is no longer busy (see below), the previous mode is handed back.
  A play from IDLE or DEACTIVATED is ignored.
- Setting the mode to ANIMATE explicitly is sticky: the robot holds stance, accepts puppeteer poses and plays, and stays until the mode changes.

Every mode decision is made by the control task, at the start of the tick after the mode arrived and in the order the modes arrive, by `decideMode` in `firmware/include/animation/mode_arbiter.h`; `firmware/test/test_mode_arbiter` replays the interleavings.

- A borrow arriving after a DEACTIVATED or IDLE is refused, the loaded play is dropped, and the standing mode is published again as `APPLIED`.
- The hand-back is only requested by the control task, as a `ModeMsg` of kind `HANDBACK` posted into its own inbox behind every mode that arrived before it, at most once until it has taken another mode.
  It is applied only while the robot is still in a borrowed ANIMATE and the runner is not busy, so an emergency stop or a sticky ANIMATE that arrived first wins, and a play chained after the request keeps the borrow; the control task asks again once it has taken another mode and the runner is idle at stance.
- `AnimationRunner::busy()` is true while the player is not idle, a play is pending, or the pose is away from stance (any joint-angle leg, or a body or foot offset above 1 mm or 0.01 rad).
  A finished Exit is restated as zero foot offsets, so a leg that blended home in joint space does not keep the runner busy.
- An explicit STAND, WALK or WALK_NN while the runner is busy does not leave at once.
  A running player is stopped, and a pose held by an idle player (a puppeteer pose) eases home through the puppet path toward stance; the requested mode becomes the hand-back target, and the mode changes once every leg is home.
  Leaving at once would snap joint-angle legs to stance at full servo speed.
  A mode observer sees the requested mode when the robot switches, about one exit time after the request.
- DEACTIVATED and IDLE apply at the next tick even mid-play, because cutting the servos or stopping their drive immediately is the safety property.
- An explicit STAND, WALK or WALK_NN from an IDLE that wrote a servo (a joint dragged, or the centring), or that was entered from ANIMATE (a play's pose, or this ease half done), borrows ANIMATE with the requested mode as the hand-back target.
  A second explicit mode taken in the same tick finds the ease busy, though it has not begun, and becomes the hand-back target as a graceful leave does.
  The runner starts from the angles the servos hold, every leg in joint angles (`AnimationRunner::enterFromJoints`), and the puppet path eases them to stance, so the mode reported is ANIMATE until every leg is home.
  A servo still limp has no angle to ease from and is written at its stance angle at once, as a stand from DEACTIVATED writes it.
  A play asked for during this ease, or in an explicit ANIMATE taken from such an IDLE, waits until every leg is home and enters from stance at the clip's own entry time, as from a stand: an Entry covers its distance in the entry time however far it is, so from a joint folded far from the stand it would outrun the ease.
  IDLE and such a mode taken in one tick from ANIMATE leave it for the IDLE and enter it again: the IDLE ends what ANIMATE ran, and the ease starts from the angles ANIMATE left.
- Any other explicit mode ends a borrow, so an explicit ANIMATE mid-play makes the robot stay in ANIMATE afterwards.

A `ModeMsg` carries a `ModeMsgKind` (`firmware/include/message_types.h`):

- `REQUEST` is a mode asked for by a client, the ESP-NOW controller, the OTA service or the firmware itself; every `{MOTION_STATE::X}` initialiser is one.
- `BORROW` is a play asking for ANIMATE, and `HANDBACK` is the control task asking for the borrowed mode back; the control task decides both against the mode they find when it takes them.
- `APPLIED` is `MotionService` reporting a mode once it is in force: every mode it switched to, and the mode a refused `BORROW` keeps; the motion inbox ignores it.

The `ModeData` bridge to the clients, the status LED and the ESP-NOW adapter's mode mirror pass only `APPLIED`.
A client therefore sees every mode the robot switched to when it switched, and never a request still queued, a borrow that was refused or a hand-back that was ignored.

Losing control stops the animation.
When a client goes (a WebSocket closes, the BLE central disconnects, or the USB host disappears) and no transport has a client left, `MotionService` asks a running or held animation to stop; a borrowed mode then hands back as usual, and a sticky ANIMATE stays in ANIMATE at stance.
Outside ANIMATE a play that is loaded but whose borrow has not landed yet is dropped, so it cannot start unattended.
A puppeteer pose is still held on a silent stream while a client remains connected.
Each adapter answers `hasClient()`, and `CommAdapterBase::onClientGone` fires after a client's subscriptions are dropped; `transport_setup.cpp` checks every adapter there.

Exit returns to zero offsets on the slider's ride height, not the body pose the other STAND sliders held before the animation.
A play while playing chains from the current pose.

### Ride height

The evaluator's body `z` is an offset; the runner (`AnimationRunner`) adds a base ride height before IK.
When the file has no `ride_height`, the base is the current ride-height slider (the STAND target `zm`), so an animation played on a tall-standing robot stays tall and Exit returns to that height.
When the file sets `ride_height`, the base is that value while the player is not idle, regardless of the slider, because some animations only work at one height; Exit still returns to the slider's height.
The base eases toward its target with the STAND smoothing factor, so the change between the two is never a step.
During Entry the base instead moves along the Entry blend (eased like the pose) from the base at the play to the base Entry converted its destination at, so it arrives exactly when Entry ends and the Entry-to-Playing seam is continuous however short the Entry; Exit keeps the base of the stop, at which it converted both of its ends.
Puppeteer poses use the slider base.
Entering ANIMATE starts the base at the slider and captures only the height beyond it as an offset, so the STAND height is not treated as part of the pose.
The base is added to the body by each platform's runner, not by the evaluator, so the evaluated body stays an offset and the parity fixtures are unaffected; the sim sandbox adds it the same way in Animate mode, without the lerp.
The base does enter every foot-to-joint conversion: `legJointsDeg` (`leg_joints_deg`), `evaluate` for a mixed leg, and the player's Entry and Exit blends and its Playing and Hold evaluation take the base, so a leg switching between a foot and joint angles is continuous at any base.
Entry converts its start at the live base and its target at the base held once Entry ends (the file's `ride_height` when set, else the live base); Exit converts both ends at the live base.

The stance itself has only about 5 mm of femur travel left at the crouched (`+50` mm) end of the slider, so no bundled animation fits the whole slider range, and all seven set `ride_height: 0`.
`simulation/tests/test_animation_library.py` checks every keyframe and midpoint on each base the runner may add: the fixed `ride_height`, or both slider ends (`-50` and `+50` mm) for an animation that follows the slider.
The robot's validate request sweeps the same bases and reports the union of the clamped joints.

### Puppeteering

A `PoseData` message (a `BodyPose` plus 0 or 6 `LegTarget`s) is applied only in ANIMATE while the player is idle.
The firmware lerps toward it with the STAND smoothing factor and holds it if the stream stops.
A joint-angle leg turns at most 3.75 deg a tick, the servo's own speed (`PUPPET_JOINT_STEP_DEG`), so a joint far from its target is not left behind by its command.
The ease out of IDLE turns one at half that, 1.875 deg a tick (`IDLE_EASE_JOINT_STEP_DEG`), until a puppeteer's pose takes over; a graceful leave keeps the pace the pose was approached at.

### Messages

Wire tags as in `platform_shared/message.proto` and `api.proto`.

| Message | Tag | Direction |
| --- | --- | --- |
| `Message.animation_play` (`name`, repeated `AnimationParam { ParamId id; float value }`) | 280 | to robot |
| `Message.animation_stop` | 281 | to robot |
| `Message.pose` (`PoseData`) | 282 | to robot |
| `Message.animation_status` (`name`, `AnimationState state`, `t`, `clamped_mask`) | 283 | from robot, observable |
| `Message.mode` (`ModeData`) | 130 | both |
| `Message.sub_notif` | 20 | to robot |

`AnimationState` is `ANIM_IDLE`, `ANIM_ENTRY`, `ANIM_PLAYING`, `ANIM_HOLD`, `ANIM_EXIT`.
A status is pushed on every state change and at 5 Hz while the player is not idle; a client subscribes to tag 283.
Missing play parameters take their defaults, values are clamped to the declared range, and undeclared ids are ignored.

Correlation requests, answered on the same correlation id:

| Request | Tag | Response | Tag |
| --- | --- | --- | --- |
| `file_write_chunk` (`path`, `offset`, `total_size`, `content`) | 100 | status code only | |
| `file_read_chunk` (`path`, `offset`, `length`) | 101 | `file_chunk` (`content`, `total_size`) | 101 |
| `file_delete` | 102 | status code only | |
| `file_list` (`path`, `offset`) | 103 | `file_list` (`entries` of `name`, `is_directory`, `size`; `total`) | 103 |
| `file_mkdir` (`path`) | 104 | status code only | |
| `animation_validate` (`name`, `params`) | 110 | `animation_report` (`ok`, `error`, `clamped_mask`) | 110 |
| `animation_list_request` | 111 | `animation_list` (`entries` of `name`, `size`) | 111 |

The generic `empty` response is tag 5.
Chunks carry at most 512 bytes, which keeps a frame well under the 2048-byte serial ceiling.
A write is refused with 400 when the chunk is larger than 512 bytes, runs past `total_size`, or does not continue the file at its current size; the path must be absolute and free of `..`.
Offset 0 truncates.
Any status other than 200 on a chunk means the client restarts the file from offset 0, or reads the size back with `file_read_chunk` and continues from there.
A failed `fwrite` can leave a partial chunk in the file, so the size read back, not the last acknowledged offset, is where a continuation starts.
`file_list` answers one directory, directories first and each group in byte order of the name, at most 26 entries from `offset`, with `total` the directory's entry count; it answers 404 for a missing directory.
The `config` directory is refused and never listed, and a name longer than 63 characters is neither listed nor counted.
`file_mkdir` creates the directory with its parents and answers 200 for one that exists, 409 when a file has its path, or 500 when a file is in the way of a parent.
Validation decodes the file, checks the structural rules, and evaluates every keyframe and 32 intermediate times per segment on the file's `ride_height`, or on both slider ends (`-50` and `+50` mm) when it has none, returning the first structural error or the union of clamped joints.
A clip is validated with the parameters given, as a play would take them, on the stance in force, the default stance or the crab at the feet distance the robot stands on, from a copy of those feet the control task notes in the motion inbox, so a stance change under way never changes the feet mid-sweep.
An invalid file is answered with status 422 and the report filled in (`ok` false and the `error`).
A clamped joint is a warning on the first robot, not a refusal.
A corner coxa of the new robot turns 30 deg towards the middle leg and 35 the other way, a middle one 30, and towards a neighbour only 25 with its knee straight (`towardsNeighbour` in `leg_design.h`), so it refuses such a clip, naming the first frame and the joint, e.g. `RF coxa out of its travel at t=7.700 s on a +0 mm base`.
It also refuses to play a clip that its validation refuses, with the play's own parameters on the stance in force (`AnimationRunner::requestPlay`), and stays in its mode; the app then asks for the validation and shows the reason.
All seven bundled animations play on it at the extremes of their parameters and of the feet distance, but for `body_roll_test`, whose turns need up to 45 deg of the corner coxas with `BODY_YAW` at its greatest or the feet close together (`firmware/test/test_new_animations`).
A frame of the sweep that brings two legs within `LEG_CLEARANCE_MM` refuses the file as an invalid one is refused, its `error` naming the first such frame and the pair, e.g. `legs RF and RM touch at t=0.375 s on a +0 mm base`, with `LEGS_TOUCH` in the mask; `animation.clearance_error` refuses it in the same words.

### Storage

Files live at `/littlefs/animations/<name>.pb`.
Three clip buffers (the active clip, the pending clip a play loads beside it, and one for validation) and the encoded and decoded file buffers are allocated once in PSRAM.
Loads run under one lock, so one file is decoded at a time.

## Parity and fixtures

`animations/fixtures/` holds animations that exercise every path (mixed legs, overlays, parameters, single keyframe) and `expected.json`, generated from the Python reference by `simulation/gen_animation_fixtures.py`.
It contains poses at fixed times and player traces covering entry from a displaced pose, a stop during Playing, and a chained play.
Each platform checks itself against it.

- Simulation: `uv run pytest` regenerates the expectations in memory and fails while the committed file is stale.
- Firmware: `pio test -e native` runs the animation tests in `firmware/test/`, which compare the C++ evaluator and player with the fixtures state by state.
  The C++ test reads `expected.txt`, a plain-text dump of the same data written by the same script; `expected.json` is the Python side's file.
- App: `pnpm test:unit` runs `tests/unit/animation-parity.spec.ts`, which compares the firmware's evaluator and player, as the app runs them compiled to WebAssembly, with the same `expected.json`.

`validation.json` (and `validation.txt` for the C++ test) holds documents that each break one validation rule, plus a few valid edge cases, with the fragments the first error must contain and whether nanopb decodes the document at all.
The simulation's test keeps it current, and the firmware's and the app's validator tests read it, so the three validators cannot drift apart unnoticed.

`uv run python check_animation.py` runs every bundled animation through the servo model and reports clamped joints, peak joint speed, tilt and falls.
It refuses, as invalid, an animation that `animation.clearance_error` finds bringing two legs within `LEG_CLEARANCE_MM` on the validation's sweep, and `test_animation_library.py` holds every bundled animation clear of it.
Regenerate the fixtures after any behaviour change in `animation.py`.

## Bench tool

`simulation/robot_animate.py` drives the robot over the native USB Serial/JTAG port, the serial path for a headless check.
The framing is `SerialAdapter`'s: 0x00, COBS(version, one `socket_message.Message`, CRC-16), 0x00 (`firmware/include/communication/serial_frame.h`); a damaged or cut frame is dropped and the next delimiter resynchronises.
The robot only sends once it sees a host on the port.
A COM port is exclusive on Windows, so `watch` cannot run beside another command.
`play` and `stop` therefore subscribe to the status (tag 283) and mode (tag 130) topics themselves and print every status and mode change by name.
They return after a mode change that follows an idle status, which is the hand-back, or after 2 s without traffic, which covers a sticky ANIMATE, a refused play and a stop with nothing playing.
They also stop following, and say why, on the first `ANIM_HOLD` status and after 2 s of `ANIM_PLAYING` whose clock has wrapped (a loop, or a repeat), because neither settles on its own; Ctrl-C stops following too.
`shell` opens the port once and reads the same commands (`list`, `upload`, `validate`, `play`, `stop`, `mode`, `watch`, `quit`) from stdin, so a looping or holding animation can be stopped, and a play chained, while the port stays open.
In the shell, Ctrl-C ends the current command, including a `list`, `upload` or `validate` waiting on the robot, and returns to the prompt with the port still open.
The tool opens the port with DTR and RTS held low, so opening it should not reset the robot.

```sh
uv run python robot_animate.py --port COM5 list
uv run python robot_animate.py --port COM5 upload wave       # ../animations/wave.json -> /animations/wave.pb
uv run python robot_animate.py --port COM5 validate wave
uv run python robot_animate.py --port COM5 play wave SPEED=1.5
uv run python robot_animate.py --port COM5 stop
uv run python robot_animate.py --port COM5 mode ANIMATE
uv run python robot_animate.py --port COM5 watch
uv run python robot_animate.py --port COM5 shell
```

## App

The web app's animation code is a port of the reference's model, the firmware's evaluator and player compiled to WebAssembly, and the `/animations` route.

### The port

- `app/src/lib/animation/model.ts`: the document is the ts-proto `Animation` generated from `animation.proto`; the file adds the constants, `validate` (the reference's rules in the reference's order, first failure returned), `froundAnimation`, `loadAnimationJson` (parse, `Animation.fromJSON`, round, validate) and `serializeAnimation`.
- `engine.ts` runs the firmware's evaluator and player (`firmware/include/animation/animation.h`) through `firmware/host/animation_api.cpp`, compiled into the virtual robot's WebAssembly module by `app/scripts/build_virtual_robot.js`, so the editor previews a clip with the code the robot plays it with.
  The editor shows once the module has loaded.
- `transfer.ts` uploads, downloads, validates, lists and deletes files on the robot.
- `library.ts` holds the built-in list, the drafts and the robot list.
  The built-ins are the root `animations/*.json`, imported at build time and validated when the module loads; a file whose `name` differs from its stem throws.
- `app/src/lib/control.ts` (outside `animation/`) sends play, stop, mode and puppeteer poses.
- `app/src/lib/stores/animation-editor.ts` holds the editor document, selection, scrub and preview; `app/src/lib/stores/animation.ts` holds the latest `AnimationStatus`, which the root layout subscribes to (tag 283) and clears on unlink.

`app/tests/unit/animation-parity.spec.ts` checks that build and its wrapper against `animations/fixtures/expected.json`, the same fixtures the firmware and the reference use.

Every document is rounded with `froundAnimation` before it is validated, evaluated, uploaded or saved; the editor itself holds the doubles typed into it.
`serializeAnimation` writes each number as the shortest decimal that rounds back to the same float32, so re-saving a bundled file adds no float noise.
It does reflow a file into the two-space proto3 JSON layout.

### Transfer

Files go to `/animations/<name>.pb` in 512-byte chunks.
A chunk answered with any status other than 200, or a request that fails, restarts the whole file from offset 0, once; a second failure is reported.
After the last chunk the app sends `animation_validate`; a report with `ok` surfaces as a success, and its clamped joints are named in a warning.
The firmware answers an invalid file with status 422 and the report; `validateAnimation` returns any report it receives, so a refusal surfaces as the report's `error` text, and it throws with the status only when no report arrives.
Download reads 512-byte chunks up to `total_size`, then rounds and validates the result.
List and delete use `animation_list_request` and `file_delete`.

### The `/animations` route

The menu entry sits after Controller.
The page has two tabs, Library and Editor, which open documents into one editor; replacing a document with unsaved edits asks for confirmation first.

**Library.**
A status line shows the latest `AnimationStatus`: name, state, `t`, and 18 dots, one per joint, red when clamped, with a tooltip naming them.
Three cards list Built-in, On robot and Drafts.
Built-in and draft rows show the description and a slider per declared parameter, with Play, Stop and Edit.
Robot rows show the name and size, with Play, Stop, Download to editor, and Delete behind a confirmation.
Draft rows have a Delete without confirmation, and a draft's Play uploads the draft before playing it.
Play and Stop are disabled while unlinked, and On robot then says "not connected".

**Editor.**
The toolbar has New, Open file, Open from (Built-in, Drafts, and Robot while linked), Save JSON, Save draft, Upload to robot, Play on robot, Stop and Show on robot.
Save JSON downloads `<name>.json` written by `serializeAnimation`; Save JSON, Upload, Play on robot and Save draft are disabled while the document is invalid.
Save draft asks before replacing a stored draft of the same name, unless that draft is the one the document was opened from or last saved as and no other tab has changed it since.
When the browser refuses to store a draft, Save draft reports an error and the draft list stays unchanged.
Draft reads go to `localStorage`, and the list follows other tabs through the `storage` event.
The editor autosaves the document, its unsaved flag and the draft it belongs to (name and content fingerprint) to `localStorage` on every edit and restores them on load, so unsaved edits survive a reload or a closed tab.
When the browser refuses the autosave, the toolbar says so and closing or reloading the tab with unsaved edits asks first.
The 3D view is `Visualization` with a handle on each foot, drawn red when that leg clamps at the scrub head.
It shows the first robot, whose firmware the preview runs, whichever robot is linked.
The Pose panel edits the selected keyframe: six body sliders, and per leg a foot/joints toggle with three numeric fields.
Flipping a leg converts its stored value (IK from foot to joints, FK from joints to foot) on the keyframe's body at the current stance and ride-height base.
The Timeline has keyframe markers (click selects, drag retimes; the first stays at 0), a scrub head, Play and Stop of a local preview, Loop (set before Play), a preview speed, the selected keyframe's time and ease with Add after, Duplicate and Delete, and the overlay list.
The preview speed scales the preview clock, Entry and Exit included; it is not the `SPEED` parameter.
Loop previews the document as if `loop` were set and `hold_end` cleared, so the clock wraps without Exit and Entry, a `hold_end` animation loops too, and Stop runs Exit.
A number field whose edit is refused, or holds no number, shows the document's value again.
The Animation panel edits name, description, loop or hold at end (setting one clears the other), entry and exit times, a fixed ride height, and the parameters with their range and a preview value, and shows the validation message.

These deviate from spec section 4:

- Autosave keeps the working document only; Save draft is still an explicit button, disabled while the document is invalid.
- The Timeline button is Stop, not Pause: it runs the player's Exit, as a stop on the robot does.
- Robot rows show no description and no sliders and play with the defaults, because the list response carries only name and size.
- Joint legs use numeric fields, not angle sliders.
- Every leg has a handle, not only foot legs; see below.
- Chunks are 512 bytes, not 1024, because the firmware refuses larger ones.

### Handles

The handles sit on the selected keyframe's own feet, not on the pose at the scrub head: foot legs as stored, joint legs through FK on the keyframe body, with no interpolation, overlays or parameters.
A drag snaps the scrub to the keyframe time and writes the handle's position, rebased onto the stance, as the leg's foot offset, which is the stored value plus the drag delta.
A dragged joint leg becomes a foot leg.
A drag during the preview playback is ignored.
Handle placement assumes a zero body rotation and translation, so on a keyframe that moves the body the handles do not line up with the rendered feet.

### Show on robot and Play on robot

"Show on robot" can only be switched on while linked.
Switching it on requests ANIMATE once and sends the current pose; from then on every pose change (an edit, the scrub, or the preview playback) sends a `PoseData`, throttled to at most one message per 50 ms (20 Hz) with the latest pose winning.
Nothing is sent while the pose is unchanged; the firmware holds the last pose.
The last pose is sent again when a `ModeData` reports ANIMATE, because the robot drops a pose that arrives before it has applied the mode, and when `AnimationStatus` returns to IDLE, because a play leaves the robot at stance.
Switching it off, losing the link, or leaving the editor cancels the stream.
The robot stays in the explicit, sticky ANIMATE (spec section 3) holding the last pose; the way back is a mode change from the controller page.
A STAND or walking mode eases the pose home before the mode switches; DEACTIVATED and IDLE apply at the next tick, even mid-play (see [Mode, borrow and hand-back](#mode-borrow-and-hand-back)).

"Play on robot" uploads the current document, overwriting any robot file of the same name, then plays it with the Animation panel's preview values.
Stop sends `animation_stop`.
The robot ignores a play from DEACTIVATED or IDLE, but the app's mode store only learns the robot's mode from changes after connecting, so Play (here and in the Library) still sends the play and shows a warning when the store reads DEACTIVATED or IDLE.

### Drafts and preview height

Drafts live in `persistentStore('animation_drafts')`, the browser's localStorage, keyed by animation name.
They are a per-browser convenience and are not synced anywhere; a draft that no longer validates is left out of the lists.

The preview runs on one fixed ride-height base, the file's `ride_height` or else the height slider's `h * 50`, and uses the feet-distance slider for the stance.
While "Show on robot" is on, the preview and the stream use the slider's base instead, because `PoseData` carries no base and the robot holds a puppeteer pose at the slider height; a file with a different fixed `ride_height` shows a hint next to the toggle.
The firmware blends the base during Entry and holds the clip's height through Exit, settling to the slider only once the player is idle (see [Ride height](#ride-height)), so a file that fixes `ride_height` away from the slider's height previews differently during Entry and the settle after Exit only.

## Acceptance on hardware

Not yet performed.
Flash with `pio run -t upload`, then `pio run -t uploadfs`; the seven bundled `.pb` files land in `/littlefs/animations`.
Watch the robot the first time the tool opens the port.
A reboot shows as the servos going limp, and the next `play` from STAND prints no mode change because the robot came back up DEACTIVATED.
If that happens, record it, put the robot back in STAND with `mode STAND` before every step, since each command opens the port again, and report it so the port handling can be fixed.

Then, on the native USB port:

1. `list` shows the seven bundled animations with sizes.
2. `validate wave` reports ok with an empty clamp mask; `validate play_dead` reports ok.
3. Put the robot in STAND from the controller or `mode STAND`, then `play wave`.
   `play` prints the mode ANIMATE, the status running ENTRY, PLAYING, EXIT, IDLE, and the mode STAND.
   The robot leans left and back, raises the right front leg, flicks it twice, and steps home.
4. Open `shell` for steps 4 to 6.
   `play wave`, press Ctrl-C mid-play to return to the prompt, then `play crouch`: the second animation enters from wherever the first is, with no jump.
5. `play wiggle`: following ends after about 2.4 s with the looping message while the robot keeps wiggling.
   Wait for the `tick max` INFO line (every 5 s while playing) and record it; `stop` then eases the robot home and hands STAND back.
   The log is on the UART0 console, a separate port from the native USB Serial/JTAG port the shell holds, so read it with a second monitor on that port.
6. `play play_dead`: the robot lies down and holds, and following ends with the holding message; `stop` brings it back over 1.2 s.
7. `mode ANIMATE`, then `play crouch`: after the play the robot stays in ANIMATE (sticky) at stance.
8. Edit `animations/wave.json` into an invalid file (a keyframe with three legs) and `upload wave`: the upload succeeds, validation reports the error, and `play wave` does nothing while the robot stays in its mode.
   Restore the file and upload again.
9. `play spooked SPEED=2`: the checker predicted a peak of 10 rad/s at speed 1, so at speed 2 the servos lag; confirm nothing worse than a softened hop.
10. Control loss: with no app connected over WiFi or BLE, put the robot in STAND, `play wiggle` from the shell, and unplug the USB cable mid-wiggle with the robot on battery.
    The robot eases home and returns to STAND.
    Closing the tool alone is not a disconnect: the serial adapter sees the host through USB start-of-frame packets, which continue while the port is closed.
11. Ride height: with the app open on the robot-hosted page, put the robot in STAND and move the height slider to the end that raises the body.
    `play play_dead` and `stop` from the shell: the robot settles to the file's `ride_height` 0 while it plays, and Exit returns it to the raised height rather than to zero.

Record the outcome of each step, including failures, under this section once performed.

### App steps

Not yet performed.
Record the outcomes in the same handoff file.

1. Open `/animations` linked over WebSocket (the robot-hosted http origin) and over BLE (an https origin); the On robot list shows the seven bundled files.
2. Upload each built-in from the editor (Open from, Built-in, then Upload to robot) and play it from its On robot row.
   The status line runs ENTRY, PLAYING, EXIT, IDLE, and the mode returns to the mode before the play.
3. Toggle "Show on robot" in the editor and drag a foot; the robot follows within a fraction of a second.
   Toggle it off and confirm the robot holds the last pose in ANIMATE.
4. "Play on robot" from the editor with a modified draft; the status runs the four states.
5. Chain two animations by playing the second while the first is in PLAYING; the second enters from the first's current pose without a jump.
6. Stop one mid-way with the library's Stop button; the robot eases home through Exit.
7. Close the browser tab while an animation plays over the only transport; the robot stops through Exit (the control-loss rule).

## Known gaps

- Controller buttons are not mapped to animations.
- The serial adapter cannot tell a closed port from an open one, so only the end of the USB session counts as the serial host gone for the control-loss rule.
- Robot rows have no description and no parameter sliders, and play with the defaults: the list response carries only name and size.
- A built-in's Play assumes the file is on the robot's LittleFS from `uploadfs`; the app does not check or upload it.
- The preview skips the firmware's Entry ride-height blend and the settle to the slider after Exit, so a file that fixes `ride_height` away from the slider's height previews differently there.
- `PoseData` carries no base, so the robot cannot be puppeteered at a file's fixed ride height; that needs a firmware change.
