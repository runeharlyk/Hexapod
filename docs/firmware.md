# Firmware

The firmware runs the hexapod on an ESP32-S3 (WROOM module with camera and octal PSRAM).
It is C++20 on ESP-IDF 6.1, built with PlatformIO through the pioarduino platform; `platformio.ini` defines the robot's environment, `esp32-wroom-camera`, a host `native` environment for unit tests, and `main-board` for the new robot's board, which exists only as a drawing ([Servo supply](#servo-supply-main-board)).
The firmware is the source of truth for gait and mode: the app and the handheld controller only send commands and display what the robot reports.

This document describes the architecture as the code implements it.
Paths are relative to `firmware/` unless they start at the repository root.

## Components and their files

| Component | Files |
| --- | --- |
| Entry point, task creation, the HTTP routes, the control and service loops | `src/main.cpp`, the services they share in `include/robot_services.h` |
| Request and command handlers of every transport | `src/request_handlers.cpp` |
| Transport bridges, state topics (`TOPICS`) and transport start-up | `src/transport_setup.cpp` |
| Analytics, static system information and the robot's identity | `src/system_info.cpp` |
| Robot facade (owns motion, sensors, servos) | `include/hexapod.h` |
| EventBus and internal message types | `include/event_bus.h`, `include/message_types.h` |
| Motion state machine | `include/motion.h` (`MotionService`), `include/motion_inbox.h`, the mode's wire values in `include/motion_state_wire.h` |
| Gait generator and command ramp | `include/gait.h`, generated `include/gait_tuned.h` |
| Classic gait speed envelope (stick to stroke and cadence, posture clamps) | `include/gait_speed.h`, generated `include/gait_envelope.h` |
| Inverse kinematics | `include/kinematics.h` |
| Leg-to-leg clearance of a pose | `include/leg_clearance.h` |
| Odometry (stance-feet fit, gyro fusion) | `include/odometry.h` |
| Goal controller (distance, turn and arc moves on the odometry) | `include/goal_controller.h`, the goal parts of `include/motion.h` |
| Heading hold of a walk driven by the sticks | `include/heading_hold.h`, `holdHeading` in `include/motion.h` |
| Climb walk (a high lift on a raised body) | `climbWalkTarget` in `include/gait_speed.h`, generated `include/gait_climb.h`, `walkPostureOf` in `include/motion.h` |
| Learned policy (WALK_NN) | `include/policy_runner.h`, generated `include/policy/hexapod_policy.h` |
| Animation player and mode arbitration | `include/animation/` (`animation.h`, `animation_codec.h`, `animation_runner.h`, `animation_store.h`, `mode_arbiter.h`) |
| Servo output (two PCA9685 boards) | `include/peripherals/servo_controller.h`, `include/peripherals/drivers/pca9685.h` |
| IMU and magnetometer | `include/peripherals/peripherals.h`, `include/peripherals/drivers/mpu6050.h`, `include/peripherals/drivers/hmc5883.h`, `include/peripherals/imu_calibration.h` |
| Shared I2C bus | `include/peripherals/i2c_bus.h` |
| I2C scan | `include/peripherals/i2c_scan.h` |
| I2C error counts and bus recovery | `include/peripherals/i2c_health.h` |
| Board description: pins, addresses, servo channels, fitted parts | `include/board.h` |
| Legs: geometry, joint travel, stand, link radii; signs and centre angles | `include/kinematics.h`, `include/gait_speed.h`, `include/leg_clearance.h`, `include/settings/servo_factory.h`; the main board's robot: `include/leg_design.h` |
| Gaits of the main board's robot, and which robot walks which gait | generated `include/gait_new_legs.h`, `newLegWalkTarget` in `include/gait_speed.h`, `include/robot_gaits.h` |
| Servo board write backoff and restart | `include/peripherals/servo_board.h` |
| Servo supply, overload alarm, battery and pack check of the main board, and what the app is told of them | `include/power/`, `src/power/`, `include/peripherals/drivers/bq25887.h`, `include/peripherals/drivers/ina3221.h` |
| Status LED | `include/peripherals/status_led.h`, `include/peripherals/status_led_pattern.h` |
| Transport base and protobuf dispatch | `include/communication/comm_base.hpp`, `include/communication/proto_helpers.h` |
| WebSocket transport | `include/communication/websocket.h`, `src/communication/websocket.cpp`, `include/communication/ws_frame.h`, `include/communication/stall_tracker.h` |
| BLE transport (Nordic UART Service) | `include/communication/ble.h`, `include/communication/ble_frame.h`, `src/communication/ble.cpp` |
| USB serial transport | `include/communication/serial_adapter.h`, `src/communication/serial_adapter.cpp`, `include/communication/serial_frame.h` |
| ESP-NOW controller receiver | `include/communication/espnow_adapter.h`, `src/communication/espnow_adapter.cpp`, `include/communication/controller_packet.h`, `include/communication/handheld_input.h` |
| HTTP server and origin check | `include/communication/webserver.h`, `src/communication/webserver.cpp`, `include/communication/origin_policy.h` |
| Embedded web app | `include/www_mount.hpp`, `src/www_mount.cpp` |
| Per-tick telemetry | `include/telemetry/telemetry.h`, `include/telemetry/spsc_ring.h` |
| Lidar (packets, scans, UART and task) | `include/lidar/ld500.h`, `include/lidar/scan_assembler.h`, `include/lidar/scan_stream.h`, `include/lidar/lidar_service.h` |
| Mapping, place and way-finding | `include/mapping/`, `include/mapping/room_navigation.h`, `include/mapping/mapping_service.h` |
| Ground sensor (VL53L5CX) | `include/ground/`, `vendor/vl53l5cx/` (ST's driver, BSD 3-clause) |
| Control-loop counters | `include/control_timing.h` |
| Firmware update (OTA) | `include/ota_service.h`, `include/ota_session.h`, `include/ota_flash.h`, `include/ota_image.h` |
| Filesystem and file transfer | `include/filesystem.h`, `src/filesystem.cpp`, `include/file_transfer.h` |
| Camera | `include/camera_service.h` |
| Core-dump readout (status page, `GET /api/coredump`) | `include/core_dump.h`, `include/core_dump_flash.h` |
| Persisted settings | `include/template/` (`stateful_service.h`, `stateful_persistence.h`), `include/settings/`, `include/*_settings_service.h`, `include/imu_calibration_service.h` |
| WiFi station, soft AP, mDNS, captive DNS | `include/wifi_service.h`, `src/wifi_service.cpp`, `include/ap_service.h`, `src/ap_service.cpp`, `include/mdns_service.h`, `src/mdns_service.cpp`, `include/mdns_scan.h`, `include/wifi/` |
| CPU usage | `include/cpu_stats.h` |
| Feature flags | `include/feature_flags.h`, `src/features.cpp`, `features.ini` |

## Tasks

`app_main` in `src/main.cpp` initialises NVS and the LittleFS filesystem, verifies the baked-in policy against its golden vector, starts the persisted settings services, checks the stored core dump ([Decoding a core dump](#decoding-a-core-dump)) and then creates two application tasks.

- The **control task** (`control`, core 1, priority 5) runs a fixed 5 ms loop: `readSensors()`, `planMotion()`, `updateActuators()` on the `Hexapod` object, then probes up to eight addresses of a requested I2C scan, records a telemetry sample if anyone listens and publishes the servo angles every 20 ms.
  The period is held with `xTaskDelayUntil`; after an overrun the schedule restarts from the current tick instead of replaying the missed ones.
  The loop counts its ticks, its overruns (a tick still at work when the next was due) and the time it spent at work, and `AnalyticsData` carries the totals since boot, so the difference between two frames is exact however many frames the link lost.
- The **service task** (`service`, priority 2) brings up WiFi, mDNS and the soft AP, then the HTTP server, the transports, ESP-NOW and the camera, in that order.
  It then loops every 100 ms: services WiFi and the AP, restarts mDNS once an update of its settings has changed them and no scan holds it, expires an abandoned OTA session, ships telemetry batches, begins and polls a requested mDNS scan and sends its reply, resends the state pushes a client could not take, samples CPU usage and emits analytics while subscribed, and confirms the running OTA image once the control loop has run 200 ticks.

Other tasks are created by the components that need them:

- one `evtbus` worker per EventBus message type (core 1, priority 6, 4 KB stack in PSRAM), started on the type's first publish or subscribe; a subscriber therefore must never touch flash, since the IDF asserts that no flash access runs on an external stack;
- `camstream` (core 0, priority 5, 4 KB stack in PSRAM), which takes each camera frame once and sends it to every MJPEG viewer, so a stream never holds the HTTP server's task and its WebSocket; a fourth viewer is refused with 503;
- `BLE_Process` (core 0, priority 6), which reassembles and decodes BLE frames;
- `serial_rx` (priority 4), which reads and decodes the USB serial link;
- `lidar` (core 0, priority 3, 4 KB stack in PSRAM), which reads the lidar and sends its scans, and sleeps while nobody listens ([Lidar](#lidar));
- `mapping` (core 0, priority 1, 8 KB stack in PSRAM), made when a client first starts the mapping, which draws the map and walks the robot over it, and sleeps while the mapping is off ([Mapping](#mapping));
- `ground` (core 0, priority 2, 4 KB stack in PSRAM), on a board with a ground sensor only and made with the mapping's, which reads that sensor while the robot maps ([The ground sensor](#the-ground-sensor));
- `dns_server` for the soft AP's captive-portal resolver;
- `imu_cal` (core 1, priority 4, 4 KB stack), started for an IMU calibration request and ended with the calibration, so its I2C transfers run on the core the bus's interrupt is bound to ([I2C scan](#i2c-scan)); the transport task waits for it at most 10 s, within the app's 15 s request timeout, and answers 504 past that, and a calibration that ends later is dropped;
- `ota_download` while an HTTPS firmware download runs (the camera is released first to free its internal RAM); the restart after an update, and the restart or deep sleep a system command asks for, run 1.5 s after the reply from a one-shot `esp_timer` created at boot (`include/after_reply.h`), so they need no memory when they fire;
- the ESP-IDF tasks for WiFi, the event loop, NimBLE and `esp_http_server`.

The control loop owns `MotionService`, `Peripherals` and `ServoController` through `Hexapod` (`include/hexapod.h`).
Everything else reaches the motion through the EventBus or through the few `Hexapod` methods the message handlers call (animation play, stop and pose, a joint dragged in IDLE, the servos' centring, IMU calibration).

### Task table

The app's system metrics page lists every FreeRTOS task with its least free stack since it started, its CPU share, the core it is pinned to, its current and base priority and its state, the tightest stack first.
It is where the stack high-water marks are read: a stack that never came near its end can be trimmed by what it never used, and one near zero is the next overflow.
The page sends a `TaskStatsRequest` when it opens and on its Refresh button, and every 10 s while its auto-refresh toggle, off by default, is on; a measurement is read by request and never pushed.
A refused or failed request leaves the last table in place and shows the error under it.
`TaskStats` (`include/task_stats.h`) answers it on the transport's task, never the control task, from one `uxTaskGetSystemState` snapshot into PSRAM buffers allocated on the first request; `include/task_table.h` holds the arithmetic, tested on the host in `test/test_task_table/`.
A task's CPU share is its run time between the robot's previous snapshot and this one, as a percentage of one core, so the shares of all tasks, both idle tasks among them, add up to 200 %.
The previous snapshot is the robot's, whichever client asked for it.
The robot takes a snapshot at most once per 10 s (`task_table::MIN_SNAPSHOT_INTERVAL_US`) and answers a request that comes sooner with the last reply, its CPU window and `snapshot_us` included, so the cost below is bounded whatever the number of pages, transports or looping clients.
The first request after boot has no window and reports no CPU, and so does one 71.6 min or more after the previous, the span of the 32-bit run-time counters (`CONFIG_FREERTOS_RUN_TIME_COUNTER_TYPE_U32` on the esp_timer clock); within a shorter window a counter's wrap is taken modulo 2^32.
Tasks are told apart by their FreeRTOS task number, which no later task reuses as it can reuse a handle's memory, so a task started within the window counts its run time since it started, and each `evtbus` worker gets a row of its own.
Each task's core comes from the snapshot itself (`CONFIG_FREERTOS_VTASKLIST_INCLUDE_COREID`), read under the same lock as the rest.
The reply lists at most 40 tasks, the roomiest stacks cut, which keeps it within the 2048-byte encode buffer, and says how many tasks there are.

The snapshot holds the kernel's lock with interrupts masked on its core while it counts every task's untouched stack bytes, and the other core waits for the lock at its next tick, so both cores stall for as long as it takes.
The reply's `snapshot_us` measures it, and the page shows it under the table beside the sum of the listed tasks' least free stack, the bytes the scan read, so one reading on the robot gives the cost of a byte.
That sum is a lower bound when the reply cut tasks, as the cut ones have the roomiest stacks.
Estimated from the disassembled scan loop in the built ELF, it takes six or seven cycles a byte, 25 to 30 ns at 240 MHz and more for the stacks in PSRAM, over the some 35 tasks' 70 to 90 KB of untouched stack: 2 to 4 ms, against the control loop's 5 ms period.
The control loop can therefore run one tick late by up to that much each time a snapshot is taken, which the telemetry's `period_us` shows.
The level-3 interrupt of the BLE controller on core 0 is masked as well, and whether a stall of that length costs BLE connection events is not known.
**Open: `snapshot_us` has not been measured on the robot.** The figures above are estimates until a flashed robot's metrics page has been read: `snapshot_us`, the scanned bytes and the task count, and the telemetry's `period_us` around a refresh.

## EventBus

`include/event_bus.h` is a typed publish/subscribe channel; each message type `Msg` is its own `EventBus<Msg>` specialisation with its own static FreeRTOS queue, subscriber table and worker task.
Template parameters set the queue depth, the subscriber limit and the batch size per type; the settings buses use a smaller configuration than the default.

- `publish(msg)` stores the message as the type's latest value and enqueues it without blocking; it returns false when the queue is full.
- `peek(out)` returns the latest published value, so a late subscriber can start from the current state.
- `subscribe(fn)` delivers every message on the worker task; `subscribe(ms, fn)` rate-limits a subscriber, batching (`EmitMode::Batch`) or keeping only the newest (`EmitMode::Latest`) between deliveries.
- `subscribe` returns an RAII `Handle` that unsubscribes when destroyed; an owner stores it in a member, and `consume(fn)` parks it in a function-local static for a subscription that lives as long as the program.
- `publish(msg, handle)` skips the subscriber the handle names, so a component does not hear its own echo.

The internal message structs (`CommandMsg`, `ModeMsg`, `GaitMsg`, `StanceMsg`, `ServoAnglesMsg`, `ServoSignalMsg`, `ServoStateMsg`, `IMUAnglesMsg`, `PoseMsg`, `AnimationCommandMsg`) live in `include/message_types.h` and exist in RAM only.
Status messages that go to the app unchanged (`OtaStatusData`, `WifiStatus`, `APStatus`, `AnimationStatus`, `GoalStatus`) travel on the bus as their generated protobuf structs.
Callbacks run on the type's worker task, so a subscriber that touches state shared with the control task has to synchronise.
`MotionService`'s subscribers write no motion state: they post into its inbox (`include/motion_inbox.h`), which the control task takes at the start of its next tick.

## Motion pipeline

`MotionService` (`include/motion.h`) subscribes to `CommandMsg`, `ModeMsg` and `GaitMsg`, and `Hexapod::planMotion()` calls its `updateMotion()` once per control tick.
Only the control task changes the motion.
The subscribers and the goal and odometry requests post into `MotionInbox` under its one mutex, and `updateMotion()` starts by taking everything posted since the last tick, so nothing changes in the middle of one.
It applies the modes in the order they arrived, then the newest gait, then the newest stance, then the newest command, then the goal's mail, and in IDLE the joints and the centring (below).
Commands and gaits coalesce, since each is a whole snapshot; modes queue, eight deep and dropping the oldest when full, since a borrow and a hand-back are decided against the mode they find.
What a goal depends on is decided on arrival, under the mutex: its takeover by a stick off centre, the end a mode or a gait implies, and the refusal of an odometry reset while a goal drives.
So is the handheld's priority over the other sources (below).
The end a mode implies is the arbiter's decision from the mode applied last.
No task waits for the control task: the mode, the goal status and the pose the replies carry are the ones the control task noted last.
A goal's 409 and a play judge the mode applied, the one the robot reports, not a mode still queued.
A stop, a puppet pose and the loss of the last client judge it too, but also take a play's borrow still queued as ANIMATE, so they reach a play that has not been applied yet.
A goal accepted while a `DEACTIVATED` is queued is answered 202, since the mode applied still allows it, and is refused at the take, which applies the mode first: its status is `REFUSED`.
A script that asks for a stand waits for the robot to report it before it sends a goal (`RealBackend.set_mode`), and that goal is accepted.
The log lines of what a tick took come after its servo write (`Hexapod::updateActuators`), so a slow console does not delay the write.
The mode is a `MOTION_STATE`: `DEACTIVATED`, `IDLE`, `STAND`, `WALK`, `WALK_NN` and `ANIMATE`.
Each crosses the wire as its `ModesEnum` value (`include/motion_state_wire.h`), so the enum's values are explicit: 2 was `POSE`, which the proto reserves, and the modes after it keep 3 to 6.
A value the robot has no mode for, 2 among them, is ignored by the mode handler and the virtual robot's interface rather than cast.
A robot on older firmware reports 2 when it is in `POSE`: the app shows that as a mode it does not know, with the firmware-too-old hint, and shows none of the modes it knows as the robot's, and the Python facade's mode reads as unknown (`None`), in which no heartbeat keeps a walk alive.

- `DEACTIVATED` puts both PCA9685 boards to sleep, and publishes every servo limp, so a client that subscribes to the angles then gets none rather than the pose the robot held before it sagged.
  A chip keeps its channel registers asleep and restarts them as it wakes, so every mode that activates the servos wakes the boards with every channel off (`ServoBoard::wakeup`) and forgets the pulses written before (`ServoController::activate`): no servo jumps back to the pose it had before the deactivation, and each is limp until written.
  A board the all-off does not reach is left asleep and counts as a failed write, in the backoff and the tick's telemetry, until a later write reaches it and wakes it so before its own pulses.
  The servo page's switch (`ServoStateData`) wakes the boards or puts them to sleep whatever the mode: it reaches the control task through `MotionInbox`, the only task that writes the cached pulses and the driven servos, which applies it at its next tick before the modes taken with it and publishes the angles with the servos it leaves limp.
  `STAND`, `WALK`, `WALK_NN` and `ANIMATE` write all 18 on their first tick, as a stand-up from `DEACTIVATED` always did.
  On the main board's legs these modes first stand up whenever a servo is limp (`include/stand_up.h`): the servos are switched on one after another, 0.15 s apart (`include/servos_in_turn.h`), which spreads the feet above the floor within 3 s, the feet are set down in 0.6 s, and the body rises over them in 1.05 s, no faster than the 60 mm/s its height may change at.
  All 18 at once would draw up to 20 times a servo's stall current and trip the overload alarm.
  A servo that goes limp meanwhile starts the stand-up over.
  For the same reason `STAND` and `WALK` change the body's height at 60 mm/s at most, as between the stand and a gait.
  The mode is reported at once and takes over from the neutral stand, with the sticks, the posture, the goal or the play that arrived meanwhile; limp servos end a goal under way.
  A walk over the map is refused until the robot is up, and one asked for before is over (`SERVOS`).
- `IDLE` keeps the boards powered and computes no pose.
  Entered from a mode that drives the servos, every servo holds the pulse it had when the motion stopped and the first write after it moves nothing else; activated from `DEACTIVATED`, every servo stays limp until a joint or the centring writes it.
  Two writes are taken in IDLE alone, through `MotionInbox` and by the control task: a joint dragged on the app's 3D model (`JointAngleData`, `Message` 212) and the calibration page's "Centre all servos" (`ServoCentreRequest`, request 82).
  A joint is the kinematics' angle in degrees, as the robot reports its angles; `ServoController::setJointAngle` holds it within the joint's travel (`withinTravel`), turns it into a pulse with the servo's calibration and direction as the motion's angles are, and writes that one channel through its board's backoff (`ServoBoard::writeChannel`).
  A joint that would bring two legs within `LEG_CLEARANCE_MM` (`include/leg_clearance.h`), judged against the angles held with the tick's earlier joints, is refused: its servo keeps its angle, and the angles held are published.
  The inbox drops a joint on arrival unless the mode applied last is `IDLE` and keeps the newest per servo until the take; the control task writes the joints only if the modes taken before them leave the robot in `IDLE`, so a joint sent behind a mode leaving it moves nothing.
  The centring is answered at once, 200 when the mode applied last is `IDLE` and no mode is queued, 409 otherwise, and sends every servo to its calibrated centre pulse at the next tick (`setCenterPwm`), before the modes that tick takes, so a mode that arrives after it cannot drop it.
  On the main board's legs it sends them one after another, as a stand-up does, over 2.6 s; a mode that leaves `IDLE` or a servo that goes limp meanwhile ends it.
  There the factory's centre of every joint is straight: the hip straight out, the femur level and the knee square, which ends the feet lower than the stand, so the robot is lifted for it.
  It replaces the joints posted before it, and a joint posted after it is written after it.
  IDLE publishes the angles its servos hold (`ServoAnglesMsg`, bridged to the `angles` topic) on change alone: as it is entered, within travel as the controller held the last pose, after each tick that writes a joint, with the joint held within its travel, and after the centring, as the centre pose in joint angles (`ServoController::centreAngle`, the calibration's centre angle negated, less the tibia's 90); never on a timer.
  A servo no pulse has driven since the boards woke has no known angle: it is published limp (`ServoAnglesMsg::limp`, from `ServoController::driven`), and crosses the wire as a bit of `AnglesData.limp` with the angle 0, or, while every servo is limp, as no angles at all (`include/servo_angles_wire.h`).
  The app's 3D view draws those angles, so a drag starts from where the servos are; a limp servo keeps the angle the model draws, so its first drag starts there, and the controls show how many servos are limp.
  A joint is a position, not a rate, so a link that drops leaves the servo where the last joint put it.
  Leaving an IDLE that wrote a servo, or that was entered from `ANIMATE` (a play's pose, or this ease half done), for `STAND` or a walking mode eases every joint from the angle it holds to the stand through a borrowed `ANIMATE`, at most 1.875 deg a tick, half the servo's top speed, and hands back to the mode asked for (`decideMode`, `docs/animation.md`); a second such mode taken in the tick of the borrow becomes the mode handed back to.
  From an IDLE entered from any other mode and written nothing since, the mode applies at once.
- `STAND` eases the body toward the commanded offset, height and tilt; the gait stays idle, except that a new stance width is reached by stepping the feet there rather than sliding them.
  A posture change is clamped to what the legs can stand in (`clampStandPosture`) and taken only once the feet are at rest.
  The left stick pushed right shifts the body right and pushed up forward; the right stick pushed right lowers the right side and pushed up the nose (`docs/conventions.md`).
- `WALK` turns the stick into a locomotion command for `GaitController`; with `GaitType::TUNED` the stick is a velocity command mapped through the searched gait in `gait_tuned.h` instead.
  For an operator behind the robot, +ly walks forward, +lx strafes right and +rx turns clockwise, in every gait (`docs/conventions.md`).
  A classical gait (`TRI_GATE`, `BI_GATE`, `WAVE`, `RIPPLE`) takes its stroke and cadence from `classicWalkTarget` in `include/gait_speed.h`.
  The `stride` slider picks the stroke per axis: 0 is each gait's speed-optimal stroke at the posture, +1 the longest feasible stroke and -1 0.3 of the optimum, linear in between.
  A positive stride changes nothing where the speed-optimal stroke is already the longest, as BI's lateral one at the default posture; there the forward stroke goes from 61 mm (BI 73 mm) to 122 mm.
  The stick's share (L1-normalised, times `speedFraction(s)`: -1, 0 and +1 give 0, 60 % and 100 %) sets the cadence as a fraction of that stroke's servo-bound top cadence, passed as an explicit `phase_rate`, with the stroke held, so slow walking takes long, slow steps.
  A mixed command takes each axis's share of its stroke and steps at the weighted harmonic mean of the axes' top cadences, which keeps every joint within the servo's speed to first order (test_virtual_robot measures the combined sticks' joint steps), so a small cross-axis part costs the main axis about its own share.
  The generated `gait_envelope.h` holds, per `Stance` (`DEFAULT`, `CRAB`), the walkable postures (`WALKABLE`) and the gait-independent geometry (`STROKE_MAX` and swing and stance kappa samples per axis and posture), and the constants the runtime needs (`STAND_FRAC` per gait, `SERVO_RAD_S`, `CADENCE_MAX`, `TRAVEL_MARGIN_DEG`, `CLEARANCE_MM`, `STATIC_MARGIN_MM`, `DEFAULT_SPEED_FRACTION`); the firmware computes the top cadences at runtime, reading kappa as the running maximum of the samples.
  Every stroke in it keeps the joints within travel less the margin and every leg pair `LEG_CLEARANCE_MM` apart over every classic timing's cycle, and a posture is walkable where its stance strides 20 mm along the axis it walks: forward in the default stance, sideways in the crab, whose feet `stanceFeet` puts straight out to the side of each coxa mount.
  Every stroke also keeps the body centre `STATIC_MARGIN_MM`, 25 mm, inside the support of the feet in stance over the cycles of `TRI_GATE`, `WAVE` and `RIPPLE`, which bounds the crab's forward stroke to 30.5 mm at most, 29 mm at the neutral posture; `BI_GATE` stands on two feet for part of its cycle, has no static margin, and walks the strokes the other timings bound.
  `MotionService` slews a stride change at 1.0 per second while walking and takes it at once at rest; a stride change is not a posture change and does not pause the walk.
  The posture sliders (`s1` lift, `h` body height, `fd` feet distance) are first clamped along a ray from neutral to the walkable region of the stance in force (`clampPosture`).
  A posture change while walking pauses the walk and settles the posture in stages: the lift comes down, the stance and body height move at the lower height, and the lift goes back up, after which the walk resumes.
  A walk entered from a stand at rest in the same posture starts at once; a rising lift needs no settling, a falling one does.
  A classic walk ignores the tilt stick and eases the stand's shift and tilt out, since the envelope was measured on a level, centred body.
  Self-levelling stays on, and the tilt it adds on a slope is not covered by the envelope.
  A stop eases the stroke out from rest and slows the cadence with it (`GaitCommandRamp` in `include/gait.h`), so it passes only through walks a slower stick would take.
  The dead-man's neutral posture is taken like any other, once the walk has stopped; in `STAND` it waits until the feet are still.
- `WALK_NN` hands stride, lift, cadence and ride height to `PolicyRunner`, which runs the exported network every fourth tick on top of the analytic gait.
  Its observation and action decoding is `PolicyCore` (`include/policy/policy_core.h`), which the training environment runs through `host/policy_api.cpp`, so the network trains on the code that deploys it.
  It walks the stance of fd 0 the policy was trained on (`DEFAULT_STANCE`), resets the policy on it and takes no `fd`; leaving `WALK_NN`, the stance steps back to the one the last feet distance set.
  Its `h` is clamped to the classic gaits' walkable region (`clampPosture`) and held for the mode after it, since the policy sets the ride height itself.
  `PolicyRunner::setCommand` turns the sticks into the policy's trained command (forward, right, counter-clockwise) with the walk's signs, so the policy's own input is unchanged by the stick mapping.
- `ANIMATE` plays a clip or a streamed puppeteer pose through `AnimationRunner`.

The stance (`Stance`: `DEFAULT`, or `CRAB`, every leg straight out to its side) is motion state, the `stance` topic (`StanceData`, `Message` 161).
A client asks for it (`MotionService::requestStance`) and the control task takes it at its next tick, after the modes and the gait, and publishes it on `StanceBus` once per change, which the bridge pushes and the snapshot peeks; nothing else changes it, so a command, a handheld frame or a goal walks the stance in force.
It boots `DEFAULT` and is not persisted, as the gait is not.
The feet step to it only where the gait steps them: a stand takes it once the feet are still, a walk stops for it and settles into it as into a posture, and `IDLE`, `DEACTIVATED` and `ANIMATE` leave the feet on the stance they stand on until a stand or a walk takes it.
A stance other than the one selected ends a goal on arrival, as a gait does.
`TUNED`, `AUTO` and `WALK_NN` walk the default stance alone: while the crab is in force, or the feet still stand on it or step from it, a gait request for `TUNED` or `AUTO` is refused before it is published, a goal in `AUTO` is answered 422, and `WALK_NN` is refused by the mode arbiter and the mode restated.
A goal is judged in the stance selected and posted under the inbox's lock with that stance: the post refuses a gait the crab does not walk (422) and a style judged in a stance another client changed meanwhile (409), and the control task refuses such a goal again as it takes it.
A stance the inbox hands over is noted there at once, so a gait or a goal judged before the control task takes it finds it.
The crab asked for in `AUTO` or `TUNED` first selects `TRI_GATE`, published as a gait, which a `TUNED` walk stops for; asked for in `WALK_NN`, or in an `ANIMATE` that hands back to it, it is refused.
The crab is refused as well where a corner coxa's own calibration cannot turn it, on the side the crab points it, as far as the crab walks it: `CRAB_COXA_MAX_DEG`, 61 deg, measured on the crab's forward and turning walks from its 45 deg rest, where the static margin and the legs' clearance and not the coxa's 90 deg travel end them.
A calibration that arrives while the crab is in force and leaves a corner coxa that short steps the feet back to the default stance, posted to the inbox as a client's `DEFAULT` is.
Applying a calibration logs, once, each coxa side it leaves less than its leg's `JOINT_LIMIT_DEG` with its servo; the envelope's longest strides clip on that side.
The control task answers each refusal with the value in force on its topic, the gait, the stance or the mode, so a client that showed the request comes back to the robot's state; it is a reply to that request, never a timer push.
An animation plays on the feet of the stance in force, so one played from the crab moves its legs from the crab's feet and its exit brings them back there; on the default stance's feet it would slide the corner feet 83.5 mm on entry.

Each tick in a stepping mode follows the same order: the body state eases toward its target, the gait command ramps toward the commanded one (`approachGaitCommand`), `GaitController::step` advances the phase and writes the six foot targets (Bezier swing, sinusoidal stance), and `Kinematics::inverseKinematics` turns body pose and feet into 18 joint angles.
The IMU's roll and pitch, turned into the body frame (`include/imu_frame.h`), are added to the commanded tilt (self-levelling), clamped to the stick's own tilt range.
`ServoController::setAngles` converts angles to PWM with the per-servo calibration, holds a servo on a non-finite command, clamps to joint travel and logs saturation per joint type.
A coxa's travel is its leg's `JOINT_LIMIT_DEG`, +-90 deg at a corner and +-45 deg in the middle, where the servo connections meet the body, within the MG92B's safe pulse span, 500 to 2500 us, about its calibrated centre (`include/servo_travel.h`; the whole limit at the factory calibration), and its pulse never leaves that span; TUNED and WALK_NN, searched and trained within 31.5 deg, keep that too (`TRAINED_COXA_LIMIT_DEG`, chosen by `MotionService::coxaTravel`); a femur's and a tibia's travel is `JOINT_LIMIT_DEG`.

Commands arrive asynchronously and only set targets.
If no command arrives within a timeout, `MotionService` applies a zero command; the timeout is shorter while a stick is steering, because the senders repeat their command while one is held.
A command the inbox drops is no command to this dead-man: its window runs from the arrival of the last command taken.
Gait changes are deferred until the gait is not commanded, not repositioning and not settling a posture, because swapping the phase schedule mid-stride drops a swinging foot.
`GaitType::AUTO` changes gait while it walks (`include/gait_morph.h`): from a standstill in the default stance, off the climb, `GaitMorph` steps the feet in place of `GaitController` until the walk's stroke has eased away.
The stick runs linearly over AUTO's speeds: the wave family's, whose duty falls from WAVE's 5/6 at a crawl through ripple-like duties to TRI's 1/2 at TRI's top, then BI's, from `BI_FLOOR`, 70% of BI's top speed, where it stands up, to its top; each duty walks at most 90% of its top speed (`RESERVE`).
The planner (`auto_morph::Planner`) picks the duty and the legs' pattern for the stick, and the morph changes gait through the legs' timing alone: a foot on the floor never moves on it, a foot lifts when the current pattern says, and its swing is stretched, or shortened as far as the servos allow, to land on the pattern's phase.
A foot waits on the floor while lifting it would leave fewer standing than its pattern stands on, three in the wave family and two in BI.
While it waits, the pattern's clock and the stance wait with it for the feet in the air, whose swings run on the servos' time, so the waiting foot stays within its joints' travel and the feet keep to the pattern; a foot that lands late lifts early, from half its duty, to catch up.
A foot in the air keeps the shape of the swing it lifted on, so a plan of another duty, as at the step between TRI and BI, moves it nowhere at once.
A foot still being lowered when the walk starts, as by the ease home of a stop cut short, swings from where it is.
A centred stick stops the walk on the plan it walked; the feet then ease home as after a classic walk.
The telemetry's gait is the classic gait nearest the plan walked, as the plan changes; the schedule loaded is that gait's from the next stop, as gait changes are.
AUTO selected while a classic gait is stepping walks that gait on, picking the slowest of `RIPPLE`, `TRI_GATE` and `BI_GATE` whose top speed covers the stick, until the next stop.
A classic gait selected while the morph walks is walked on as AUTO until the next stop, and a classic gait's goal waits for that stop before it starts.
A stand or a walk entered from `WALK_NN` snaps out the stroke the walk before it left commanded, and the feet ease home from where the policy left them.
`test/test_auto_morph` checks AUTO's walks against the classic walks' joint speed and the feet their patterns stand on.

Mode changes are decided by the pure function in `include/animation/mode_arbiter.h` and applied only by the control task, in the order the modes arrived, which makes it the one place the mode changes.
An animation play borrows `ANIMATE` from the current mode, and the control task asks for the mode back when the clip ends by posting the hand-back into its own inbox, behind every mode that arrived before it.
`DEACTIVATED` and `IDLE` always apply at the next tick, even mid-play, which is the safety property.
Waking or sleeping the two PCA9685 boards waits 5 ms per board (`include/peripherals/drivers/pca9685.h`), so the tick that enters or leaves `DEACTIVATED` overruns its 5 ms period by about 10 ms, two ticks, on which the robot is not being driven.
`deactivateServos()` in `src/request_handlers.cpp` publishes `DEACTIVATED` and waits 50 ms before a restart, a reset or a deep sleep.
The control task takes the mode within the rest of its period and the next tick's sensor read, and writes the second board's sleep bit about 5 ms after the first, so both are asleep at most about 12 ms after the publish; the 50 ms leaves room for one I2C transfer timing out on the way (20 ms), not two.
`MotionService` publishes every mode it applies, and the mode a refused borrow keeps, as `ModeMsgKind::APPLIED`, after it is in force and noted for the replies.
The robot reports a mode only then: the app bridge and the ESP-NOW adapter's mode mirror take `APPLIED` alone, so a client never sees a mode the robot is not in, and one that waits for the report finds it in force.
The status LED shows the latest mode message only if it is `APPLIED`, so it can lag during a graceful leave.

The gait and kinematics math has two mirrors outside the firmware.
`simulation/src/robot/firmware_gait.py` is the port the simulation's research modes run on and must stay in step, enforced by `simulation/tests/test_firmware_gait_parity.py`; the app draws the robot with its own forward kinematics, which the firmware has none of.
`include/gait_tuned.h` is generated by `simulation/export_gait.py`, `include/gait_envelope.h` by `simulation/export_envelope.py` and `include/policy/hexapod_policy.h` by `simulation/export_policy.py`; none is edited by hand.
`include/gait_climb.h` is generated by `simulation/export_climb.py` and is not edited by hand either.
The same holds for `include/gait_new_legs.h`, by `simulation/export_new_gaits.py`.

### Handheld priority

The ESP-NOW adapter tags each command with its origin (`CommandOrigin`, `include/message_types.h`): `HANDHELD_MOVING` when any axis of the frame is off centre, the `STAND` height trim included, and `HANDHELD` otherwise (`include/communication/handheld_input.h`); every other command is a `CLIENT`'s.
An axis under 3 % of full scale (`HANDHELD_AXIS_THRESHOLD`) is centred first: the controller rescales from its own deadzone, so a thumbstick drifting just past it sends small axes at 50 Hz.
The handheld drives for `MotionInbox::HANDHELD_PRIORITY_MS` (600 ms, equal to `STEERING_TIMEOUT_MS`) after its last moving frame.
Meanwhile the inbox drops every client's command, centred or not, so the app's 200 ms heartbeat and the facade's keep-alive no longer stop the handheld's walk for a tick and move its posture; the handheld's own centred frame is its stop and is taken.
A handheld whose link drops mid-walk is therefore stopped about 600 ms after its last frame, though the app's heartbeat goes on arriving.
The stop is the dead-man's, with `link_lost` set, unless a client's centred heartbeat arrives between the window's end and the tick that would fire the dead-man: that command is then taken and stops the walk itself, without `link_lost`.
With the app open, a radio loss so walks the handheld's last stick for up to the full 600 ms, where the app's heartbeat used to stop it within 200 ms; only a mode stops it sooner.
A goal asked for meanwhile is refused with 423, and a running goal ends `CANCELLED` on any moving frame of the handheld, its tilt stick and its height trim included.
After the window the robot stays stopped: a client's stick off centre is dropped until a client has sent a centred command, so neither a script's keep-alive nor a stick the app held through the drive walks the robot again by itself, as long as that client is the only one.
Commands carry no client's identity, so one centred command from any client ends that wait for all of them.
With a second client connected a stale stick can therefore walk again: the app's centred heartbeat releases a non-facade script's stream, the facade's centred keep-alive releases a stick held in the app, and a second app tab releases the first's.
The app's heartbeat, centred while its sticks are untouched, ends the wait within 200 ms in `STAND`, `WALK` and `WALK_NN`, the modes it heartbeats in; in `IDLE` or `DEACTIVATED` the wait lasts until its first centred send, so the first stick pushed after a switch to `STAND` can be dropped.
Modes, gaits, animation plays, poses, servo writes and settings from any source are not gated, so the stops always pass: `DEACTIVATED`, `goal_cancel` and `AnimationStop`.
Whether the handheld drives is reported with the mode, as `ModeData.handheld`: the control task reports the mode applied again, as `APPLIED`, on each change of the flag, so the mode's other observers see an unchanged mode, and the snapshot a subscribe to the mode is answered with carries both to a client that connects between pushes.
Outside the window the handheld's centred frames, which it sends at 5 Hz whenever it is switched on and at 50 Hz while a button is held, are dropped whole, posture included, while a client's command is in force (roadmap 11.1b).
A client's command is in force for `MotionInbox::CLIENT_IN_FORCE_MS` (2 s, equal to `COMMAND_TIMEOUT_MS`, the dead-man's longest window) after its arrival, if the handheld let it through; a centred heartbeat that a goal swallows counts, as the goal is a client's.
So an idle handheld beside the app or a script neither stops its walk nor moves its posture: the height, lift (`s1`), feet distance and tilt are the client's.
A dropped frame is no command to the dead-man, so it keeps no lost walk alive: a lost client's stick is still stopped after 600 ms, with `link_lost` set until the handheld's frames are taken again, 2 s after the client's last command.
With no client in force the frames are the handheld's commands, taken whole: a handheld on its own holds its height trim and refreshes the dead-man, so it ends no session with a dead-man stop.
The live client therefore wins the posture: after a trim with the app open, the app's height returns once the window ends, 600 ms after the release.
A stick that drifts 3 % or more past the controller's deadzone holds the window open: the app is muted and goals are refused while the app shows "Handheld driving"; switching the handheld off, or raising its deadzone (`deadzone <n>` on its CLI), ends it.

## Odometry and goal moves

`include/odometry.h` dead-reckons the robot's pose from the gait it commands, and `include/goal_controller.h` closes a move on that pose.
Both are ports of SpotMicroESP32-Leika's, to six legs and the body frame of `docs/conventions.md`: x right, y forward, yaw counter-clockwise, in metres and radians, in the frame the robot faced at the last reset.

### Odometry

`KinematicOdometry` takes the six foot targets the gait placed, before the body's tilt and shift, since those move the body over the planted feet and the robot travels only as far as the gait strokes them.
A foot is on the floor when its gait phase is in stance and it is within `LIFTED_MM` (3 mm) of the lowest foot, which keeps a foot a stopped walk is lowering from counting.
The robot's step each tick is the inverse of the least-squares rigid motion of the feet that were on the floor in both this tick and the last; the yaw comes from the fit only when at least two feet were down in both.
The stop's ease home is credited tick by tick through the same fit, as the feet that stay carry the body while the lifted ones come down; `restStep` predicts where that ease will leave the robot, fitted in parts from one foot's joining to the next, for the goal's rest pose only.
It knows only what the gait commanded: servo lag, slip and short steps make the robot travel otherwise.

`FusedOdometry` corrects the heading with the gyro's yaw rate, taken from the DMP's yaw: its change between two packets over the time between them, in the body frame through `imu_frame.h`'s `YAW_SIGN`.
The chip integrates the gyro at 200 Hz, so the walk's yaw rocking does not alias into that mean as it did into one raw gyro sample held over the read period; the raw gyro is still read for the policy.
The IMU is read every 25 ms and the control runs every 5 ms, so a packet's rate is fused on the tick that read it, over the time since the last one, and only while the packet before it is at most `GYRO_STALE_S` (50 ms) old and no FIFO reset came between them; the heading follows the feet in between and across a stall.
The two rates are weighted by their variances, which puts the gyro's weight up while walking and the feet's while standing.
The gyro's bias is learned by a scalar Kalman filter on the difference of the two rates, and only while the robot is still: every foot down and no gait cycling, the body's yaw over the planted feet still, and the feet's own rate quiet, all kept up for `SETTLE_S` (0.2 s).
A stance change, a body tilt or an easing body shift is therefore taken neither for bias nor for travel.
A still robot whose gyro reads more than `HAND_TURN_RATE` (0.15 rad/s, three times the bias the filter expects) off the feet and the learned bias is being turned by hand: the heading takes the gyro's turn, and nothing is learned from it.
A slower turn by hand is learned as bias within seconds and lost to the odometry, so do not count on its heading after one.
The mapping, which sees the walls, follows such a turn, but its heading stays up to 5 deg off after a quarter turn (simulated).
Do not lower the threshold or tie it to the bias's variance: a robot turned slowly in its first seconds would learn that as bias, take standing still for a hand's turn from then on, and its heading would run away without recovering.
The constants are Leika's (gyro noise measured on its Pico, the feet's error model fitted in its MuJoCo model); neither is measured on this robot.
The feet's own yaw is kept beside the fused one as `kinematicYaw`, for diagnosis.
The odometry runs in every mode that steps the gait, is paused when the motion leaves it (so no sample or stillness spans the gap), and holds its value otherwise.

The pose is in every telemetry tick (`TickSample` fields 16 to 20: `odom_x`, `odom_y`, `odom_yaw`, `odom_kinematic_yaw`, `odom_distance`), and `odometry_get` (request 130, reply 130) reads it and optionally resets it.
A reset must be asked of a robot that is still: a walk under way would be counted into the new frame.
A reset asked while a goal drives is refused with 409 and resets nothing, since it would move the goal's frame.

### Goal moves

A goal is a correlation request (`goal_move`, 131) carrying a kind and the walking style, accepted by `MotionService::startGoal` on the adapter's task and walked by the control task, through the motion inbox as every other input.
The kinds are `FORWARD` (m, negative is backwards), `SIDEWAYS` (m, positive is right in the firmware's frame, which the facade maps), `TURN` (rad, counter-clockwise positive) and `ARC` (radius in m above 0 and an angle, positive curving left; a circle is an arc of 360 deg).
The style carries `gait`, `speed`, `stride`, `s1`, `h` and `fd`.
Speed is a share in (0, 1] of the gait's top speed at the posture (`goalTops` over `gait_speed.h`'s envelope), and AUTO's is the stick it walks on AUTO's speed scale, whose top is the span of its linear run (`auto_morph::StickScale`), so the speed a goal slows and stops at walks in proportion to its stick.
The reply is 202 with the goal's status when accepted, 400 when malformed, 409 when the mode the robot last reported, not one requested and not yet applied, is other than `STAND` or `WALK` (deactivated, animating, or `WALK_NN`, which has no stance flags for the odometry) or a firmware update is running, and 422 for a style it cannot walk: TUNED (no speed envelope), a posture none of whose cells walks the goal's axes, and on the main board's robot any gait but `WALK` (`walksGoals`).
A goal asked for while the ESP-NOW handheld drives is answered 423 (Handheld priority).
A goal accepted while a `DEACTIVATED` is queued is answered 202, and is then refused at the take with the status `REFUSED`, since the robot is deactivated by then.
A goal accepted while another runs replaces it.
A posture that is not walkable is clamped as the sliders' is.
On acceptance the goal takes the style's posture and gait through the existing WALK posture paths (the settle) and the gait swap, enters `WALK` from `STAND`, and then writes the walk's sticks itself every `GOAL_PERIOD_TICKS` (4) control ticks, through the path the app's commands take.
An AUTO swap at rest is not a gait change and does not cancel.

Every four control ticks `GoalController` compares the rest pose with the target in the frame the goal started in.
The rest pose is where the robot would come to rest if its sticks centred now: `MotionService::restPose` walks that stop ahead on copies of the command ramp, the stepper walking (the classic gait, or AUTO's morph) and the fused odometry, in steps of four control ticks (`STOP_PREDICTION_DT_S`, 20 ms) until the gait stops cycling, and adds the ease home through `restStep`.
On the virtual robot the prediction made as the sticks centre is within 4.4 mm and 2.3 deg of where the robot settles; stepped at the control period, at four times the cost, it is within 0.02 mm, and its fused heading within 0.5 deg, as it fuses no gyro.
A prediction costs 13-14 us on average on the host built with `-O2`, and 43 us in the native test env's unoptimised build, where its worst call over a sweep of goals was 147 us; its cost on the ESP32-S3 is not measured yet.
Each goal's worst prediction is logged at INFO once the goal ends, after that tick's servo write (`goal <id>: rest prediction worst <us> us of <count>`).
Each kind of goal sets its sticks from the rest pose:

- **Distance:** the remaining distance along the axis sets the stick: the asked speed, slowed in proportion over the last `SLOW_DOWN_M` (50 mm), or over the distance two stops' coasts cover at that speed when longer, and never below `MIN_FRACTION` (0.2) of the asked speed.
  The start heading is held with a turn stick of `HEADING_GAIN` (2.0 per rad of fused heading error) clipped to 0.3, and the start line with a stick across it.
- **Turn:** the remaining angle on the unwrapped fused yaw, slowed over `SLOW_DOWN_RAD` (30 deg) to the same floor.
- **Arc:** a forward stick with the turn stick its radius implies, slowed on the angle its position has left to sweep about the arc's centre; the same heading gain steers the heading toward the arc's tangent at that position.
  The turn stick is scaled by a gain learnt from the heading's lag behind that tangent (`TURN_GAIN_RATE`), as BI's feet slip in a turn and the heading hold alone keeps a lag that lays the walk outside the circle.
  A settled arc is reached when the fused yaw is within 3 deg of the arc's angle, the swept angle within 3 deg or, on a tight arc, within what 30 mm of its end allows, and the position within `ARC_REACHED_M` (30 mm) of its end.
  One on its end point whose heading misses gets a pass that turns in place; one whose angle is swept off its circle has no remainder to walk and ends `TIMED_OUT`.

The goal's walk strides no further along its axis than what remains from its rest pose (`GoalController::strokeCap`, applied in `applyWalkTarget` by `withStrokeCap` in `gait_speed.h`): every stroke is scaled down alike and the cadence raised in proportion, up to the shorter strokes' top cadence at the duty walked, AUTO's plan's own under the morph, so the speed holds and no step carries the robot past the target; the cap never goes under the gait's deadband, which would stop the gait with the goal still running, and a client's walk keeps the stride's stroke.
The main board's robot needs no cap: its stick shortens the stroke itself, so the slowdown's last steps are short ones.

Once stopping now lands nearer the target than stopping at the next prediction would (the rest pose within half of what it moved since the last), or the rest pose is within a quarter of the tolerance (`ARRIVE_SLACK`), the pass has arrived for good: the sticks centre, or a straight walk off its line walks only across it, and the controller waits until the gait is not commanded and the feet are at rest, then judges the settled pose.
The capped stroke makes the last centimetre slow at the wave family's high duties, whose short strokes step at about 1.2 cycles a second.
Each of 21 forward goals (0.90 to 1.10 m) and 21 turns (70 to 110 deg) on every classic gait, at full and half speed, ends in one pass on the virtual robot, within 3.4 mm and 1.9 deg, and so does each crab goal measured on every classic gait: five sideways walks of 0.90 to 1.10 m, five turns and a forward 0.2 m, at full and half speed.
The progress is the furthest the rest pose has come toward the target: within each step it moves back and forth by a few millimetres, which is not reported as going back.
So it reads 100 % from an overshoot on, through a corrective pass back and a goal that then ends `TIMED_OUT`.
The tolerances are 10 mm and 3 deg, an arc's end within 30 mm and 3 deg, and a straight walk's cross-track within 20 mm.
Outside them it runs a corrective pass on the remainder, `MAX_PASSES` (3) passes in all, and then ends `TIMED_OUT`; so does a pass longer than twice its expected time plus 2 s.

A goal ends early, as `CANCELLED`, on:

- a `goal_cancel` request (132);
- a stick off centre (lx, ly or rx) on the `CommandMsg` bus from the app, a gamepad or a script, unless the inbox drops it (Handheld priority);
- the ESP-NOW handheld moving any of its axes;
- a mode change, or a gait change requested over the wire;
- the requesting client leaving, found by its adapter and id, so another client's disconnect does not end it while the app stays connected;
- 2 s (`OWNER_SILENCE_MS`) without a frame from the requesting client, for a link that went away without saying so.

While a goal runs, a command with every stick centred is ignored, posture fields included, so the app's heartbeat, the Python keep-alive and the ESP-NOW controller's centred packets do not disturb it, and the dead-man stop does not stop it.
A goal taken after the dead-man stop fired ends that stop, as a command would, and once the goal ends the stop watches the link again.
When a goal ends the robot stands at rest with no cadence left.

The status (`GoalStatus`: id, state, kind, target, progress, x, y, yaw, passes) is an observable: `observeStatus` pushes it as `Message` 300 on every state change and every 5 % of progress, never on a timer, and a subscribe to it is answered with the current one.
The states are `IDLE`, `SETTLING`, `RUNNING`, `REACHED`, `CANCELLED`, `TIMED_OUT` and `REFUSED`; `SETTLING` is both the start (posture and gait) and the rest before each judging.

### Heading hold

A client's `ControllerInputData` with `hold_heading` (field 8) set asks a classic walk to hold its heading on the fused odometry's yaw while its turn stick is centred; the app's walk adjustments carry a toggle for it, and the ESP-NOW handheld never sets it.
`HeadingHold` takes the heading once the walk stick is off centre and the turn stick has been centred for `SETTLE_S` (two of the command ramp's time constants, as a let-go turn coasts on), then adds a turn stick against the yaw's error by the goals' law (`HEADING_GAIN`, at most `HEADING_STICK_MAX`) outside a 1 deg deadband.
A turn stick, a centred walk stick, a command without the flag, a goal, TUNED, an odometry reset or a mode other than `WALK` lets the heading go, and the dead-man stop clears it with the command.
In MuJoCo a full forward stick on BI turned 8.4 deg in 8 s without the hold and 0.5 deg with it (`simulation/tests/test_heading_hold.py`); TRI and WAVE drift under 0.5 deg there, inside the deadband, so the hold steers them nothing.

### Climb

A client's `ControllerInputData` with `climb` (field 9) set asks a classic walk in the default stance to walk the climb's posture instead of its sliders': an 80 mm lift on a body raised 37.5 mm (h -0.75) over the neutral stance, where the classic lift, `(s1 + 1) * 20` mm, stops at 40 mm.
A lift that high walks only on a raised body, outside the classic envelope's grid, so `simulation/export_climb.py` measures that one posture by the envelope's own checks (joint travel, reach, leg clearance and static margin) and writes its strokes and kappa samples to `include/gait_climb.h`; `climbWalkTarget` turns the stick into a stroke and cadence from them by the classic law.
`walkPostureOf` makes the climb part of the walk's posture, so turning it on or off settles between steps as any posture change does: the lift comes down, the body rises or sinks, and the lift goes up.
AUTO climbs on WAVE; the crab and TUNED walk their own posture when asked to climb, no goal climbs, and the ESP-NOW handheld never sets it.
Walking steadily, every full stick in every classic gait keeps the joints within travel and the servos' speed; BI turning at full stick moves a tibia 4.37 deg in one tick of its first steps, past the servo's 3.75 (`test_climb`).
In MuJoCo, against a sharp-edged step and from six start distances over a stride, the climb on WAVE got onto 70 mm from all six, and the classic walk at its tallest lift on a raised body (s1 1, h -0.5) from two at most (`simulation/tests/test_climb.py`); both stop at 80 mm.
The climb cannot feel the ground: it steps every foot as high, and stepping down off a step lands the feet where the walk expects a floor.

## Sensors

`Peripherals` (`include/peripherals/peripherals.h`) owns the IMU the board carries (`Board::imu`: the MPU6050, or the LSM6DSV16X on the main board; orientation, gravity, gyro) and the HMC5883 magnetometer, each behind its `USE_*` flag, on the shared `I2CBus` (`include/peripherals/i2c_bus.h`, `esp_driver_i2c`).
The control task reads the IMU every 25 ms and publishes roll, pitch, yaw and compass heading together as one `IMUAnglesMsg`.
The bus takes its lock with a bounded wait, so a busy bus fails a transfer instead of stalling the 5 ms loop.
Bus pins and frequency come from the persisted peripheral settings and are applied at boot only: re-opening a live bus would invalidate every device handle.
The two PCA9685 servo boards sit on the same bus: 0x41 drives the right legs (servos 0-8) and 0x40 the left (servos 9-17).
On the main board each servo's pulse begins at a count of its own within the 20 ms (`Board::pulseStart`), so the servos of a side take their new targets 2.15 ms apart and do not all start at once.
A channel's start never moves and no pulse runs past count 4095, or the chip would skip a pulse at every new width; the servo page's pulse is refused beyond that.
IMU calibration offsets are measured on request while the robot rests, persisted by `ImuCalibrationService`, and given to the driver at boot because the chip forgets them at power-off.
The stored file names the IMU it was made on (`imu_calibration::madeOn`), so one copied from a robot with the other chip is left alone; a file without a name is the MPU6050's.

### LSM6DSV16X

The main board's IMU (`include/peripherals/drivers/lsm6dsv16x.h`, 0x6B on the servos' bus) fuses the accelerometer and the gyro itself and hands out a rotation vector, 120 a second, through its FIFO.
Each read takes the FIFO's words one transfer each, usually three, and keeps the newest; with the count, the gyro and the temperature that is about 1 ms on the bus every 25 ms, by calculation.
No transfer has more than 8 data bytes, 0.25 ms at 400 kHz, since a longer one would delay the overload alarm's readings.
More than eight waiting words are dropped unread, which counts as a FIFO reset for the odometry.
The driver computes roll, pitch, yaw and gravity with the MPU6050's formulas (`include/peripherals/imu_angles.h`), so `imu_frame.h` holds for both chips.
The chip gives x, y and z of the rotation as half-precision numbers and never w, which near half a turn from the heading at the start is almost 0 and lost in their rounding: completed from them alone, the heading is up to 2.5 degrees off there and stands still and jumps.
So the driver carries w on with the gyro, less a bias it learns against the chip's rotation while the robot hardly turns, and holds it between the bounds that one step of x, y and z leaves.
After a transfer that failed the heading starts again from the chip's own w, at most 2.5 deg off near half a turn, since the gyro's next reading says nothing of the turn before it.
On the host, with a gyro bias of 1 deg/s and an error of scale of 1 % (the datasheet's typical is 0.3 %), the heading is then at most 0.6 degrees off and steps by at most 0.2 in turns of 3 and 5 deg/s and 0.4 at 60, level and tilted.
A robot that rests there for long can drift to those bounds, up to some 4 degrees, without a jump.
The first second's vectors are not used: the datasheet gives the fusion 0.7 s to find the attitude and 0.8 s for the gyro's bias.
The chip learns that bias again whenever it lies still, so it is not stored for the fusion; the calibration stores the raw gyro's bias and the level, which the driver takes out of what it reports.
The gyro measures up to 1000 deg/s and the accelerometer up to 8 g; in MuJoCo the sprint reaches 300 deg/s and 4 g beside gravity.

Nothing has run on a chip.
From the datasheet, before any calibration: gyro bias 1 deg/s and accelerometer offset 12 mg (0.7 degrees of tilt), both typical; noise 2.8 mdps/sqrt(Hz), some 0.02 deg/s in the 49 Hz that 120 readings a second leave; heading drift 0.7 to 5.9 degrees in 5 minutes, by how roughly it is moved.
Only the chip can show:

- **The rotation vector's direction.** The driver takes it to turn the body into the world, the usual meaning, which neither ST document states. Tilt the robot by hand with the servos off: nose down gives a negative roll and right side down a negative pitch in the telemetry, and a turn to the left a falling yaw. All three reversed means the vector turns the other way; negating x, y and z where the driver decodes them (`rotation()`) corrects the angles and the carried w together.
- **The heading past half a turn from the start.** It should pass smoothly in a slow turn by hand; steps of a degree or more mean the gyro carries w the wrong way.
- **The heading over a full turn.** The chip's clock is off by a share it does not say whether the fusion corrects; four turns by hand should read 1440 degrees.
- **Bias, drift and noise on the walking robot,** and whether the servos' vibration keeps the fusion from settling.

### I2C scan

The I2C page's scan probes every unreserved address, 0x08 to 0x77, and the reply lists every one that acknowledged (`include/peripherals/i2c_scan.h`).
The probes run on the control task: the bus's interrupt is bound to the core that opened the bus, the control task's core 1, and in IDF 5.4.2 an `i2c_master_probe` from core 0 can take a stale completion of the previous probe for its own and report a device that is not there.
Probed from the BLE task on core 0, the scan returned some 16 random low addresses, cut at the reply's former 16 entries, and none of the robot's real devices; the race is read from the driver source and not yet confirmed on the robot.
Every other transfer runs on core 1 as well: the control task's, the EventBus worker's servo writes and the IMU calibration's `imu_cal` task, so no transfer from core 0 meets a probe's latched completion.
The request handler posts the scan and waits for it, at most 500 ms; the control task probes up to eight addresses after each tick's servo write, so the sweep takes 14 ticks.
A probe the driver times out holds its tick for 20 ms instead, some four missed ticks, and ends the sweep; the driver fixes that limit for a probe's clock stretching, and a shorter wait would return with the probe still on the bus.
The driver probes at 100 kHz whatever the bus frequency, about 0.1 ms an address on the wire, so the eight cost a tick some 1 ms by estimate; the tick's `compute_us` in the telemetry includes them, which is where to read the real cost.
A probe takes the bus lock without waiting, so the control task never waits on another task for it.
A bus that another task holds fails the scan with 503, "The I2C bus is busy", and one that is not running or failed a probe, a timeout among them, with 503, "The I2C bus is not running or failed a probe", instead of reporting the address as empty; a second request while a scan runs is refused with 503 as well.
`test/test_i2c_scan/` checks the set reported, the range, the probes per tick and the refusals against the register fake, which cannot reproduce the driver's cross-core race itself.

### I2C errors and recovery

The IDF 5.4 driver fails a NACK and a timeout alike, with `ESP_ERR_INVALID_STATE`, so `I2CBus` classifies each failed transfer itself (`include/peripherals/i2c_health.h`).
A failure that left SDA or SCL low, or that spent the transfer timeout (20 ms, less one tick), counts as a timeout; any other is a NACK.
The counts are kept per device address since boot, survive a restart of the bus, and reach the app in `AnalyticsData.i2c_errors` with `i2c_bus_recoveries`; the metrics page lists them.
A device cut off mid-read holds SDA low until it has clocked out its byte, and the driver's own bus clear does not free it on the ESP32-S3, because the peripheral reset that follows cuts the hardware's pulses short.
So after a failure with SDA low and SCL high the bus releases its pins, gives up to nine SCL pulses on them and a STOP, and starts again, at most once a second.
Only the core that opened the bus recovers it, as starting the bus binds its interrupt to the core that starts it: a failure on the other core leaves the once-a-second slot to the owner core's next transfer, which finds the same held SDA.
A held SCL is clock stretching or a device without power clamping the lines, which pulses cannot free.

`I2CBus` has two instances: `instance()` on port 0, the servo boards' and the motion sensors', and `camera()` on port 1.
On the present board the camera's driver opens port 1 itself and `camera()` stays closed.
A board whose sensors share the camera's pins sets `cameraSharesBus` in `include/board.h`: `camera()` then opens the bus and the camera's driver uses it.
That bus is not recovered from a held SDA, since a recovery deletes the driver's bus and the driver refuses that while the camera's device is on it.
Its errors are counted but not yet part of the analytics, and an I2C scan covers `instance()` alone.

Each PCA9685 is a `ServoBoard` with its own write backoff, so a board that stops answering neither stalls the control loop nor stops the other board's writes.
After three failed writes in a row a board is tried every 500 ms, and on each of its turns again once it answers.
A board that answers again without auto-increment in MODE1 lost power, so it is started again: asleep, prescale set, the current pose written into its channels, and woken only if the servos were active.
A board that did not answer at boot is started the same way when it first answers.

## Servo supply (main board)

The main board switches the servos' 6 V supplies and both PCA9685s' outputs with one pin each (`power` in `include/board.h`), and watches its battery and its charger.
The robot in use has none of this, and none of it runs there.
No main board exists yet: the order below is tested on the host (`test/test_servo_power/`, `test/test_overload_guard/`, `test/test_power_policy/`), and every voltage and time in it is a proposal.

**Switching on** is one call of the control task, `ServoController::activate()`, which every mode and the servo page's switch go through:

1. Refuse if the power task blocks the servos, or if an update or a test command has the supply.
   One claim decides that in one step (`SupplyClaim`), since an update starts on another task; the servos hold it until their supply is off.
2. Start both servo boards afresh, awake with every channel off, and read back that they run.
3. Set both sensors to raise the overload alarm (below), read that back, and watch it.
   Until step 6 any alarm cuts at once, since the servos have no pulses that explain one, and so does a timer after 200 ms, whatever the bus does.
4. Raise the supplies and wait until no leg draws more than 100 mA: without pulses three servos take some 30 mA, and the sensor's offset is under 5 mA.
   So a fault in a leg that is too small for the alarm keeps the servos off.
5. Wait until the sensors read 5.5 to 6.6 V at all six legs.
   They measure voltages beside the currents then, so the alarm goes on and only sees an overload in twice the time.
   Then currents alone again, read back, and once more no leg above 100 mA, since a leg without its voltage draws none.
6. The first tick whose pulses reached every board it wrote turns the outputs on (`endTick`).

Each wait takes 50 ms at the most, during which the control loop stands still and the servos are limp.
Supply and outputs go on only while nothing has cut, decided under the same lock as the cuts, so none is undone.
The servo page's pulses arrive on another task and wait for the next tick, which writes them as it writes the motion's.

A failure in any step switches off again: outputs, then supplies, then the boards, so the first two need no bus.
So does a servo board that stops answering for three writes while the servos run, because one side would hold its last pulses while the other walks on.
The motion then goes to `DEACTIVATED` and reports it, and nothing raises the supplies again but a new mode or the servo page's switch.
While the servos run the sensors measure currents alone, so a leg whose voltage collapses then goes unseen.

**What blocks the servos** is decided by `PowerPolicy` in the `power` task (core 0, priority 3, 4 KB stack in PSRAM, every 100 ms):

- no pack proven: the charger stops charging and loads the battery's net for 1 s, which only a pack holds above 1 V (`PackCheck`), at the start and each time USB is plugged in or out;
- USB plugged in, or five polls of the charger without an answer, one a second;
- a low battery: under 6.9 V at the start, or under 6.5 V for 3 s, latched until the next start.

When a block arrives while the servos run, the motion sits down first (`MotionService::sitDown`): it stands, lowers the body as far as the stance allows and goes limp, within 4 s, and hears nothing from a client meanwhile but a stop.
A robot that was standing up is lowered from the height it had reached, one whose body still lies on the floor goes limp at once, and one whose servos are limp already wakes none.
Whoever holds the controller is told why: `PowerStatus` (`Message` 322, `include/power/power_status.h`) carries what blocks the servos, why the robot last refused them power or took it, and how often it did, so the same reason twice is news twice; whether they have power now, which the servo page's switch follows, through a restart too; and what the charge does, below.
A reason or a change of the charge is pushed at once, the battery's voltage and the legs' currents once a second at the most and only if they moved; the app raises a notice with the reason on any page and shows the figures beside the servo page's switch.
On the robot in use the message stays zero and the app shows nothing.
A low battery on battery power then ends in deep sleep, half a second after its reason went out, without a wake-up source; the switch or the reset button starts the robot again.

**The charge** is the BQ25887's own; the firmware only sets its limits and may stop it (`ChargeControl`, `Bq25887::SETTINGS`), once a second from the `power` task:

- 4.10 V a cell instead of the chip's 4.20 V, 1.5 A, and what USB may give, which half the voltage of the port's CC line on GPIO2 tells (`UsbPort`): 0.5, 1.5 or 2.5 A.
  That limit falls at once and rises after three equal readings, and is written only once the chip has detected the supply, because the detection writes it too.
- Every setting is read back on every poll.
  One that differs is written again with charging stopped, and the charger charges only while all read back right.
- Every poll serves the chip's watchdog, unless the chip keeps neither its settings nor the stop: its own defaults are then the safer ones.
  40 s after the firmware stops, the chip goes back to its own defaults, 4.20 V, 1.5 A and charging, and a stopped charge starts again: **only pulling the plug surely stops one**.
  Every page of the app says to pull it while a setting does not hold, while the supply's voltage or the charger is out of its limits, and while the cells' temperature is.
- Without a proven pack it charges only from a port of more than 500 mA, to wake a pack its protector has cut off.
  It does so for 2 h in all from one plug to the next, then stops until the plug is pulled, and the app says so (`ChargeControl::UNPROVEN_MS`).
  That is the chip's own fixed precharge time (SLUSD89B, 8.3.4.6), which the firmware counts because the pack check, every 10 s, stops the charge and so clears the chip's timer.
  If the battery or the overload alarm cannot be watched, no pack check runs, and since that proves no pack the 2 h hold too.
  A restart of the firmware starts them anew.
- Any pack is charged for 12 h at the most from one plug to the next, or since the chip last ended a charge by itself (`ChargeControl::CHARGE_MS`).
  The firmware counts them, and this time ends the charge: every stop, for a pack check or to write a setting, clears the chip's own timer, and that one runs at half the rate while the input is limited, so an undisturbed charge would last up to 24 h (SLUSD89B, 8.3.4.6).
  The chip's timer stays at its default as the backup.
  A 0.5 A port may not fill an empty pack in that time.
- With the robot on a charge does not end by itself, since the logic's current hides the chip's end point; one that has used up its 12 h starts again below 8.0 V if the pack has been at 8.0 V or more at rest since then, and otherwise only after the plug was pulled.
  A restart of the firmware forgets this and starts a new 12 h, as the chip's own watchdog does without the firmware.
- With the robot on, a weak port or an empty pack may not charge at all, since the robot takes what the charger gives.
  If the battery has not gained 10 mV in five minutes with USB in, the app says once on any page, and as long as it lasts on the servo page, to switch the robot off to charge (`ChargeProgress`; the figures are proposals).

`test/test_charger/` checks the registers against the datasheet's bit weights (SLUSD89B, tables 8 to 16) and the control against a chip that forgets, refuses or falls silent.

**The overload alarm** cuts the servos before the battery's protector cuts everything, the processor too, 2.4 ms after the pack passes 21.3 A.
Each side's INA3221 (`LegSupplies`) pulls GPIO3 low while its three legs together draw more than 9.5 A or one leg more than 7.5 A.
From that edge on, a hardware timer cuts the supplies after 1.2 ms unless readings prove both sides together under 19 A and every leg under 7.5 A (`OverloadGuard`).
The legs count apart because a leg's reading ends at 8.19 A and the sum is made of the clipped readings.
So a bus that hangs, a task that does not run and a sensor that does not answer all end in the cut.

- A round of proof is four transfers of some 0.12 ms: each side's flags of its legs over their limit, and each side's sum.
  A flag stands until it is read, so a flagged leg's own current is read too.
  Each proof has its own date, the oldest is renewed next, and the cut comes 1.2 ms after the oldest one's reading began.
  Rounds follow each other until the pin has been high for a round of conversions, 0.46 ms: reading the flags clears them, and the datasheet does not say whether the pin follows.
- The readings are the `overload` task's (core 1, priority 20, 3 KB stack in internal RAM, `SensorReader`).
  By the clock, every 17 ms and during an alarm between two rounds, it also reads one leg's current or one of the sensors' settings (`SensorWatch`).
  Behind that, outside an alarm, it reads both sides' sums for the step rate limit: two transfers under one hold of the bus, 0.24 ms, that leave the sensors' flags, limits and conversions as they are.
  An alarm that comes meanwhile waits for one transfer at the most.
  It cuts when a leg passes 5 A in ten readings running, over a second (three stalled servos take 3.75 A), when a setting is not what was written, and when a sensor misses three readings running.
  A leg's current older than 0.3 s counts as none.
- Simulated with a servo board's write before every round, the proofs keep a harmless alarm alive up to 0.17 ms a transfer (`test/test_overload_guard/`).
  A peak that is over within 0.3 ms passes when no alarm was up before it; during a lasting alarm the margin is smaller.
- No transfer on the servos' bus may take longer than 0.3 ms, or a proof that waits for it comes too late: a servo board's write goes out two channels at a time, 0.23 ms each (`channelsPerTransfer`), and a driver for this board's IMU must split its reads.
  60 us between two rounds let another task have the bus.
- Both interrupts, and all they call and touch, lie in internal RAM, since a flash write stops every task on both cores; no proof is possible meanwhile, so an alarm that lasts through one cuts.
  `sdkconfig.defaults.main-board` puts the timer's driver there, for this environment alone.
- Interrupts masked on core 1 delay the cut, and there is 0.2 ms to spare.
  So while the servos have power the board refuses the [task table](#task-table), whose snapshot masks them for an estimated 2 to 4 ms, and repeats its last figure for the largest free block, whose search walks the heap.
- After a cut the motion goes to `DEACTIVATED`, as after any other loss of the servos.

**Flash writes** wait on this board until no servo has been asked to move for a second, or none has power (`ServoController::still`, `include/power/flash_writes.h`), since no proof is possible while the flash is written and a side above 9.5 A at that moment would cost a walking robot its servos.
A changed setting is in force at once and only its file waits; power lost before then leaves the old one.
Writing, deleting and creating files, an animation's upload among them, are refused with 409 while the robot moves, erasing a core dump as on any robot unless it rests, and an update with 409 while the servos have power, which also stay off as long as one runs.

Whether the interrupts and the proofs come in time beside WiFi, the camera and the flash, only a board can show.

**Restarts.**
A restart by software, a panic's included, resets the processors and leaves the pins as they are (`esp_restart_noos` in the IDF).
So the supplies are cut by a shutdown handler, by a deep-sleep hook, and before a panic writes its core dump (`__wrap_esp_panic_handler`).
Only a reset of the whole chip, the reset button's or a power loss's, lets the resistors on the board do it.

**The first power-on** has its own build, `pio run -e main-board-bench` (`include/power/bench.h`): the same firmware with commands that anyone on its network can give, so it is not for a robot that walks.
`simulation/main_board_bench.py` sends them over WiFi, since USB blocks the servos.

- `v6 <seconds>` switches the 6 V on with the outputs held off and without asking for six voltages (`BenchSupply`).
  It refuses for the same reasons as the normal order, but has no time limit on its start; it has the overload alarm set and watched before the supply rises, and ends by itself; the robot does not switch its servos on meanwhile.
- `status` reads the battery, the reasons, the legs' currents and the alarm line, and `scan` the addresses on both buses.
- `restart`, `crash` and `hang` show whether the 6 V falls whenever the processor stops.

**Measuring the servos' currents** on the walking robot has its own build too, `pio run -e main-board-measure`: the normal firmware, whose `overload` task keeps every reading it makes (`include/power/current_record.h`).
Its sensors call from 8.5 A a side instead of 9.5, so no total from 17 A on goes unrecorded; the cuts are the normal build's.
The record lies in 2 MB of PSRAM, enough for over a minute of a lasting alarm, spans any number of runs, and once full counts what it could not keep.
With the servos off, `simulation/main_board_currents.py save <file>` fetches it as a CSV file, prints each run's highest total, longest time above 17 A and 19 A, highest leg and end, and clears it.
An overload cut without an overload in the record is marked as a timing cut: the readings came too late, so the run says nothing about the gait.

## Legs (main board)

`include/leg_design.h` holds the geometry, joint travel, servo signs, centre angles, stand and link radii of the main board's robot, which `newLegs` in `include/board.h` puts in the place of the first robot's.
They are the CAD's figures, and `test/test_new_legs/` checks the inverse kinematics against the feet the CAD places in two poses.
Only the built robot can show the rest:

- **Signs:** (+, -, +) for coxa, femur and tibia follows from the CAD's shaft directions if a rising pulse turns an MG92B counter-clockwise, which no document states.
  Move each joint alone, with the legs off the ground, before the first stand.
- **Travel:** the femur's and the tibia's mechanical travel is wider than a servo's, so on this robot every joint's pulse, and not a coxa's alone, is held within the servos' safe span.
  A coxa is held within 30 degrees of straight out towards a middle leg, and a middle leg's within 30 to either side, and only with its own knee folded 75 or more; a corner coxa turns 35 the other way.
  With the knee folded 60 or less it stops at 25, and between the two the limit rises evenly (`towardsNeighbour`): two straight legs at 30 towards each other leave 10 mm between their feet, at 25 34 mm, and under this limit no two come within 13.6 mm in the CAD.
  A knee whose servo has no pulse counts as straight.
  A pose that stretches the knee turns the coxa back, and a knee dragged straight stops where its coxa needs it folded.
  No gait and no bundled clip meets the limit; a stand with the height or feet slider at an end and the sticks near theirs can, by up to 4.7 degrees, and drags that planted foot by up to about 16 mm.
  A knee folds at most 155 degrees, and less the lower its femur (`foldLimit`: 145 with the femur at -50, 139 at -70), before the foot meets its own coxa or the tray.
  A pose that asks for more has its knee held, a dragged knee stops there, and a femur dragged down stops where its knee begins to hold it; only the servo page's raw pulses are free of it.
  Those hold a coxa to its servo's safe pulses, and a femur or knee to its own travel at its calibration, whatever the other joints of the leg do (`ServoController::heldPulse`).
- **Walking:** the robot walks `WALK`, `RUN` and `STEADY_RUN`, tuned in MuJoCo for these legs as `SPRINT` is, and starts in `WALK`.

### Gaits of the main board's robot

`include/gait_new_legs.h` holds each gait's feet, height, lift, duty, cadence, stroke and leg order.
`simulation/export_new_gaits.py` generates it from `simulation/src/resources/new_leg_gaits.json`, a copy of the tuner's results, and a build for other legs than the gaits were tuned on fails.
The sprint walks 92 % of its tuned stroke (`SHARE_OF_STROKE` there), which keeps its coxas within the 30 degrees they turn towards the middle legs; the figures of sprints below were taken at the full one.
A new tuning is one command, `python simulation/export_new_gaits.py --tuned <final.json> <runner.json>`, which replaces the copy and the header.
The `WALK` is settled for any stiffness of the servos; the others are to be tuned again once that is measured.

- **Leg order:** `RUN` is a bi-gait: two legs opposite each other across the body step at a time, one pair after another a third of a cycle apart, and for a third of the time no foot stands.
  The others are tripods: `STEADY_RUN` is the slower run, `WALK` always has three feet down.
- **Swing:** the feet follow the tuner's own path: straight and even on the floor, and in the air a curve that leaves and meets the floor at the floor's speed.
- **Speed:** a stick scales the stroke at the gait's own cadence, and the speed slider gives 60 % of the full stroke at its default and all of it at its end.
  In `main-board-measure` the slider sets the step rate at the full stroke instead, 60 % at its default and never under 40 % (`slowing`).
- **Step rate limit:** the robot slows its steps before its currents reach the overload alarm (`StepRateLimit` in `include/power/step_rate_limit.h`).
  Step rate is what counts: in MuJoCo a sprint of 20.1 A peaked at 17.8 A with 40 % of its stroke and at 13.1 A with 40 % of its step rate.
  Each gait starts at 40 % of its rate after a boot and rises once a half cycle by 2 % for every ampere the highest total read in it left under 17 A.
  A total over 17 A, or a leg over 5 A in five readings running, takes 15 % off and holds it there for 20 s.
  The rate reached is kept from one walk to the next, for each gait on its own.
  In MuJoCo `WALK` from rest to a full stick for 20 s stays under the alarm's 19 A with every servo assumed.
  With the stiffest and strongest of them (full torque within 1 degree, 1.25 A stall) the tripod run (now `STEADY_RUN`, then with a lift of 22 mm) and a sideways goal in `WALK` pass it for up to 2 ms, at 19.2 and 19.3 A, in 8 of 100 phases tried between the two servo chips and the control tick, so a cut is possible there.
  With all servos' pulses starting at once that goal passes it in 88 of the 100, at up to 19.7 A for up to 7 ms.
  It cannot answer a peak that is under way, so the alarm remains the protection; `main-board-measure` and robots without current sensors walk without it.
- **Goals:** only `WALK` walks them, at the rate the limit allows, and a goal's clock runs at that rate too.
  In MuJoCo goals of 0.1 to 1 m, 10 to 90 degrees and two arcs ended in one pass at 5 and 20 ms between pulses, within 8 mm on the odometry and 35 mm in truth (49 with the stiffest and strongest servo assumed), as slip is not measured.
- **Posture:** each gait walks on feet and a height of its own, so in `WALK` the height, feet distance, step height, stride and climb of a command change nothing, and the app hides them.
- **Heading hold:** `STEADY_RUN` and `SPRINT` veer, most of all sideways, and the feet's own yaw does not show it: with the simulated IMU the hold cut a sideways run's 18 degrees in 5 s to 1, and without one it cannot.
- **Start:** from rest the robot walks at once: the swings of the first cycle bring the feet to the gait's places while the body rises at 60 mm/s (`takeGaitPosture` in `include/motion.h`).
  In MuJoCo 90 % of the speed is reached in 0.3 to 0.8 s, against 1.6 to 2.3 s when the posture was settled first; where currents are measured, the first walk after a boot starts at 40 % of the step rate all the same.
  With the stick centred it steps to those places on the spot, in `WALK`'s leg order and duty, since the runs have moments with no foot on the floor; a stick pushed meanwhile waits for that, about 1 s.
- **Another gait in mid-walk:** two gaits' leg orders cannot be exchanged under feet in the air, so the robot stops by itself, takes the gait standing and walks on, about 1.5 s in all; the stick may stay where it is.
- **Refused:** the first robot's gaits, the crab and `WALK_NN` on this robot, and these four gaits on the first one (`include/robot_gaits.h`): their tables were made for the other legs.
- **Sprint:** it may draw more than the supply gives, so until a servo's stall current is measured no build for the robot takes it, `main-board-measure` included; the simulation and the tests do (`OFFER_SPRINT`).
  A request for it is answered with the gait in force and the reason goes to the log; the app lists it with the reason and lets nobody choose it.
- **Odometry:** it counts no travel while no foot is on the floor and knows no slip, so it is only roughly right in the runs and `SPRINT`: in MuJoCo it read 1.57 m of a `STEADY_RUN` of 2.13 m forward, and 3.83 m of a sideways sprint of 3.12 m, against 0.95 m of 0.96 m in `WALK`.
  `RUN` is read as 0.38 to 0.40 m/s whatever the servos make of it, 0.40 to 0.57 in MuJoCo.
  For 38 % of its time the gait has no foot in stance and the odometry stands still, while the body goes on as fast as before; in the rest the feet are commanded back at 0.62 m/s, of which the servos follow 0.42 to 0.55.
  The distance is therefore 1.03 to 1.5 times the one read, depending on the servo, the direction and the speed, so no factor corrects it, and goals stay with `WALK`.

`test/test_new_gaits/` checks travel, reach, clearance and pulses in every direction, and `simulation/tests/test_new_gaits.py` compares the joints with the tuned paths.

A servo calibration carries the name of the robot it was made on (`ServoSettings.robot`, empty on the first robot), and a robot refuses another's: on the wrong legs it would turn joints the wrong way.
The main board's robot also refuses a centre whose pulse is not a safe one or whose angle lies outside the joint's travel, since "Centre all servos" would drive the joint there; the first robot takes any of a femur or tibia, so that no calibration stored on it is dropped.
The servo page calibrates by eye: it steps the chosen servo until its joint looks straight and saves that pulse as the servo's centre, which moves nothing.
It does so only for a servo whose centre angle is 0, since at any other the centre stands for another pose; such a servo is calibrated in the table.
Its step buttons are named for the joint's motion and follow the stored direction, so a joint that moves the other way shows a wrong direction.

## Lidar

An LD500 (the LDROBOT family: LD06, LD19, STL-19P) sends its points on one wire at 230400 baud, in packets of 12 with a CRC-8.
Its data wire goes to the board's pin for it (`lidarData` in `include/board.h`: GPIO14 on the Freenove board, 38 on the main board), its supply to the board's 5 V and ground; its PWM input, unused, is tied to ground, which makes it hold its own speed.
GPIO14 is free on the Freenove board as the robot is wired: the camera holds 4 to 13 and 15 to 18, the I2C bus 21 and 47, the LED 48, USB 19 and 20 and the console 43 and 44.

While a client subscribes to `lidar_scan` or the robot maps, and only then, the `lidar` task opens UART1; with neither left it closes the port, which frees its 2 KB of internal RAM.
To its subscribers it sends one `LidarScan` a revolution, and to the mapping it hands every packet with the time its last byte arrived, which `lidar_clock.h` tells from the lidar's own time stamps, since a packet is often read later than it came.
A scan holds whole packets, each with its first and last angle, and begins with the packet whose last point is the first past the lidar's own zero.
It holds at most 46 packets, the most that fit `PROTO_BUFFER_SIZE`; a slower revolution goes out in parts marked `continued`.
The angles are in the body frame of `docs/conventions.md`: counter-clockwise seen from above, 0 along +x, the robot's right.
The lidar counts clockwise from the direction of its arrow (LD19 manual), so the firmware sends `lidarMountingDeg` of the board less the lidar's angle; it is the body angle the arrow points to, 90 for forward, and a packet's angles fall from its first point to its last.
`lidar_slam.py` converts a lidar on a serial port by the same formula and its `--mounting`.
A packet with a wrong checksum is left out and counted, and a revolution with a gap of more than 50 ms is dropped.

The scans do not pass through the EventBus, whose workers run on the control task's core and above its priority: the `lidar` task encodes and sends them itself, on core 0.
A client that cannot take a scan loses it, and `seq` shows the gap.
A scan is about 1.6 KB, so ten a second suit WiFi or USB; over BLE, where a chunk that cannot be sent ends the connection, do not subscribe to them.
`test/test_lidar/` and `simulation/tests/test_lidar.py` read the same streams and the same expected frames, `platform_shared/lidar_vectors.json`.

## Mapping

`include/mapping/` draws a map of the room from the lidar, keeps the robot's place in it and walks it to a goal.
All but `mapping_service.h` is headers without ESP-IDF, so the host tests and the simulation run the same code.
`room_navigation.h` puts the parts together, `room_walk.h` runs them with the rules for walking by itself, and `mapping_service.h` gives them a task and some 1.8 MB of PSRAM when a client first starts the mapping.

- `scan.h` places every return by the odometry and the tilt at the moment it was measured, and leaves out the floor and the robot's own legs.
  A beam without return says nothing, least of all that the way is free.
- `occupancy_map.h` holds 20 x 20 m in cells of 5 cm, a byte each.
- `localizer.h` with `scan_matcher.h` corrects the odometry's pose by each scan.
  What a scan does not show, such as the way along a bare corridor, stays as the odometry tells, and the localizer keeps count of how far off that may be (`unsureBy`): 10 % of the way in a goal move's gait and 30 % when steered, both assumed.
  Only walls across that way hold it: those within some 3 m, or farther off ones that the map knows from near or that stand ahead as well as behind.
  Any other may be the floor, which a beam that points a little down meets there and which goes along with the robot.
  From 0.30 m on the place counts as unsure, and a walk ends; it is sure again once a wall within some 3 m fits the map in one place only.
  While the scans keep pulling the pose away from the odometry, which is a robot that is carried or held, the odometry counts less and nothing is drawn.
  Once the robot has turned itself on the spot, all of a scan is drawn only every 10 s or after 5 cm, and the scans in between add only what was never seen: drawn as often as otherwise, a robot that looks to and fro makes its map and its place creep.
  After the robot was blind, in a mode that neither stands nor walks or without scans, or once less than 80 % of the returns fit in five scans in a row, as when a hand moves it fast along a wall, its place counts as in doubt: nothing is drawn and no goal taken until five scans in a row agree with the map, and where they do not the place is lost.
  A walk ends as soon as the place is in doubt.
- `place_search.h` finds a robot that was set down elsewhere, and refuses to choose between places that look alike.
- `path_planner.h` plans over cells seen free, with 0.30 m kept to everything else and 0.50 m to a drop; `obstacle_layer.h` adds what the lidar passes over: points from a sensor that looks at the ground, and places the robot bumped into.
  It also knows on which cells that sensor saw the floor, and forgets them whenever the place was in doubt, or one scan or a few in a row move it by more than 3 cm or 1 deg: seen from a wrong place, floor would lie on the map where a stair goes down.
  Smaller corrections add up without fading: each cell of seen floor keeps the sum as it was seen (`ObstacleLayer::correct`), and is forgotten once that has moved on by 18 to 32 mm, as it falls on the steps of 5 mm that a stamp counts in.
  What feet that slip explain does not count towards that sum: 10 % of the way and 50 mm a radian turned (`Localizer::addCorrection`), of which the simulated feet lost 3 %, and 46 mm on a rug.
  Feet that push against something fall short by more and make the robot look at its floor again, as that cannot be told from a place that was wrong; only the 3 cm above leave out what a step falls short by.
  A heading corrected slowly, by less than 1 deg in a few scans, is not noticed.
- `navigator.h` walks the way with the robot's goal moves, plans again before each, starts it while the stop of the last one fades out, stops for what a scan shows in its way, and takes a walk that gains nothing for 1.5 s, or ends far short of its length on the map, for a bump, after which it goes back up to 0.15 m.
  It turns only while the lidar shows nothing within the circle its feet turn in; beside someone who stands there it first steps up to 0.15 m back the way it came, or ahead, or waits, for 30 s at most.
  `Footprint` holds what room the robot takes, for the robot in use and for the main board's; `simulation/tests/test_room_run.py` measures both.

The lidar's place in the body frame is a build flag in mm, `LIDAR_X_MM`, `LIDAR_Y_MM` and `LIDAR_Z_MM` (0, -50 and 80, the new body's), and its direction `lidarMountingDeg` in `include/board.h`.
The present robot's mount has not been measured; set them to it, as the map is drawn wrong by whatever they are off.

### The ground sensor

A VL53L5CX in the front of the body looks 25 deg down at what the lidar passes over, 8 x 8 zones 15 times a second.
`tofEnable` in `include/board.h`, the GPIO of its enable pin, says that a board has one, as the main board does (GPIO40); the present robot has none, and its firmware neither holds the driver nor behaves otherwise for it.

- `ground/vl53l5cx.h` runs ST's driver over `I2CBus::camera()`, in pieces of 256 bytes with a rest after each, so that the camera and others get the bus; never put it on `I2CBus::instance()`, whose transfers must stay short.
  A start loads 84 KB into the sensor and takes 2 to 3 s; `ground/look_stream.h` starts it with the mapping, and again 2 s after it failed.
- `mapping/ground_look.h` turns each zone into a point by the tilt and height the body had at that moment, and calls it floor, raised or a drop only where a flat floor cannot explain it, whatever part of the zone returned the light.
  A zone that sees nothing is a drop where a floor would surely have returned its light; so a black floor passes for a drop, and the robot does not walk on it.
- `mapping/ground_watch.h` puts them into the obstacle layer, one verdict a cell and look, and stops a walk for what is in the strip ahead.
  The robot then backs off by up to 0.15 m over the floor it came by, as its feet sweep a circle when it turns.
- With the sensor the robot in use walks by itself at 0.6 of its top speed, `RoomWalk::WATCHING_SPEED`, for it knows an edge of the floor only some 0.3 m ahead of the body's middle.
  The main board's robot walks at its top speed, which is no faster than that, and both turn at full speed.

A walk that began with the sensor seeing ends when no look has shown the floor for 0.5 s; it can be started again without, and `MappingStatus.ground` tells the app to say so.
Near the feet the sensor sees less than the robot's width, so the outer feet can touch the end of a low box that it did not see from farther off.
An edge met at less than some 35 deg to the way would for that reason be seen only once the foot next to it had passed it, so the robot walks on no floor that it has not seen:

- A walk goes only as far as all the floor its feet can touch, 0.24 m to either side of its middle or 0.27 m on the main board's robot, was seen by the sensor or stood on (`RoomNavigation::floorAhead`).
  With less than 0.10 m of that ahead the robot turns to one side and the other to look, at most twice between two walks, and goes on.
- Floor seen stays known until the map is cleared or the place on it turns out wrong, so the second way over it takes no longer than without the looks.
- Floor that no look shows is closed, and another way sought.
- A place that turns out wrong ends the move under way, and the walk plans anew from the floor it then sees.
- A straight walk stops as soon as floor that its feet would touch before it could stop is no longer known, looks and goes on; that is no new way (`Navigator::leavesFloor`).
  A robot that gains no ground, as before a pane of glass, is left to push until that counts as a bump.
- Every move is judged by the floor known as it begins, one back from an edge and the second half of a look round included.
  Only the way back from what stopped a walk needs no floor seen: it goes no farther than that walk came, by its place on the map, and not over anything recorded there.
- Where it is given a goal, the robot takes the circle of its feet for floor, once, as it cannot look there without turning: set it down with 0.30 m of floor all round.
  With a drop seen within that circle it does not turn; it first goes straight back, if it has seen the floor behind it.
- `no_open_stairs` in the mapping settings switches all this off, for a home without a drop.
  Then an edge met at a flat angle is seen too late: the simulated robot tipped over a stair met at 20 deg.

It is not counted on to see glass, and none of this has been tried on a robot; close off stairs until it has.

Its place is a build flag in mm, `TOF_X_MM`, `TOF_Y_MM` and `TOF_Z_MM` (0, 117 and 2, the new body's), its angle `TOF_DOWN_DEG`, and `TOF_QUARTER_TURNS` how it is turned about its line of sight (`mapping::GroundMount`).
To try one on the present board, wire a module to 3V3 and GND, SDA to GPIO 4 and SCL to GPIO 5, the camera's bus, and LPn to GPIO 41.
`pio run -e esp32-wroom-camera-tof-bench` prints what the sensor sees and starts nothing else; `esp32-wroom-camera-tof` is the robot with it.

### What a client sees

- `MappingControl` starts, stops and clears the mapping; the map lies in RAM alone and is gone after a restart.
- `mapping_status` is a state topic: whether the robot knows its place, the walk under way or why the last one ended, and the way in corners.
- `map_pose` is a stream, once for each scan taken in: the place, the map's version, what the scan cost in time, and the widest gaps in the lidar's view since the mapping was switched on (Seeing the way, below).
  The task takes the newest scan whenever it is done with the one before, so its rate follows from its speed; `scans_missed` counts the revolutions it left out.
- `MapTilesGet` answers with the tiles of the map that changed since a version, twelve at most, so the map never goes out unasked.
- `mapping_settings` is a settings topic with two switches, `walk_without_app` and `no_open_stairs`.

### Walking by itself

A `RoomGoal` from a client is the only thing that starts a walk over the map; a restart, a reconnect or a place found again starts none.
It is refused unless the robot stands or walks, has an IMU and knows its place, and while the handheld drives or an update runs.
It is refused over the USB serial link too: the chip sees that a computer is there, not whether the app's port is open, so another program on that port within 2 s would keep the walk of a closed app going (`CommAdapterBase::reportsLeaving`).
The map itself and the stop work over that link.
A plain `GoalMove` is still taken there: a closed app falls silent, which ends the move after 2 s, and only a second program on the same port within that time could keep it going.
It walks in the gait the robot starts in, the tripod gait or the main board robot's `WALK`, at the neutral posture, and ends for good, with the reason in `mapping_status`, on each of these:

| End | What | Seen by |
| --- | --- | --- |
| `STOPPED` | a `GoalCancel`, the app's stop | motion inbox |
| `HANDHELD`, `STICK` | the handheld moves an axis, or a client's stick is off centre, even one that does not drive yet as no client has centred its own since the handheld drove | motion inbox |
| `MODE`, `GAIT`, `OTHER_GOAL` | another mode, gait or stance, or a `GoalMove` | motion inbox |
| `TILTED` | the body tilts by more than 12 deg | control task |
| `SERVOS` | the servo switch, a servo board that does not answer, or, on the main board, servos that lost their supply or are about to | control task, motion inbox |
| `MAPPING_OFF` | the mapping is switched off, also if it is switched on again at once | motion inbox |
| `NO_SCAN` | the last scan that showed the room, and for a straight walk what lies where it leads, ended more than 300 ms ago (Seeing the way, below) | control task, mapping task |
| `PLACE_LOST` | the place is in doubt, or the map was cleared | mapping task, motion inbox |
| `PLACE_UNSURE` | the scans have shown only walls along the way for so long that the place may be 0.30 m off | mapping task |
| `LINK_LOST` | the client that gave the goal left or sent nothing, 2 s after it was last heard and whoever has its id by then, unless `walk_without_app` is set | mapping task |
| `GROUND_UNSEEN` | the ground sensor, seeing as the walk began, showed no floor for 0.5 s | mapping task |
| `GOAL_CLOSED`, `NO_WAY`, `TOO_MANY_WAYS` | the goal is too near something, no way leads there, or more than ten new ways had to be found | mapping task |
| `REFUSED` | the motion refused a move, or 20 in a row were planned too slowly to begin | mapping task |

Whatever the control task or the inbox sees stops the robot within a tick or a reading of the IMU, however long the mapping's task is at work.
A scan that comes in while the task works on another is old by the time it is taken in, so the 300 ms also bound the task's time per scan (`scan_us`): in simulation all 36 goals were reached at 80 ms a scan, and one of 36 at 100 ms.

**Seeing the way.**
A scan with fewer than 125 returns from beyond the robot shows only what covers the lidar.
For a straight walk the scan must also show the room in every direction in which the robot would have to stop: some 40 deg to either side of its front, or 53 deg of its rear when it backs off (`Navigator::gapsInWay`).
A gap there of 32 deg without returns counts as covered, or of 12 deg if the lidar sees the robot itself in it, which is how a cable or a hand within 0.22 m of the body's middle looks (`Scan::shows`).
In the simulated rooms the gaps ahead stay under 10 deg, and none of their goals ends by this.
Black surfaces leave wider ones: round a black cupboard 2 m wide it ends 2 of 45 goals, along a black wall 2 of 114, and between two black walls nearly every one.
What hides less than 32 deg without returning the beam goes unnoticed, and a thing of up to 0.24 m can then stand unseen behind it.
A turn asks for the 125 returns alone.
The widest gaps of either kind that lasted three scans, ahead and behind, whether the robot walked or not, stand under Timing on the map page (`gap_ahead_deg` and its three neighbours in `MapPose`): they tell what a real room does to a real lidar.

The inbox counts these takeovers (`MotionInbox::takeovers`), and a move is refused when there was one since the goal was given, so none can slip in behind a stop.
A move carries the end time of the scan it was planned by: later than 300 ms after that it is not begun, and the walk plans again on the next scan.
The app pings every 4 s, so while a walk it asked for is under way it pings every 0.5 s (`DataBroker.keepAlive`), on whatever page the user is.

The first robot cannot measure its servos' supply: a supply that is cut while the boards still answer shows only as a robot that gains nothing, which counts as a bump and ends as `NO_WAY` or `TOO_MANY_WAYS`.

`test/test_room_walk/` checks each rule on the virtual robot, `test/test_mapping_*` and `test/test_map_tiles/` test the parts in made-up rooms, `test/test_vl53l5cx/` runs ST's driver against a stand-in for the sensor, and `simulation/room_run.py` walks the simulated robot through furnished ones with the same code.
`pio run -e esp32-wroom-camera-mapping-bench` builds a firmware that only prints what the library costs on the chip.

## Status LED

The board's WS2812 (GPIO 48) shows the motion mode and whether a client is connected.

| Mode | Colour |
| --- | --- |
| `DEACTIVATED` | dim white |
| `IDLE` | blue |
| `STAND` | green |
| `WALK` | cyan |
| `WALK_NN` | yellow |
| `ANIMATE` | orange |

The colour is steady while a client is connected over WebSocket, BLE or the USB serial link, and blinks once a second, half on and half off, while none is.
A USB host counts as a client, as it does for stopping an animation when the last client goes; the ESP-NOW controller does not, since it only broadcasts.
The LED shows the latest mode message on the bus only if that message is `APPLIED`, so it can lag during a graceful leave.
Red is kept out of the mode colours for the battery warning, which becomes one more input to the pattern in `include/peripherals/status_led_pattern.h` once a battery signal exists (roadmap 2.1).

The service task drives the LED every 100 ms and sends a colour only when it changes, through the IDF's RMT TX driver and its bytes encoder: one RMT channel, no DMA and no LED-strip component.
The driver's channel, queues and encoder take an estimated few hundred bytes of internal RAM (from the IDF 5.4 sources); `logHeap("status led")` logs the free internal RAM right after they are allocated.
The LED starts first in the service task: the WS2812 keeps its colour while powered, so a later start would leave the colour from before a reset showing through the bring-up.

## Transports

The app reaches the robot over three byte transports that carry the same protobuf frames, `socket_message_Message` from `platform_shared/message.proto` (repository root), compiled to nanopb C under `src/platform_shared/` by `scripts/pre_build.py` on every build.

- **WebSocket** at `/api/ws` on the HTTP server (`Websocket`).
  A socket that stays full for longer than a stall limit is treated as gone, since TCP alone notices a vanished peer only after minutes.
- **BLE**, the Nordic UART Service on NimBLE (`BLE`), with one connection; messages larger than the MTU travel as length-prefixed chunks and are reassembled on `BLE_Process`.
  That task also lets a client go, so that none of its frames counts as the next one's, which has the same id.
- **USB serial** on the native USB Serial/JTAG port (`SerialAdapter`, behind `USE_SERIAL_LINK`), framed as COBS with a CRC-16 so a reader can resynchronise after lost bytes (`include/communication/serial_frame.h`, test vectors in `platform_shared/serial_frame_vectors.json`).
  The log console stays on UART0, so log output and frames never interleave.

`CommAdapterBase` (`include/communication/comm_base.hpp`) is the shared base.
Its `ProtoDecoder` dispatches each decoded message to the handler registered for its type, answers pings and records per-client tag subscriptions.
`emit` encodes a message once and sends it to the clients subscribed to its tag, or to one client for a reply; with no subscriber it returns before encoding.

`registerHandlers` in `src/request_handlers.cpp` registers the same handlers on every adapter.
Commands, modes, gaits and raw servo signals are validated and republished onto the EventBus; animation requests and dragged joints call into `Hexapod`; a `CorrelationRequest` is answered with a `CorrelationResponse` carrying the same correlation id (system information, features, I2C scan, the WiFi networks scan, the updates of the WiFi, AP, mDNS, servo, peripheral, camera and mapping settings, starting and stopping the mapping, a goal on the map and its tiles, the mDNS scan, servo centring, IMU calibration, OTA chunks, file chunks, directory listing and creation, animation listing and validation).
A request the firmware does not know is answered 501 without a message, and no other reply is a 501, so the app reads it as firmware too old for the request (`app/src/lib/transport/reply.ts`).
Firmware up to v0.1.1 answered a bare 400 there, the status of a malformed request too, so the app reads that as too old only for a request without fields.
The mDNS scan is answered later: its query collects answers for 3 s, and a transport task that waited them out took no other message from its client meanwhile, sticks, modes and pings included.
So the handler only queues the query (`include/mdns_scan.h`), the service task begins it with `mdns_query_async_new` and polls it on its 100 ms pass, and sends the reply through the client's adapter once the query has ended.
The reply goes out through `CommAdapterBase::offer`, which sends only when the client's socket can take data now and drops the reply otherwise, so a stalled client does not hold the service task in a blocking send; the app's request then times out after 15 s.
A reply larger than the socket's free space can still wait for httpd's 5 s send timeout.
One scan runs at a time, a second request is refused with 503, and a client that leaves gets no reply; `test/test_mdns_scan/` checks this against a fake mDNS stack.

Outgoing data takes one of four shapes, chosen by the kind of data:

- **Streams** (servo angles, IMU, analytics, per-tick telemetry, lidar scans, the place on the map) are emitted at their own rate while a client subscribes.
- **Observable state** (mode, gait, WiFi status, AP status, OTA progress, animation status, goal status, mapping status) is published on the EventBus by its producer when it changes and pushed to every subscribed client; a subscribe is answered with the current value, so a client that joins late needs no request.
  State is never sent on a timer.
- **Settings** (servo, peripheral, camera, WiFi, AP, mDNS and mapping) are state topics written by an update request, which is answered with the stored group; there is no get request.
  A push carries the whole group, which the app's form folds into a draft field by field, so a push never overwrites a field being edited.
- **Commands** (sticks, mode, dragged joints) are fire-and-forget.
  Restart, factory reset and sleep are requests instead, answered before the robot acts on them (`include/system_command.h`): a reset's reply says whether every setting was erased, and it restarts either way.

Streams and observable state reach the transports through bridges in `setupComm()` (`addBridge`, `observeStatus<T>()`).
A bridge holds its EventBus subscription only while some client on some transport subscribes to its tag, so nothing is converted for nobody.
`emitAll` sends a message on every transport.

`platform_shared/topics.json` names each topic's kind, state or stream, and `include/communication/topics.h` and the app's `src/lib/transport/topics.ts` are checked against it (`test/test_topic_snapshot/`, `app/tests/unit/topics.spec.ts`).
`src/transport_setup.cpp`'s `TOPICS` gives each state topic a snapshot function that reads its owner, as the replies do: `MotionInbox` for the mode and the goal, `EventBus::peek` for the gait, the stance, the joint angles, the OTA and the animation status, and the WiFi and AP services for theirs.
The six settings groups are state topics whose snapshot and push read the group under its service's lock and redact the passwords and the merge fingerprint (`include/settings/settings_topics.h`); each copy lives in PSRAM, since internal RAM is the binding limit, and a push is sent after the update has released the service's lock.
The joint angles are a state topic so that a client subscribing while the robot idles gets the angles its servos hold, which IDLE publishes only on change; before the motion first publishes any, the snapshot is an empty `AnglesData`, which the app reads as no pose.
A status nobody has published yet is its idle value, so every state topic has a value from boot; a `static_assert` holds `TOPICS` to `TOPIC_KINDS` in `topics.h`, which `test/test_topic_snapshot/` holds to the shared table.
`CommAdapterBase::subscribe` adds the client unless it already subscribes, attaches the bridge on the tag's first subscriber, and then, under the adapter's `encodeMutex_`, sends a state topic's snapshot and then the `sub_notif` echoed to that client as the ack; a stream, and a tag that is no topic, get the ack alone.
Every push to the adapter encodes and sends under the same lock, so a change made after the snapshot's read is pushed after the snapshot, never before it, and the bridge attaching first means no such change goes unpushed; a change made before the read may arrive twice, which only repeats the value.
Two rules follow, and `test/test_topic_snapshot/` checks the ordering with a change made between the read and the send.
An owner never pushes while it holds a lock that its snapshot reads under: owners publish to the EventBus, whose `publish` never waits, and the bridges push from the bus worker after the owner's lock is gone.
A snapshot never waits on an EventBus worker, since that worker may itself be waiting for the adapter's `encodeMutex_`.
A state push that a client cannot take now (`ready()` false, a full WebSocket) is dropped as every frame is, but it marks that client's subscription dirty; the service task's 100 ms pass calls `resendDirty()` on each adapter, which sends each dirty client that can take a frame the topic's current value from its snapshot, once, and clears the mark.
A dropped stream frame is not resent: the next frame supersedes it.
A push whose send fails on a client that looked ready is marked the same way: `send()` reports whether the frame went out, a serial write fails when the host does not take it within 20 ms, a WebSocket send on a socket error, and a BLE frame when it did not go out whole.
A serial frame cut short is dropped by the app's CRC, and the next delimiter finds the next frame.
A BLE frame is a notification per 180-byte chunk (`include/communication/ble_frame.h`), and a notify fails when NimBLE finds no mbuf for it within its own 10 ms of retries.
A frame whose first chunk fails is lost whole and resent as above.
A later chunk is retried five times, 10 ms apart, because the app reassembles a frame by its length prefix and would complete one cut short with the next frames' bytes.
A chunk that still fails ends the BLE connection, so no frame follows the cut one: the app reconnects with an empty buffer, and its subscribes bring every state topic's current value.
The app also drops a stream whose notifications break the framing, and reconnects (`src/lib/transport/ble-framing.ts`).
A subscribe from a client that cannot take a frame now (`ready()` false) is answered with nothing: a send that waited on that client would hold the encode lock, and with it every push to the adapter's other clients, a mode or a stop among them, for up to httpd's 5 s send timeout.
Its state topic is marked dirty instead, so `resendDirty()` sends the current value once the client can take it, and the client, without its ack, subscribes again; a snapshot whose send fails is left unacked and marked the same way.
When the last client on every transport has gone, a playing animation stops, so nothing runs unattended.

Per-tick telemetry (`include/telemetry/telemetry.h`) is recorded by the control task into a lock-free single-producer ring, only while someone subscribes, and shipped in whole batches by the service task; a full ring drops samples and counts them rather than blocking the control loop.
Each `TickSample` also carries the tick's servo write: the 18 pulses written or meant to be written (`pwm`, in PCA9685 counts), the time the write took (`servo_write_us`) and each board's result (`servo_write_right`, `servo_write_left`).
A board's result is `OK`, `FAILED` for a write it did not acknowledge, `SKIPPED` for one left out while the board backs off, which never reached the bus, `RESTARTED` for one it took after being started again, and `NONE` for a tick that wrote nothing: a mode that drives no servo, a `WALK_NN` tick on which the policy produced no angles, or a tick on which a servo calibration signal took over the pulses.
A joint dragged in `IDLE` is its board's write of the tick: written to its one channel, backed off and started again as the motion's writes are, and reported for that board, the other board reporting `NONE`; `pwm` reports that servo's pulse alone, the other 17 as 0.
The motion's pose goes to one board a tick, in turn, so a board is written every 10 ms and the other reports `NONE`: the servos take a pulse only every 20 ms, and the tick keeps the bus time of the second write.
A pose therefore reaches one side a tick after the other at worst.
The first pose after an activation goes to both boards on its own tick, and when the motion stops driving the servos, as on entering `IDLE`, the next tick writes the board the last pose had not reached.
Switching the servos off, by `DEACTIVATED` or on the servo page, puts both boards to sleep at once.
The centring writes both boards and is reported too.
`link_lost` is set from the tick the dead-man stop zeroed the command until a command arrives or a goal takes the walk, so the tick it rises on is the tick the stop fired.
`simulation/report_recording.py` lists the failed writes and the dead-man stops of a recording.

The **ESP-NOW receiver** (`EspNowAdapter`) is input only: it turns the handheld controller's broadcasts into `CommandMsg`, `ModeMsg` and `GaitMsg` on the EventBus, so the controller drives `MotionService` as the app does, with priority over the other sources' sticks and goals while it moves a stick (Handheld priority).
Its mode button steps from the mode the robot reports through `DEACTIVATED`, `IDLE`, `STAND` and `WALK`, back to `DEACTIVATED` (`nextHandheldMode`, `include/communication/handheld_input.h`); both buttons together are the emergency `DEACTIVATED`.
A press in `ANIMATE`, which the cycle has no place for, asks for `STAND`: the robot is there for a play or the ease out of IDLE, so the stand is a graceful leave that eases every leg home, and the press never stops the legs half-eased in `IDLE` nor cuts the servos.
ESP-NOW hears only the radio's current channel, so the robot pins its radio to `ESPNOW_WIFI_CHANNEL` unless a station connection holds it elsewhere, and it broadcasts a beacon on whatever channel it is on so the controller can find it.
The packet format in `include/communication/controller_packet.h` is shared with the controller firmware and `simulation/controller_bridge.py`, so the three change together.

Which transport a browser may use depends on the page's origin, not on the firmware; `docs/connectivity.md` covers that.

## HTTP server

`WebServer` (`include/communication/webserver.h`) wraps `esp_http_server`.
It serves the WebSocket, `/api/features`, the stored core dump (`/api/coredump`), firmware upload and download (`/api/firmware*`), the camera's MJPEG stream (`/api/camera/stream`), and, when built with `EMBED_WEBAPP=1`, the web app itself (`include/www_mount.hpp`).
The origin check in `include/communication/origin_policy.h` allows pages from the local network, the hosted app, and clients that send no `Origin`.
A WebSocket opened by any other page is closed before it carries a frame, and an HTTP answer to one carries no CORS header, so the browser withholds it and refuses its preflighted requests.

## Settings and persistence

Settings services derive from `StatefulService<T>` (`include/template/stateful_service.h`), which guards the state with a mutex and runs update and hook handlers on change.
`FSPersistencePB` (`include/template/stateful_persistence.h`) stores each one as binary protobuf under `/littlefs/config/` (paths in `include/filesystem.h`; the files keep their legacy `.json` names), writing beside the file and renaming over it so a reset mid-write keeps the old settings, and keeping an unloadable file as `.bak` before defaults replace it.
A save writes `<file>.tmp`, closes it, which commits its data on LittleFS, and moves it over the file with `FileSystem::replaceFile` (`src/filesystem.cpp`).
LittleFS makes that move one metadata commit that deletes the old file's entry and moves the new one into its place (`lfs_rename_` in the `joltwallet/littlefs` component's `lfs.c`), so a reset leaves either the old settings or the new ones whole.
A move that fails leaves the stored file alone and removes the `.tmp`; removing the stored file and retrying would lose it whenever the failure persists, as on a full file system.
A `.tmp` that a reset leaves behind is never read, and the next save writes over it.
`test/test_settings_persistence/` checks these cases on the host, with a `replaceFile` that can fail or cut the power at the move.
Servo calibration, peripheral settings and IMU calibration are also published on their own EventBus types, so the servo and sensor code picks them up with `peek` at start and by subscription afterwards.
The camera's settings are stored by `CameraSettingsService` (`include/settings/camera_settings_service.h`), since the sensor forgets them at every reset, and `camera_service::init` (`include/camera_service.h`) sets them on the sensor once the camera starts, through `applyHoldingSensor`, and `camera_service::apply` after every stored change.
An update is refused with 400 for a value out of range or, on an OV2640 or MEGA_CCM sensor, for a nonzero sharpness or denoise, which those sensors do not have.
Factory defaults (app name and version, WiFi, AP, `NUM_SERVO`) come from `factory_settings.ini`.

## Flash layout and firmware update

The 16 MB flash holds NVS, OTA data, two 6.25 MB app slots, a LittleFS data partition (labelled `spiffs`) and a core-dump partition (`partition_table/default_16MB.csv`).

An update is written into the slot the robot is not running from, and the boot partition changes only after the whole image has arrived and validated.
It arrives by one of three paths: a raw `.bin` body on `POST /api/firmware`, an HTTPS URL on `POST /api/firmware/download` (fetched by `esp_https_ota` against the mbedTLS root-CA bundle), or chunked `OtaStart`/`OtaChunk`/`OtaFinish` requests over any protobuf transport (`OtaSession`, `include/ota_session.h`).
Every image names its board (`Board::target`) in ESP-IDF's place for a custom structure behind the application description (`src/board_description.cpp`), and on all three paths the robot reads it from the first bytes and refuses another board's image, whose pins would switch other parts (`include/ota_image.h`).
An image that names no board, as those from before they did, is taken by the first robot and refused by the main board; a flash over USB is not checked.
One update runs at a time, the motion is deactivated while it runs, and progress is published as `OtaStatusData`.
Bootloader rollback is enabled: the service task marks a new image valid only after networking is up and the control loop has run 200 ticks, so an image that crashes before that boots back into the previous one.

## Decoding a core dump

A crash writes an ELF core dump to the 64 KB `coredump` partition, where it stays through restarts and updates until it is erased or the next crash replaces it.
A core dump from release firmware decodes only against the ELF of the build that produced it.
Each GitHub release attaches that ELF as `esp32-wroom-camera.elf`, beside the `.bin` images ([releases](https://github.com/runeharlyk/Hexapod/releases), `docs/releasing.md`, roadmap 10.16); the workflow gained that step after `v0.1.1` was tagged, so `v0.1.1` and the releases before it hold none.

### Reading it from the robot

The app's status page shows the last crash without a decode step: the task that crashed, its PC, a backtrace of at most 16 entries (the faulting PC, then the return addresses), the task watchdog's message after a watchdog panic, and the SHA-256 of the crashed build's ELF.
IDF 5.4 keeps no other panic's message in the dump, so an exception's, assert's or abort's is on the serial log alone.
It says whether that hash begins the running build's `firmware_elf_sha256`, the case in which the running build's ELF decodes the dump.
A build's ELF hash is the SHA-256 of the `.elf` file itself, so `sha256sum esp32-wroom-camera.elf` finds the release that crashed.
`CONFIG_APP_RETRIEVE_LEN_ELF_SHA=64` (`sdkconfig.defaults`) has the dump keep all 64 hex digits; a build from before kept the IDF's default of 9, which the comparison accepts as a prefix.

The page's Download button saves the dump as `coredump-<first 8 digits of the hash>.bin`, and its Erase button erases it after a confirmation.
Both work over every transport:

| Request (`message.proto`) | Answer |
| --- | --- |
| `CoreDumpGet` | `CoreDumpReport`: whether a dump is stored, its size, whether it is readable (this firmware's format, checksum holding), and the crash summary |
| `CoreDumpRead` (offset, length up to 512) | `FileChunk` with the bytes and the dump's size, as `FileReadChunk` is answered; 404 without a dump |
| `CoreDumpErase` | `CoreDumpReport` after the erase; 409 unless the robot is deactivated or idle, since erasing flash stalls both cores |

Over WiFi the dump is also a plain download, which the HTTP server's task streams from flash in 512-byte chunks, answering 404 without a dump:

```sh
curl -o coredump.bin http://hexapod.local/api/coredump
```

`include/core_dump.h` holds the summary's formatting, the chunked read and the hash comparison, tested on the host in `test/test_core_dump/`; `include/core_dump_flash.h` holds the IDF calls (`esp_core_dump_image_get`, `esp_core_dump_image_check`, `esp_core_dump_get_summary`, `esp_core_dump_get_panic_reason`, `esp_core_dump_image_erase`).
The summary is read only from a dump in this firmware's format whose checksum holds: `esp_core_dump_get_summary` parses the mapped partition as an ELF dump without checking either.
The format is the low half of the dump header's version word, `0x0104` for an ELF dump with a SHA-256 checksum (`COREDUMP_VERSION_ELF_SHA256`), the only checksum IDF 6 offers; any other is reported as unreadable.
The checksum check reads the whole dump from flash in 32-byte steps, and every flash read parks the other core, so `app_main` checks once, before the transports and the control task start, and `CoreDumpGet` and a refused erase are answered from that report.
An erase checks again, at rest; the dump changes otherwise only by a crash, which restarts the robot.
`CONFIG_ESP_COREDUMP_CHECK_BOOT=n` keeps the IDF from reading the dump a second time at startup, so the boot spends no more on it than it did before the readout.
A full 64 KB dump is 2048 reads, each paying the flash driver's cache-off and other-core handshake, an estimated 20-60 ms in all; the serial log's `Core dump: ... checked in N us` line gives the measured time.

### Decoding

With the dump downloaded and the ELF of the build that crashed, run:

```sh
esp-coredump info_corefile -t raw -c <dump.bin> esp32-wroom-camera.elf
```

`esp-coredump` ships in the ESP-IDF Python environment; `uv tool install esp-coredump` also provides it.
The command prints the crashed task's registers, the call stack, the task list and the memory regions.

## Task watchdog

The control task subscribes itself to the IDF task watchdog once `Hexapod::initialize()` has returned, and resets it at the start of every tick (`controlLoop` in `src/main.cpp`).
`CONFIG_ESP_TASK_WDT_PANIC` with a 5 s `CONFIG_ESP_TASK_WDT_TIMEOUT_S` (`sdkconfig.defaults`) makes a tick that does not end within 5 s a panic: the board writes its core dump and restarts, and the next boot reports the reset reason `task watchdog`.
Without it a hung control task leaves both PCA9685 boards driving the last pulses, and a `DEACTIVATED` published meanwhile is never applied, since only the control task applies modes.
The idle tasks of both cores stay watched, as the IDF default, so a core that runs no idle task for 5 s now restarts the board as well, where it used to log only.
Watching the idle tasks alone does not cover the control task: a busy loop on core 1 starves its idle task, but a deadlock blocks the control task and leaves the idle task running.
There is no separate sensor task; the control task reads the IMU and the magnetometer itself.
The service task, the bus workers and the transport tasks are not watched: none of them drives the servos on every tick, and the bus workers block on their queues without a timeout, so they have no loop to reset the watchdog from.
`Hexapod::initialize()` is not watched either: the MPU6050's start alone, on the first robot, waits 350 ms and uploads the DMP firmware in several hundred transfers, which a failing bus would stretch past the timeout into a restart loop.

The timeout has to exceed the longest stall of a tick that is not hung:

- An I2C transfer waits at most 50 ms for the bus lock and 20 ms for the transfer (`include/peripherals/i2c_bus.h`).
  A tick that reads the IMU and the magnetometer and writes both boards, as the first pose after an activation does, makes about seven transfers, 140 ms when each times out on a held bus; a board that has failed three times in a row is then skipped.
  The worst tick wakes both boards and restarts both on their first write, some 31 transfers: about 2.2 s if every one of them also waits out the lock.
- Entering or leaving `DEACTIVATED` sleeps 5 ms per board.
- The control task reads and writes no flash: animation clips are loaded by the adapter tasks, and the control task takes the clip lock without waiting.
  A flash erase or write on another task stops both cores while the cache is off, but only for one erase: firmware updates erase one 4 KB sector at a time as they write (`OTA_WITH_SEQUENTIAL_WRITES`, which `esp_https_ota` uses as well unless `bulk_flash_erase` is set), LittleFS erases one 4 KB block at a time, and the IDF yields between erases (`CONFIG_SPI_FLASH_YIELD_DURING_ERASE`).
  A 4 KB erase takes at most a few hundred milliseconds by the datasheets of common SPI NOR parts; the module's flash part has not been read off.
  The control task holds no lock that the update or the file system takes, so neither can block it.

5 s is more than twice that bound and the IDF default, which leaves the idle tasks' timing as it was.

### What the restart leaves

The ESP32's reset does not reach the PCA9685 boards, which share only the I2C bus with it: they keep their registers and go on driving the last pulses through the panic, the core dump and the boot.
The servos go limp when `ServoController::begin()`, in `Hexapod::initialize()` after the IMU's start, starts each board asleep with every channel off (`PCA9685Driver::begin`, checked by `test/test_pca9685/`).
The motion starts in `DEACTIVATED`, so the boards stay asleep until a client asks for a mode.
From the hang to limp servos is therefore the 5 s timeout, the core dump's write and about a second of boot and IMU start, an estimate from the code that has not been timed on the robot.
A board that does not answer at boot is not started then; in `DEACTIVATED` no tick writes to it, so it goes on driving its last pulses until a mode that writes the servos starts it.

### Checking it on the robot

`DEBUG_HANG_CONTROL_S` in `features.ini` (0 by default) builds a control task that suspends itself that many seconds after boot: blocked for good while the idle task runs, as in a deadlock.
The `esp32-wroom-camera-hang` env in `platformio.ini` builds the robot's firmware with it set to 20, so no file is edited; it is built only by name, and CI does not build it.
`docs/hardware-acceptance.md` (Session checklist, section 4) has these steps as commands that run on the owner's machine.

1. Flash it over the UART port (`pio run -e esp32-wroom-camera-hang -t upload --upload-port <COMx>`) and open the console (`pio device monitor -e esp32-wroom-camera-hang -p <COMx>`).
2. The boot logs `debug build: the control task hangs 20 s after boot`.
   About 25 s after boot the console shows `Task watchdog got triggered. The following tasks/users did not reset the watchdog in time:` with `control (CPU 1)` under it, then the core dump being written, and the board restarts.
3. The status page reports the reset reason `task watchdog`.
4. Close the console, which holds the port, and read the core dump straight from flash with `esp-coredump --chip esp32s3 --port <COMx> info_corefile --gdb <xtensa-esp32s3-elf-gdb> .pio/build/esp32-wroom-camera-hang/firmware.elf`, against the hang env's ELF, which the board runs; the gdb is PlatformIO's `tool-xtensa-esp-elf-gdb` package, which is not on the PATH.
   `Panic reason:` repeats the watchdog's message, and the task list shows `control` suspended in `controlLoop`.
5. Flash the robot's env back (`pio run -e esp32-wroom-camera -t upload --upload-port <COMx>`); until then the board restarts every 25 s or so.

## RAM budget

Internal DMA-capable RAM, not total heap, is the limit on this board.
`esp_get_free_heap_size()` reports megabytes because the PSRAM dominates it, while WiFi, the soft AP, the BLE controller, the HTTP server, the camera's DMA buffer and every task stack need internal RAM.

The project's 2026-08-29 measurement put internal RAM at about 260 KB, of which about 225 KB was spoken for at boot.
The same measurement attributed roughly 64 KB to WiFi initialisation, 64 KB to the BLE controller before its trimming in `sdkconfig.defaults`, 25 KB to the HTTP server, 26 KB to the transports and WebSocket, 26 KB to the camera and 9 KB to ESP-NOW.
These are one measurement, not datasheet figures; `docs/ram-budget.md` (roadmap 1.5) will replace this section with a per-stage table.
On 2026-10-15 `logHeap("camera")` read 32.4 KB of internal RAM free, largest block 23.5 KB, on `v0.1.1`; before the bus workers moved to PSRAM it read 5.1 KB, and some workers or the camera failed to start (`docs/hardware-acceptance.md`).

`AnalyticsData` carries the free DMA-capable RAM and its largest block, and `simulation/lidar_load_test.py` compares them, and the control loop's overruns, with and without the lidar's scans.

`logHeap()` (`include/utils/heap_log.h`) logs free internal RAM, free DMA RAM and the largest free block of each at the tight points of the service task's bring-up, and before and after the mapping takes its memory.
By the ELF's symbols the mapping holds 2.7 KB of internal RAM from boot, most of it its two buses; once started it adds the task's and the two workers' control blocks and, with the lidar's port open, that port's 2 KB, which has not been measured on the robot.
The bring-up order follows from the budget: the soft AP claims its buffers first, because its driver does not null-check its allocations and panics when starved, while BLE, the camera and ESP-NOW degrade cleanly and come later.
`sdkconfig.defaults` (repository root) moves what it can out of internal RAM: WiFi, LWIP, NimBLE host and TLS buffers into PSRAM, WiFi and BT controller code into flash, smaller WiFi buffer pools and a peripheral-only BLE controller, and software AES and SHA so the crypto drivers allocate no DMA buffers.
Large one-off buffers in the firmware (telemetry ring, animation clips) are allocated so they land in PSRAM.
So are the WebSocket, BLE and serial adapters, some 6 KB each for the messages they decode and encode, through `inPsram()` (`include/utils/psram.h`), which is for what no interrupt touches.
An update's or a file's chunk of 512 bytes is written to the flash from there, which the IDF does 32 bytes at a time instead of a page: correct, but slower, and not yet measured.
The main board's build leaves out every camera driver but its OV2640's, so another camera is not detected there, and the walking policy, which was trained on the first robot's legs: 9 KB and 2 KB.
Every task's least free stack, the internal stacks and those in PSRAM alike, is listed on the app's system metrics page (Task table), the measured figure to trim a stack by.

An edit to `sdkconfig.defaults` does nothing once a build has run.
PlatformIO generates `sdkconfig.esp32-wroom-camera` (gitignored) from it on the first build and treats that file as the configuration afterwards, silently ignoring new defaults.
Delete the generated file before rebuilding, and check that the option arrived with `grep <OPTION> sdkconfig.esp32-wroom-camera`.

## Build configuration

- `platformio.ini` (repository root): the board environment, the board it builds for (`HEXAPOD_BOARD`, a name in `include/board.h`) and hardware flags such as `USE_CAMERA`, the partition table, and the build scripts.
- `features.ini`: feature flags (`USE_SERIAL_LINK`, `USE_POLICY`, `USE_MPU6050` (the IMU, whichever the board carries), `USE_MAG`, `USE_ESPNOW`, `ESPNOW_WIFI_CHANNEL`, `EMBED_WEBAPP`) and the debug-only `DEBUG_HANG_CONTROL_S` (Task watchdog); `include/feature_flags.h` supplies the defaults and `FT_ENABLED`.
- `factory_settings.ini`: factory defaults for settings.
- `sdkconfig.defaults` (repository root): ESP-IDF options (1 kHz FreeRTOS tick for the 5 ms loop, PSRAM, BLE and WiFi memory placement, rollback, core dumps, the task watchdog's panic).
- `sdkconfig.defaults.main-board`: what the main board adds to them, the overload timer in internal RAM and no camera driver but the OV2640's.

Every build runs `scripts/pre_build.py` (nanopb generation), `scripts/pack_animations.py` (root `animations/*.json` into `data/animations/*.pb` for the filesystem image) and `scripts/build_app.py` (bakes the web app into `include/WWWData.h` when `EMBED_WEBAPP=1`), and afterwards `scripts/merge_factory.py`, which writes `firmware.factory.bin` (bootloader, partition table, OTA data and app from offset 0) for flashing a blank board.
The release workflow publishes that image, and the GitHub Pages site serves it through the ESP Web Tools page in `flasher/` (repository root).

## Host tests

Header-only logic (gait, mode arbiter, animation, serial framing, OTA session, telemetry ring, origin policy and others) is unit-tested on the host with Unity in the `native` environment: one suite per directory in `test/test_<name>/`, fakes in `test/fakes/`.
Run them with `pio test -e native`; the suites need a C++20 host compiler.

## Virtual robot

`firmware/host/virtual_robot.h` runs the firmware's own `Hexapod` off the robot: the real `MotionService`, gait, kinematics, policy and animation runner, built against host stand-ins in `firmware/host/` for the clock, logging, FreeRTOS, the EventBus, `Peripherals` and `ServoController`.
The EventBus stand-in queues each publish with the real queue depth and delivers on `host_bus::drainAll()`, and a tick is one pass of `main.cpp`'s 5 ms control loop.
`test/test_virtual_robot/` exercises the motion pipeline through it natively, the steering dead-man's 600 ms among it.
`firmware/host/virtual_robot_api.cpp` exposes it as a C interface, which `app/scripts/build_virtual_robot.js` compiles with Emscripten (`pnpm virtual-robot`) for the app's simulation view, with the flags in `features.ini` and the packed animations embedded, and `simulation/src/sim/virtual_robot.py` compiles as a native library for the Python simulation's `FirmwareLoop`.
Anything the motion code includes must therefore build against `firmware/host/` as well: a new ESP-IDF header in that path needs a stand-in there.
