<script lang="ts">
  import { onDestroy, onMount } from 'svelte'
  import { outControllerData } from '#lib/stores/index.ts'
  import { gait, mode } from '#lib/robot/state.ts'
  import { loadModel } from '#lib/utilities/model-utilities.ts'
  import SceneBuilder from '#lib/sceneBuilder.ts'
  import type { URDFRobot } from 'urdf-loader'
  import { degToRad, radToDeg } from 'three/src/math/MathUtils'
  import { GaitType } from '#lib/gait.ts'
  import { MotionModes, limpOf, modeToWire, reportedPose, urdfJointOrder } from '#lib/motion.ts'
  import { dataBroker } from '#lib/transport/databroker.ts'
  import { AnglesData, IMUData } from '#lib/platform_shared/message.ts'
  import { Quaternion, Vector3 } from 'three'
  import { isLinked } from '#lib/stores/link.ts'
  import { animationPreview, type AnimationPreview } from '#lib/stores/animation.ts'
  import { ShownRobot } from '#lib/ground-placement.ts'
  import { FIRST_ROBOT, type RobotDesign } from '#lib/robot-design.ts'
  import {
    loadVirtualRobot,
    TICK_SECONDS,
    type Command,
    type VirtualRobot
  } from '#lib/simulation/virtual-robot.ts'
  import type { Vec3 } from '#lib/animation/model.ts'
  import { DEFAULT_FEET } from '#lib/animation/model.ts'
  import { handleColor, legMask, sceneToOffset, stanceToScene } from '#lib/animation/handles.ts'
  import {
    JointDrive,
    draggedPose,
    drivingJoints,
    limpServos,
    servoOfUrdfJoint,
    withinTravel
  } from '#lib/joint-drive.ts'
  import { JointDrag } from '#lib/joint-drag.ts'
  import type { URDFJoint } from 'urdf-loader'

  // A view of the robot: it reads the robot's angles, mode and gait and never changes the robot's mode, which only the
  // controller does. The controller page's view, given driveJoints, is the one that sends anything: while the robot
  // idles, a joint dragged with the pointer drives that servo (joint-drive.ts).
  interface Props {
    // The robot drawn, for as long as the view lives; LinkedRobotView draws the one linked.
    design?: RobotDesign
    sky?: boolean
    orbit?: boolean
    ground?: boolean
    // Drives the preview locally instead of following the robot's mode store.
    previewMode?: MotionModes
    // Draggable foot spheres; offsets are body-frame mm from DEFAULT_FEET.
    handles?: { onDrag: (leg: number, offsetMm: Vec3) => void; onDragEnd: () => void }
    // The controller page's view: its joints drive the robot's servos while drivingJoints holds.
    driveJoints?: boolean
  }

  let {
    design = FIRST_ROBOT,
    sky = true,
    orbit = false,
    ground = true,
    previewMode,
    handles,
    driveJoints = false
  }: Props = $props()

  let sceneManager = $state(new SceneBuilder())
  let canvas: HTMLCanvasElement | null = $state(null)

  const targetAngles = new Array(18).fill(0)

  type LegRad = [number, number, number]
  // svelte-ignore state_referenced_locally
  const shown = new ShownRobot(design)
  let jointNames: string[] = []

  // While no robot sends its angles, the firmware's own motion code animates the model. The robot-hosted build is
  // always linked, and the build-time constant leaves the virtual robot out of it.
  let virtualRobot: VirtualRobot | undefined
  // Shown on the canvas as data-virtual-robot="ready" once the virtual robot runs; from then on this view judges a drag
  // too.
  let virtualRobotReady = $state(false)
  let sticks: Command = [0, 0, 0, 0, 0, 0, 0, 0, 0, false, false]
  let pendingSeconds = 0
  let lastFrame = 0
  const MAX_FRAME_SECONDS = 0.05
  const gaitIndex = (g: GaitType) => Object.values(GaitType).indexOf(g)

  let useInternalKinematics = true
  // Shown on the canvas as data-pose="reported" while the model is drawn at a pose the robot reported, until the link
  // drops.
  let reportedPoseShown = $state(false)

  let lastRobotPosition = new Vector3()
  let unsubscribers: (() => void)[] = []
  let destroyed = false
  let preview: AnimationPreview | null = null
  let jointDrive: JointDrive | undefined
  let jointDrag: JointDrag | undefined

  onMount(async () => {
    const loaded = await loadModel(design)
    if (destroyed) return
    if (loaded.isErr()) {
      console.error(loaded.inner, { exception: loaded.exception })
      return
    }
    const [model, names] = loaded.inner
    jointNames = names
    createScene(model)
    // Until the robot sends its angles; the virtual robot below brings the first robot's stand.
    if (design.stand) show(design.stand)
    if (driveJoints) {
      jointDrive = new JointDrive(drivingJoints)
      unsubscribers.push(drivingJoints.subscribe(followDriving))
    }

    unsubscribers.push(
      outControllerData.subscribe(data => (sticks = data)),
      // The robot's angles, as it reports them on subscribing and on every change: in IDLE the angles its servos hold,
      // and which of them are limp, which the model keeps where it draws them.
      dataBroker.on(AnglesData, data => {
        if (driveJoints) limpServos.set(limpOf(data))
        const pose = reportedPose(data, drawnPose(), dragged())
        if (!pose) return
        useInternalKinematics = false
        show(pose)
        reportedPoseShown = true
      }),
      dataBroker.on(IMUData, data => shown.measure(data)),
      // Without a link no angles arrive, so the local model has to animate the robot again.
      isLinked.subscribe(linked => {
        shown.link(linked)
        if (!linked) {
          useInternalKinematics = true
          reportedPoseShown = false
        }
      }),
      gait.subscribe(g => virtualRobot?.setGait(gaitIndex(g))),
      animationPreview.subscribe(value => (preview = value)),
      // A mode this app does not know is none the local model can animate; it keeps the last one.
      ...(previewMode ? [] : [mode.subscribe(m => m && virtualRobot?.setMode(modeToWire(m)))])
    )
    // The virtual robot is the first robot, whose motion and clearances are not another's.
    if (import.meta.env.VITE_USE_HOST_NAME !== 'true' && !design.stand) {
      loadVirtualRobot()
        .then(robot => {
          if (destroyed) return
          // Until the firmware sends a pose, the model rests in its stand rather than with its legs out straight; a pose
          // the robot reported, or one set by hand, while the virtual robot loaded is kept.
          if (useInternalKinematics) show(robot.standPose())
          const shownMode = previewMode ?? $mode
          if (shownMode) robot.setMode(modeToWire(shownMode))
          robot.setGait(gaitIndex($gait))
          virtualRobot = robot
          virtualRobotReady = true
          lastFrame = performance.now()
        })
        .catch(error => console.warn('The 3D view cannot animate the robot on its own:', error))
    }
  })

  onDestroy(() => {
    destroyed = true
    if (driveJoints) limpServos.set(0)
    unsubscribers.forEach(unsubscribe => unsubscribe())
    jointDrag?.dispose()
    jointDrive?.dispose()
    sceneManager.dispose()
    canvas?.remove()
  })

  // Dragging a joint takes effect only while the robot idles over a link; leaving IDLE or losing the link ends it.
  const followDriving = (driving: boolean) => {
    if (!driving) {
      jointDrag?.dispose()
      jointDrag = undefined
    } else if (!jointDrag && sceneManager.model) {
      jointDrag = new JointDrag(
        sceneManager.model,
        sceneManager.camera,
        sceneManager.renderer.domElement,
        turnJoint
      )
    }
  }

  // The model shows the dragged joint within the servo's travel and the model's limits, and sends the robot that angle. A
  // drag that would bring two legs together, judged by the firmware's own check in the virtual robot, leaves the joint
  // where it is and sends nothing, as the robot would refuse it; without the virtual robot (not loaded yet, left out of
  // the build the robot hosts, or another robot than the one drawn) the robot alone refuses it and reports the pose it
  // holds.
  const turnJoint = (joint: URDFJoint, angle: number) => {
    const index = jointNames.indexOf(joint.urdfName)
    if (index < 0) return
    if (
      virtualRobot &&
      !draggedPose(design.travel, drawnPose(), index, angle, virtualRobot.keepsLegsApart)
    )
      return
    joint.setJointValue(withinTravel(design.travel, index, angle))
    useInternalKinematics = false
    targetAngles[index] = joint.angle
    sceneManager.invalidate()
    jointDrive?.drag(index, joint.angle)
  }

  // The servo the pointer is turning, at the angle the drag gave it.
  const dragged = () => {
    const joint = jointDrag?.turning
    const index = joint ? jointNames.indexOf(joint.urdfName) : -1
    return joint && index >= 0 ?
        { servo: servoOfUrdfJoint(index), degrees: radToDeg(joint.angle as number) }
      : undefined
  }

  // The angles the model is drawn at, in degrees in the firmware's order.
  const drawnPose = () => {
    const deg = new Array<number>(18).fill(0)
    targetAngles.forEach((rad, joint) => (deg[servoOfUrdfJoint(joint)] = radToDeg(rad)))
    return deg
  }

  // Joint angles in degrees in the firmware's order, as the robot reports them and the virtual robot drives them.
  const show = (anglesDeg: ArrayLike<number>) => {
    const rad = Array.from(anglesDeg, degToRad)
    setTargetAngles(urdfJointOrder(rad))
    shown.show(legsOf(rad))
  }

  const legsOf = (rad: readonly number[]): LegRad[] =>
    [0, 1, 2, 3, 4, 5].map(leg => rad.slice(leg * 3, leg * 3 + 3) as LegRad)

  // Runs the virtual robot for the time since the last frame in whole control ticks, at most MAX_FRAME_SECONDS.
  const stepVirtualRobot = (robot: VirtualRobot) => {
    const now = performance.now()
    pendingSeconds = Math.min(pendingSeconds + (now - lastFrame) / 1000, MAX_FRAME_SECONDS)
    lastFrame = now
    for (; pendingSeconds >= TICK_SECONDS; pendingSeconds -= TICK_SECONDS) {
      robot.command(sticks)
      robot.tick()
    }
    if (robot.servosDriven()) show(robot.servoAngles())
  }

  const setTargetAngles = (angles: number[]) => {
    for (let i = 0; i < angles.length; i++) {
      targetAngles[i] = angles[i]
    }
  }

  $effect(() => {
    if (sceneManager.orbit) sceneManager.orbit.autoRotate = orbit
  })

  const createScene = (model: URDFRobot) => {
    if (!canvas) return
    sceneManager
      .addRenderer({ antialias: true, canvas, alpha: true })
      .addPerspectiveCamera({ x: -0.5, y: 0.5, z: 1 })
      .addOrbitControls(design.nearestView, 50, orbit)
      .addDirectionalLight({ x: 10, y: 20, z: 10, color: 0xffffff, intensity: 3 })
      .addAmbientLight({ color: 0xffffff, intensity: 0.5 })
      .addFogExp2(0xcccccc, 0.015)
      .addModel(model)
      .fillParent()
      .addRenderCb(render)
      .startRenderLoop()

    if (ground) sceneManager.addGroundPlane()

    if (sky) sceneManager.addSky()

    if (handles) createHandles()
  }

  const createHandles = () => {
    sceneManager.addFootHandles(DEFAULT_FEET.map(stanceToScene))
    const transform = sceneManager.transform!
    transform.addEventListener('objectChange', () => {
      const leg = sceneManager.handles.findIndex(handle => handle === transform.object)
      if (leg < 0) return
      handles?.onDrag(leg, sceneToOffset(transform.object!.position.toArray(), DEFAULT_FEET[leg]))
    })
    transform.addEventListener('mouseUp', () => handles?.onDragEnd())
  }

  const updateHandles = () => {
    const feet = preview?.handleFeet ?? preview?.body.feet ?? DEFAULT_FEET
    const transform = sceneManager.transform
    const dragged = transform?.dragging ? transform.object : undefined
    sceneManager.handles.forEach((handle, leg) => {
      if (handle !== dragged) sceneManager.setHandlePosition(leg, stanceToScene(feet[leg]))
      sceneManager.setHandleColor(leg, handleColor(legMask(preview?.mask ?? 0, leg)))
    })
  }

  const update_camera = (robot: URDFRobot) => {
    const delta = robot.position.clone().sub(lastRobotPosition)
    sceneManager.orbit.target.add(delta)
    sceneManager.camera.position.add(delta)
    lastRobotPosition.copy(robot.position)
  }

  const placedQuaternion = new Quaternion()
  const placedPosition = new Vector3()

  const placeRobot = (robot: URDFRobot) => {
    const { orientation, position } = shown.placement(
      preview && { legs: legsOf(preview.angles), yaw: -preview.body.psi }
    )
    placedQuaternion.copy(robot.quaternion)
    placedPosition.copy(robot.position)
    robot.quaternion.copy(orientation)
    robot.position.copy(position)
    if (!robot.quaternion.equals(placedQuaternion) || !robot.position.equals(placedPosition))
      sceneManager.invalidate()
  }

  const render = () => {
    const robot = sceneManager.model
    if (!robot) return
    if (preview) {
      setTargetAngles(urdfJointOrder(preview.angles))
    } else if (useInternalKinematics && virtualRobot) {
      stepVirtualRobot(virtualRobot)
    }
    update_camera(robot)
    placeRobot(robot)
    if (handles) updateHandles()

    for (let i = 0; i < jointNames.length; i++) {
      if (robot.joints[jointNames[i]].setJointValue(targetAngles[i])) sceneManager.invalidate()
    }
  }
</script>

<svelte:window onresize={sceneManager.fillParent} />

<canvas
  bind:this={canvas}
  data-robot={design.name}
  data-virtual-robot={virtualRobotReady ? 'ready' : undefined}
  data-pose={reportedPoseShown ? 'reported' : undefined}
></canvas>
