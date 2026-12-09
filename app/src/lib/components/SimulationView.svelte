<script lang="ts">
  import { onDestroy, onMount } from 'svelte'
  import { get } from 'svelte/store'
  import { Box3, Group, Mesh, Object3D, Quaternion, Vector3 } from 'three'
  import type { URDFRobot } from 'urdf-loader'
  import SceneBuilder from '#lib/sceneBuilder.ts'
  import { simulation } from '#lib/stores/drive.ts'
  import { loadModel } from '#lib/utilities/model-utilities.ts'
  import { modeToWire, urdfJointOrder } from '#lib/motion.ts'
  import { GaitType } from '#lib/gait.ts'
  import { stanceFromWire, stanceToWire } from '#lib/stance.ts'
  import { loadSimulation } from '#lib/simulation/load.ts'
  import { HexapodSim } from '#lib/simulation/hexapod-sim.ts'
  import type { VirtualRobot } from '#lib/simulation/virtual-robot.ts'
  import { mountModel } from '#lib/simulation/model-mount.ts'
  import { notifications } from '#lib/components/toasts/notifications.ts'

  // The 3D view draws 12 mm per scene unit.
  const SCENE_UNITS_PER_METRE = 1000 / 12

  let canvas: HTMLCanvasElement
  let status = $state<'loading' | 'running' | 'error'>('loading')
  let error = $state('')
  let fallen = $state(false)

  const sceneManager = new SceneBuilder()
  let resize: ResizeObserver | undefined
  let sim: HexapodSim | undefined
  let robot: VirtualRobot | undefined
  let model: URDFRobot | undefined
  let jointNames: string[] = []
  const pose = new Object3D()
  let lastFrame = 0
  let destroyed = false
  let unsubscribers: (() => void)[] = []
  let pendingAnimation: (() => void) | undefined
  const followed = new Vector3()
  const robotWorld = new Vector3()

  async function start() {
    status = 'loading'
    simulation.player.set(null)
    simulation.animationStatus.set(null)
    try {
      const [{ mujoco, robot: loaded, sceneXml }, urdf] = await Promise.all([
        loadSimulation(),
        loadModel()
      ])
      if (destroyed) return
      if (urdf.isErr()) throw new Error(urdf.inner)
      robot = loaded
      sim = new HexapodSim(mujoco, sceneXml, robot)
      ;[model, jointNames] = urdf.inner
      placeModel(model)
      unsubscribers = [
        simulation.mode.subscribe(m => {
          pendingAnimation = undefined
          robot?.setMode(modeToWire(m))
        }),
        simulation.gait.subscribe(g => robot?.setGait(Object.values(GaitType).indexOf(g))),
        simulation.stance.subscribe(s => robot?.setStance(stanceToWire(s)))
      ]
      lastFrame = performance.now()
      status = 'running'
      simulation.player.set({
        playAnimation: (name, values) => {
          pendingAnimation = () => loaded.playAnimation(name, values)
        },
        stopAnimation: () => {
          pendingAnimation = () => loaded.stopAnimation()
        }
      })
    } catch (cause) {
      if (destroyed) return
      error = cause instanceof Error ? cause.message : String(cause)
      status = 'error'
    }
  }

  /**
   * MuJoCo's world (metres, z up) maps onto the scene through `world`, and the base pose goes onto `pose` as is.
   * The URDF model sits in `pose` in the MuJoCo body frame, lowered so its feet meet the floor at spawn.
   */
  function placeModel(urdf: URDFRobot) {
    const world = new Group()
    world.rotation.x = -Math.PI / 2
    world.scale.setScalar(SCENE_UNITS_PER_METRE)
    mountModel(urdf, pose)
    world.add(pose)
    sceneManager.scene.add(world)
    update()
    // Box3 reads world matrices but refreshes none of the parents', so the scene's are brought up to date first.
    sceneManager.scene.updateMatrixWorld(true)
    urdf.position.z = -new Box3().setFromObject(urdf).min.y / SCENE_UNITS_PER_METRE
    sceneManager.invalidate()
  }

  const lastPosition = new Vector3()
  const lastQuaternion = new Quaternion()

  function update() {
    if (!sim || !model) return
    const [x, y, z] = sim.basePosition()
    const [w, qx, qy, qz] = sim.baseQuaternion()
    lastPosition.copy(pose.position)
    lastQuaternion.copy(pose.quaternion)
    pose.position.set(x, y, z)
    pose.quaternion.set(qx, qy, qz, w)
    let moved = !pose.position.equals(lastPosition) || !pose.quaternion.equals(lastQuaternion)
    const angles = urdfJointOrder(sim.jointAngles())
    jointNames.forEach((name, i) => {
      moved = model!.joints[name]?.setJointValue(angles[i]) || moved
    })
    if (moved) sceneManager.invalidate()
  }

  function frame() {
    if (!sim || !robot) return
    const now = performance.now()
    robot.command(get(simulation.command))
    const before = sim.controlTicks
    sim.step((now - lastFrame) / 1000)
    if (sim.controlTicks > before) followReports(robot)
    if (sim.controlTicks > before && pendingAnimation) {
      const action = pendingAnimation
      pendingAnimation = undefined
      try {
        action()
      } catch (cause) {
        notifications.error(cause instanceof Error ? cause.message : String(cause))
      }
    }
    const next = robot.animationStatus()
    const previous = get(simulation.animationStatus)
    if (
      !previous ||
      next.name !== previous.name ||
      next.state !== previous.state ||
      next.t !== previous.t ||
      next.clampedMask !== previous.clampedMask
    )
      simulation.animationStatus.set(next)
    lastFrame = now
    update()
    followRobot()
    fallen = sim.hasFallen()
  }

  // The gait and the stance shown are those the robot reports, as the controller shows the real robot's: the robot takes
  // a request on its next tick, refuses AUTO and TUNED in the crab, and switches from either to TRI_GATE when the crab
  // is asked for.
  function followReports(robot: VirtualRobot) {
    const gait = Object.values(GaitType)[robot.gait()]
    if (gait !== undefined && gait !== get(simulation.gait)) simulation.gait.set(gait)
    const stance = stanceFromWire(robot.stance())
    if (stance !== undefined && stance !== get(simulation.stance)) simulation.stance.set(stance)
  }

  // The camera travels with the robot, so a walking robot stays in view at the chosen angle.
  function followRobot() {
    pose.getWorldPosition(robotWorld)
    robotWorld.y = 0
    const delta = robotWorld.clone().sub(followed)
    sceneManager.camera.position.add(delta)
    sceneManager.orbit.target.add(delta)
    followed.copy(robotWorld)
  }

  const reset = () => {
    pendingAnimation = undefined
    simulation.animationStatus.set(null)
    sim?.reset()
    robot?.setMode(modeToWire(get(simulation.mode)))
    lastFrame = performance.now()
  }

  onMount(() => {
    sceneManager
      .addRenderer({ antialias: true, canvas, alpha: true })
      .addPerspectiveCamera({ x: -30, y: 25, z: 40 })
      .addOrbitControls(5, 80, false)
      .addDirectionalLight({ x: 10, y: 20, z: 10, color: 0xffffff, intensity: 3 })
      .addAmbientLight({ color: 0xffffff, intensity: 0.5 })
      .addFogExp2(0xcccccc, 0.015)
      .addGroundPlane()
      .fillParent()
      .addRenderCb(frame)
      .startRenderLoop()

    const parent = canvas.parentElement
    if (parent) {
      resize = new ResizeObserver(() => sceneManager.fillParent())
      resize.observe(parent)
    }
    void start()
  })

  onDestroy(() => {
    destroyed = true
    pendingAnimation = undefined
    simulation.player.set(null)
    simulation.animationStatus.set(null)
    unsubscribers.forEach(unsubscribe => unsubscribe())
    sceneManager.dispose()
    resize?.disconnect()
    sim?.dispose()
    model?.traverse(part => {
      if (!(part instanceof Mesh)) return
      part.geometry.dispose()
      for (const material of [part.material].flat()) material.dispose()
    })
  })
</script>

<div class="relative h-full w-full">
  <canvas bind:this={canvas}></canvas>

  <span class="bg-base-100/70 rounded-box absolute top-2 left-2 px-2 py-1 text-xs opacity-80">
    Simulation: the firmware's motion code, approximate physics
  </span>

  {#if status === 'loading'}
    <div class="absolute inset-0 flex flex-col items-center justify-center gap-2">
      <span class="loading loading-spinner loading-lg text-primary"></span>
      <span class="text-sm">Loading the physics engine (10 MB)</span>
    </div>
  {:else if status === 'error'}
    <div role="alert" class="alert alert-error absolute inset-x-4 top-12">
      <span>The simulation could not start: {error}</span>
      <button class="btn btn-sm" onclick={start}>Retry</button>
    </div>
  {:else if fallen}
    <div
      role="status"
      class="bg-base-100/80 rounded-box absolute top-12 left-1/2 flex -translate-x-1/2 items-center gap-3 px-3 py-2 text-sm"
    >
      The hexapod fell over
      <button class="btn btn-sm btn-primary" onclick={reset}>Reset</button>
    </div>
  {/if}
</div>
