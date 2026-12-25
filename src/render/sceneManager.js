import * as THREE from 'three';
import { MPS_TO_MPH, clamp } from '../sim/math.js';
import { CABIN_SPECS } from '../sim/cabinSpecs.js';
import { buildScenarioWorld } from './roadBuilder.js';
import { createAICarMesh } from './aiCarMesh.js';
import { createPedestrianMesh } from './pedestrianMesh.js';
import { createPlayerInterior } from './playerInterior.js';

const MAX_YAW = 2.53; // ~145 deg for shoulder blind-spot checks past B/C pillars
const MIN_PITCH = (-25 * Math.PI) / 180;
const MAX_PITCH = (30 * Math.PI) / 180;

export function createSceneManager(canvas) {
  const renderer = new THREE.WebGLRenderer({
    canvas,
    antialias: true,
    powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#b9cfe3');
  scene.fog = new THREE.Fog('#b9cfe3', 120, 360);

  const hemiLight = new THREE.HemisphereLight(0xdceeff, 0x3b423b, 0.85);
  scene.add(hemiLight);

  const sunLight = new THREE.DirectionalLight(0xfff5e4, 1.35);
  sunLight.position.set(60, 100, 45);
  scene.add(sunLight);

  const playerCarGroup = new THREE.Group();
  scene.add(playerCarGroup);

  const playerInterior = createPlayerInterior(renderer);
  playerCarGroup.add(playerInterior.group);

  const headRig = new THREE.Group();
  headRig.position.copy(playerInterior.driverEyeLocal);
  headRig.rotation.order = 'YXZ';
  playerCarGroup.add(headRig);

  const driverCamera = new THREE.PerspectiveCamera(CABIN_SPECS.mainCameraFov, 16 / 9, 0.08, 450);
  headRig.add(driverCamera);

  let lookYaw = 0;
  let lookPitch = 0;

  let worldHandle = null;
  const aiMeshes = new Map();
  const pedMeshes = new Map();

  function updateSize() {
    const w = canvas.clientWidth || window.innerWidth || 1280;
    const h = canvas.clientHeight || window.innerHeight || 720;
    renderer.setSize(w, h, false);
    driverCamera.aspect = w / Math.max(1, h);
    driverCamera.updateProjectionMatrix();
  }
  updateSize();

  function setLookAngles(yaw, pitch) {
    lookYaw = clamp(yaw, -MAX_YAW, MAX_YAW);
    lookPitch = clamp(pitch, MIN_PITCH, MAX_PITCH);
    headRig.rotation.set(lookPitch, lookYaw, 0);
  }

  function resetLook() {
    setLookAngles(0, 0);
  }

  function getLookAngles() {
    return { yaw: lookYaw, pitch: lookPitch };
  }

  function isPointerLocked() {
    return document.pointerLockElement === canvas;
  }

  function requestPointerLock() {
    try {
      const res = canvas.requestPointerLock?.();
      if (res && typeof res.catch === 'function') {
        res.catch(() => {});
      }
    } catch {
      // Ignore pointer lock rejection in automated/headless environments
    }
  }

  function exitPointerLock() {
    if (document.pointerLockElement === canvas) {
      try {
        document.exitPointerLock?.();
      } catch {
        // Ignore
      }
    }
  }

  function onMouseMove(e) {
    if (!isPointerLocked()) return;
    const sensitivity = 0.0022;
    setLookAngles(lookYaw - e.movementX * sensitivity, lookPitch - e.movementY * sensitivity);
  }

  function onMouseDown(e) {
    if (e.button === 2) {
      e.preventDefault();
      resetLook();
    } else if (e.button === 0 && !isPointerLocked()) {
      requestPointerLock();
    }
  }

  function onContextMenu(e) {
    e.preventDefault();
  }

  window.addEventListener('resize', updateSize);
  document.addEventListener('mousemove', onMouseMove);
  canvas.addEventListener('mousedown', onMouseDown);
  canvas.addEventListener('contextmenu', onContextMenu);

  function clearAiMeshes() {
    for (const handle of aiMeshes.values()) {
      scene.remove(handle.group);
      handle.dispose?.();
    }
    aiMeshes.clear();
  }

  function clearPedMeshes() {
    for (const handle of pedMeshes.values()) {
      scene.remove(handle.group);
      handle.dispose?.();
    }
    pedMeshes.clear();
  }

  function loadScenario(scenario) {
    if (worldHandle) {
      scene.remove(worldHandle.group);
      worldHandle.dispose?.();
      worldHandle = null;
    }
    clearAiMeshes();
    clearPedMeshes();
    worldHandle = buildScenarioWorld(scenario);
    scene.add(worldHandle.group);
    resetLook();
  }

  function syncState(simState) {
    if (!simState) return;

    const { player, vehicles, pedestrians, lightStates, simTime } = simState;

    if (player) {
      playerCarGroup.position.set(player.x, 0, player.z);
      playerCarGroup.rotation.y = player.yaw;
      playerInterior.updateCluster({
        speedMph: Math.abs(player.speed) * MPS_TO_MPH,
        gear: player.gear,
        signal: player.signal,
        signalFlashOn: player.signalFlashOn,
      });
    }

    if (worldHandle) {
      worldHandle.updateTrafficLights?.(lightStates, simTime);
      worldHandle.updateTargetHighlight?.(simTime);
    }

    if (Array.isArray(vehicles)) {
      const seen = new Set();
      for (let i = 0; i < vehicles.length; i++) {
        const v = vehicles[i];
        seen.add(v.id);
        let handle = aiMeshes.get(v.id);
        if (!handle) {
          handle = createAICarMesh(v);
          aiMeshes.set(v.id, handle);
          scene.add(handle.group);
        }
        handle.update(v);
      }

      for (const [id, handle] of aiMeshes.entries()) {
        if (!seen.has(id)) {
          scene.remove(handle.group);
          handle.dispose?.();
          aiMeshes.delete(id);
        }
      }
    }

    if (Array.isArray(pedestrians)) {
      const seenPeds = new Set();
      for (let i = 0; i < pedestrians.length; i++) {
        const p = pedestrians[i];
        seenPeds.add(p.id);
        let handle = pedMeshes.get(p.id);
        if (!handle) {
          handle = createPedestrianMesh(p);
          pedMeshes.set(p.id, handle);
          scene.add(handle.group);
        }
        handle.update(p);
      }

      for (const [id, handle] of pedMeshes.entries()) {
        if (!seenPeds.has(id)) {
          scene.remove(handle.group);
          handle.dispose?.();
          pedMeshes.delete(id);
        }
      }
    }
  }

  function render(simState) {
    if (simState) {
      syncState(simState);
    }
    playerInterior.renderMirrors(scene, playerCarGroup);
    renderer.render(scene, driverCamera);
  }

  function dispose() {
    window.removeEventListener('resize', updateSize);
    document.removeEventListener('mousemove', onMouseMove);
    canvas.removeEventListener('mousedown', onMouseDown);
    canvas.removeEventListener('contextmenu', onContextMenu);
    exitPointerLock();

    if (worldHandle) {
      scene.remove(worldHandle.group);
      worldHandle.dispose?.();
      worldHandle = null;
    }
    clearAiMeshes();
    clearPedMeshes();
    playerInterior.dispose();
    renderer.dispose();
  }

  return {
    loadScenario,
    syncState,
    render,
    resetLook,
    setLookAngles,
    getLookAngles,
    isPointerLocked,
    requestPointerLock,
    exitPointerLock,
    dispose,
  };
}
