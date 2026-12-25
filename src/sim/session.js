/**
 * Unified simulation session controller coordinating scenario state,
 * AI traffic engine, AI pedestrian engine, player vehicle physics,
 * OBB collision & clearance, rule tracking, and deterministic replay.
 * Pure ES module (zero Three.js imports).
 */

import {
  MPS_TO_MPH,
  angleDiff,
  checkObbCollision,
  getObbCorners,
  pointInBox,
} from './math.js';
import { getScenario } from './scenarios.js';
import { createPedestrianEngine } from './pedestrianEngine.js';
import { DENSITY_PRESETS, createTrafficEngine } from './trafficEngine.js';
import { createTrafficLightController } from './trafficLights.js';
import {
  PLAYER_CAR_SPECS,
  createPlayerState,
  stepPlayerVehicle,
  togglePlayerSignal,
} from './vehiclePhysics.js';

/**
 * Shortest distance from point (px, pz) to segment (ax, az)-(bx, bz).
 */
function pointToSegDist(px, pz, ax, az, bx, bz) {
  const dx = bx - ax;
  const dz = bz - az;
  const lenSq = dx * dx + dz * dz;
  if (lenSq < 1e-12) return Math.hypot(px - ax, pz - az);
  let t = ((px - ax) * dx + (pz - az) * dz) / lenSq;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  return Math.hypot(px - (ax + t * dx), pz - (az + t * dz));
}

/**
 * Exact 2D OBB-to-OBB edge clearance in meters (0 if overlapping).
 */
function obbClearanceMeters(a, b) {
  if (checkObbCollision(a, b, 0)) return 0;
  const ca = getObbCorners(a.x, a.z, a.yaw, a.length, a.width);
  const cb = getObbCorners(b.x, b.z, b.yaw, b.length, b.width);
  let minD = Infinity;
  for (let i = 0; i < 4; i++) {
    const p = ca[i];
    for (let j = 0; j < 4; j++) {
      const q0 = cb[j];
      const q1 = cb[(j + 1) % 4];
      const d = pointToSegDist(p.x, p.z, q0.x, q0.z, q1.x, q1.z);
      if (d < minD) minD = d;
    }
  }
  for (let i = 0; i < 4; i++) {
    const p = cb[i];
    for (let j = 0; j < 4; j++) {
      const q0 = ca[j];
      const q1 = ca[(j + 1) % 4];
      const d = pointToSegDist(p.x, p.z, q0.x, q0.z, q1.x, q1.z);
      if (d < minD) minD = d;
    }
  }
  return minD;
}

/**
 * Derive a fresh deterministic seed from the current seed.
 */
function nextDeterministicSeed(seed) {
  const s = (Math.imul(seed >>> 0, 1664525) + 1013904223) >>> 0;
  return s === 0 ? 1 : s;
}

/**
 * Create a simulation session controller.
 * @param {{ scenarioId?: string, density?: 'light'|'medium'|'dense', seed?: number }} [options]
 */
export function createSession(options = {}) {
  let scenarioId = options.scenarioId ?? 'right-on-red';
  let density = DENSITY_PRESETS[options.density] ? options.density : 'dense';

  let scenario = getScenario(scenarioId);
  let seed = (options.seed ?? scenario.defaultSeed ?? 1) >>> 0;

  let lightController;
  let trafficEngine;
  let pedestrianEngine;
  let player;
  let ruleTracker;
  let simTime = 0;
  let status = 'running';
  let minClearance = Infinity;
  let vehicles = [];
  let pedestrians = [];
  let lightStates = {};
  let result = null;

  function init() {
    scenario = getScenario(scenarioId);
    const timeOffset = scenario.trafficLights?.getInitialOffset?.(seed) ?? 0;
    lightController = createTrafficLightController(scenario.trafficLights, { timeOffset });
    lightStates = lightController.getStateAt(0);
    trafficEngine = createTrafficEngine(scenario, { seed, density, timeOffset });
    pedestrianEngine = createPedestrianEngine(scenario, {
      seed,
      density,
      timeOffset,
      initialLightStates: lightStates,
    });
    player = createPlayerState(scenario.playerSpawn);
    ruleTracker = scenario.createRuleTracker();
    simTime = 0;
    status = 'running';
    minClearance = Infinity;
    vehicles = trafficEngine.getVehicles();
    pedestrians = pedestrianEngine.getPedestrians();
    result = null;
  }

  init();

  function buildResult(outcome, collisionTarget = null) {
    const checks = ruleTracker.finalize(outcome, collisionTarget);
    const passedAll = outcome === 'completed' && checks.every((c) => c.passed);
    return {
      status: outcome,
      collisionTarget,
      simTime,
      minClearance: Number.isFinite(minClearance) ? minClearance : null,
      checks,
      passedAll,
    };
  }

  function step(input = {}, dt = 1 / 60) {
    if (status !== 'running' || dt <= 0) {
      return getState();
    }

    simTime += dt;
    lightStates = lightController.getStateAt(simTime);
    pedestrianEngine.step(dt, lightStates, vehicles);
    pedestrians = pedestrianEngine.getPedestrians();

    trafficEngine.step(dt, pedestrians);
    stepPlayerVehicle(player, input, dt);

    vehicles = trafficEngine.getVehicles();

    const playerBox = {
      x: player.x,
      z: player.z,
      yaw: player.yaw,
      length: PLAYER_CAR_SPECS.length,
      width: PLAYER_CAR_SPECS.width,
    };

    let collisionTarget = null;
    for (let i = 0; i < vehicles.length; i++) {
      const v = vehicles[i];
      if (checkObbCollision(playerBox, v, 0)) {
        collisionTarget = 'vehicle';
        minClearance = 0;
        break;
      }
      const d = Math.hypot(v.x - player.x, v.z - player.z);
      if (d < 16.0) {
        const c = obbClearanceMeters(playerBox, v);
        if (c < minClearance) minClearance = c;
      }
    }

    if (!collisionTarget && pedestrians.length > 0) {
      for (let i = 0; i < pedestrians.length; i++) {
        const ped = pedestrians[i];
        if (checkObbCollision(playerBox, ped, 0)) {
          collisionTarget = 'pedestrian';
          minClearance = 0;
          break;
        }
        const d = Math.hypot(ped.x - player.x, ped.z - player.z);
        if (d < 12.0) {
          const c = obbClearanceMeters(playerBox, ped);
          if (c < minClearance) minClearance = c;
        }
      }
    }

    ruleTracker.update(player, lightStates, dt, vehicles, pedestrians);

    if (collisionTarget) {
      status = 'collided';
      result = buildResult('collided', collisionTarget);
    } else if (
      pointInBox(player.x, player.z, scenario.targetZone) &&
      Math.abs(angleDiff(scenario.targetZone.yaw, player.yaw)) <= scenario.targetZone.headingTolerance
    ) {
      status = 'completed';
      result = buildResult('completed');
    }

    return getState();
  }

  function toggleSignal(side) {
    if (status === 'running') {
      togglePlayerSignal(player, side);
    }
    return getState();
  }

  function replaySame() {
    init();
    return getState();
  }

  function replayNew() {
    seed = nextDeterministicSeed(seed);
    init();
    return getState();
  }

  function setScenario(id) {
    scenarioId = id;
    const nextScenario = getScenario(id);
    seed = nextScenario.defaultSeed >>> 0;
    init();
    return getState();
  }

  function setDensity(d) {
    if (!DENSITY_PRESETS[d]) {
      throw new Error(`Unknown density preset: ${d}`);
    }
    density = d;
    init();
    return getState();
  }

  function getState() {
    return {
      scenarioId,
      scenario,
      density,
      seed,
      simTime,
      status,
      player: {
        ...player,
        wheelAngles: { ...player.wheelAngles },
        length: PLAYER_CAR_SPECS.length,
        width: PLAYER_CAR_SPECS.width,
        speedMph: Math.abs(player.speed) * MPS_TO_MPH,
      },
      vehicles,
      pedestrians,
      lightStates,
      minClearance: Number.isFinite(minClearance) ? minClearance : null,
      liveHints: ruleTracker.getLiveHints(),
      result,
    };
  }

  return {
    step,
    toggleSignal,
    replaySame,
    replayNew,
    setScenario,
    setDensity,
    getState,
  };
}
