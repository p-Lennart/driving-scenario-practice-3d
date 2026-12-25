/**
 * Deterministic pedestrian simulation engine.
 * - Spawns simplistic AI pedestrians at random intervals scaled by density
 * - Strictly complies with corner pedestrian signals ('walk' vs 'flashing-dont-walk'/'dont-walk')
 * - Pre-warms deterministically using createRng(seed ^ 0x9e3779b9)
 * - Strictly ignores player position/state
 * Pure ES module (zero Three.js imports).
 */

import { clamp, createRng, distance2D, yawFromDir } from './math.js';
import { createTrafficLightController } from './trafficLights.js';

export const PEDESTRIAN_DENSITY_PRESETS = {
  light: {
    id: 'light',
    spawnIntervalRange: [7.0, 12.5],
    maxPedestrians: 5,
  },
  medium: {
    id: 'medium',
    spawnIntervalRange: [3.5, 6.5],
    maxPedestrians: 10,
  },
  dense: {
    id: 'dense',
    spawnIntervalRange: [1.6, 3.4],
    maxPedestrians: 18,
  },
};

const SHIRT_COLORS = [
  '#2563eb',
  '#dc2626',
  '#d97706',
  '#0d9488',
  '#e2e8f0',
  '#7c3aed',
  '#16a34a',
  '#e11d48',
];

const PANTS_COLORS = ['#1e293b', '#334155', '#3f3f46', '#292524'];

/**
 * Create a deterministic AI pedestrian engine for a scenario.
 * @param {ReturnType<import('./scenarios.js').getScenario>} scenario
 * @param {{ seed?: number, density?: 'light'|'medium'|'dense', timeOffset?: number, initialLightStates?: Record<string, string> }} [options]
 */
export function createPedestrianEngine(scenario, options = {}) {
  const crossings = scenario.pedestrianCrossings ?? [];
  if (crossings.length === 0) {
    return {
      step() {},
      getPedestrians() {
        return [];
      },
    };
  }

  const densityKey = PEDESTRIAN_DENSITY_PRESETS[options.density] ? options.density : 'dense';
  const preset = PEDESTRIAN_DENSITY_PRESETS[densityKey];
  const seed = ((options.seed ?? scenario.defaultSeed ?? 1) ^ 0x9e3779b9) >>> 0;
  const rng = createRng(seed);

  const lightController = createTrafficLightController(scenario.trafficLights, {
    timeOffset: options.timeOffset ?? 0,
  });

  let nextPedId = 1;
  /** @type {Array<any>} */
  let pedestrians = [];

  function randomRange(min, max) {
    return min + rng() * (max - min);
  }

  let spawnCooldown = randomRange(0.25, preset.spawnIntervalRange[0] * 0.45);

  function trySpawnPedestrian() {
    if (pedestrians.length >= preset.maxPedestrians) return false;

    // Pick a random crossing
    const crossing = crossings[Math.floor(rng() * crossings.length)];

    // Compute unit vector along crossing (start -> end) and perpendicular lateral axis
    const cdx = crossing.end.x - crossing.start.x;
    const cdz = crossing.end.z - crossing.start.z;
    const cLen = Math.hypot(cdx, cdz) || 1;
    const ux = cdx / cLen;
    const uz = cdz / cLen;
    const latX = -uz;
    const latZ = ux;

    const lateralMax = Math.min(0.55, (crossing.width || 1.8) * 0.31);
    const lateralOffset = (rng() * 2 - 1) * lateralMax;

    const sx = crossing.approachStart.x + latX * lateralOffset;
    const sz = crossing.approachStart.z + latZ * lateralOffset;

    for (let i = 0; i < pedestrians.length; i++) {
      if (distance2D(sx, sz, pedestrians[i].x, pedestrians[i].z) < 1.0) {
        return false;
      }
    }

    const startPt = {
      x: crossing.start.x + latX * lateralOffset,
      z: crossing.start.z + latZ * lateralOffset,
    };
    const endPt = {
      x: crossing.end.x + latX * lateralOffset,
      z: crossing.end.z + latZ * lateralOffset,
    };
    const exitPt = {
      x: crossing.exitEnd.x + latX * lateralOffset,
      z: crossing.exitEnd.z + latZ * lateralOffset,
    };

    const baseSpeed = randomRange(1.45, 1.75);
    const shirtColor = SHIRT_COLORS[Math.floor(rng() * SHIRT_COLORS.length)];
    const pantsColor = PANTS_COLORS[Math.floor(rng() * PANTS_COLORS.length)];

    const yaw = yawFromDir(startPt.x - sx, startPt.z - sz);

    pedestrians.push({
      id: nextPedId++,
      x: sx,
      z: sz,
      yaw,
      speed: baseSpeed,
      baseSpeed,
      state: 'approaching',
      walkPhase: rng() * Math.PI * 2,
      shirtColor,
      pantsColor,
      crossingId: crossing.id,
      pedGroup: crossing.pedGroup,
      startPt,
      endPt,
      exitPt,
      crossUx: ux,
      crossUz: uz,
      crossYaw: yawFromDir(ux, uz),
    });
    return true;
  }

  function stepInternal(dt, lightStates) {
    if (dt <= 0) return;

    spawnCooldown -= dt;
    if (spawnCooldown <= 0) {
      const spawned = trySpawnPedestrian();
      const [minInt, maxInt] = preset.spawnIntervalRange;
      spawnCooldown = spawned ? randomRange(minInt, maxInt) : 0.45;
    }

    const active = [];

    for (let i = 0; i < pedestrians.length; i++) {
      const p = pedestrians[i];
      const sig = lightStates?.[p.pedGroup] ?? 'dont-walk';

      if (p.state === 'approaching') {
        const dx = p.startPt.x - p.x;
        const dz = p.startPt.z - p.z;
        const dist = Math.hypot(dx, dz);

        if (dist < 0.25) {
          // Snap back behind grass curb waiting slot, staggering further back if another waiting ped is close
          let waitX = p.startPt.x - p.crossUx * 0.6;
          let waitZ = p.startPt.z - p.crossUz * 0.6;
          for (let j = 0; j < pedestrians.length; j++) {
            const other = pedestrians[j];
            if (other.id !== p.id && other.state === 'waiting' && distance2D(waitX, waitZ, other.x, other.z) < 0.85) {
              waitX -= p.crossUx * 0.75;
              waitZ -= p.crossUz * 0.75;
            }
          }
          p.x = waitX;
          p.z = waitZ;
          p.yaw = p.crossYaw;
          p.speed = 0;
          p.state = 'waiting';
        } else {
          const stepDist = Math.min(dist, p.baseSpeed * dt);
          p.x += (dx / dist) * stepDist;
          p.z += (dz / dist) * stepDist;
          p.yaw = yawFromDir(dx, dz);
          p.speed = p.baseSpeed;
        }
      } else if (p.state === 'waiting') {
        p.yaw = p.crossYaw;
        p.speed = 0;
        // STRICT COMPLIANCE: only enter crosswalk on solid 'walk'
        if (sig === 'walk') {
          p.state = 'crossing';
          p.speed = p.baseSpeed;
        }
      } else if (p.state === 'crossing') {
        const dx = p.endPt.x - p.x;
        const dz = p.endPt.z - p.z;
        const dist = Math.hypot(dx, dz);

        // Hurry slightly if signal turned flashing-dont-walk or dont-walk mid-crosswalk; never freeze mid-street
        const crossSpeed = sig === 'walk' ? p.baseSpeed : Math.max(p.baseSpeed, 2.15);
        if (dist < 0.25) {
          p.x = p.endPt.x;
          p.z = p.endPt.z;
          p.state = 'exiting';
          p.speed = p.baseSpeed;
          p.yaw = yawFromDir(p.exitPt.x - p.x, p.exitPt.z - p.z);
        } else {
          const stepDist = Math.min(dist, crossSpeed * dt);
          p.x += (dx / dist) * stepDist;
          p.z += (dz / dist) * stepDist;
          p.yaw = yawFromDir(dx, dz);
          p.speed = crossSpeed;
        }
      } else if (p.state === 'exiting') {
        const dx = p.exitPt.x - p.x;
        const dz = p.exitPt.z - p.z;
        const dist = Math.hypot(dx, dz);
        if (dist < 0.25) {
          continue; // Despawn
        }
        const stepDist = Math.min(dist, p.baseSpeed * dt);
        p.x += (dx / dist) * stepDist;
        p.z += (dz / dist) * stepDist;
        p.yaw = yawFromDir(dx, dz);
        p.speed = p.baseSpeed;
      }

      if (p.speed > 0.05) {
        p.walkPhase += p.speed * dt * 5.2;
      }
      active.push(p);
    }

    pedestrians = active;
  }

  // Deterministic pre-warm so corners/crosswalks feel alive at t = 0
  const prewarmSeconds = scenario.prewarmSeconds ?? 14;
  if (prewarmSeconds > 0) {
    const prewarmDt = 0.1;
    const steps = Math.round(prewarmSeconds / prewarmDt);
    const initialLights = options.initialLightStates ?? lightController.getStateAt(0);
    for (let s = 0; s < steps; s++) {
      stepInternal(prewarmDt, initialLights);
    }
  }

  function step(dt, lightStates) {
    stepInternal(dt, lightStates);
  }

  function getPedestrians() {
    return pedestrians.map((p) => ({
      id: p.id,
      x: clamp(p.x, -500, 500),
      z: clamp(p.z, -500, 500),
      yaw: p.yaw,
      speed: p.speed,
      state: p.state,
      walkPhase: p.walkPhase,
      length: 0.68,
      width: 0.68,
      radius: 0.34,
      shirtColor: p.shirtColor,
      pantsColor: p.pantsColor,
      crossingId: p.crossingId,
      pedGroup: p.pedGroup,
    }));
  }

  return {
    step,
    getPedestrians,
    getDensity: () => densityKey,
    getSeed: () => seed,
  };
}
