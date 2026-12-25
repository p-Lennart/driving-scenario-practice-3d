/**
 * Deterministic IDM + conflict-aware AI traffic engine.
 * - Pre-warms deterministically using createRng(seed)
 * - Co-linear cross-route IDM car-following + local crossing/merge yielding
 * - Obeys traffic lights and roundabout yield lines
 * - Zero AI-AI OBB collisions across all presets and densities
 * - Strictly ignores player position/state
 * Pure ES module (zero Three.js imports).
 */

import {
  angleDiff,
  checkObbCollision,
  clamp,
  computeAckermannAngles,
  createRng,
  distance2D,
  forwardFromYaw,
} from './math.js';
import { createPath } from './path.js';
import { createTrafficLightController } from './trafficLights.js';

export const DENSITY_PRESETS = {
  light: {
    id: 'light',
    label: 'Light',
    spawnRateScale: 0.5,
    maxVehicles: 16,
    minTimeGap: 2.3,
    platoonDuration: [5.0, 7.5],
    gapDuration: [4.8, 6.5],
  },
  medium: {
    id: 'medium',
    label: 'Medium',
    spawnRateScale: 0.85,
    maxVehicles: 26,
    minTimeGap: 1.7,
    platoonDuration: [6.5, 9.5],
    gapDuration: [4.4, 5.8],
  },
  dense: {
    id: 'dense',
    label: 'Dense',
    spawnRateScale: 1.25,
    maxVehicles: 38,
    minTimeGap: 1.32,
    platoonDuration: [7.5, 11.0],
    gapDuration: [4.2, 5.4],
  },
};

export const AI_CAR_ARCHETYPES = {
  sedan: {
    id: 'sedan',
    length: 4.55,
    width: 1.88,
    height: 1.46,
    wheelbase: 2.74,
    trackWidth: 1.56,
    wheelRadius: 0.34,
  },
  hatchback: {
    id: 'hatchback',
    length: 4.1,
    width: 1.82,
    height: 1.48,
    wheelbase: 2.58,
    trackWidth: 1.52,
    wheelRadius: 0.32,
  },
  suv: {
    id: 'suv',
    length: 4.82,
    width: 1.98,
    height: 1.74,
    wheelbase: 2.88,
    trackWidth: 1.64,
    wheelRadius: 0.38,
  },
};

const ARCHETYPE_KEYS = Object.keys(AI_CAR_ARCHETYPES);

const CAR_COLORS = [
  '#c9ced6', // silver
  '#e7eaee', // pearl white
  '#3e5368', // steel blue
  '#30363d', // charcoal
  '#7d3238', // burgundy
  '#4e6357', // sage green
  '#a69882', // metallic sand
  '#2c3f59', // navy
];

const SIGNAL_FLASH_HZ = 1.6;
const SIGNAL_PERIOD = 1 / SIGNAL_FLASH_HZ;

/**
 * Intelligent Driver Model (IDM) longitudinal acceleration.
 */
function idmAccel(speed, desiredSpeed, gap, leadSpeed, params) {
  const { aMax, bComf, s0, headway } = params;
  const v0 = Math.max(1.0, desiredSpeed);
  const v = Math.max(0, speed);
  const freeTerm = 1 - Math.pow(v / v0, 4);

  if (gap === Infinity) {
    return aMax * freeTerm;
  }

  const dv = v - Math.max(0, leadSpeed);
  const sStar = s0 + Math.max(0, v * headway + (v * dv) / (2 * Math.sqrt(aMax * bComf)));
  const effGap = Math.max(0.25, gap);
  const intTerm = (sStar / effGap) * (sStar / effGap);
  return clamp(aMax * (freeTerm - intTerm), -8.5, aMax);
}

/**
 * Precompute only true crossing / merge-entry conflict points between distinct routes
 * (excluding co-linear shared-lane corridors, which are handled dynamically by forward IDM car-following).
 */
function buildRouteConflicts(compiledRoutes) {
  const sampleStep = 1.5;
  const conflictThreshold = 3.2;

  const samples = compiledRoutes.map((r) => {
    const pts = [];
    for (let s = 0; s <= r.path.length; s += sampleStep) {
      pts.push(r.path.sample(s));
    }
    return pts;
  });

  for (let i = 0; i < compiledRoutes.length; i++) {
    compiledRoutes[i].conflictsWith = [];
    for (let j = 0; j < compiledRoutes.length; j++) {
      if (i === j) continue;
      const ptsA = samples[i];
      const ptsB = samples[j];

      let inZone = false;
      let aStart = 0;
      let aEnd = 0;
      let bMin = Infinity;
      let bMax = -Infinity;
      let maxHeadingDiff = 0;
      let minHeadingDiff = Infinity;

      for (let ia = 0; ia < ptsA.length; ia++) {
        const pa = ptsA[ia];
        let hitB = false;
        for (let ib = 0; ib < ptsB.length; ib++) {
          const pb = ptsB[ib];
          if (distance2D(pa.x, pa.z, pb.x, pb.z) < conflictThreshold) {
            const hd = Math.abs(angleDiff(pa.yaw, pb.yaw));
            if (hd > maxHeadingDiff) maxHeadingDiff = hd;
            if (hd < minHeadingDiff) minHeadingDiff = hd;
            hitB = true;
            if (pb.s < bMin) bMin = pb.s;
            if (pb.s > bMax) bMax = pb.s;
          }
        }
        if (hitB) {
          if (!inZone) {
            inZone = true;
            aStart = pa.s;
          }
          aEnd = pa.s;
        } else if (inZone) {
          // Only record as a crossing conflict if headings stay divergent (> 0.25 rad)
          // and zone is localized (< 22 m); tangential merges and shared corridors use 4c + forward IDM.
          if (minHeadingDiff > 0.25 && maxHeadingDiff > 0.25 && aEnd - aStart < 22.0) {
            compiledRoutes[i].conflictsWith.push({
              otherRouteIdx: j,
              aStart,
              aEnd,
              bStart: bMin,
              bEnd: bMax,
            });
          }
          inZone = false;
          bMin = Infinity;
          bMax = -Infinity;
          maxHeadingDiff = 0;
          minHeadingDiff = Infinity;
        }
      }
      if (inZone && minHeadingDiff > 0.25 && maxHeadingDiff > 0.25 && aEnd - aStart < 22.0) {
        compiledRoutes[i].conflictsWith.push({
          otherRouteIdx: j,
          aStart,
          aEnd,
          bStart: bMin,
          bEnd: bMax,
        });
      }
    }
  }
}

/**
 * Create a deterministic AI traffic engine for a scenario.
 * @param {ReturnType<import('./scenarios.js').getScenario>} scenario
 * @param {{ seed?: number, density?: 'light'|'medium'|'dense' }} [options]
 */
export function createTrafficEngine(scenario, options = {}) {
  const densityKey = DENSITY_PRESETS[options.density] ? options.density : 'dense';
  const preset = DENSITY_PRESETS[densityKey];
  const seed = (options.seed ?? scenario.defaultSeed ?? 1) >>> 0;
  const rng = createRng(seed);

  const timeOffset = options.timeOffset ?? scenario.trafficLights?.getInitialOffset?.(seed) ?? 0;

  const lightController = createTrafficLightController(
    scenario.trafficLights ?? { cycleLength: 60, phases: [{ duration: 60, groups: {} }], fixtures: [] },
    { timeOffset }
  );

  // Compile routes
  const compiledRoutes = (scenario.aiRoutes ?? []).map((r, idx) => ({
    ...r,
    idx,
    path: createPath(r.points, { spacing: 0.5, curvatureWindowMeters: 3.5 }),
    priority: r.priority ?? 5,
    signalWindows: r.signalWindows ?? [],
    yieldRules: r.yieldRules ?? [],
    nextSpawnCooldown: rng() * 1.1,
  }));

  buildRouteConflicts(compiledRoutes);

  // Coordinated platoon gap groups
  const gapGroups = new Map();
  for (let i = 0; i < compiledRoutes.length; i++) {
    const gg = compiledRoutes[i].gapGroup;
    if (gg && !gapGroups.has(gg)) {
      const dur = preset.platoonDuration[0] + rng() * (preset.platoonDuration[1] - preset.platoonDuration[0]);
      gapGroups.set(gg, {
        inGap: false,
        timer: dur * (0.3 + 0.7 * rng()),
      });
    }
  }

  let simTime = 0;
  let nextVehicleId = 1;
  /** @type {Array<any>} */
  let vehicles = [];

  const idmParams = {
    aMax: 2.8,
    bComf: 3.6,
    s0: 2.7,
    headway: densityKey === 'dense' ? 1.2 : densityKey === 'medium' ? 1.4 : 1.65,
  };

  function updateVehiclePoseFields(v) {
    const sample = compiledRoutes[v.routeIdx].path.sample(v.s);
    v.x = sample.x;
    v.z = sample.z;
    v.yaw = sample.yaw;
    v.curvature = sample.curvature;
    v.wheelAngles = computeAckermannAngles(
      sample.curvature,
      v.dims.wheelbase,
      v.dims.trackWidth,
      0.65
    );

    let sig = 'none';
    const windows = compiledRoutes[v.routeIdx].signalWindows;
    for (let i = 0; i < windows.length; i++) {
      if (v.s >= windows[i].startS && v.s <= windows[i].endS) {
        sig = windows[i].side;
        break;
      }
    }
    v.signal = sig;
    if (sig !== 'none') {
      const phase = (simTime + v.signalPhaseOffset) % SIGNAL_PERIOD;
      v.signalOn = phase < SIGNAL_PERIOD * 0.5;
    } else {
      v.signalOn = false;
    }
  }

  function trySpawnOnRoute(route) {
    if (vehicles.length >= preset.maxVehicles) return false;
    if (route.gapGroup) {
      const groupState = gapGroups.get(route.gapGroup);
      if (groupState && groupState.inGap) return false;
    }

    const archKey = ARCHETYPE_KEYS[Math.floor(rng() * ARCHETYPE_KEYS.length)];
    const dims = AI_CAR_ARCHETYPES[archKey];
    const color = CAR_COLORS[Math.floor(rng() * CAR_COLORS.length)];
    const spawnS = 2.0;
    const pose = route.path.sample(spawnS);
    const spawnBox = {
      x: pose.x,
      z: pose.z,
      yaw: pose.yaw,
      length: dims.length,
      width: dims.width,
    };

    const minSameRouteS = dims.length + 10.0;
    for (let i = 0; i < vehicles.length; i++) {
      const other = vehicles[i];
      if (other.routeIdx === route.idx && other.s - spawnS < minSameRouteS) {
        return false;
      }
      if (checkObbCollision(spawnBox, other, 4.5)) {
        return false;
      }
    }

    const speedFactor = 0.94 + rng() * 0.12;
    const desiredSpeed = route.speedLimitMps * speedFactor;

    const v = {
      id: nextVehicleId++,
      archetype: archKey,
      color,
      dims,
      length: dims.length,
      width: dims.width,
      height: dims.height,
      wheelbase: dims.wheelbase,
      trackWidth: dims.trackWidth,
      wheelRadius: dims.wheelRadius,
      routeIdx: route.idx,
      routeId: route.id,
      s: spawnS,
      speed: desiredSpeed * 0.85,
      desiredSpeed,
      accel: 0,
      x: pose.x,
      z: pose.z,
      yaw: pose.yaw,
      curvature: pose.curvature,
      wheelAngles: { left: 0, right: 0, center: 0 },
      wheelRoll: rng() * Math.PI * 2,
      signal: 'none',
      signalOn: false,
      signalPhaseOffset: rng() * SIGNAL_PERIOD,
      braking: false,
    };
    updateVehiclePoseFields(v);
    vehicles.push(v);
    return true;
  }

  function stepInternal(dt, lightStatesOverride = null, pedestrians = []) {
    if (dt <= 0) return;
    simTime += dt;

    const lightStates = lightStatesOverride ?? lightController.getStateAt(simTime);

    // 1. Update coordinated platoon gap groups
    for (const groupState of gapGroups.values()) {
      groupState.timer -= dt;
      if (groupState.timer <= 0) {
        groupState.inGap = !groupState.inGap;
        const range = groupState.inGap ? preset.gapDuration : preset.platoonDuration;
        groupState.timer = range[0] + rng() * (range[1] - range[0]);
      }
    }

    // 2. Spawn new vehicles deterministically
    for (let i = 0; i < compiledRoutes.length; i++) {
      const route = compiledRoutes[i];
      route.nextSpawnCooldown -= dt;
      if (route.nextSpawnCooldown <= 0) {
        const spawned = trySpawnOnRoute(route);
        const baseInterval = preset.minTimeGap / Math.max(0.25, route.spawnWeight * 0.45 * preset.spawnRateScale);
        const clampedInterval = clamp(baseInterval, preset.minTimeGap, 9.0);
        route.nextSpawnCooldown = spawned
          ? clampedInterval * (0.75 + rng() * 0.55)
          : 0.45 + rng() * 0.35;
      }
    }

    // 3. Sort vehicles front-to-back & by route priority
    vehicles.sort((a, b) => {
      const pa = compiledRoutes[a.routeIdx].priority;
      const pb = compiledRoutes[b.routeIdx].priority;
      if (pa !== pb) return pb - pa;
      if (a.routeIdx !== b.routeIdx) return a.routeIdx - b.routeIdx;
      return b.s - a.s;
    });

    const byRoute = new Array(compiledRoutes.length);
    for (let i = 0; i < compiledRoutes.length; i++) byRoute[i] = [];
    for (let i = 0; i < vehicles.length; i++) {
      byRoute[vehicles[i].routeIdx].push(vehicles[i]);
    }

    // 4. Compute IDM acceleration & step each vehicle with hard OBB safety guard
    for (let i = 0; i < vehicles.length; i++) {
      const v = vehicles[i];
      const route = compiledRoutes[v.routeIdx];
      let minAccel = idmAccel(v.speed, v.desiredSpeed, Infinity, v.desiredSpeed, idmParams);
      let stopReasonAhead = false;

      // 4a. Same-route lead vehicle AND co-linear cross-route vehicles ahead on shared corridor
      const lookAheadMax = Math.max(36.0, v.speed * 2.6 + 10.0);
      for (let j = 0; j < vehicles.length; j++) {
        if (i === j) continue;
        const other = vehicles[j];
        if (other.routeIdx === v.routeIdx) {
          if (other.s > v.s && other.s - v.s < lookAheadMax + 15.0) {
            const gap = other.s - other.length * 0.5 - (v.s + v.length * 0.5);
            const aLead = idmAccel(v.speed, v.desiredSpeed, gap, other.speed, idmParams);
            if (aLead < minAccel) {
              minAccel = aLead;
              if (other.speed < 1.5 && gap < 18) stopReasonAhead = true;
            }
          }
        } else {
          // Quick distance check before projecting onto route
          const d = distance2D(v.x, v.z, other.x, other.z);
          if (d < lookAheadMax) {
            const nearest = route.path.findNearestS(other.x, other.z);
            const headingDiff = Math.abs(angleDiff(nearest.yaw, other.yaw));
            if (nearest.s > v.s + 0.5 && nearest.dist < 2.25 && headingDiff < 0.75) {
              const gap = nearest.s - other.length * 0.5 - (v.s + v.length * 0.5);
              const aShared = idmAccel(v.speed, v.desiredSpeed, gap, other.speed, idmParams);
              if (aShared < minAccel) {
                minAccel = aShared;
                if (other.speed < 1.5 && gap < 18) stopReasonAhead = true;
              }
            }
          }
        }
      }

      // 4b. Traffic lights
      let mustHoldBeforeStopBar = false;
      if (route.lightGroup && route.stopLineS != null) {
        const light = lightStates[route.lightGroup] ?? 'green';
        const frontS = v.s + v.length * 0.5;
        const distToBar = route.stopLineS - frontS;
        if (light === 'red' || light === 'yellow') {
          const canStopYellow =
            light === 'red' ||
            (distToBar >= 0.25 && (v.speed * v.speed) / (2 * 5.2) <= distToBar);
          if (distToBar >= -0.05 && canStopYellow) {
            mustHoldBeforeStopBar = light === 'red';
            const stopGap = Math.max(0.05, distToBar - 0.55);
            const aLight = idmAccel(v.speed, v.desiredSpeed, stopGap, 0, idmParams);
            if (aLight < minAccel) {
              minAccel = aLight;
              stopReasonAhead = true;
            }
          }
        }
      }

      // 4c. Roundabout yield rules (only while approaching yield line)
      let mustHoldBeforeYieldLine = false;
      let yieldLineMaxS = Infinity;
      for (let y = 0; y < route.yieldRules.length; y++) {
        const yr = route.yieldRules[y];
        const frontS = v.s + v.length * 0.5;
        const distToYield = yr.yieldAtS - frontS;
        if (distToYield >= -0.05 && distToYield < 34.0) {
          const entryPt = route.path.sample(yr.yieldAtS + 6.5);
          const entryAngle = Math.atan2(entryPt.z, entryPt.x);
          const vArrive = Math.max(0, distToYield) / Math.max(3.5, v.speed);
          let threat = false;
          for (let j = 0; j < vehicles.length; j++) {
            const other = vehicles[j];
            if (other.id === v.id) continue;
            if (!yr.checkRoutes.includes(other.routeId)) continue;
            const otherRoute = compiledRoutes[other.routeIdx];
            const otherYieldAtS = otherRoute.yieldRules[0]?.yieldAtS;
            if (otherYieldAtS != null && other.s + other.length * 0.5 <= otherYieldAtS + 0.6) {
              continue;
            }
            const rOther = Math.hypot(other.x, other.z);
            if (rOther > yr.circleRadiusMax) continue;

            // CCW decreases atan2(z, x), so an upstream CCW vehicle has positive ccwDelta
            const otherAngle = Math.atan2(other.z, other.x);
            let ccwDelta = (otherAngle - entryAngle) % (Math.PI * 2);
            if (ccwDelta < 0) ccwDelta += Math.PI * 2;

            if (
              distToYield < 16.0 &&
              (ccwDelta > Math.PI * 2 - 0.35 || ccwDelta < 0.55) &&
              distance2D(other.x, other.z, entryPt.x, entryPt.z) < 11.5
            ) {
              threat = true;
              break;
            }
            if (ccwDelta > 0 && ccwDelta < Math.PI * 1.15) {
              const arcDist = ccwDelta * rOther;
              const otherSpd = Math.max(other.speed, other.desiredSpeed * 0.85);
              const eta = arcDist / otherSpd;
              const requiredGap = yr.minTimeToYield - clamp(v.speed / 10.0, 0, 1) * 0.9;
              if (eta >= vArrive - 1.1 && eta <= vArrive + requiredGap) {
                threat = true;
                break;
              }
            }
          }
          if (threat) {
            mustHoldBeforeYieldLine = true;
            yieldLineMaxS = Math.min(yieldLineMaxS, yr.yieldAtS - v.length * 0.5 - 0.25);
            const yGap = Math.max(0.05, distToYield - 0.55);
            const aYield = idmAccel(v.speed, v.desiredSpeed, yGap, 0, idmParams);
            if (aYield < minAccel) {
              minAccel = aYield;
              stopReasonAhead = true;
            }
          }
        }
      }

      // 4d. Local crossing/merge-entry conflict zones
      const vYieldAtS = route.yieldRules[0]?.yieldAtS ?? null;
      const vInRoundabout = vYieldAtS != null && v.s + v.length * 0.5 > vYieldAtS + 0.6;
      for (let c = 0; c < route.conflictsWith.length; c++) {
        const cz = route.conflictsWith[c];
        const frontS = v.s + v.length * 0.5;
        const distToConflict = cz.aStart - frontS;
        if (distToConflict > -0.5 && distToConflict < 24.0) {
          const otherRoute = compiledRoutes[cz.otherRouteIdx];
          const otherYieldAtS = otherRoute.yieldRules[0]?.yieldAtS ?? null;
          const otherIsEnteringHere = otherYieldAtS != null && cz.bStart - otherYieldAtS <= 10.0;
          const others = byRoute[cz.otherRouteIdx];
          let yieldConflict = false;
          for (let k = 0; k < others.length; k++) {
            const other = others[k];
            const otherFront = other.s + other.length * 0.5;
            const otherRear = other.s - other.length * 0.5;
            if (otherYieldAtS != null && otherFront <= otherYieldAtS + 0.6) {
              continue;
            }
            const inConflict =
              vInRoundabout && otherIsEnteringHere
                ? otherFront >= cz.bStart + 0.5 && otherRear <= cz.bEnd + 1.5
                : otherFront >= cz.bStart - 3.0 && otherRear <= cz.bEnd + 2.0;
            if (inConflict) {
              yieldConflict = true;
              break;
            }
            const otherStoppedAtRed =
              otherRoute.lightGroup &&
              (lightStates[otherRoute.lightGroup] ?? 'green') === 'red' &&
              otherRoute.stopLineS != null &&
              otherFront <= otherRoute.stopLineS + 0.5;
            if (otherStoppedAtRed) continue;
            const otherDist = cz.bStart - otherFront;
            if (otherDist > 0 && otherDist < 20.0) {
              if (vInRoundabout && otherIsEnteringHere) {
                continue;
              }
              if (
                vYieldAtS != null &&
                !vInRoundabout &&
                otherYieldAtS != null &&
                otherFront > otherYieldAtS + 0.6
              ) {
                yieldConflict = true;
                break;
              }
              const vEta = Math.max(0, distToConflict) / Math.max(3.0, v.speed);
              const oEta = otherDist / Math.max(3.0, other.speed);
              if (
                otherRoute.priority > route.priority ||
                (otherRoute.priority === route.priority &&
                  (oEta < vEta - 0.3 || (Math.abs(oEta - vEta) <= 0.3 && other.id < v.id)))
              ) {
                yieldConflict = true;
                break;
              }
            }
          }
          if (yieldConflict) {
            if (vYieldAtS != null && !vInRoundabout) {
              mustHoldBeforeYieldLine = true;
              yieldLineMaxS = Math.min(yieldLineMaxS, vYieldAtS - v.length * 0.5 - 0.35);
            }
            const cGap = Math.max(0.05, distToConflict - 3.0);
            const aConf = idmAccel(v.speed, v.desiredSpeed, cGap, 0, idmParams);
            if (aConf < minAccel) {
              minAccel = aConf;
              stopReasonAhead = true;
            }
          }
        }
      }

      // 4e. Smooth perpendicular-only crosswalk pedestrian yielding (never deadlocks or yields to parallel sidewalks)
      if (pedestrians && pedestrians.length > 0) {
        const frontS = v.s + v.length * 0.5;
        for (let pIdx = 0; pIdx < pedestrians.length; pIdx++) {
          const ped = pedestrians[pIdx];
          if (ped.state !== 'crossing') continue;
          const d = distance2D(v.x, v.z, ped.x, ped.z);
          if (d > 30.0) continue;
          const nearest = route.path.findNearestS(ped.x, ped.z);
          if (nearest.s <= frontS + 0.1 || nearest.s >= frontS + 28.0) continue;
          // Ignore pedestrians walking parallel to this vehicle's path
          if (Math.abs(Math.sin(angleDiff(nearest.yaw, ped.yaw))) <= 0.35) continue;

          const inLane = nearest.dist < v.width * 0.5 + 0.95;
          let approachingLane = false;
          if (!inLane && nearest.dist < v.width * 0.5 + 2.8) {
            const pedFwd = forwardFromYaw(ped.yaw);
            approachingLane =
              pedFwd.x * (nearest.x - ped.x) + pedFwd.z * (nearest.z - ped.z) > 0;
          }
          if (inLane || approachingLane) {
            const pedGap = Math.max(0.05, nearest.s - frontS - 2.4);
            const aPed = idmAccel(v.speed, v.desiredSpeed, pedGap, 0, idmParams);
            if (aPed < minAccel) {
              minAccel = aPed;
              stopReasonAhead = true;
            }
          }
        }
      }

      // Propose step
      let nextSpeed = clamp(v.speed + minAccel * dt, 0, v.desiredSpeed * 1.05);
      let nextS = v.s + 0.5 * (v.speed + nextSpeed) * dt;

      if (mustHoldBeforeStopBar) {
        const maxAllowedS = route.stopLineS - v.length * 0.5 - 0.25;
        if (nextS > maxAllowedS) {
          nextS = Math.max(v.s, maxAllowedS);
          if (nextS <= v.s + 1e-4) nextSpeed = 0;
        }
      }

      if (mustHoldBeforeYieldLine && v.s <= yieldLineMaxS + 0.05 && nextS > yieldLineMaxS) {
        nextS = yieldLineMaxS;
        if (nextS <= v.s + 1e-4) nextSpeed = 0;
      }

      // Hard OBB safety guard against ALL other AI vehicles
      const candPose = route.path.sample(nextS);
      const candBox = {
        x: candPose.x,
        z: candPose.z,
        yaw: candPose.yaw,
        length: v.dims.length,
        width: v.dims.width,
      };
      let blocked = false;
      for (let j = 0; j < vehicles.length; j++) {
        if (i === j) continue;
        if (checkObbCollision(candBox, vehicles[j], 0.35)) {
          blocked = true;
          break;
        }
      }

      if (blocked) {
        v.accel = -6.0;
        v.speed = 0;
        v.braking = true;
      } else {
        v.accel = (nextSpeed - v.speed) / dt;
        v.speed = nextSpeed;
        v.s = nextS;
        v.wheelRoll += (v.speed * dt) / v.dims.wheelRadius;
        v.braking = v.accel < -0.5 || (v.speed < 0.4 && stopReasonAhead);
        updateVehiclePoseFields(v);
      }
    }

    // 5. Despawn vehicles past end of route
    vehicles = vehicles.filter((v) => v.s < compiledRoutes[v.routeIdx].path.length - 1.5);
  }

  // Deterministic pre-warm using initial light state
  const prewarmSeconds = scenario.prewarmSeconds ?? 14;
  if (prewarmSeconds > 0) {
    const prewarmDt = 1 / 20;
    const steps = Math.round(prewarmSeconds / prewarmDt);
    const initialLightState = lightController.getStateAt(0);
    for (let s = 0; s < steps; s++) {
      stepInternal(prewarmDt, initialLightState);
    }
    simTime = 0;
  }

  function step(dt, pedestrians = []) {
    stepInternal(dt, null, pedestrians);
  }

  function getVehicles() {
    return vehicles.map((v) => ({
      id: v.id,
      archetype: v.archetype,
      color: v.color,
      x: v.x,
      z: v.z,
      yaw: v.yaw,
      length: v.length,
      width: v.width,
      height: v.height,
      wheelbase: v.wheelbase,
      trackWidth: v.trackWidth,
      wheelRadius: v.wheelRadius,
      speed: v.speed,
      accel: v.accel,
      curvature: v.curvature,
      wheelAngles: { ...v.wheelAngles },
      wheelRoll: v.wheelRoll,
      signal: v.signal,
      signalOn: v.signalOn,
      braking: v.braking,
      routeId: v.routeId,
      s: v.s,
    }));
  }

  return {
    step,
    getVehicles,
    getDensity: () => densityKey,
    getSeed: () => seed,
  };
}
