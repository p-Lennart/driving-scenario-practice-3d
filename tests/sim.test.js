import test from 'node:test';
import assert from 'node:assert/strict';

import {
  LANE_WIDTH,
  MPH_TO_MPS,
  MPS_TO_MPH,
  angleDiff,
  checkObbCollision,
  clamp,
  computeAckermannAngles,
  createRng,
  distance2D,
  forwardFromYaw,
  getObbCorners,
  lerp,
  normalizeAngle,
  pointInBox,
  rightFromYaw,
  yawFromDir,
} from '../src/sim/math.js';
import {
  arcPoints,
  createPath,
  cubicBezierPoints,
  joinSegments,
  linePoints,
} from '../src/sim/path.js';
import {
  PLAYER_CAR_SPECS,
  createPlayerState,
  stepPlayerVehicle,
  togglePlayerSignal,
} from '../src/sim/vehiclePhysics.js';
import { createTrafficLightController } from '../src/sim/trafficLights.js';
import { SCENARIO_LIST, getScenario } from '../src/sim/scenarios.js';
import { AI_CAR_ARCHETYPES, DENSITY_PRESETS, createTrafficEngine } from '../src/sim/trafficEngine.js';
import { createSession } from '../src/sim/session.js';
import { createPedestrianEngine } from '../src/sim/pedestrianEngine.js';
import { CABIN_SPECS, computeAdjacentBlindSpot, getAPillarSlopeDeg } from '../src/sim/cabinSpecs.js';

function approxEqual(actual, expected, tol = 1e-4, msg = '') {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${msg ? msg + ': ' : ''}expected ${actual} to be within ${tol} of ${expected}`
  );
}

// ============================================================================
// 1. math.js
// ============================================================================
test('math: constants and deterministic createRng', () => {
  approxEqual(MPS_TO_MPH, 2.23693629, 1e-8);
  approxEqual(MPH_TO_MPS * MPS_TO_MPH, 1, 1e-12);
  assert.equal(LANE_WIDTH, 3.6);

  const r1 = createRng(12345);
  const r2 = createRng(12345);
  const r3 = createRng(54321);

  const seq1 = Array.from({ length: 10 }, () => r1());
  const seq2 = Array.from({ length: 10 }, () => r2());
  const seq3 = Array.from({ length: 10 }, () => r3());

  assert.deepEqual(seq1, seq2);
  assert.notDeepEqual(seq1, seq3);
  for (const v of seq1) {
    assert.ok(v >= 0 && v < 1, `RNG output out of [0,1): ${v}`);
  }
});

test('math: forwardFromYaw, rightFromYaw, yawFromDir, normalizeAngle, angleDiff', () => {
  // yaw = 0 -> North (-Z), right -> East (+X)
  approxEqual(forwardFromYaw(0).x, 0, 1e-12);
  approxEqual(forwardFromYaw(0).z, -1, 1e-12);
  approxEqual(rightFromYaw(0).x, 1, 1e-12);
  approxEqual(rightFromYaw(0).z, 0, 1e-12);

  // yaw = -PI/2 -> East (+X), right -> South (+Z)
  approxEqual(forwardFromYaw(-Math.PI / 2).x, 1, 1e-12);
  approxEqual(forwardFromYaw(-Math.PI / 2).z, 0, 1e-12);
  approxEqual(rightFromYaw(-Math.PI / 2).x, 0, 1e-12);
  approxEqual(rightFromYaw(-Math.PI / 2).z, 1, 1e-12);

  // yaw = +PI/2 -> West (-X), right -> North (-Z)
  approxEqual(forwardFromYaw(Math.PI / 2).x, -1, 1e-12);
  approxEqual(forwardFromYaw(Math.PI / 2).z, 0, 1e-12);
  approxEqual(rightFromYaw(Math.PI / 2).x, 0, 1e-12);
  approxEqual(rightFromYaw(Math.PI / 2).z, -1, 1e-12);

  // yawFromDir round-trip
  for (const yaw of [0, -Math.PI / 2, Math.PI / 2, -Math.PI + 0.01, 0.73, -1.92]) {
    const f = forwardFromYaw(yaw);
    approxEqual(angleDiff(yawFromDir(f.x, f.z), yaw), 0, 1e-12);
  }

  // normalizeAngle wraps into [-PI, PI)
  approxEqual(normalizeAngle(3 * Math.PI), -Math.PI, 1e-12);
  approxEqual(normalizeAngle(-3 * Math.PI), -Math.PI, 1e-12);
  approxEqual(angleDiff(-Math.PI + 0.1, Math.PI - 0.1), 0.2, 1e-12);
  assert.equal(clamp(5, 0, 3), 3);
  approxEqual(lerp(10, 20, 0.25), 12.5, 1e-12);
});

test('math: computeAckermannAngles left/right signs and inner/outer geometry', () => {
  const wb = 2.74;
  const tw = 1.56;

  // Positive curvature = left turn (+), inner left wheel steeper than outer right wheel
  const leftTurn = computeAckermannAngles(1 / 18.2, wb, tw);
  assert.ok(leftTurn.left > 0 && leftTurn.right > 0 && leftTurn.center > 0);
  assert.ok(
    leftTurn.left > leftTurn.center && leftTurn.center > leftTurn.right,
    `Expected left > center > right for left turn, got ${JSON.stringify(leftTurn)}`
  );

  // Negative curvature = right turn (-), inner right wheel steeper (more negative) than outer left wheel
  const rightTurn = computeAckermannAngles(-1 / 18.2, wb, tw);
  assert.ok(rightTurn.left < 0 && rightTurn.right < 0 && rightTurn.center < 0);
  assert.ok(
    rightTurn.right < rightTurn.center && rightTurn.center < rightTurn.left,
    `Expected right < center < left for right turn, got ${JSON.stringify(rightTurn)}`
  );

  // Zero curvature
  const straight = computeAckermannAngles(0, wb, tw);
  approxEqual(straight.left, 0, 1e-12);
  approxEqual(straight.right, 0, 1e-12);
  approxEqual(straight.center, 0, 1e-12);

  // Max angle clamping
  const extreme = computeAckermannAngles(2.0, wb, tw, 0.58);
  assert.ok(extreme.left <= 0.58 + 1e-12);
});

test('math: checkObbCollision, getObbCorners, pointInBox, distance2D', () => {
  const a = { x: 0, z: 0, yaw: 0, length: 4.5, width: 1.9 };
  const bOverlap = { x: 1.2, z: 3.0, yaw: 0.2, length: 4.5, width: 1.9 };
  const bSep = { x: 3.0, z: 0, yaw: 0, length: 4.5, width: 1.9 };

  assert.equal(checkObbCollision(a, bOverlap), true);
  assert.equal(checkObbCollision(a, bSep), false);
  assert.equal(checkObbCollision(a, bSep, 1.2), true);

  // Rotated 90 deg check: box at (0,0) length 4.5 along Z, width 1.8 along X;
  // rotated box at (3.0, 0) yaw=PI/2 has length 4.5 along X (half=2.25) -> reaches x=0.75, while box A reaches x=0.9 -> overlaps!
  const rotOverlap = { x: 3.0, z: 0, yaw: Math.PI / 2, length: 4.5, width: 1.8 };
  const rotClear = { x: 3.3, z: 0, yaw: Math.PI / 2, length: 4.5, width: 1.8 };
  assert.equal(checkObbCollision(a, rotOverlap), true);
  assert.equal(checkObbCollision(a, rotClear), false);

  const corners = getObbCorners(0, 0, 0, 4, 2);
  assert.equal(corners.length, 4);
  approxEqual(distance2D(0, 0, 3, 4), 5, 1e-12);

  const box = { x: 10, z: -5, yaw: -Math.PI / 2, length: 10, width: 4 };
  assert.equal(pointInBox(14, -5, box), true);
  assert.equal(pointInBox(16, -5, box), false);
  assert.equal(pointInBox(10, -2.5, box), false);
});

// ============================================================================
// 2. path.js
// ============================================================================
test('path: linePoints, arcPoints CCW roundabout positive curvature, cubicBezierPoints, sample & findNearestS', () => {
  const line = linePoints(0, 20, 0, 0, 2.0);
  assert.equal(line.length, 11);
  approxEqual(line[0].z, 20);
  approxEqual(line[line.length - 1].z, 0);

  // Roundabout CCW arc: South (+PI/2) -> East (0) -> North (-PI/2) at R = 18.2
  const R = 18.2;
  const ccwArc = arcPoints(0, 0, R, Math.PI / 2, -Math.PI / 2, 0.5);
  const path = createPath(ccwArc, { spacing: 0.5, curvatureWindowMeters: 3.5 });
  approxEqual(path.length, Math.PI * R, 0.25);

  const mid = path.sample(path.length * 0.5);
  // Midpoint is East (x = +R, z = 0) heading North (yaw = 0) with positive curvature +1/R
  approxEqual(mid.x, R, 0.1);
  approxEqual(mid.z, 0, 0.1);
  approxEqual(angleDiff(mid.yaw, 0), 0, 0.05);
  approxEqual(mid.curvature, 1 / R, 0.01, 'CCW roundabout arc must have positive curvature +1/R');

  const nearest = path.findNearestS(R + 1.5, 0);
  approxEqual(nearest.s, path.length * 0.5, 0.3);
  approxEqual(nearest.dist, 1.5, 0.1);

  const bez = cubicBezierPoints(
    { x: 0, z: 10 },
    { x: 0, z: 4 },
    { x: 4, z: 0 },
    { x: 10, z: 0 },
    20
  );
  assert.equal(bez.length, 21);
  const joined = joinSegments([linePoints(0, 20, 0, 10, 2), bez]);
  assert.ok(joined.length > 20);
  const bezPath = createPath(joined);
  // Right turn from North (-Z) to East (+X) has negative curvature
  const midBez = bezPath.sample(bezPath.length * 0.65);
  assert.ok(midBez.curvature < -0.02, `Expected negative curvature on right turn, got ${midBez.curvature}`);
});

// ============================================================================
// 3. vehiclePhysics.js
// ============================================================================
test('vehiclePhysics: W forward, S brakes to 0 then hold > 0.38s engages R, A/D steer + auto-center, Q/E auto-cancel', () => {
  const dt = 1 / 60;
  const p = createPlayerState({ x: 0, z: 20, yaw: 0 });
  assert.equal(p.gear, 'D');

  // W accelerates forward (-Z)
  for (let i = 0; i < 60; i++) {
    stepPlayerVehicle(p, { gas: true }, dt);
  }
  assert.ok(p.speed > 4.5, `Expected forward speed > 4.5 m/s, got ${p.speed}`);
  assert.ok(p.z < 18.0, `Expected forward movement toward -Z, got z=${p.z}`);
  assert.equal(p.gear, 'D');

  // S brakes to 0 without immediately reversing
  for (let i = 0; i < 60; i++) {
    stepPlayerVehicle(p, { brake: true }, dt);
    if (p.speed === 0) break;
  }
  assert.equal(p.speed, 0);
  assert.equal(p.gear, 'D', 'Must not immediately enter Reverse upon reaching 0 mph');

  // Hold S for 0.25s (< 0.38s) -> still D
  for (let i = 0; i < 15; i++) {
    stepPlayerVehicle(p, { brake: true }, dt);
  }
  assert.equal(p.gear, 'D');
  assert.equal(p.speed, 0);

  // Hold S past 0.38s total -> engages R and moves backward (+Z)
  const zBeforeRev = p.z;
  for (let i = 0; i < 40; i++) {
    stepPlayerVehicle(p, { brake: true }, dt);
  }
  assert.equal(p.gear, 'R');
  assert.ok(p.speed < -0.5, `Expected negative reverse speed, got ${p.speed}`);
  assert.ok(p.z > zBeforeRev, 'Expected reverse movement toward +Z');

  // Pressing W returns to gear D
  for (let i = 0; i < 50; i++) {
    stepPlayerVehicle(p, { gas: true }, dt);
  }
  assert.equal(p.gear, 'D');
  assert.ok(p.speed > 0);

  // Speed-sensitive steering: max achievable steerAngle at 25 m/s < max at 2 m/s
  const slow = createPlayerState({ x: 0, z: 0, yaw: 0 });
  slow.speed = 2.0;
  const fast = createPlayerState({ x: 0, z: 0, yaw: 0 });
  fast.speed = 28.0;
  for (let i = 0; i < 90; i++) {
    stepPlayerVehicle(slow, { gas: true, left: true }, dt);
    stepPlayerVehicle(fast, { gas: true, left: true }, dt);
  }
  assert.ok(slow.steerAngle > 0 && fast.steerAngle > 0);
  assert.ok(
    slow.steerAngle > fast.steerAngle * 2.0,
    `Expected speed-sensitive steering reduction: slow=${slow.steerAngle}, fast=${fast.steerAngle}`
  );
  assert.ok(slow.yaw > 0, 'Holding A (left) while moving forward must increase yaw');
  assert.ok(slow.wheelAngles.left > slow.wheelAngles.right);

  // Auto-centering when neither A nor D pressed
  const prevSteer = slow.steerAngle;
  for (let i = 0; i < 30; i++) {
    stepPlayerVehicle(slow, { gas: true }, dt);
  }
  assert.ok(slow.steerAngle < prevSteer && slow.steerAngle >= 0);

  // Q/E toggle & auto-cancel after completing a turn
  const turner = createPlayerState({ x: 0, z: 20, yaw: 0 });
  togglePlayerSignal(turner, 'right');
  assert.equal(turner.signal, 'right');
  togglePlayerSignal(turner, 'right');
  assert.equal(turner.signal, 'none');
  togglePlayerSignal(turner, 'left');
  assert.equal(turner.signal, 'left');

  // Accelerate and turn left > 45 deg, then straighten out
  for (let i = 0; i < 45; i++) stepPlayerVehicle(turner, { gas: true }, dt);
  for (let i = 0; i < 65; i++) stepPlayerVehicle(turner, { gas: true, left: true }, dt);
  assert.ok(turner.yaw > 0.85, `Expected >0.85 rad left turn, got ${turner.yaw}`);
  for (let i = 0; i < 60; i++) stepPlayerVehicle(turner, { gas: true }, dt);
  assert.equal(turner.signal, 'none', 'Turn signal should auto-cancel after turn completes and wheel straightens');
});

// ============================================================================
// 4. trafficLights.js
// ============================================================================
test('trafficLights: phase cycle wrapping and NS vs EW group states', () => {
  const ctrl = createTrafficLightController({
    cycleLength: 20,
    phases: [
      { duration: 10, groups: { NS: 'green', EW: 'red' } },
      { duration: 3, groups: { NS: 'yellow', EW: 'red' } },
      { duration: 7, groups: { NS: 'red', EW: 'green' } },
    ],
  });

  assert.equal(ctrl.getGroupState(0, 'NS'), 'green');
  assert.equal(ctrl.getGroupState(0, 'EW'), 'red');
  assert.equal(ctrl.getGroupState(11, 'NS'), 'yellow');
  assert.equal(ctrl.getGroupState(15, 'EW'), 'green');
  assert.equal(ctrl.getGroupState(15, 'NS'), 'red');

  // Wrapping across multiple cycles & negative time
  const wrapped = ctrl.getStateAt(40 + 11.5);
  assert.equal(wrapped.NS, 'yellow');
  assert.equal(wrapped.EW, 'red');
  approxEqual(wrapped.phaseTime, 11.5, 1e-9);
  assert.equal(ctrl.getGroupState(-5, 'EW'), 'green');
});

// ============================================================================
// 5. trafficEngine.js & scenarios.js (All 4 presets x 3 densities)
// ============================================================================
test('trafficEngine: 0 AI-AI OBB collisions, movement, lights, yields, signals, Ackermann wheels across all 4x3 combos', () => {
  const densities = Object.keys(DENSITY_PRESETS);
  const dt = 1 / 30;
  const steps = 40 * 30; // 40 seconds

  for (const meta of SCENARIO_LIST) {
    let scenarioSawSignal = false;
    let scenarioSawSteeredWheels = false;

    for (const density of densities) {
      const scenario = getScenario(meta.id);
      const timeOffset = scenario.trafficLights?.getInitialOffset?.(meta.defaultSeed) ?? 0;
      const engine = createTrafficEngine(scenario, { seed: meta.defaultSeed, density, timeOffset });
      const lightCtrl = createTrafficLightController(scenario.trafficLights, { timeOffset });

      // Build stop-line lookup by routeId for red-light check
      const routeById = new Map(scenario.aiRoutes.map((r) => [r.id, r]));

      let maxVehiclesSeen = 0;
      let totalMovedDist = 0;
      let sawSignal = false;
      let sawSteeredWheels = false;
      let prevPos = new Map();

      // Track vehicles already past stop bar when light turned red (or from pre-warm)
      const clearedBeforeRed = new Set();
      for (const v of engine.getVehicles()) {
        const route = routeById.get(v.routeId);
        if (route?.stopLineS != null && v.s + v.length * 0.5 >= route.stopLineS - 0.1) {
          clearedBeforeRed.add(v.id);
        }
      }

      for (let stepIdx = 0; stepIdx < steps; stepIdx++) {
        engine.step(dt);
        const t = (stepIdx + 1) * dt;
        const lights = lightCtrl.getStateAt(t);
        const vehicles = engine.getVehicles();
        if (vehicles.length > maxVehiclesSeen) maxVehiclesSeen = vehicles.length;

        // 1. ZERO AI-AI OBB collisions at EVERY step
        for (let i = 0; i < vehicles.length; i++) {
          const a = vehicles[i];
          for (let j = i + 1; j < vehicles.length; j++) {
            const b = vehicles[j];
            const hit = checkObbCollision(a, b, 0);
            assert.equal(
              hit,
              false,
              `AI-AI OBB collision in ${meta.id} (${density}) at t=${t.toFixed(2)}s between v#${a.id}(${a.routeId}) and v#${b.id}(${b.routeId})`
            );
          }

          // Track distance moved
          const pOld = prevPos.get(a.id);
          if (pOld) {
            totalMovedDist += distance2D(pOld.x, pOld.z, a.x, a.z);
          }
          prevPos.set(a.id, { x: a.x, z: a.z });

          // Track turn signals & wheel steering angles
          if (a.signal !== 'none') {
            sawSignal = true;
            scenarioSawSignal = true;
          }
          if (Math.abs(a.wheelAngles.left) > 0.04 && Math.abs(a.wheelAngles.right) > 0.04) {
            sawSteeredWheels = true;
            scenarioSawSteeredWheels = true;
            // Verify sign matches curvature
            if (a.curvature > 0.01) {
              assert.ok(a.wheelAngles.left > 0 && a.wheelAngles.right > 0);
            } else if (a.curvature < -0.01) {
              assert.ok(a.wheelAngles.left < 0 && a.wheelAngles.right < 0);
            }
          }

          // Check red-light stop-bar obedience
          const route = routeById.get(a.routeId);
          if (route?.lightGroup && route.stopLineS != null) {
            const frontS = a.s + a.length * 0.5;
            const light = lights[route.lightGroup];
            if (light !== 'red') {
              if (frontS >= route.stopLineS - 0.1) clearedBeforeRed.add(a.id);
            } else if (!clearedBeforeRed.has(a.id)) {
              assert.ok(
                frontS <= route.stopLineS + 0.15,
                `AI vehicle #${a.id} (${a.routeId}) crossed stop bar on RED in ${meta.id} (${density}) at t=${t.toFixed(2)}s: frontS=${frontS.toFixed(2)}, stopLineS=${route.stopLineS}`
              );
            }
          }
        }
      }

      assert.ok(
        maxVehiclesSeen >= 3,
        `Expected >=3 active AI vehicles in ${meta.id} (${density}), saw max ${maxVehiclesSeen}`
      );
      assert.ok(
        totalMovedDist > 200,
        `Expected active moving AI traffic in ${meta.id} (${density}), moved ${totalMovedDist}`
      );
      if (meta.id === 'multi-lane-roundabout') {
        assert.ok(sawSteeredWheels, `Expected non-zero Ackermann wheel angles in ${meta.id} (${density})`);
        assert.ok(sawSignal, `Expected AI turn signals in ${meta.id} (${density})`);
      }
    }

    if (meta.id !== 'highway-onramp') {
      assert.ok(scenarioSawSteeredWheels, `Expected non-zero Ackermann wheel angles on curves in ${meta.id}`);
      assert.ok(scenarioSawSignal, `Expected AI turn signals on turning routes in ${meta.id}`);
    }
  }
});

test('trafficEngine: roundabout CCW wheel angles are positive and approaching AI yields to circulating traffic', () => {
  const scenario = getScenario('multi-lane-roundabout');
  const engine = createTrafficEngine(scenario, { seed: 4203, density: 'dense' });

  let sawPositiveCirculatingSteer = false;
  let sawYieldSlowdown = false;

  for (let s = 0; s < 30 * 25; s++) {
    engine.step(1 / 30);
    const vehicles = engine.getVehicles();
    for (const v of vehicles) {
      const r = Math.hypot(v.x, v.z);
      // Circulating inside ring (away from entry/exit bezier transitions)
      if (r >= 13.5 && r <= 19.5 && v.curvature > 0.04) {
        assert.ok(
          v.wheelAngles.left > 0.08 && v.wheelAngles.right > 0.08,
          `Expected positive left steer inside CCW roundabout, got ${JSON.stringify(v.wheelAngles)}`
        );
        assert.ok(
          v.wheelAngles.left > v.wheelAngles.right,
          `Expected inner left wheel steeper than outer right in CCW roundabout`
        );
        sawPositiveCirculatingSteer = true;
      }
      // Check approaching vehicles yielding near yieldAtS (~89.2)
      const route = scenario.aiRoutes.find((rt) => rt.id === v.routeId);
      const yr = route?.yieldRules?.[0];
      if (yr) {
        const frontS = v.s + v.length * 0.5;
        if (frontS > yr.yieldAtS - 8 && frontS < yr.yieldAtS + 0.5 && v.speed < 5.5 && v.braking) {
          sawYieldSlowdown = true;
        }
      }
    }
  }
  assert.ok(sawPositiveCirculatingSteer, 'Should observe positive CCW steering inside roundabout');
  assert.ok(sawYieldSlowdown, 'Should observe approaching AI vehicles braking/yielding at roundabout entry');
});

test('trafficEngine & session: AI strictly ignores player position and replay is deterministic', () => {
  for (const meta of SCENARIO_LIST) {
    const scenario = getScenario(meta.id);
    const timeOffset = scenario.trafficLights?.getInitialOffset?.(meta.defaultSeed) ?? 0;
    const lightCtrl = createTrafficLightController(scenario.trafficLights, { timeOffset });
    const rawEngine = createTrafficEngine(scenario, { seed: meta.defaultSeed, density: 'dense', timeOffset });
    const rawPedEngine = createPedestrianEngine(scenario, {
      seed: meta.defaultSeed,
      density: 'dense',
      timeOffset,
      initialLightStates: lightCtrl.getStateAt(0),
    });
    const sessionA = createSession({ scenarioId: meta.id, density: 'dense', seed: meta.defaultSeed });
    const sessionB = createSession({ scenarioId: meta.id, density: 'dense', seed: meta.defaultSeed });

    // Drive player aggressively in sessionA while keeping player idle in sessionB
    for (let i = 0; i < 180; i++) {
      const simT = (i + 1) / 60;
      const ls = lightCtrl.getStateAt(simT);
      rawPedEngine.step(1 / 60, ls, rawEngine.getVehicles());
      rawEngine.step(1 / 60, rawPedEngine.getPedestrians());
      sessionA.step({ gas: true, left: i % 40 < 10 }, 1 / 60);
      sessionB.step({}, 1 / 60);

      const stA = sessionA.getState();
      if (stA.status === 'running') {
        const vRaw = rawEngine.getVehicles();
        const vA = stA.vehicles;
        const vB = sessionB.getState().vehicles;
        assert.equal(vA.length, vRaw.length);
        assert.equal(vB.length, vRaw.length);
        for (let k = 0; k < vRaw.length; k++) {
          assert.equal(vA[k].id, vRaw[k].id);
          assert.equal(vA[k].x, vRaw[k].x);
          assert.equal(vA[k].z, vRaw[k].z);
          assert.equal(vA[k].speed, vRaw[k].speed);
          assert.equal(vA[k].signal, vRaw[k].signal);
          assert.equal(vB[k].x, vRaw[k].x);
          assert.equal(vB[k].z, vRaw[k].z);
        }
      }
    }

    // replaySame produces identical initial state & subsequent steps
    const s1 = sessionB.replaySame();
    const s2 = createSession({ scenarioId: meta.id, density: 'dense', seed: meta.defaultSeed }).getState();
    assert.equal(s1.seed, s2.seed);
    assert.equal(s1.vehicles.length, s2.vehicles.length);
    for (let k = 0; k < s1.vehicles.length; k++) {
      assert.equal(s1.vehicles[k].x, s2.vehicles[k].x);
      assert.equal(s1.vehicles[k].z, s2.vehicles[k].z);
    }

    // replayNew produces different seed and traffic pattern
    const beforeSeed = s1.seed;
    const afterNew = sessionB.replayNew();
    assert.notEqual(afterNew.seed, beforeSeed);
    const samePos =
      afterNew.vehicles.length === s1.vehicles.length &&
      afterNew.vehicles.every((v, idx) => v.x === s1.vehicles[idx].x && v.z === s1.vehicles[idx].z);
    assert.equal(samePos, false, `replayNew should generate a different traffic pattern for ${meta.id}`);
  }
});

// ============================================================================
// 6. session.js: collisions, target completion, and rule checks for all 4 presets
// ============================================================================
test('session: detects collision and target-zone completion cleanly', () => {
  // Collision test on right-on-red: pull up near stop bar, then accelerate into live EW cross traffic
  const colSession = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4201 });
  let collided = false;
  let launched = false;
  for (let i = 0; i < 1200; i++) {
    const cur = colSession.getState();
    let input = {};
    if (!launched) {
      if (cur.player.z > 14.5) {
        input = { gas: cur.player.speed < 5.0 };
      } else {
        const ebThreat = cur.vehicles.some(
          (v) =>
            (v.routeId === 'eb-outer-thru' || v.routeId === 'eb-inner-thru') &&
            v.x > -24.0 &&
            v.x < -8.0 &&
            v.speed > 8.0
        );
        if (ebThreat) {
          launched = true;
          input = { gas: true };
        } else {
          input = { brake: cur.player.speed > 0.1 };
        }
      }
    } else {
      input = { gas: true };
    }
    const st = colSession.step(input, 1 / 60);
    if (st.status === 'collided') {
      collided = true;
      assert.ok(st.result);
      assert.equal(st.result.status, 'collided');
      assert.equal(st.result.passedAll, false);
      assert.equal(st.result.minClearance, 0);
      assert.equal(st.result.checks.some((c) => !c.passed), true);
      break;
    }
  }
  assert.ok(collided, 'Driving straight through dense EW green cross traffic should collide');
});

/**
 * Helper to steer a player smoothly toward a sequence of waypoints using simple lookahead steering.
 */
function steerToward(player, targetX, targetZ, desiredSpeedMps) {
  const dx = targetX - player.x;
  const dz = targetZ - player.z;
  const desiredYaw = yawFromDir(dx, dz);
  const err = angleDiff(desiredYaw, player.yaw);
  return {
    gas: player.speed < desiredSpeedMps,
    brake: player.speed > desiredSpeedMps + 1.5,
    left: err > 0.03,
    right: err < -0.03,
  };
}

test('session: right-on-red full stop + signal passes, rolling stop fails', () => {
  // 1) Clean full stop behind stop bar + right signal + wait for gap -> pass all
  const passSess = createSession({ scenarioId: 'right-on-red', density: 'light', seed: 4201 });
  passSess.toggleSignal('right');
  const dt = 1 / 60;
  let stoppedDone = false;

  for (let i = 0; i < 2400; i++) {
    const st = passSess.getState();
    if (st.status !== 'running') break;
    const p = st.player;

    let input = {};
    if (!stoppedDone) {
      if (p.z > 17.5) {
        input = { gas: p.speed < 4.5 };
      } else if (p.speedMph > 0.25) {
        input = { brake: true };
      } else {
        stoppedDone = true;
      }
    } else if (p.z > 13.0) {
      // Check EB cross traffic gap & South/East crosswalk pedestrians near right turn
      const ebThreat = st.vehicles.some(
        (v) => v.z > 1.5 && v.x > -34 && v.x < 14 && Math.abs(v.yaw + Math.PI / 2) < 0.45
      );
      const pedThreat = st.pedestrians.some(
        (ped) => ped.state === 'crossing' && ped.x > 0 && ped.z > 4.0 && ped.z < 13.0
      );
      if (!ebThreat && !pedThreat) {
        input = { gas: p.speed < 6.0 };
      } else {
        input = { brake: p.speed > 0.1 };
      }
    } else if (p.x < 15.0) {
      // Right turn arc toward EB outer lane (z = 7.2)
      input = steerToward(p, 19.0, 7.2, 7.5);
    } else {
      input = steerToward(p, 36.0, 7.2, 10.0);
    }
    passSess.step(input, dt);
  }

  const finalPass = passSess.getState();
  assert.equal(finalPass.status, 'completed', `Expected completed, got ${finalPass.status}`);
  assert.equal(finalPass.result.passedAll, true, JSON.stringify(finalPass.result.checks));

  // 2) Rolling stop on red (never slow below 0.5 mph behind stop bar) + no signal -> rule checks fail
  const failSess = createSession({ scenarioId: 'right-on-red', density: 'light', seed: 4201 });
  for (let i = 0; i < 2400; i++) {
    const st = failSess.getState();
    if (st.status !== 'running') break;
    const p = st.player;
    let input;
    if (p.z > 13.0) {
      const pedThreat = st.pedestrians.some(
        (ped) => ped.state === 'crossing' && ped.x > 0 && ped.z > 4.0 && ped.z < 13.5
      );
      const ebThreat = st.vehicles.some(
        (v) => v.z > 1.5 && v.x > -34 && v.x < 14 && Math.abs(v.yaw + Math.PI / 2) < 0.45
      );
      // Roll slowly (~2.5 m/s ~ 5.6 mph, never stopping < 0.5 mph) if waiting for ped/car, else roll through
      const targetSpd = pedThreat || ebThreat ? 1.5 : 5.0;
      input = { gas: p.speed < targetSpd, brake: p.speed > targetSpd + 0.5 };
    } else if (p.x < 15.0) {
      input = steerToward(p, 19.0, 7.2, 7.5);
    } else {
      input = steerToward(p, 36.0, 7.2, 10.0);
    }
    failSess.step(input, dt);
  }
  const finalFail = failSess.getState();
  assert.equal(finalFail.status, 'completed', `Expected completed (even with rule fail), got ${finalFail.status}`);
  const stopCheck = finalFail.result.checks.find((c) => c.label === 'Full stop on red');
  const sigCheck = finalFail.result.checks.find((c) => c.label === 'Right turn signal (E)');
  assert.equal(stopCheck.passed, false, 'Rolling stop on red must fail Full stop check');
  assert.equal(sigCheck.passed, false, 'Missing signal must fail Right turn signal check');
  assert.equal(finalFail.result.passedAll, false);
});

test('session: unprotected-left green entry + left signal passes, red entry fails', () => {
  // 1) Clean green entry + left signal
  const passSess = createSession({ scenarioId: 'unprotected-left', density: 'light', seed: 4202 });
  passSess.toggleSignal('left');
  const dt = 1 / 60;

  for (let i = 0; i < 2400; i++) {
    const st = passSess.getState();
    if (st.status !== 'running') break;
    const p = st.player;
    let input = {};

    if (p.z > 6.5) {
      input = { gas: p.speed < 6.0 };
    } else if (p.z > 1.5 && p.x > -4.0) {
      // Wait for gap in SB oncoming lanes (x in [-8, -2], z in [-42, 6])
      const oncomingThreat = st.vehicles.some(
        (v) => v.x < -1.0 && v.x > -9.0 && v.z > -42.0 && v.z < 6.0
      );
      if (oncomingThreat) {
        input = { brake: p.speed > 0.1 };
      } else {
        input = steerToward(p, -14.0, -1.8, 7.0);
      }
    } else {
      input = steerToward(p, -38.0, -1.8, 10.0);
    }
    passSess.step(input, dt);
  }

  const finalPass = passSess.getState();
  assert.equal(finalPass.status, 'completed', `Expected completed, got ${finalPass.status}`);
  assert.equal(finalPass.result.passedAll, true, JSON.stringify(finalPass.result.checks));

  // 2) Wait out green/yellow until NS & NS_LEFT are RED (t > 23.0s), then enter without signal -> fails both checks
  const redSess = createSession({ scenarioId: 'unprotected-left', density: 'light', seed: 4202 });
  for (let i = 0; i < 1440; i++) {
    redSess.step({}, dt); // wait 24.0s so NS and NS_LEFT are red
  }
  assert.equal(redSess.getState().lightStates.NS, 'red');
  assert.equal(redSess.getState().lightStates.NS_LEFT, 'red');
  for (let i = 0; i < 1200; i++) {
    const st = redSess.getState();
    if (st.status !== 'running') break;
    const p = st.player;
    const input =
      p.z > 5.0
        ? { gas: p.speed < 6.0 }
        : p.x > -14.0
          ? steerToward(p, -14.0, -1.8, 7.0)
          : steerToward(p, -38.0, -1.8, 10.0);
    redSess.step(input, dt);
  }
  const finalRed = redSess.getState();
  if (finalRed.status === 'completed') {
    const greenCheck = finalRed.result.checks.find((c) => c.label === 'Entered on green/yellow');
    const sigCheck = finalRed.result.checks.find((c) => c.label === 'Left turn signal (Q)');
    assert.equal(greenCheck.passed, false);
    assert.equal(sigCheck.passed, false);
    assert.equal(finalRed.result.passedAll, false);
  } else {
    // Colliding on red cross traffic also proves failure
    assert.equal(finalRed.status, 'collided');
  }
});

test('session: multi-lane-roundabout CCW outer lane + right exit signal passes, missing signal fails', () => {
  function runRoundabout(useSignal) {
    const sess = createSession({ scenarioId: 'multi-lane-roundabout', density: 'light', seed: 4203 });
    const dt = 1 / 60;
    let signaled = false;

    for (let i = 0; i < 3600; i++) {
      const st = sess.getState();
      if (st.status !== 'running') break;
      const p = st.player;

      let input = {};
      const r = Math.hypot(p.x, p.z);

      if (p.z > 24.5 && p.x > 0) {
        // Approach yield line (z=22.8), yield if circulating car in SW quadrant
        const threat = st.vehicles.some(
          (v) => Math.hypot(v.x, v.z) < 22 && v.x > -20 && v.x < 7 && v.z > 0
        );
        if (threat && p.z < 27.5) {
          input = { brake: p.speed > 0.1 };
        } else {
          input = steerToward(p, 7.5, 16.5, 7.0);
        }
      } else if (p.z > -20.0 && (r < 22.0 || p.z > 0)) {
        // Follow CCW outer ring (R = 18.2) around East to North exit
        const curA = Math.atan2(p.z, p.x);
        const lookA = curA - 0.35; // CCW decreases angle
        if (useSignal && !signaled && curA < 0.35 && curA > -0.8) {
          sess.toggleSignal('right');
          signaled = true;
        }
        if (curA < -Math.PI / 2 + 0.45) {
          input = steerToward(p, 6.2, -32.0, 8.5);
        } else {
          // Since AI traffic ignores the player, slow for any AI vehicle entering from East ahead of us
          const eastHazard =
            p.x > 6.0 &&
            p.z > -4.0 &&
            st.vehicles.some(
              (v) =>
                v.x > 10.0 &&
                v.x < 26.0 &&
                v.z > -12.0 &&
                v.z < 2.0 &&
                v.z < p.z + 2.0
            );
          const tx = 18.2 * Math.cos(lookA);
          const tz = 18.2 * Math.sin(lookA);
          input = eastHazard
            ? { ...steerToward(p, tx, tz, 2.0), gas: false, brake: p.speed > 1.5 }
            : steerToward(p, tx, tz, 8.0);
        }
      } else {
        input = steerToward(p, 6.2, -46.0, 10.0);
      }

      sess.step(input, dt);
    }
    return sess.getState();
  }

  const passRes = runRoundabout(true);
  assert.equal(passRes.status, 'completed', `Expected completed, got ${passRes.status}`);
  assert.equal(passRes.result.passedAll, true, JSON.stringify(passRes.result.checks));

  const noSigRes = runRoundabout(false);
  assert.equal(noSigRes.status, 'completed');
  const exitSig = noSigRes.result.checks.find((c) => c.label === 'Right exit signal (E)');
  assert.equal(exitSig.passed, false);
  assert.equal(noSigRes.result.passedAll, false);
});

test('session: highway-onramp 45+ mph + left signal + clean merge passes, slow/no-signal fails', () => {
  function runOnramp({ useSignal, maxSpeedMps }) {
    const sess = createSession({ scenarioId: 'highway-onramp', density: 'light', seed: 4204 });
    const dt = 1 / 60;
    let signaled = false;

    for (let i = 0; i < 3000; i++) {
      const st = sess.getState();
      if (st.status !== 'running') break;
      const p = st.player;
      let input;

      if (p.z > 106.0) {
        // Stay on ramp / acceleration lane entry (x ~ 5.4 at z=110)
        input = steerToward(p, 5.4, 95.0, maxSpeedMps);
      } else if (p.z > -10.0 && p.x > 2.4) {
        // Accelerate in parallel lane, then signal left and merge into x=1.8
        if (useSignal && !signaled) {
          sess.toggleSignal('left');
          signaled = true;
        }
        const gapClear = !st.vehicles.some(
          (v) =>
            Math.abs(v.x - 1.8) < 1.8 &&
            v.z - p.z < 65.0 && // oncoming from behind (+Z)
            v.z - p.z > -28.0 // ahead (-Z)
        );
        if (p.z < 65.0 && p.speed >= maxSpeedMps - 1.5 && gapClear) {
          input = steerToward(p, 1.8, p.z - 28.0, maxSpeedMps);
        } else {
          input = steerToward(p, 5.4, p.z - 25.0, maxSpeedMps);
        }
      } else {
        input = steerToward(p, 1.8, -135.0, maxSpeedMps);
      }
      sess.step(input, dt);
    }
    return sess.getState();
  }

  // Pass case: >= 45 mph (~24 m/s) + left signal + clean merge before taper
  const passRes = runOnramp({ useSignal: true, maxSpeedMps: 25.0 });
  assert.equal(passRes.status, 'completed', `Expected completed, got ${passRes.status}`);
  assert.equal(passRes.result.passedAll, true, JSON.stringify(passRes.result.checks));

  // Fail case: slow merge (< 45 mph, e.g. 14 m/s ~ 31 mph) and no signal
  const slowRes = runOnramp({ useSignal: false, maxSpeedMps: 14.0 });
  assert.equal(slowRes.status, 'completed', `Expected completed, got ${slowRes.status}`);
  const sigCheck = slowRes.result.checks.find((c) => c.label === 'Left merge signal (Q)');
  const spdCheck = slowRes.result.checks.find((c) => c.label === 'Matched highway speed (45+ mph)');
  assert.equal(sigCheck.passed, false);
  assert.equal(spdCheck.passed, false);
  assert.equal(slowRes.result.passedAll, false);
});

// ============================================================================
// 7. cabinSpecs.js: sedan A-pillar slant, roof/floor enclosure & blind spots
// ============================================================================
test('cabinSpecs: sedan A-pillar slant, roof/floor enclosure, forward mirrors, and genuine blind spot', () => {
  const slopeDeg = getAPillarSlopeDeg();
  assert.ok(
    slopeDeg >= 30 && slopeDeg <= 40,
    `Expected sedan A-pillar slope in [30, 40] deg, got ${slopeDeg.toFixed(2)}`
  );

  const { pillars, roof, floor, mirrors } = CABIN_SPECS;
  assert.ok(roof.minX <= pillars.aLeft.top[0] && roof.maxX >= pillars.aRight.top[0]);
  assert.ok(roof.minZ <= pillars.aLeft.top[2] && roof.maxZ >= pillars.cLeft.top[2]);
  assert.ok(floor.minX <= pillars.aLeft.bottom[0] && floor.maxX >= pillars.aRight.bottom[0]);
  assert.ok(floor.minZ <= pillars.aLeft.bottom[2] && floor.maxZ >= pillars.cLeft.bottom[2]);

  assert.ok(mirrors.left.pos[2] <= -0.9, `Left mirror z=${mirrors.left.pos[2]} should sit near A-pillar`);
  assert.ok(mirrors.right.pos[2] <= -0.9, `Right mirror z=${mirrors.right.pos[2]} should sit near A-pillar`);

  const aspects = [16 / 9, 16 / 10, 4 / 3];
  for (const side of ['left', 'right']) {
    for (const [archName, arch] of Object.entries(AI_CAR_ARCHETYPES)) {
      for (const aspect of aspects) {
        const res = computeAdjacentBlindSpot({
          side,
          aspect,
          carLength: arch.length,
          carWidth: arch.width,
          laneOffset: LANE_WIDTH,
        });
        assert.ok(
          res.blindSpotGapMeters >= 1.0,
          `${side} ${archName} aspect=${aspect.toFixed(2)}: expected blindSpotGapMeters >= 1.0, got ${res.blindSpotGapMeters.toFixed(3)}`
        );
        assert.ok(
          res.sideMirrorFarStartZ >= 45,
          `${side} ${archName}: expected sideMirrorFarStartZ >= 45m, got ${res.sideMirrorFarStartZ.toFixed(2)}`
        );
      }
    }
  }
});

// ============================================================================
// 8. Protected left arrows & AI pedestrian signal compliance
// ============================================================================
test('protected left arrows: right-on-red seeded active left arrow & unprotected-left 4-lens cycle', () => {
  // Seed 4200 % 5 === 0 -> EW_LEFT starts GREEN immediately, EW through is RED, crosswalks DON'T WALK
  const leftActiveSess = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4200 });
  const initSt = leftActiveSess.getState();
  assert.equal(initSt.lightStates.EW_LEFT, 'green');
  assert.equal(initSt.lightStates.EW, 'red');
  assert.equal(initSt.lightStates.PED_EW, 'dont-walk');
  assert.equal(initSt.lightStates.PED_NS, 'dont-walk');

  // Verify AI left-turners move while EB through cars hold behind stop bar, and player can turn freely after full stop
  leftActiveSess.toggleSignal('right');
  const dt = 1 / 60;
  let stoppedDone = false;
  let sawLeftTurnerMoving = false;
  for (let i = 0; i < 900; i++) {
    const st = leftActiveSess.getState();
    if (st.status !== 'running') break;
    if (st.vehicles.some((v) => (v.routeId === 'eb-left-turn' || v.routeId === 'wb-left-turn') && v.x > -10 && v.x < 10 && v.speed > 4.0)) {
      sawLeftTurnerMoving = true;
    }
    const p = st.player;
    let input = {};
    if (!stoppedDone) {
      if (p.z > 17.5) input = { gas: p.speed < 4.5 };
      else if (p.speedMph > 0.25) input = { brake: true };
      else stoppedDone = true;
    } else if (p.z > 13.0) {
      input = { gas: p.speed < 6.0 };
    } else if (p.x < 15.0) {
      input = steerToward(p, 19.0, 7.2, 7.5);
    } else {
      input = steerToward(p, 36.0, 7.2, 10.0);
    }
    leftActiveSess.step(input, dt);
  }
  const endSt = leftActiveSess.getState();
  assert.ok(sawLeftTurnerMoving, 'AI left-turners should move through intersection during active EW_LEFT green');
  assert.equal(endSt.status, 'completed', `Expected completed during protected left, got ${endSt.status}`);
  assert.equal(endSt.result.passedAll, true, JSON.stringify(endSt.result.checks));

  // Unprotected Left: starts permissive green, cycles to protected NS_LEFT green arrow
  const ulScenario = getScenario('unprotected-left');
  const ulLights = createTrafficLightController(ulScenario.trafficLights);
  assert.equal(ulLights.getGroupState(0, 'NS'), 'green');
  assert.equal(ulLights.getGroupState(0, 'NS_LEFT'), 'permissive');
  assert.equal(ulLights.getGroupState(45.0, 'NS'), 'red');
  assert.equal(ulLights.getGroupState(45.0, 'NS_LEFT'), 'green');
});

function isOnGrassCorner(px, pz, halfX, halfZ, filletR = 5.0) {
  const ax = Math.abs(px);
  const az = Math.abs(pz);
  if (ax < halfX || az < halfZ) return false;
  const cx = halfX + filletR;
  const cz = halfZ + filletR;
  if (ax < cx && az < cz) {
    return Math.hypot(ax - cx, az - cz) <= filletR - 0.1;
  }
  return true;
}

test('pedestrianEngine & session: strict signal compliance, no deadlocks, grass waiting, density scaling, and player collision', () => {
  for (const scenarioId of ['right-on-red', 'unprotected-left']) {
    const scenario = getScenario(scenarioId);
    const halfX = scenarioId === 'right-on-red' ? 7.2 : 9.0;
    const halfZ = scenarioId === 'right-on-red' ? 9.0 : 7.2;
    const routeById = new Map(scenario.aiRoutes.map((r) => [r.id, r]));
    const avgByDensity = {};

    for (const density of ['light', 'medium', 'dense']) {
      const timeOffset = scenario.trafficLights?.getInitialOffset?.(scenario.defaultSeed) ?? 0;
      const lightCtrl = createTrafficLightController(scenario.trafficLights, { timeOffset });
      const initLights = lightCtrl.getStateAt(0);
      const pedEngine = createPedestrianEngine(scenario, {
        seed: scenario.defaultSeed,
        density,
        timeOffset,
        initialLightStates: initLights,
      });
      const trafficEngine = createTrafficEngine(scenario, {
        seed: scenario.defaultSeed,
        density,
        timeOffset,
      });

      const prevStates = new Map();
      const stuckOnGreen = new Map();
      let totalPedSamples = 0;
      const dt = 1 / 30;
      const steps = Math.round(55 / dt);

      for (let stepIdx = 0; stepIdx < steps; stepIdx++) {
        const t = (stepIdx + 1) * dt;
        const lights = lightCtrl.getStateAt(t);
        pedEngine.step(dt, lights);
        const peds = pedEngine.getPedestrians();
        trafficEngine.step(dt, peds);
        const cars = trafficEngine.getVehicles();
        totalPedSamples += peds.length;

        for (const p of peds) {
          const prev = prevStates.get(p.id);
          if (prev === 'waiting' && p.state === 'crossing') {
            assert.equal(
              lights[p.pedGroup],
              'walk',
              `${scenarioId}/${density}: ped ${p.id} started crossing when ${p.pedGroup}=${lights[p.pedGroup]}`
            );
          }
          prevStates.set(p.id, p.state);

          // Waiting pedestrians must stand strictly behind the grass curb (never on asphalt)
          if (p.state === 'waiting') {
            assert.equal(
              isOnGrassCorner(p.x, p.z, halfX, halfZ, 5.0),
              true,
              `${scenarioId}/${density} t=${t.toFixed(2)}: waiting ped ${p.id} (${p.crossingId}) at (${p.x.toFixed(2)}, ${p.z.toFixed(2)}) is not behind grass curb`
            );
          }

          // Crossing pedestrians must never freeze mid-street
          if (p.state === 'crossing') {
            assert.ok(
              p.speed >= 1.2,
              `${scenarioId}/${density} t=${t.toFixed(2)}: crossing ped ${p.id} stalled at speed ${p.speed}`
            );
          }
        }

        // No through AI vehicle may sit stuck on its own green light without a vehicle blocking it ahead
        for (const c of cars) {
          const route = routeById.get(c.routeId);
          const isThru = c.routeId.endsWith('-thru');
          if (isThru && route?.lightGroup && lights[route.lightGroup] === 'green' && c.speed < 0.2) {
            const hasCarAhead = cars.some(
              (o) =>
                o.id !== c.id &&
                Math.abs(angleDiff(o.yaw, c.yaw)) < 0.4 &&
                distance2D(o.x, o.z, c.x, c.z) < 12.0 &&
                (o.x - c.x) * -Math.sin(c.yaw) + (o.z - c.z) * -Math.cos(c.yaw) > 0
            );
            if (!hasCarAhead) {
              const cnt = (stuckOnGreen.get(c.id) || 0) + 1;
              stuckOnGreen.set(c.id, cnt);
              assert.ok(
                cnt < Math.round(3.5 / dt),
                `${scenarioId}/${density} t=${t.toFixed(2)}: AI car ${c.id} (${c.routeId}) stuck on GREEN at (${c.x.toFixed(2)}, ${c.z.toFixed(2)})`
              );
            } else {
              stuckOnGreen.set(c.id, 0);
            }
          } else {
            stuckOnGreen.set(c.id, 0);
          }
        }
      }
      avgByDensity[density] = totalPedSamples / steps;
    }

    assert.ok(
      avgByDensity.dense > avgByDensity.light,
      `${scenarioId}: expected dense avg peds (${avgByDensity.dense.toFixed(2)}) > light (${avgByDensity.light.toFixed(2)})`
    );
  }

  // Determinism & player-ignorance check for pedestrians
  const s1 = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4201 });
  const s2 = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4201 });
  for (let i = 0; i < 120; i++) {
    s1.step({ gas: true }, 1 / 60);
    s2.step({}, 1 / 60);
  }
  const p1 = s1.getState().pedestrians;
  const p2 = s2.getState().pedestrians;
  assert.equal(p1.length, p2.length);
  for (let i = 0; i < p1.length; i++) {
    assert.equal(p1[i].x, p2[i].x);
    assert.equal(p1[i].z, p2[i].z);
    assert.equal(p1[i].state, p2[i].state);
  }

  // Player-vs-pedestrian collision detection (wait for ped crossing player's own NB right lane, drive straight ahead)
  const pedColSess = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4201 });
  let hitPed = false;
  for (let i = 0; i < 1500; i++) {
    const st = pedColSess.getState();
    if (st.status === 'collided') {
      if (st.result.collisionTarget === 'pedestrian') {
        hitPed = true;
      }
      break;
    }
    const targetPed = st.pedestrians.find(
      (p) => p.state === 'crossing' && p.z > 9.5 && p.x > 1.8 && p.x < 7.5
    );
    const input = targetPed ? { gas: st.player.speed < 8.5 } : { brake: st.player.speed > 0.1 };
    pedColSess.step(input, 1 / 60);
  }
  assert.ok(hitPed, 'Driving into a crossing pedestrian should trigger pedestrian collision');
});

test('trafficEngine: roundabout circulating cars never false-yield or deadlock at entrances across densities & seeds', () => {
  const scenario = getScenario('multi-lane-roundabout');
  const routeById = new Map(scenario.aiRoutes.map((r) => [r.id, r]));
  const densities = Object.keys(DENSITY_PRESETS);
  const seeds = [4203, 1001, 2002, 3003];
  const dt = 1 / 30;
  const steps = Math.round(50 / dt);

  for (const density of densities) {
    let sawYieldSlowdown = false;

    for (const seed of seeds) {
      const engine = createTrafficEngine(scenario, { seed, density });
      const slowStreak = new Map();
      const falseSlowStreak = new Map();

      for (let stepIdx = 0; stepIdx < steps; stepIdx++) {
        engine.step(dt);
        const t = (stepIdx + 1) * dt;
        const vehicles = engine.getVehicles();

        for (let i = 0; i < vehicles.length; i++) {
          const v = vehicles[i];
          for (let j = i + 1; j < vehicles.length; j++) {
            assert.equal(
              checkObbCollision(v, vehicles[j], 0),
              false,
              `Roundabout OBB collision (${density}, seed=${seed}, t=${t.toFixed(2)}s): #${v.id}(${v.routeId}) vs #${vehicles[j].id}(${vehicles[j].routeId})`
            );
          }

          const route = routeById.get(v.routeId);
          const yieldAtS = route.yieldRules[0].yieldAtS;
          const frontS = v.s + v.length * 0.5;
          const r = Math.hypot(v.x, v.z);

          // Approaching AI vehicles must still yield cleanly behind the yield line
          if (frontS > yieldAtS - 8.0 && frontS <= yieldAtS + 0.2 && v.speed < 5.5 && v.braking) {
            sawYieldSlowdown = true;
          }

          // No stopped vehicle may sit creeping just past its yield line blocking an entrance mouth
          if (v.speed < 0.5 && frontS > yieldAtS + 0.1 && v.s < yieldAtS + 4.0) {
            assert.fail(
              `Roundabout (${density}, seed=${seed}, t=${t.toFixed(2)}s): stopped vehicle #${v.id}(${v.routeId}) crept past yieldAtS (${frontS.toFixed(2)} > ${yieldAtS.toFixed(2)})`
            );
          }

          // Circulating vehicles inside the ring must never stall/deadlock or false-yield to waiting entrants
          const isCirculating = v.s > yieldAtS + 6.0 && r <= 20.5;
          if (isCirculating && v.speed < 1.5) {
            const dur = (slowStreak.get(v.id) ?? 0) + dt;
            slowStreak.set(v.id, dur);
            assert.ok(
              dur < 1.0,
              `Roundabout (${density}, seed=${seed}, t=${t.toFixed(2)}s): circulating #${v.id}(${v.routeId}, s=${v.s.toFixed(1)}, r=${r.toFixed(1)}) stalled (${v.speed.toFixed(2)} m/s) for ${dur.toFixed(2)}s`
            );
          } else {
            slowStreak.set(v.id, 0);
          }

          if (isCirculating && v.speed < 5.0 && v.accel < -0.5) {
            const hasNearbyCirculating = vehicles.some((other) => {
              if (other.id === v.id) return false;
              const oRoute = routeById.get(other.routeId);
              const oYieldAtS = oRoute.yieldRules[0].yieldAtS;
              const oR = Math.hypot(other.x, other.z);
              return other.s > oYieldAtS + 0.6 && oR <= 22.0 && distance2D(v.x, v.z, other.x, other.z) < 22.0;
            });
            if (!hasNearbyCirculating) {
              const dur = (falseSlowStreak.get(v.id) ?? 0) + dt;
              falseSlowStreak.set(v.id, dur);
              assert.ok(
                dur < 0.5,
                `Roundabout (${density}, seed=${seed}, t=${t.toFixed(2)}s): circulating #${v.id}(${v.routeId}) false-braked to ${v.speed.toFixed(2)} m/s for ${dur.toFixed(2)}s with no other circulating vehicle within 22m`
              );
            } else {
              falseSlowStreak.set(v.id, 0);
            }
          } else {
            falseSlowStreak.set(v.id, 0);
          }
        }
      }
    }

    assert.ok(sawYieldSlowdown, `Expected approaching AI vehicles to yield in roundabout (${density})`);
  }
});
