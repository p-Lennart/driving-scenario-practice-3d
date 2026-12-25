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
      const engine = createTrafficEngine(scenario, { seed: meta.defaultSeed, density });
      const lightCtrl = createTrafficLightController(scenario.trafficLights);

      // Build stop-line lookup by routeId for red-light check
      const routeById = new Map(scenario.aiRoutes.map((r) => [r.id, r]));

      let maxVehiclesSeen = 0;
      let totalMovedDist = 0;
      let sawSignal = false;
      let sawSteeredWheels = false;
      let prevPos = new Map();

      // Track vehicles already past stop bar when light turned red
      const clearedBeforeRed = new Set();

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
    const rawEngine = createTrafficEngine(scenario, { seed: meta.defaultSeed, density: 'dense' });
    const sessionA = createSession({ scenarioId: meta.id, density: 'dense', seed: meta.defaultSeed });
    const sessionB = createSession({ scenarioId: meta.id, density: 'dense', seed: meta.defaultSeed });

    // Drive player aggressively in sessionA while keeping player idle in sessionB
    for (let i = 0; i < 180; i++) {
      rawEngine.step(1 / 60);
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
  // Collision test on right-on-red by driving straight into EW cross traffic
  const colSession = createSession({ scenarioId: 'right-on-red', density: 'dense', seed: 4201 });
  let collided = false;
  for (let i = 0; i < 600; i++) {
    const st = colSession.step({ gas: true }, 1 / 60);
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
      if (p.z > 13.5) {
        input = { gas: p.speed < 4.5 };
      } else if (p.speedMph > 0.25) {
        input = { brake: true };
      } else {
        stoppedDone = true;
      }
    } else if (p.z > 9.5) {
      // Check EB cross traffic gap near intersection
      const ebThreat = st.vehicles.some(
        (v) => v.z > 0 && v.x > -30 && v.x < 12 && Math.abs(v.yaw + Math.PI / 2) < 0.4
      );
      if (!ebThreat) {
        input = { gas: p.speed < 6.0 };
      } else {
        input = { brake: p.speed > 0.1 };
      }
    } else if (p.x < 14.0) {
      // Right turn arc toward (14, 5.4)
      input = steerToward(p, 18.0, 5.4, 7.5);
    } else {
      input = steerToward(p, 35.0, 5.4, 10.0);
    }
    passSess.step(input, dt);
  }

  const finalPass = passSess.getState();
  assert.equal(finalPass.status, 'completed', `Expected completed, got ${finalPass.status}`);
  assert.equal(finalPass.result.passedAll, true, JSON.stringify(finalPass.result.checks));

  // 2) Rolling stop on red (never slow below 0.5 mph behind stop bar) + no signal -> rule checks fail
  const failSess = createSession({ scenarioId: 'right-on-red', density: 'light', seed: 4201 });
  for (let i = 0; i < 1800; i++) {
    const st = failSess.getState();
    if (st.status !== 'running') break;
    const p = st.player;
    let input;
    if (p.z > 9.5) {
      input = { gas: p.speed < 5.0 }; // roll straight past stop bar without stopping
    } else if (p.x < 14.0) {
      input = steerToward(p, 18.0, 5.4, 7.5);
    } else {
      input = steerToward(p, 35.0, 5.4, 10.0);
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

  // 2) Wait out green/yellow until NS is RED (t > 22.5s), then enter without signal -> fails both checks
  const redSess = createSession({ scenarioId: 'unprotected-left', density: 'light', seed: 4202 });
  for (let i = 0; i < 1400; i++) {
    redSess.step({}, dt); // wait ~23.3s so NS is red
  }
  assert.equal(redSess.getState().lightStates.NS, 'red');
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
          const tx = 18.2 * Math.cos(lookA);
          const tz = 18.2 * Math.sin(lookA);
          input = steerToward(p, tx, tz, 8.0);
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
