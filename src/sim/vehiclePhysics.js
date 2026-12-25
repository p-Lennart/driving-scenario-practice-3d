/**
 * Player vehicle kinematic bicycle physics, braking/reverse gear state machine,
 * speed-sensitive steering, Ackermann wheel angles, and auto-cancelling turn signals.
 * Zero external dependencies.
 */

import {
  angleDiff,
  clamp,
  computeAckermannAngles,
  forwardFromYaw,
  normalizeAngle,
} from './math.js';

export const PLAYER_CAR_SPECS = {
  length: 4.5,
  width: 1.88,
  wheelbase: 2.74,
  trackWidth: 1.56,
  wheelRadius: 0.34,
  maxSpeedFwd: 35,
  maxSpeedRev: 8,
  accelRate: 5.5,
  brakeRate: 11.5,
  reverseAccel: 3.4,
  dragDecel: 1.4,
  maxSteerAngle: 0.58,
  steerRate: 2.4,
  steerReturnRate: 3.2,
  reverseHoldDelay: 0.38,
};

const SIGNAL_FLASH_HZ = 1.6;
const SIGNAL_PERIOD = 1 / SIGNAL_FLASH_HZ;

/**
 * Create initial player state from a spawn pose { x, z, yaw }.
 * @param {{ x: number, z: number, yaw: number }} spawn
 */
export function createPlayerState(spawn) {
  const yaw = normalizeAngle(spawn.yaw ?? 0);
  return {
    x: spawn.x,
    z: spawn.z,
    yaw,
    speed: 0,
    steerAngle: 0,
    wheelAngles: { left: 0, right: 0, center: 0 },
    wheelRoll: 0,
    gear: 'D',
    reverseHoldTimer: 0,
    signal: 'none',
    signalTimer: 0,
    signalFlashOn: false,
    signalCumYaw: 0,
    signalTurnReached: false,
    signalSteeredIntoTurn: false,
    signalCounterSteered: false,
    braking: false,
    throttle: false,
  };
}

/**
 * Toggle left or right turn signal. Toggles off if already on that side.
 * @param {ReturnType<typeof createPlayerState>} state
 * @param {'left' | 'right'} side
 */
export function togglePlayerSignal(state, side) {
  if (side !== 'left' && side !== 'right') return state;
  if (state.signal === side) {
    state.signal = 'none';
    state.signalTimer = 0;
    state.signalFlashOn = false;
    state.signalCumYaw = 0;
    state.signalTurnReached = false;
    state.signalSteeredIntoTurn = false;
    state.signalCounterSteered = false;
  } else {
    state.signal = side;
    state.signalTimer = 0;
    state.signalFlashOn = true;
    state.signalCumYaw = 0;
    state.signalTurnReached = false;
    state.signalSteeredIntoTurn = false;
    state.signalCounterSteered = false;
  }
  return state;
}

/**
 * Advance player vehicle physics by dt seconds.
 * @param {ReturnType<typeof createPlayerState>} state
 * @param {{ gas?: boolean, brake?: boolean, left?: boolean, right?: boolean }} input
 * @param {number} dt
 */
export function stepPlayerVehicle(state, input = {}, dt = 1 / 60) {
  if (dt <= 0) return state;

  const specs = PLAYER_CAR_SPECS;
  const gas = Boolean(input.gas);
  const brake = Boolean(input.brake);
  const left = Boolean(input.left);
  const right = Boolean(input.right);

  let braking = false;
  let throttle = false;

  // 1. Longitudinal speed, braking & hold-to-reverse gear logic
  if (gas && brake) {
    // Both pedals pressed -> emergency brake toward 0
    state.reverseHoldTimer = 0;
    braking = true;
    if (state.speed > 0) {
      state.speed = Math.max(0, state.speed - specs.brakeRate * dt);
    } else if (state.speed < 0) {
      state.speed = Math.min(0, state.speed + specs.brakeRate * dt);
    }
  } else if (gas) {
    state.gear = 'D';
    state.reverseHoldTimer = 0;
    if (state.speed < 0) {
      state.speed = Math.min(0, state.speed + specs.brakeRate * dt);
      braking = true;
    } else {
      state.speed = Math.min(specs.maxSpeedFwd, state.speed + specs.accelRate * dt);
      throttle = true;
    }
  } else if (brake) {
    if (state.gear === 'D') {
      if (state.speed >= 0.08) {
        state.speed = Math.max(0, state.speed - specs.brakeRate * dt);
        state.reverseHoldTimer = 0;
        braking = true;
      } else if (state.speed <= -0.08) {
        state.speed = Math.min(0, state.speed + specs.brakeRate * dt);
        state.reverseHoldTimer = 0;
        braking = true;
      } else {
        state.speed = 0;
        state.reverseHoldTimer += dt;
        braking = true;
        if (state.reverseHoldTimer >= specs.reverseHoldDelay) {
          state.gear = 'R';
        }
      }
    } else {
      // Gear 'R': accelerate backward
      state.speed = Math.max(-specs.maxSpeedRev, state.speed - specs.reverseAccel * dt);
      throttle = true;
    }
  } else {
    state.reverseHoldTimer = 0;
    if (state.speed > 0) {
      state.speed = Math.max(0, state.speed - specs.dragDecel * dt);
    } else if (state.speed < 0) {
      state.speed = Math.min(0, state.speed + specs.dragDecel * dt);
    }
  }

  state.braking = braking;
  state.throttle = throttle;

  // 2. Speed-sensitive steering (nimble at low speed, smooth at highway speeds)
  const absSpeed = Math.abs(state.speed);
  const maxSteerAtSpeed = Math.max(
    0.065,
    specs.maxSteerAngle / (1 + 0.0085 * absSpeed * absSpeed)
  );
  const effectiveSteerRate = specs.steerRate / (1 + 0.045 * absSpeed);

  const steerDir = (left ? 1 : 0) - (right ? 1 : 0);
  if (steerDir !== 0) {
    const target = steerDir * maxSteerAtSpeed;
    const step = effectiveSteerRate * dt;
    if (state.steerAngle < target) {
      state.steerAngle = Math.min(target, state.steerAngle + step);
    } else if (state.steerAngle > target) {
      state.steerAngle = Math.max(target, state.steerAngle - step);
    }
  } else {
    // Auto-center toward 0 when neither left nor right is held
    const retStep = specs.steerReturnRate * dt;
    if (state.steerAngle > 0) {
      state.steerAngle = Math.max(0, state.steerAngle - retStep);
    } else if (state.steerAngle < 0) {
      state.steerAngle = Math.min(0, state.steerAngle + retStep);
    }
  }
  state.steerAngle = clamp(state.steerAngle, -maxSteerAtSpeed, maxSteerAtSpeed);

  // 3. Rear-axle bicycle model mapped back to geometric center (x, z, yaw)
  const prevYaw = state.yaw;
  const L = specs.wheelbase;
  const f0 = forwardFromYaw(prevYaw);
  let rearX = state.x - L * 0.5 * f0.x;
  let rearZ = state.z - L * 0.5 * f0.z;

  const kappa = Math.tan(state.steerAngle) / L;
  const ds = state.speed * dt;
  const dyaw = ds * kappa;
  const yaw1 = normalizeAngle(prevYaw + dyaw);

  if (Math.abs(dyaw) > 1e-6 && Math.abs(kappa) > 1e-7) {
    rearX += (Math.cos(prevYaw + dyaw) - Math.cos(prevYaw)) / kappa;
    rearZ += (-Math.sin(prevYaw + dyaw) + Math.sin(prevYaw)) / kappa;
  } else {
    const fMid = forwardFromYaw(prevYaw + 0.5 * dyaw);
    rearX += fMid.x * ds;
    rearZ += fMid.z * ds;
  }

  const f1 = forwardFromYaw(yaw1);
  state.x = rearX + L * 0.5 * f1.x;
  state.z = rearZ + L * 0.5 * f1.z;
  state.yaw = yaw1;

  // 4. Ackermann front wheel angles & wheel rolling
  state.wheelAngles = computeAckermannAngles(
    kappa,
    specs.wheelbase,
    specs.trackWidth,
    specs.maxSteerAngle
  );
  state.wheelRoll += (state.speed * dt) / specs.wheelRadius;

  // 5. Turn signal flasher & auto-cancel
  if (state.signal !== 'none') {
    state.signalTimer += dt;
    state.signalFlashOn = (state.signalTimer % SIGNAL_PERIOD) < SIGNAL_PERIOD * 0.5;

    const frameYawDelta = angleDiff(state.yaw, prevYaw);
    state.signalCumYaw += frameYawDelta;
    const yawRate = Math.abs(frameYawDelta) / dt;

    if (Math.abs(state.signalCumYaw) > 0.75) {
      state.signalTurnReached = true;
    }

    if (
      state.signalTurnReached &&
      Math.abs(state.steerAngle) < 0.08 &&
      yawRate < 0.15
    ) {
      state.signal = 'none';
      state.signalTimer = 0;
      state.signalFlashOn = false;
      state.signalCumYaw = 0;
      state.signalTurnReached = false;
      state.signalSteeredIntoTurn = false;
      state.signalCounterSteered = false;
    } else if (absSpeed > 2) {
      const sign = state.signal === 'left' ? 1 : -1;
      if (state.steerAngle * sign > 0.04) {
        state.signalSteeredIntoTurn = true;
      }
      if (state.signalSteeredIntoTurn && state.steerAngle * sign < -0.03) {
        state.signalCounterSteered = true;
      }
      if (
        state.signalCounterSteered &&
        Math.abs(state.steerAngle) < 0.06 &&
        Math.abs(state.signalCumYaw) < 0.25 &&
        state.signalTimer > 0.8
      ) {
        state.signal = 'none';
        state.signalTimer = 0;
        state.signalFlashOn = false;
        state.signalCumYaw = 0;
        state.signalTurnReached = false;
        state.signalSteeredIntoTurn = false;
        state.signalCounterSteered = false;
      }
    }
  } else {
    state.signalFlashOn = false;
  }

  return state;
}
