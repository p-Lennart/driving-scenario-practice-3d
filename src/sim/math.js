/**
 * Canonical math, coordinate, Ackermann steering, RNG, and 2D XZ geometry helpers.
 * Coordinate system: Three.js right-handed Y-up (+Y up, North = -Z, South = +Z, East = +X, West = -X).
 * Zero external dependencies.
 */

export const MPS_TO_MPH = 2.23693629;
export const MPH_TO_MPS = 1 / MPS_TO_MPH;
export const LANE_WIDTH = 3.6;

/**
 * Deterministic Mulberry32 PRNG returning floats in [0, 1).
 * @param {number} [seed=1]
 * @returns {() => number}
 */
export function createRng(seed = 1) {
  let a = seed >>> 0;
  return function next() {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * @param {number} v
 * @param {number} min
 * @param {number} max
 * @returns {number}
 */
export function clamp(v, min, max) {
  return v < min ? min : v > max ? max : v;
}

/**
 * @param {number} a
 * @param {number} b
 * @param {number} t
 * @returns {number}
 */
export function lerp(a, b, t) {
  return a + (b - a) * t;
}

/**
 * Wrap angle into [-PI, PI).
 * @param {number} a
 * @returns {number}
 */
export function normalizeAngle(a) {
  const twoPi = Math.PI * 2;
  let r = (a + Math.PI) % twoPi;
  if (r < 0) r += twoPi;
  return r - Math.PI;
}

/**
 * Signed shortest angular difference from current to target in [-PI, PI).
 * @param {number} target
 * @param {number} current
 * @returns {number}
 */
export function angleDiff(target, current) {
  return normalizeAngle(target - current);
}

/**
 * Unit forward vector in XZ plane for Three.js rotation.y = yaw (yaw=0 -> North -Z).
 * @param {number} yaw
 * @returns {{ x: number, z: number }}
 */
export function forwardFromYaw(yaw) {
  return {
    x: -Math.sin(yaw),
    z: -Math.cos(yaw),
  };
}

/**
 * Unit right vector in XZ plane for Three.js rotation.y = yaw (yaw=0 -> East +X).
 * @param {number} yaw
 * @returns {{ x: number, z: number }}
 */
export function rightFromYaw(yaw) {
  return {
    x: Math.cos(yaw),
    z: -Math.sin(yaw),
  };
}

/**
 * Heading yaw (radians, matching rotation.y) from a 2D XZ direction vector.
 * @param {number} dx
 * @param {number} dz
 * @returns {number}
 */
export function yawFromDir(dx, dz) {
  return Math.atan2(-dx, -dz);
}

/**
 * Ackermann front wheel steering angles (radians, +Y rotation = left turn).
 * @param {number} curvature
 * @param {number} wheelbase
 * @param {number} trackWidth
 * @param {number} [maxAngle=0.65]
 * @returns {{ left: number, right: number, center: number }}
 */
export function computeAckermannAngles(curvature, wheelbase, trackWidth, maxAngle = 0.65) {
  const left = clamp(
    Math.atan2(wheelbase * curvature, 1 - 0.5 * trackWidth * curvature),
    -maxAngle,
    maxAngle
  );
  const right = clamp(
    Math.atan2(wheelbase * curvature, 1 + 0.5 * trackWidth * curvature),
    -maxAngle,
    maxAngle
  );
  const center = clamp(Math.atan(wheelbase * curvature), -maxAngle, maxAngle);
  return { left, right, center };
}

/**
 * Euclidean distance in the XZ plane.
 * @param {number} ax
 * @param {number} az
 * @param {number} bx
 * @param {number} bz
 * @returns {number}
 */
export function distance2D(ax, az, bx, bz) {
  return Math.hypot(bx - ax, bz - az);
}

/**
 * Four ground-plane OBB corners in order: front-left, front-right, rear-right, rear-left.
 * @param {number} x
 * @param {number} z
 * @param {number} yaw
 * @param {number} length
 * @param {number} width
 * @returns {Array<{ x: number, z: number }>}
 */
export function getObbCorners(x, z, yaw, length, width) {
  const f = forwardFromYaw(yaw);
  const r = rightFromYaw(yaw);
  const hl = length * 0.5;
  const hw = width * 0.5;
  return [
    { x: x + f.x * hl - r.x * hw, z: z + f.z * hl - r.z * hw },
    { x: x + f.x * hl + r.x * hw, z: z + f.z * hl + r.z * hw },
    { x: x - f.x * hl + r.x * hw, z: z - f.z * hl + r.z * hw },
    { x: x - f.x * hl - r.x * hw, z: z - f.z * hl - r.z * hw },
  ];
}

/**
 * Separating Axis Theorem (SAT) collision test for two 2D oriented bounding boxes in XZ.
 * @param {{ x: number, z: number, yaw: number, length: number, width: number }} a
 * @param {{ x: number, z: number, yaw: number, length: number, width: number }} b
 * @param {number} [padding=0] Total clearance padding (added equally to half-extents of each box)
 * @returns {boolean}
 */
export function checkObbCollision(a, b, padding = 0) {
  const dx = b.x - a.x;
  const dz = b.z - a.z;
  const halfPad = padding * 0.5;

  const aHl = a.length * 0.5 + halfPad;
  const aHw = a.width * 0.5 + halfPad;
  const bHl = b.length * 0.5 + halfPad;
  const bHw = b.width * 0.5 + halfPad;

  // Quick bounding-circle rejection
  const maxDist = Math.hypot(aHl, aHw) + Math.hypot(bHl, bHw);
  if (dx * dx + dz * dz > maxDist * maxDist) {
    return false;
  }

  const af = forwardFromYaw(a.yaw);
  const ar = rightFromYaw(a.yaw);
  const bf = forwardFromYaw(b.yaw);
  const br = rightFromYaw(b.yaw);

  // Test 4 candidate separating axes: af, ar, bf, br
  const axes = [af, ar, bf, br];
  for (let i = 0; i < 4; i++) {
    const ux = axes[i].x;
    const uz = axes[i].z;
    const centerProj = Math.abs(dx * ux + dz * uz);
    const aProj =
      aHl * Math.abs(af.x * ux + af.z * uz) + aHw * Math.abs(ar.x * ux + ar.z * uz);
    const bProj =
      bHl * Math.abs(bf.x * ux + bf.z * uz) + bHw * Math.abs(br.x * ux + br.z * uz);
    if (centerProj > aProj + bProj) {
      return false;
    }
  }
  return true;
}

/**
 * Point-in-oriented-rectangle test in XZ plane.
 * @param {number} px
 * @param {number} pz
 * @param {{ x: number, z: number, yaw: number, width: number, length: number }} box
 * @returns {boolean}
 */
export function pointInBox(px, pz, box) {
  const dx = px - box.x;
  const dz = pz - box.z;
  const f = forwardFromYaw(box.yaw);
  const r = rightFromYaw(box.yaw);
  const localFwd = dx * f.x + dz * f.z;
  const localRight = dx * r.x + dz * r.z;
  return (
    Math.abs(localFwd) <= box.length * 0.5 && Math.abs(localRight) <= box.width * 0.5
  );
}
