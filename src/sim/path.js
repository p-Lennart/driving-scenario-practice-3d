/**
 * Path geometry primitives, resampling, arc-length parameterization, and smooth signed curvature.
 * Zero external dependencies.
 */

import { angleDiff, clamp, distance2D, lerp, normalizeAngle, yawFromDir } from './math.js';

/**
 * Sample a straight line segment from (x0, z0) to (x1, z1).
 * @param {number} x0
 * @param {number} z0
 * @param {number} x1
 * @param {number} z1
 * @param {number} [step=1.0]
 * @returns {Array<{ x: number, z: number }>}
 */
export function linePoints(x0, z0, x1, z1, step = 1.0) {
  const dist = Math.hypot(x1 - x0, z1 - z0);
  if (dist < 1e-6) {
    return [{ x: x0, z: z0 }];
  }
  const n = Math.max(1, Math.ceil(dist / Math.max(1e-3, step)));
  const pts = [];
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    pts.push({
      x: lerp(x0, x1, t),
      z: lerp(z0, z1, t),
    });
  }
  return pts;
}

/**
 * Sample a circular arc in the XZ plane: x = cx + R*cos(a), z = cz + R*sin(a).
 * Decreasing angle (e.g. South +PI/2 -> East 0 -> North -PI/2) yields CCW circulation (+1/R curvature).
 * @param {number} cx
 * @param {number} cz
 * @param {number} radius
 * @param {number} startAngle
 * @param {number} endAngle
 * @param {number} [step=0.6]
 * @returns {Array<{ x: number, z: number }>}
 */
export function arcPoints(cx, cz, radius, startAngle, endAngle, step = 0.6) {
  const arcLen = Math.abs(endAngle - startAngle) * Math.abs(radius);
  if (arcLen < 1e-6) {
    return [
      {
        x: cx + radius * Math.cos(startAngle),
        z: cz + radius * Math.sin(startAngle),
      },
    ];
  }
  const n = Math.max(1, Math.ceil(arcLen / Math.max(1e-3, step)));
  const pts = [];
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    const a = startAngle + (endAngle - startAngle) * t;
    pts.push({
      x: cx + radius * Math.cos(a),
      z: cz + radius * Math.sin(a),
    });
  }
  return pts;
}

/**
 * Sample a cubic Bezier curve in XZ.
 * @param {{ x: number, z: number }} p0
 * @param {{ x: number, z: number }} p1
 * @param {{ x: number, z: number }} p2
 * @param {{ x: number, z: number }} p3
 * @param {number} [samples=32]
 * @returns {Array<{ x: number, z: number }>}
 */
export function cubicBezierPoints(p0, p1, p2, p3, samples = 32) {
  const n = Math.max(1, Math.round(samples));
  const pts = [];
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    const u = 1 - t;
    const u2 = u * u;
    const t2 = t * t;
    const b0 = u2 * u;
    const b1 = 3 * u2 * t;
    const b2 = 3 * u * t2;
    const b3 = t2 * t;
    pts.push({
      x: b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
      z: b0 * p0.z + b1 * p1.z + b2 * p2.z + b3 * p3.z,
    });
  }
  return pts;
}

/**
 * Concatenate an array of point arrays, deduplicating near-identical junction points.
 * @param {Array<Array<{ x: number, z: number }>>} segments
 * @param {number} [epsilon=1e-3]
 * @returns {Array<{ x: number, z: number }>}
 */
export function joinSegments(segments, epsilon = 1e-3) {
  const out = [];
  for (let s = 0; s < segments.length; s++) {
    const seg = segments[s];
    if (!seg || seg.length === 0) continue;
    for (let i = 0; i < seg.length; i++) {
      const pt = seg[i];
      if (out.length === 0) {
        out.push({ x: pt.x, z: pt.z });
      } else {
        const last = out[out.length - 1];
        if (distance2D(last.x, last.z, pt.x, pt.z) > epsilon) {
          out.push({ x: pt.x, z: pt.z });
        }
      }
    }
  }
  return out;
}

/**
 * Build an arc-length parameterized path with smooth yaw and filtered signed curvature.
 * @param {Array<{ x: number, z: number }>} points
 * @param {{ spacing?: number, curvatureWindowMeters?: number }} [options]
 */
export function createPath(points, options = {}) {
  const spacing = options.spacing ?? 0.5;
  const curvatureWindowMeters = options.curvatureWindowMeters ?? 3.5;

  // Deduplicate consecutive near-identical points
  const clean = [];
  for (let i = 0; i < points.length; i++) {
    const p = points[i];
    if (clean.length === 0 || distance2D(clean[clean.length - 1].x, clean[clean.length - 1].z, p.x, p.z) > 1e-5) {
      clean.push({ x: p.x, z: p.z });
    }
  }

  if (clean.length === 0) {
    throw new Error('createPath requires at least one point');
  }
  if (clean.length === 1) {
    const p = { x: clean[0].x, z: clean[0].z, s: 0, yaw: 0, curvature: 0 };
    return {
      length: 0,
      points: [p],
      sample: () => ({ ...p }),
      findNearestS: (x, z) => ({
        s: 0,
        dist: distance2D(x, z, p.x, p.z),
        x: p.x,
        z: p.z,
        yaw: 0,
      }),
    };
  }

  // Compute raw cumulative arc length
  const rawS = [0];
  let totalLen = 0;
  for (let i = 1; i < clean.length; i++) {
    totalLen += distance2D(clean[i - 1].x, clean[i - 1].z, clean[i].x, clean[i].z);
    rawS.push(totalLen);
  }

  // Evenly resample polyline
  const count = Math.max(2, Math.ceil(totalLen / Math.max(0.05, spacing)) + 1);
  const ds = totalLen / (count - 1);
  const resampled = new Array(count);

  let segIdx = 0;
  for (let i = 0; i < count; i++) {
    const targetS = i === count - 1 ? totalLen : i * ds;
    while (segIdx < clean.length - 2 && rawS[segIdx + 1] < targetS) {
      segIdx++;
    }
    const s0 = rawS[segIdx];
    const s1 = rawS[segIdx + 1];
    const segLen = s1 - s0;
    const t = segLen > 1e-9 ? clamp((targetS - s0) / segLen, 0, 1) : 0;
    resampled[i] = {
      x: lerp(clean[segIdx].x, clean[segIdx + 1].x, t),
      z: lerp(clean[segIdx].z, clean[segIdx + 1].z, t),
      s: targetS,
      yaw: 0,
      curvature: 0,
    };
  }

  // Compute heading yaw via central difference (forward/backward at endpoints)
  for (let i = 0; i < count; i++) {
    const prev = resampled[Math.max(0, i - 1)];
    const next = resampled[Math.min(count - 1, i + 1)];
    resampled[i].yaw = normalizeAngle(yawFromDir(next.x - prev.x, next.z - prev.z));
  }

  // Compute raw signed curvature d(yaw)/ds
  const rawCurvature = new Float64Array(count);
  for (let i = 0; i < count; i++) {
    if (i === 0) {
      rawCurvature[i] = angleDiff(resampled[1].yaw, resampled[0].yaw) / ds;
    } else if (i === count - 1) {
      rawCurvature[i] = angleDiff(resampled[count - 1].yaw, resampled[count - 2].yaw) / ds;
    } else {
      rawCurvature[i] = angleDiff(resampled[i + 1].yaw, resampled[i - 1].yaw) / (2 * ds);
    }
  }

  // Symmetric tent-weighted smoothing over ~curvatureWindowMeters so front wheels transition smoothly
  const halfWin = Math.max(1, Math.round((curvatureWindowMeters * 0.5) / ds));
  for (let i = 0; i < count; i++) {
    const start = Math.max(0, i - halfWin);
    const end = Math.min(count - 1, i + halfWin);
    let wSum = 0;
    let kSum = 0;
    for (let j = start; j <= end; j++) {
      const w = halfWin + 1 - Math.abs(j - i);
      wSum += w;
      kSum += w * rawCurvature[j];
    }
    resampled[i].curvature = wSum > 0 ? kSum / wSum : rawCurvature[i];
  }

  function sample(s) {
    const clampedS = clamp(s, 0, totalLen);
    if (totalLen <= 1e-9) {
      return { ...resampled[0] };
    }
    const idx = Math.min(count - 2, Math.floor(clampedS / ds));
    const p0 = resampled[idx];
    const p1 = resampled[idx + 1];
    const segLen = p1.s - p0.s;
    const t = segLen > 1e-9 ? clamp((clampedS - p0.s) / segLen, 0, 1) : 0;
    return {
      x: lerp(p0.x, p1.x, t),
      z: lerp(p0.z, p1.z, t),
      yaw: normalizeAngle(p0.yaw + angleDiff(p1.yaw, p0.yaw) * t),
      curvature: lerp(p0.curvature, p1.curvature, t),
      s: clampedS,
    };
  }

  function findNearestS(x, z) {
    let bestDistSq = Infinity;
    let bestS = 0;
    let bestX = resampled[0].x;
    let bestZ = resampled[0].z;
    let bestYaw = resampled[0].yaw;

    for (let i = 0; i < count - 1; i++) {
      const p0 = resampled[i];
      const p1 = resampled[i + 1];
      const dx = p1.x - p0.x;
      const dz = p1.z - p0.z;
      const lenSq = dx * dx + dz * dz;
      let t = 0;
      if (lenSq > 1e-12) {
        t = clamp(((x - p0.x) * dx + (z - p0.z) * dz) / lenSq, 0, 1);
      }
      const projX = p0.x + dx * t;
      const projZ = p0.z + dz * t;
      const ex = x - projX;
      const ez = z - projZ;
      const dSq = ex * ex + ez * ez;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestS = lerp(p0.s, p1.s, t);
        bestX = projX;
        bestZ = projZ;
        bestYaw = normalizeAngle(p0.yaw + angleDiff(p1.yaw, p0.yaw) * t);
      }
    }

    return {
      s: bestS,
      dist: Math.sqrt(bestDistSq),
      x: bestX,
      z: bestZ,
      yaw: bestYaw,
    };
  }

  return {
    length: totalLen,
    points: resampled,
    sample,
    findNearestS,
  };
}
