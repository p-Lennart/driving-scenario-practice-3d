import * as THREE from 'three';
import { forwardFromYaw, rightFromYaw } from '../sim/math.js';

const GROUND_SIZE = 1200;

/**
 * Create a Three.js Shape in XZ mapped to Shape XY via (x, -z)
 * so rotating the resulting geometry by rotation.x = -Math.PI / 2
 * places it accurately in the XZ ground plane with +Y upward normal.
 */
function createXZShape(points) {
  const shape = new THREE.Shape();
  if (!points || points.length === 0) return shape;
  shape.moveTo(points[0].x, -points[0].z);
  for (let i = 1; i < points.length; i++) {
    shape.lineTo(points[i].x, -points[i].z);
  }
  shape.closePath();
  return shape;
}

/**
 * Build a flat ribbon BufferGeometry in the XZ plane along a polyline.
 * All triangles are wound CCW when viewed from +Y (normal = +Y).
 */
function createRibbonGeometry(points, width, y, offsetLateral = 0) {
  const n = points.length;
  if (n < 2) return null;

  const halfW = width * 0.5;
  const positions = new Float32Array(n * 2 * 3);
  const normals = new Float32Array(n * 2 * 3);
  const indices = [];

  for (let i = 0; i < n; i++) {
    const pPrev = points[Math.max(0, i - 1)];
    const pNext = points[Math.min(n - 1, i + 1)];

    let dx = pNext.x - pPrev.x;
    let dz = pNext.z - pPrev.z;
    let len = Math.hypot(dx, dz);
    if (len < 1e-6) {
      dx = 0;
      dz = -1;
      len = 1;
    }
    const fx = dx / len;
    const fz = dz / len;
    // Right-hand perpendicular in XZ when facing (fx, fz): (-fz, fx)
    let rx = -fz;
    let rz = fx;

    // Miter correction for sharp polyline corners
    if (i > 0 && i < n - 1) {
      const p0 = points[i - 1];
      const p1 = points[i];
      const p2 = points[i + 1];
      const d1x = p1.x - p0.x;
      const d1z = p1.z - p0.z;
      const l1 = Math.hypot(d1x, d1z) || 1;
      const d2x = p2.x - p1.x;
      const d2z = p2.z - p1.z;
      const l2 = Math.hypot(d2x, d2z) || 1;

      const r1x = -d1z / l1;
      const r1z = d1x / l1;
      const r2x = -d2z / l2;
      const r2z = d2x / l2;
      const mx = r1x + r2x;
      const mz = r1z + r2z;
      const mLen = Math.hypot(mx, mz);
      if (mLen > 0.25) {
        const ux = mx / mLen;
        const uz = mz / mLen;
        const dot = ux * r1x + uz * r1z;
        const scale = Math.min(2.0, 1 / Math.max(0.5, dot));
        rx = ux * scale;
        rz = uz * scale;
      }
    }

    const cx = points[i].x + rx * offsetLateral;
    const cz = points[i].z + rz * offsetLateral;

    const lx = cx - rx * halfW;
    const lz = cz - rz * halfW;
    const rpx = cx + rx * halfW;
    const rpz = cz + rz * halfW;

    const base = i * 6;
    positions[base] = lx;
    positions[base + 1] = y;
    positions[base + 2] = lz;
    positions[base + 3] = rpx;
    positions[base + 4] = y;
    positions[base + 5] = rpz;

    normals[base] = 0;
    normals[base + 1] = 1;
    normals[base + 2] = 0;
    normals[base + 3] = 0;
    normals[base + 4] = 1;
    normals[base + 5] = 0;
  }

  for (let i = 0; i < n - 1; i++) {
    const a = i * 2;
    const b = a + 1;
    const c = a + 2;
    const d = a + 3;
    // Left(i) -> Left(i+1) -> Right(i) gives +Y normal in XZ (since forward x right = -Y? Let's check: (0,0,-1) x (1,0,0) = (0,-1,0), so Left->Right->NextLeft gives +Y!)
    // Verify: L(i)=(-1,0,0), R(i)=(1,0,0), L(i+1)=(-1,0,-1).
    // (R(i)-L(i)) x (L(i+1)-L(i)) = (2,0,0) x (0,0,-1) = (0, +2, 0) -> +Y!
    indices.push(a, b, c, b, d, c);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
  geo.setIndex(indices);
  return geo;
}

/**
 * Sample dashed sub-polylines along a source polyline.
 */
function buildDashedSegments(points, dashLength = 3.0, gapLength = 4.5) {
  const segments = [];
  if (!points || points.length < 2) return segments;

  const period = dashLength + gapLength;
  let dist = 0;
  let currentDash = null;

  function addPt(pt) {
    if (!currentDash) currentDash = [];
    currentDash.push(pt);
  }

  function finishDash() {
    if (currentDash && currentDash.length >= 2) {
      segments.push(currentDash);
    }
    currentDash = null;
  }

  for (let i = 0; i < points.length - 1; i++) {
    const p0 = points[i];
    const p1 = points[i + 1];
    const segLen = Math.hypot(p1.x - p0.x, p1.z - p0.z);
    if (segLen < 1e-6) continue;

    let localS = 0;
    while (localS < segLen - 1e-6) {
      const globalS = dist + localS;
      const phase = globalS % period;
      const inDash = phase < dashLength - 1e-6;

      if (inDash) {
        const remDash = dashLength - phase;
        const step = Math.min(remDash, segLen - localS);
        const t0 = localS / segLen;
        const t1 = (localS + step) / segLen;
        if (!currentDash) {
          addPt({
            x: p0.x + (p1.x - p0.x) * t0,
            z: p0.z + (p1.z - p0.z) * t0,
          });
        }
        addPt({
          x: p0.x + (p1.x - p0.x) * t1,
          z: p0.z + (p1.z - p0.z) * t1,
        });
        localS += step;
        if (Math.abs(step - remDash) < 1e-5) {
          finishDash();
        }
      } else {
        const remGap = period - phase;
        const step = Math.min(remGap, segLen - localS);
        localS += step;
      }
    }
    dist += segLen;
  }
  finishDash();
  return segments;
}

/**
 * Create a flat XZ ShapeGeometry mesh for pavement symbols (arrows, chevrons, triangles).
 */
function createArrowShape(kind) {
  const shapes = [];

  if (kind === 'straight') {
    const s = new THREE.Shape();
    s.moveTo(-0.16, -1.6);
    s.lineTo(0.16, -1.6);
    s.lineTo(0.16, 0.55);
    s.lineTo(0.48, 0.55);
    s.lineTo(0, 1.6);
    s.lineTo(-0.48, 0.55);
    s.lineTo(-0.16, 0.55);
    s.closePath();
    shapes.push(s);
    return shapes;
  }

  if (kind === 'left' || kind === 'right') {
    const dir = kind === 'left' ? -1 : 1;
    const s = new THREE.Shape();
    // Shape X = world X, Shape Y = -world Z (so +Y is forward -Z)
    s.moveTo(-0.16 * dir, -1.55);
    s.lineTo(0.16 * dir, -1.55);
    s.lineTo(0.16 * dir, 0.32);
    s.lineTo(0.65 * dir, 0.72);
    s.lineTo(0.45 * dir, 1.05);
    s.lineTo(1.25 * dir, 1.05);
    s.lineTo(0.95 * dir, 0.25);
    s.lineTo(0.78 * dir, 0.45);
    s.lineTo(-0.16 * dir, -0.15);
    s.closePath();
    shapes.push(s);
    return shapes;
  }

  if (kind === 'straight-left' || kind === 'straight-right') {
    const dir = kind === 'straight-left' ? -1 : 1;
    // Straight arrow
    const s1 = new THREE.Shape();
    s1.moveTo(-0.15, -1.6);
    s1.lineTo(0.15, -1.6);
    s1.lineTo(0.15, 0.55);
    s1.lineTo(0.44, 0.55);
    s1.lineTo(0, 1.55);
    s1.lineTo(-0.44, 0.55);
    s1.lineTo(-0.15, 0.55);
    s1.closePath();
    shapes.push(s1);

    // Side branch
    const s2 = new THREE.Shape();
    s2.moveTo(0.12 * dir, -0.55);
    s2.lineTo(0.72 * dir, 0.05);
    s2.lineTo(0.55 * dir, 0.28);
    s2.lineTo(1.28 * dir, 0.35);
    s2.lineTo(0.98 * dir, -0.35);
    s2.lineTo(0.82 * dir, -0.16);
    s2.lineTo(0.12 * dir, -0.88);
    s2.closePath();
    shapes.push(s2);
    return shapes;
  }

  return shapes;
}

function createChevronShape(width = 1.9, thickness = 0.34, sweep = 0.85) {
  const hw = width * 0.5;
  const s = new THREE.Shape();
  s.moveTo(0, sweep * 0.5 + thickness * 0.5);
  s.lineTo(hw, -sweep * 0.5 + thickness * 0.5);
  s.lineTo(hw, -sweep * 0.5 - thickness * 0.5);
  s.lineTo(0, sweep * 0.5 - thickness * 0.5);
  s.lineTo(-hw, -sweep * 0.5 - thickness * 0.5);
  s.lineTo(-hw, -sweep * 0.5 + thickness * 0.5);
  s.closePath();
  return s;
}

/**
 * Build the 3D environment for a scenario: flat ground, crisp roads & markings,
 * islands/curbs, target zone highlight, and overhead mast-arm traffic lights.
 */
export function buildScenarioWorld(scenario) {
  const group = new THREE.Group();
  const geometries = [];
  const materials = [];
  const textures = [];

  const trackGeo = (g) => {
    geometries.push(g);
    return g;
  };
  const trackMat = (m) => {
    materials.push(m);
    return m;
  };
  const trackTex = (t) => {
    textures.push(t);
    return t;
  };

  // 1. Minimal muted flat ground plane at y = 0.0
  const groundGeo = trackGeo(new THREE.PlaneGeometry(GROUND_SIZE, GROUND_SIZE));
  const groundMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x353d36,
      roughness: 0.96,
      metalness: 0.0,
    })
  );
  const groundMesh = new THREE.Mesh(groundGeo, groundMat);
  groundMesh.rotation.x = -Math.PI / 2;
  groundMesh.position.y = 0.0;
  group.add(groundMesh);

  // 2. Asphalt surfaces layered tightly around y = 0.015 (micro-offsets prevent coplanar Z-fighting)
  const asphaltMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x26292e,
      roughness: 0.92,
      metalness: 0.04,
    })
  );

  const roadSpec = scenario.roadSpec || {};
  let asphaltLayerIdx = 0;
  const nextAsphaltY = () => 0.014 + (asphaltLayerIdx++ % 16) * 0.00025;

  for (const rect of roadSpec.asphaltRects || []) {
    const geo = trackGeo(new THREE.PlaneGeometry(rect.width, rect.length));
    const mesh = new THREE.Mesh(geo, asphaltMat);
    mesh.rotation.order = 'YXZ';
    mesh.rotation.set(-Math.PI / 2, rect.yaw || 0, 0);
    mesh.position.set(rect.x, nextAsphaltY(), rect.z);
    group.add(mesh);
  }

  for (const poly of roadSpec.asphaltPolygons || []) {
    if (!poly.points || poly.points.length < 3) continue;
    const shape = createXZShape(poly.points);
    const geo = trackGeo(new THREE.ShapeGeometry(shape));
    const mesh = new THREE.Mesh(geo, asphaltMat);
    mesh.rotation.x = -Math.PI / 2;
    mesh.position.y = nextAsphaltY();
    group.add(mesh);
  }

  for (const ring of roadSpec.asphaltRings || []) {
    const geo = trackGeo(new THREE.RingGeometry(ring.innerR, ring.outerR, 72));
    const mesh = new THREE.Mesh(geo, asphaltMat);
    mesh.rotation.x = -Math.PI / 2;
    mesh.position.set(ring.cx, nextAsphaltY(), ring.cz);
    group.add(mesh);
  }

  // 3. Islands & Curbs (y = 0.05..0.20)
  const curbConcreteMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x8f969e,
      roughness: 0.85,
      metalness: 0.05,
    })
  );
  const apronMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x675e56,
      roughness: 0.9,
      metalness: 0.04,
    })
  );
  const islandCapMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x425243,
      roughness: 0.94,
      metalness: 0.0,
    })
  );

  for (const isl of roadSpec.islands || []) {
    if (isl.type === 'circle') {
      const innerR = isl.radius;
      const apronR = isl.apronRadius || innerR;
      if (apronR > innerR) {
        // Outer mountable curb lip
        const lipGeo = trackGeo(new THREE.CylinderGeometry(apronR - 0.12, apronR, 0.04, 64));
        const lipMesh = new THREE.Mesh(lipGeo, curbConcreteMat);
        lipMesh.position.set(isl.cx, 0.035, isl.cz);
        group.add(lipMesh);

        // Sloped truck apron frustum
        const apronGeo = trackGeo(new THREE.CylinderGeometry(innerR, apronR - 0.12, 0.055, 64));
        const apronMesh = new THREE.Mesh(apronGeo, apronMat);
        apronMesh.position.set(isl.cx, 0.068, isl.cz);
        group.add(apronMesh);
      }

      // Central raised curb cylinder + muted green top cap
      const curbGeo = trackGeo(new THREE.CylinderGeometry(innerR - 0.05, innerR + 0.08, 0.12, 64));
      const curbMesh = new THREE.Mesh(curbGeo, curbConcreteMat);
      curbMesh.position.set(isl.cx, 0.135, isl.cz);
      group.add(curbMesh);

      const capGeo = trackGeo(new THREE.CircleGeometry(Math.max(0.5, innerR - 0.35), 64));
      const capMesh = new THREE.Mesh(capGeo, islandCapMat);
      capMesh.rotation.x = -Math.PI / 2;
      capMesh.position.set(isl.cx, 0.197, isl.cz);
      group.add(capMesh);
    } else if (isl.type === 'polygon' && isl.points && isl.points.length >= 3) {
      const shape = createXZShape(isl.points);
      const extGeo = trackGeo(
        new THREE.ExtrudeGeometry(shape, {
          depth: 0.12,
          bevelEnabled: true,
          bevelThickness: 0.02,
          bevelSize: 0.05,
          bevelSegments: 1,
        })
      );
      const mesh = new THREE.Mesh(extGeo, curbConcreteMat);
      mesh.rotation.x = -Math.PI / 2;
      mesh.position.y = 0.02;
      group.add(mesh);
    }
  }

  // 4. Crisp Road Markings at y = 0.028..0.030
  const whitePaintMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0xebeff4,
      emissive: 0xebeff4,
      emissiveIntensity: 0.08,
      roughness: 0.72,
      metalness: 0.0,
    })
  );
  const yellowPaintMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0xe7b834,
      emissive: 0xe7b834,
      emissiveIntensity: 0.08,
      roughness: 0.72,
      metalness: 0.0,
    })
  );

  for (const line of roadSpec.lines || []) {
    if (!line.points || line.points.length < 2) continue;

    if (line.type === 'solid-white') {
      const geo = createRibbonGeometry(line.points, line.width || 0.16, 0.028);
      if (geo) group.add(new THREE.Mesh(trackGeo(geo), whitePaintMat));
    } else if (line.type === 'stop-bar') {
      const geo = createRibbonGeometry(line.points, line.width || 0.55, 0.0285);
      if (geo) group.add(new THREE.Mesh(trackGeo(geo), whitePaintMat));
    } else if (line.type === 'solid-yellow') {
      const geo = createRibbonGeometry(line.points, line.width || 0.16, 0.028);
      if (geo) group.add(new THREE.Mesh(trackGeo(geo), yellowPaintMat));
    } else if (line.type === 'double-yellow') {
      const w = line.width || 0.13;
      const gL = createRibbonGeometry(line.points, w, 0.028, -0.135);
      const gR = createRibbonGeometry(line.points, w, 0.028, 0.135);
      if (gL) group.add(new THREE.Mesh(trackGeo(gL), yellowPaintMat));
      if (gR) group.add(new THREE.Mesh(trackGeo(gR), yellowPaintMat));
    } else if (line.type === 'dashed-white') {
      const dashes = buildDashedSegments(line.points, line.dashLength || 3.0, line.gapLength || 4.5);
      const w = line.width || 0.16;
      for (const seg of dashes) {
        const geo = createRibbonGeometry(seg, w, 0.028);
        if (geo) group.add(new THREE.Mesh(trackGeo(geo), whitePaintMat));
      }
    }
  }

  // Continental zebra crosswalks
  for (const cw of roadSpec.crosswalks || []) {
    const dx = cw.x1 - cw.x0;
    const dz = cw.z1 - cw.z0;
    const cwLen = Math.hypot(dx, dz);
    if (cwLen < 0.5) continue;

    const ux = dx / cwLen;
    const uz = dz / cwLen;
    const yaw = Math.atan2(-ux, -uz);
    const stripeW = 0.55;
    const stripeL = cw.width || 2.4;
    const pitch = 1.15;
    const count = Math.max(2, Math.floor((cwLen - 0.6) / pitch) + 1);
    const startOff = (cwLen - (count - 1) * pitch) * 0.5;
    const stripeGeo = trackGeo(new THREE.PlaneGeometry(stripeW, stripeL));

    for (let i = 0; i < count; i++) {
      const s = startOff + i * pitch;
      const sx = cw.x0 + ux * s;
      const sz = cw.z0 + uz * s;
      const m = new THREE.Mesh(stripeGeo, whitePaintMat);
      m.rotation.order = 'YXZ';
      m.rotation.set(-Math.PI / 2, yaw, 0);
      m.position.set(sx, 0.0285, sz);
      group.add(m);
    }
  }

  // Pavement directional arrows
  const arrowGeoCache = new Map();
  for (const arr of roadSpec.arrows || []) {
    let geos = arrowGeoCache.get(arr.kind);
    if (!geos) {
      const shapes = createArrowShape(arr.kind);
      geos = shapes.map((s) => trackGeo(new THREE.ShapeGeometry(s)));
      arrowGeoCache.set(arr.kind, geos);
    }
    const holder = new THREE.Group();
    holder.position.set(arr.x, 0.029, arr.z);
    holder.rotation.y = arr.yaw || 0;
    for (const g of geos) {
      const m = new THREE.Mesh(g, whitePaintMat);
      m.rotation.x = -Math.PI / 2;
      holder.add(m);
    }
    group.add(holder);
  }

  // Yield shark's-teeth white triangles
  for (const yl of roadSpec.yieldLines || []) {
    const dx = yl.x1 - yl.x0;
    const dz = yl.z1 - yl.z0;
    const lineLen = Math.hypot(dx, dz);
    if (lineLen < 0.3) continue;

    const ux = dx / lineLen;
    const uz = dz / lineLen;
    const fwd = forwardFromYaw(yl.facingYaw || 0);

    const pitch = 0.62;
    const baseW = 0.42;
    const tipH = 0.62;
    const count = Math.max(1, Math.floor(lineLen / pitch));
    const startOffset = (lineLen - (count - 1) * pitch) * 0.5;

    const positions = [];
    const normals = [];
    for (let i = 0; i < count; i++) {
      const s = startOffset + i * pitch;
      const cx = yl.x0 + ux * s;
      const cz = yl.z0 + uz * s;

      const b0x = cx - ux * (baseW * 0.5);
      const b0z = cz - uz * (baseW * 0.5);
      const b1x = cx + ux * (baseW * 0.5);
      const b1z = cz + uz * (baseW * 0.5);
      const tx = cx + fwd.x * tipH;
      const tz = cz + fwd.z * tipH;

      // Ensure +Y normal regardless of (ux, uz) vs fwd orientation
      const crossY = (b1z - b0z) * (tx - b0x) - (b1x - b0x) * (tz - b0z);
      if (crossY >= 0) {
        positions.push(b0x, 0.029, b0z, b1x, 0.029, b1z, tx, 0.029, tz);
      } else {
        positions.push(b0x, 0.029, b0z, tx, 0.029, tz, b1x, 0.029, b1z);
      }
      normals.push(0, 1, 0, 0, 1, 0, 0, 1, 0);
    }

    const triGeo = trackGeo(new THREE.BufferGeometry());
    triGeo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    triGeo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
    group.add(new THREE.Mesh(triGeo, whitePaintMat));
  }

  // Painted highway gore chevrons
  for (const gc of roadSpec.goreChevrons || []) {
    const fwd = forwardFromYaw(gc.yaw || 0);
    const rgt = rightFromYaw(gc.yaw || 0);
    const halfLen = (gc.length || 14) * 0.5;
    const spacing = gc.spacing || 2.8;
    const chevronShape = createChevronShape(gc.width || 2.0, 0.34, 0.9);
    const chevronGeo = trackGeo(new THREE.ShapeGeometry(chevronShape));

    // Side edge lines along gore
    const edgeL = [
      { x: gc.x - rgt.x * (gc.width * 0.5) - fwd.x * halfLen, z: gc.z - rgt.z * (gc.width * 0.5) - fwd.z * halfLen },
      { x: gc.x - rgt.x * (gc.width * 0.5) + fwd.x * halfLen, z: gc.z - rgt.z * (gc.width * 0.5) + fwd.z * halfLen },
    ];
    const edgeR = [
      { x: gc.x + rgt.x * (gc.width * 0.5) - fwd.x * halfLen, z: gc.z + rgt.z * (gc.width * 0.5) - fwd.z * halfLen },
      { x: gc.x + rgt.x * (gc.width * 0.5) + fwd.x * halfLen, z: gc.z + rgt.z * (gc.width * 0.5) + fwd.z * halfLen },
    ];
    const gEL = createRibbonGeometry(edgeL, 0.15, 0.029);
    const gER = createRibbonGeometry(edgeR, 0.15, 0.029);
    if (gEL) group.add(new THREE.Mesh(trackGeo(gEL), whitePaintMat));
    if (gER) group.add(new THREE.Mesh(trackGeo(gER), whitePaintMat));

    for (let s = -halfLen + 1.0; s <= halfLen - 1.0; s += spacing) {
      const m = new THREE.Mesh(chevronGeo, whitePaintMat);
      m.rotation.order = 'YXZ';
      m.rotation.set(-Math.PI / 2, gc.yaw || 0, 0);
      m.position.set(gc.x + fwd.x * s, 0.0295, gc.z + fwd.z * s);
      group.add(m);
    }
  }

  // 5. Target Zone Highlight (y = 0.035..0.037)
  const targetChevronMats = [];
  let targetFillMat = null;
  let targetBorderMat = null;

  if (scenario.targetZone) {
    const tz = scenario.targetZone;
    const tzGroup = new THREE.Group();
    tzGroup.position.set(tz.x, 0, tz.z);
    tzGroup.rotation.y = tz.yaw || 0;
    group.add(tzGroup);

    const fillGeo = trackGeo(new THREE.PlaneGeometry(tz.width, tz.length));
    targetFillMat = trackMat(
      new THREE.MeshBasicMaterial({
        color: 0x22c55e,
        transparent: true,
        opacity: 0.16,
        depthWrite: false,
      })
    );
    const fillMesh = new THREE.Mesh(fillGeo, targetFillMat);
    fillMesh.rotation.x = -Math.PI / 2;
    fillMesh.position.y = 0.035;
    tzGroup.add(fillMesh);

    // Crisp glowing perimeter frame
    targetBorderMat = trackMat(
      new THREE.MeshStandardMaterial({
        color: 0x4ade80,
        emissive: 0x22c55e,
        emissiveIntensity: 1.5,
        roughness: 0.4,
      })
    );
    const bw = 0.18;
    const hw = tz.width * 0.5;
    const hl = tz.length * 0.5;
    const borderParts = [
      { w: tz.width, l: bw, x: 0, z: -hl },
      { w: tz.width, l: bw, x: 0, z: hl },
      { w: bw, l: tz.length, x: -hw, z: 0 },
      { w: bw, l: tz.length, x: hw, z: 0 },
    ];
    for (const bp of borderParts) {
      const bGeo = trackGeo(new THREE.PlaneGeometry(bp.w, bp.l));
      const bMesh = new THREE.Mesh(bGeo, targetBorderMat);
      bMesh.rotation.x = -Math.PI / 2;
      bMesh.position.set(bp.x, 0.036, bp.z);
      tzGroup.add(bMesh);
    }

    // Target lane chevrons
    const tChevShape = createChevronShape(Math.min(2.4, tz.width * 0.55), 0.36, 1.0);
    const tChevGeo = trackGeo(new THREE.ShapeGeometry(tChevShape));
    for (const chev of tz.chevrons || []) {
      const cMat = trackMat(
        new THREE.MeshStandardMaterial({
          color: 0x6ee7b7,
          emissive: 0x10b981,
          emissiveIntensity: 1.8,
          transparent: true,
          opacity: 0.9,
          roughness: 0.3,
        })
      );
      targetChevronMats.push(cMat);
      const cMesh = new THREE.Mesh(tChevGeo, cMat);
      cMesh.rotation.order = 'YXZ';
      cMesh.rotation.set(-Math.PI / 2, chev.yaw || 0, 0);
      cMesh.position.set(chev.x, 0.037, chev.z);
      group.add(cMesh);
    }
  }

  // 6. US Overhead Mast-Arm Traffic Light Fixtures
  const poleMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x525a63,
      roughness: 0.48,
      metalness: 0.65,
    })
  );
  const housingMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1c1f24,
      roughness: 0.6,
      metalness: 0.25,
    })
  );
  const visorMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x111317,
      roughness: 0.7,
      metalness: 0.15,
    })
  );

  // Helpers for crisp CanvasTexture arrow lenses & pedestrian signals
  function createArrowLensTexture(fillHex, active) {
    const canvas = document.createElement('canvas');
    canvas.width = 128;
    canvas.height = 128;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = '#0a0d11';
    ctx.fillRect(0, 0, 128, 128);

    // Circular lens disc background
    ctx.beginPath();
    ctx.arc(64, 64, 58, 0, Math.PI * 2);
    ctx.fillStyle = active ? '#0d1912' : '#080b0e';
    ctx.fill();
    ctx.lineWidth = 4;
    ctx.strokeStyle = active ? fillHex : '#1e242c';
    ctx.stroke();

    // Left-pointing arrow (tip at x = 20 -> u = 0 -> Driver's LEFT when plane rotated PI around Y)
    ctx.save();
    if (active) {
      ctx.shadowColor = fillHex;
      ctx.shadowBlur = 18;
    }
    ctx.fillStyle = fillHex;
    ctx.beginPath();
    ctx.moveTo(20, 64);
    ctx.lineTo(58, 26);
    ctx.lineTo(58, 48);
    ctx.lineTo(106, 48);
    ctx.lineTo(106, 80);
    ctx.lineTo(58, 80);
    ctx.lineTo(58, 102);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    const tex = trackTex(new THREE.CanvasTexture(canvas));
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    return tex;
  }

  function createPedestrianSignalTexture(mode) {
    const canvas = document.createElement('canvas');
    canvas.width = 128;
    canvas.height = 128;
    const ctx = canvas.getContext('2d');

    ctx.fillStyle = '#090b0f';
    ctx.fillRect(0, 0, 128, 128);
    ctx.strokeStyle = '#1f252e';
    ctx.lineWidth = 4;
    ctx.strokeRect(4, 4, 120, 120);

    if (mode === 'walk') {
      ctx.save();
      ctx.shadowColor = '#ffffff';
      ctx.shadowBlur = 12;
      ctx.fillStyle = '#f8fafc';
      ctx.strokeStyle = '#f8fafc';
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';

      // Head
      ctx.beginPath();
      ctx.arc(68, 26, 10, 0, Math.PI * 2);
      ctx.fill();

      // Torso
      ctx.lineWidth = 12;
      ctx.beginPath();
      ctx.moveTo(64, 40);
      ctx.lineTo(58, 72);
      ctx.stroke();

      // Arms swinging
      ctx.lineWidth = 8;
      ctx.beginPath();
      ctx.moveTo(62, 46);
      ctx.lineTo(42, 64);
      ctx.moveTo(62, 46);
      ctx.lineTo(86, 62);
      ctx.stroke();

      // Legs striding
      ctx.lineWidth = 10;
      ctx.beginPath();
      ctx.moveTo(58, 72);
      ctx.lineTo(42, 106);
      ctx.moveTo(58, 72);
      ctx.lineTo(82, 104);
      ctx.stroke();
      ctx.restore();
    } else if (mode === 'dont-walk') {
      ctx.save();
      ctx.shadowColor = '#ff5a1f';
      ctx.shadowBlur = 14;
      ctx.fillStyle = '#ff5a1f';

      // Palm
      ctx.beginPath();
      ctx.roundRect(44, 54, 40, 44, 10);
      ctx.fill();

      // Four fingers + thumb
      const fingers = [
        { x: 44, y: 24, w: 8, h: 34 },
        { x: 54.5, y: 18, w: 8, h: 40 },
        { x: 65, y: 20, w: 8, h: 38 },
        { x: 75.5, y: 27, w: 8, h: 31 },
      ];
      for (const f of fingers) {
        ctx.beginPath();
        ctx.roundRect(f.x, f.y, f.w, f.h, 4);
        ctx.fill();
      }

      // Thumb
      ctx.save();
      ctx.translate(38, 72);
      ctx.rotate(-0.45);
      ctx.beginPath();
      ctx.roundRect(-4, -14, 9, 26, 4);
      ctx.fill();
      ctx.restore();
      ctx.restore();
    }

    const tex = trackTex(new THREE.CanvasTexture(canvas));
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    return tex;
  }

  const arrowTextures = {
    greenActive: createArrowLensTexture('#22ff66', true),
    greenDim: createArrowLensTexture('#0d2c17', false),
    yellowActive: createArrowLensTexture('#ffcc22', true),
    yellowDim: createArrowLensTexture('#2c220a', false),
  };

  const pedTextures = {
    walk: createPedestrianSignalTexture('walk'),
    dontWalk: createPedestrianSignalTexture('dont-walk'),
    off: createPedestrianSignalTexture('off'),
  };

  // Per-light-group lens materials & dynamic head updaters
  const groupLensMats = new Map();
  function getLensMats(lightGroup) {
    if (!groupLensMats.has(lightGroup)) {
      const red = trackMat(
        new THREE.MeshStandardMaterial({
          color: 0x3a1010,
          emissive: 0xff2222,
          emissiveIntensity: 0.08,
          roughness: 0.25,
        })
      );
      const yellow = trackMat(
        new THREE.MeshStandardMaterial({
          color: 0x3a2e0c,
          emissive: 0xffb800,
          emissiveIntensity: 0.08,
          roughness: 0.25,
        })
      );
      const green = trackMat(
        new THREE.MeshStandardMaterial({
          color: 0x0c3318,
          emissive: 0x18e858,
          emissiveIntensity: 0.08,
          roughness: 0.25,
        })
      );
      groupLensMats.set(lightGroup, { red, yellow, green });
    }
    return groupLensMats.get(lightGroup);
  }

  const arrowGroupMats = new Map();
  function getArrowMats(lightGroup) {
    if (!arrowGroupMats.has(lightGroup)) {
      const red = trackMat(
        new THREE.MeshStandardMaterial({
          color: 0x3a1010,
          emissive: 0xff2222,
          emissiveIntensity: 0.08,
          roughness: 0.25,
        })
      );
      const yellowArrow = trackMat(
        new THREE.MeshBasicMaterial({
          map: arrowTextures.yellowDim,
          toneMapped: false,
        })
      );
      const greenArrow = trackMat(
        new THREE.MeshBasicMaterial({
          map: arrowTextures.greenDim,
          toneMapped: false,
        })
      );
      arrowGroupMats.set(lightGroup, { red, yellowArrow, greenArrow });
    }
    return arrowGroupMats.get(lightGroup);
  }

  const pedGroupMats = new Map();
  function getPedMat(pedGroup) {
    if (!pedGroupMats.has(pedGroup)) {
      pedGroupMats.set(
        pedGroup,
        trackMat(
          new THREE.MeshBasicMaterial({
            map: pedTextures.dontWalk,
            toneMapped: false,
          })
        )
      );
    }
    return pedGroupMats.get(pedGroup);
  }

  const protectedPermissiveHeads = [];

  const housing3Geo = trackGeo(new THREE.BoxGeometry(0.42, 1.18, 0.34));
  const housing4Geo = trackGeo(new THREE.BoxGeometry(0.42, 1.54, 0.34));
  const lensGeo = trackGeo(new THREE.SphereGeometry(0.125, 16, 12));
  const arrowPlaneGeo = trackGeo(new THREE.PlaneGeometry(0.25, 0.25));
  const visorTopGeo = trackGeo(new THREE.BoxGeometry(0.32, 0.036, 0.14));
  const visorSideGeo = trackGeo(new THREE.BoxGeometry(0.032, 0.14, 0.07));
  const plinthGeo = trackGeo(new THREE.CylinderGeometry(0.28, 0.32, 0.35, 12));
  const poleGeo = trackGeo(new THREE.CylinderGeometry(0.11, 0.16, 6.25, 12));

  function addVisor(headGroup, ly) {
    const vTop = new THREE.Mesh(visorTopGeo, visorMat);
    vTop.position.set(0, ly + 0.135, -0.23);
    headGroup.add(vTop);

    const vLeft = new THREE.Mesh(visorSideGeo, visorMat);
    vLeft.position.set(-0.15, ly + 0.05, -0.205);
    headGroup.add(vLeft);

    const vRight = new THREE.Mesh(visorSideGeo, visorMat);
    vRight.position.set(0.15, ly + 0.05, -0.205);
    headGroup.add(vRight);
  }

  const fixtures = scenario.trafficLights?.fixtures || [];
  for (const fix of fixtures) {
    const { polePos, armEnd, heads, group: defaultGroup } = fix;

    // Concrete base + vertical pole
    const plinth = new THREE.Mesh(plinthGeo, curbConcreteMat);
    plinth.position.set(polePos.x, 0.175, polePos.z);
    group.add(plinth);

    const pole = new THREE.Mesh(poleGeo, poleMat);
    pole.position.set(polePos.x, 3.125, polePos.z);
    group.add(pole);

    // Horizontal mast arm at y = 5.98 from polePos to armEnd
    const armDx = armEnd.x - polePos.x;
    const armDz = armEnd.z - polePos.z;
    const armLen = Math.hypot(armDx, armDz);
    if (armLen > 0.1) {
      const armGeo = trackGeo(new THREE.CylinderGeometry(0.075, 0.105, armLen, 10));
      const armMesh = new THREE.Mesh(armGeo, poleMat);
      armMesh.position.set((polePos.x + armEnd.x) * 0.5, 5.98, (polePos.z + armEnd.z) * 0.5);
      const armDir = new THREE.Vector3(armDx / armLen, 0, armDz / armLen);
      armMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), armDir);
      group.add(armMesh);
    }

    // Signal heads along the mast arm (local -Z faces approaching drivers)
    for (const head of heads || []) {
      const headType = head.type || 'ball-3';
      const headGroup = new THREE.Group();
      const hy = head.y ?? 5.6;
      headGroup.position.set(head.x, hy, head.z);
      headGroup.rotation.y = head.facingYaw || 0;

      const is4Lens = headType === 'left-protected-permissive';
      const housingTopOffset = is4Lens ? 0.77 : 0.59;
      const hangerH = Math.max(0.15, 5.98 - (hy + housingTopOffset) + 0.15);
      const hangerGeo = trackGeo(new THREE.CylinderGeometry(0.035, 0.035, hangerH, 8));
      const hanger = new THREE.Mesh(hangerGeo, poleMat);
      hanger.position.set(0, housingTopOffset + hangerH * 0.5 - 0.1, 0);
      headGroup.add(hanger);

      const housing = new THREE.Mesh(is4Lens ? housing4Geo : housing3Geo, housingMat);
      headGroup.add(housing);

      if (headType === 'left-arrow-3') {
        const aMats = getArrowMats(head.group || defaultGroup);
        const redLens = new THREE.Mesh(lensGeo, aMats.red);
        redLens.scale.set(1, 1, 0.35);
        redLens.position.set(0, 0.35, -0.17);
        headGroup.add(redLens);
        addVisor(headGroup, 0.35);

        const yMesh = new THREE.Mesh(arrowPlaneGeo, aMats.yellowArrow);
        yMesh.rotation.y = Math.PI;
        yMesh.position.set(0, 0.0, -0.175);
        headGroup.add(yMesh);
        addVisor(headGroup, 0.0);

        const gMesh = new THREE.Mesh(arrowPlaneGeo, aMats.greenArrow);
        gMesh.rotation.y = Math.PI;
        gMesh.position.set(0, -0.35, -0.175);
        headGroup.add(gMesh);
        addVisor(headGroup, -0.35);
      } else if (headType === 'left-protected-permissive') {
        const throughGroup = head.group || defaultGroup;
        const leftGroup = head.leftGroup || `${throughGroup}_LEFT`;
        const redMat = trackMat(
          new THREE.MeshStandardMaterial({
            color: 0x3a1010,
            emissive: 0xff2222,
            emissiveIntensity: 0.08,
            roughness: 0.25,
          })
        );
        const greenBallMat = trackMat(
          new THREE.MeshStandardMaterial({
            color: 0x0c3318,
            emissive: 0x18e858,
            emissiveIntensity: 0.08,
            roughness: 0.25,
          })
        );
        const yellowArrowMat = trackMat(
          new THREE.MeshBasicMaterial({
            map: arrowTextures.yellowDim,
            toneMapped: false,
          })
        );
        const greenArrowMat = trackMat(
          new THREE.MeshBasicMaterial({
            map: arrowTextures.greenDim,
            toneMapped: false,
          })
        );

        const redLens = new THREE.Mesh(lensGeo, redMat);
        redLens.scale.set(1, 1, 0.35);
        redLens.position.set(0, 0.525, -0.17);
        headGroup.add(redLens);
        addVisor(headGroup, 0.525);

        const yArrowMesh = new THREE.Mesh(arrowPlaneGeo, yellowArrowMat);
        yArrowMesh.rotation.y = Math.PI;
        yArrowMesh.position.set(0, 0.175, -0.175);
        headGroup.add(yArrowMesh);
        addVisor(headGroup, 0.175);

        const gBallLens = new THREE.Mesh(lensGeo, greenBallMat);
        gBallLens.scale.set(1, 1, 0.35);
        gBallLens.position.set(0, -0.175, -0.17);
        headGroup.add(gBallLens);
        addVisor(headGroup, -0.175);

        const gArrowMesh = new THREE.Mesh(arrowPlaneGeo, greenArrowMat);
        gArrowMesh.rotation.y = Math.PI;
        gArrowMesh.position.set(0, -0.525, -0.175);
        headGroup.add(gArrowMesh);
        addVisor(headGroup, -0.525);

        protectedPermissiveHeads.push({
          throughGroup,
          leftGroup,
          redMat,
          greenBallMat,
          yellowArrowMat,
          greenArrowMat,
        });
      } else {
        const lensMats = getLensMats(head.group || defaultGroup);
        const lensOffsets = [
          { y: 0.35, mat: lensMats.red },
          { y: 0.0, mat: lensMats.yellow },
          { y: -0.35, mat: lensMats.green },
        ];
        for (const lo of lensOffsets) {
          const lens = new THREE.Mesh(lensGeo, lo.mat);
          lens.scale.set(1, 1, 0.35);
          lens.position.set(0, lo.y, -0.17);
          headGroup.add(lens);
          addVisor(headGroup, lo.y);
        }
      }

      group.add(headGroup);
    }
  }

  // Corner Pedestrian Signal Fixtures
  const pedFixtures = scenario.trafficLights?.pedestrianFixtures || [];
  if (pedFixtures.length > 0) {
    const pedPoleGeo = trackGeo(new THREE.CylinderGeometry(0.055, 0.07, 2.65, 8));
    const pedHousingGeo = trackGeo(new THREE.BoxGeometry(0.38, 0.38, 0.24));
    const pedFaceGeo = trackGeo(new THREE.PlaneGeometry(0.32, 0.32));
    const pedVisorGeo = trackGeo(new THREE.BoxGeometry(0.34, 0.03, 0.12));

    for (const pf of pedFixtures) {
      const pfGroup = new THREE.Group();
      const py = pf.y ?? 2.6;
      pfGroup.position.set(pf.x, py, pf.z);
      pfGroup.rotation.y = pf.facingYaw || 0;

      const poleMesh = new THREE.Mesh(pedPoleGeo, poleMat);
      poleMesh.position.set(0, 1.325 - py, 0);
      pfGroup.add(poleMesh);

      const boxMesh = new THREE.Mesh(pedHousingGeo, housingMat);
      pfGroup.add(boxMesh);

      const faceMat = getPedMat(pf.group || 'PED_EW');
      const faceMesh = new THREE.Mesh(pedFaceGeo, faceMat);
      faceMesh.rotation.y = Math.PI;
      faceMesh.position.set(0, 0, -0.125);
      pfGroup.add(faceMesh);

      const visorMesh = new THREE.Mesh(pedVisorGeo, visorMat);
      visorMesh.position.set(0, 0.185, -0.18);
      pfGroup.add(visorMesh);

      group.add(pfGroup);
    }
  }

  function updateTrafficLights(lightStates, timeSec = 0) {
    if (!lightStates) return;

    for (const [lightGroup, mats] of groupLensMats.entries()) {
      const state = lightStates[lightGroup] || 'red';
      const isRed = state === 'red';
      const isYellow = state === 'yellow';
      const isGreen = state === 'green';

      mats.red.emissiveIntensity = isRed ? 2.8 : 0.08;
      mats.red.color.setHex(isRed ? 0xff4444 : 0x3a1010);

      mats.yellow.emissiveIntensity = isYellow ? 2.8 : 0.08;
      mats.yellow.color.setHex(isYellow ? 0xffcc22 : 0x3a2e0c);

      mats.green.emissiveIntensity = isGreen ? 2.8 : 0.08;
      mats.green.color.setHex(isGreen ? 0x22ff66 : 0x0c3318);
    }

    for (const [lightGroup, aMats] of arrowGroupMats.entries()) {
      const state = lightStates[lightGroup] || 'red';
      const isRed = state === 'red';
      const isYellow = state === 'yellow';
      const isGreen = state === 'green';

      aMats.red.emissiveIntensity = isRed ? 2.8 : 0.08;
      aMats.red.color.setHex(isRed ? 0xff4444 : 0x3a1010);

      aMats.yellowArrow.map = isYellow ? arrowTextures.yellowActive : arrowTextures.yellowDim;
      aMats.greenArrow.map = isGreen ? arrowTextures.greenActive : arrowTextures.greenDim;
    }

    for (let i = 0; i < protectedPermissiveHeads.length; i++) {
      const h = protectedPermissiveHeads[i];
      const tState = lightStates[h.throughGroup] || 'red';
      const lState = lightStates[h.leftGroup] || 'red';

      const redOn = lState === 'red';
      const gBallOn = tState === 'green' || lState === 'permissive';
      const yArrowOn = lState === 'yellow';
      const gArrowOn = lState === 'green';

      h.redMat.emissiveIntensity = redOn ? 2.8 : 0.08;
      h.redMat.color.setHex(redOn ? 0xff4444 : 0x3a1010);

      h.greenBallMat.emissiveIntensity = gBallOn ? 2.8 : 0.08;
      h.greenBallMat.color.setHex(gBallOn ? 0x22ff66 : 0x0c3318);

      h.yellowArrowMat.map = yArrowOn ? arrowTextures.yellowActive : arrowTextures.yellowDim;
      h.greenArrowMat.map = gArrowOn ? arrowTextures.greenActive : arrowTextures.greenDim;
    }

    const flashShow = Math.floor(timeSec * 2.5) % 2 === 0;
    for (const [pedGroup, mat] of pedGroupMats.entries()) {
      const state = lightStates[pedGroup] || 'dont-walk';
      if (state === 'walk') {
        mat.map = pedTextures.walk;
      } else if (state === 'flashing-dont-walk') {
        mat.map = flashShow ? pedTextures.dontWalk : pedTextures.off;
      } else {
        mat.map = pedTextures.dontWalk;
      }
    }
  }

  function updateTargetHighlight(timeSec = 0) {
    if (targetFillMat) {
      targetFillMat.opacity = 0.14 + 0.06 * Math.sin(timeSec * 3.0);
    }
    if (targetBorderMat) {
      targetBorderMat.emissiveIntensity = 1.35 + 0.45 * Math.sin(timeSec * 3.0);
    }
    for (let i = 0; i < targetChevronMats.length; i++) {
      const wave = 0.5 + 0.5 * Math.sin(timeSec * 4.2 - i * 1.1);
      targetChevronMats[i].emissiveIntensity = 1.0 + wave * 1.4;
      targetChevronMats[i].opacity = 0.65 + wave * 0.35;
    }
  }

  function dispose() {
    for (let i = 0; i < geometries.length; i++) {
      geometries[i].dispose();
    }
    for (let i = 0; i < materials.length; i++) {
      materials[i].dispose();
    }
    for (let i = 0; i < textures.length; i++) {
      textures[i].dispose();
    }
  }

  return {
    group,
    updateTrafficLights,
    updateTargetHighlight,
    dispose,
  };
}
