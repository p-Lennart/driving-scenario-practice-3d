import * as THREE from 'three';
import { CABIN_SPECS } from '../sim/cabinSpecs.js';

const UP = new THREE.Vector3(0, 1, 0);

function createBeam(p0, p1, width, depth, material) {
  const v0 = new THREE.Vector3(p0[0], p0[1], p0[2]);
  const v1 = new THREE.Vector3(p1[0], p1[1], p1[2]);
  const dir = v1.clone().sub(v0);
  const length = dir.length();
  const geo = new THREE.BoxGeometry(width, length, depth);
  const mesh = new THREE.Mesh(geo, material);
  mesh.position.copy(v0).add(v1).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(UP, dir.normalize());
  return mesh;
}

function orientPlusZToward(obj, pos, target) {
  const m = new THREE.Matrix4().lookAt(target, pos, UP);
  obj.quaternion.setFromRotationMatrix(m);
}

function orientCameraToward(cam, pos, target) {
  const m = new THREE.Matrix4().lookAt(pos, target, UP);
  cam.quaternion.setFromRotationMatrix(m);
}

function createMirrorPlaneGeometry(width, height) {
  const geo = new THREE.PlaneGeometry(width, height);
  const uv = geo.attributes.uv;
  for (let i = 0; i < uv.count; i++) {
    uv.setX(i, 1 - uv.getX(i));
  }
  uv.needsUpdate = true;
  return geo;
}

export function createPlayerInterior(renderer) {
  const group = new THREE.Group();
  const { driverEye, pillars, roof, floor, cluster, mirrors: mirrorSpecs } = CABIN_SPECS;
  const driverEyeLocal = new THREE.Vector3(driverEye.x, driverEye.y, driverEye.z);

  const disposables = {
    geometries: [],
    materials: [],
    renderTargets: [],
    textures: [],
  };

  const trackGeo = (g) => {
    disposables.geometries.push(g);
    return g;
  };
  const trackMat = (m) => {
    disposables.materials.push(m);
    return m;
  };

  const pillarMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1e242d,
      roughness: 0.85,
      metalness: 0.08,
    })
  );

  const roofMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x2b313c,
      roughness: 0.92,
      metalness: 0.04,
    })
  );

  const floorMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x161a21,
      roughness: 0.95,
      metalness: 0.03,
    })
  );

  const lowerTubMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1b2028,
      roughness: 0.88,
      metalness: 0.06,
    })
  );

  const housingMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x14171c,
      roughness: 0.72,
      metalness: 0.15,
    })
  );

  const addBeam = (p0, p1, width, depth, mat = pillarMat) => {
    const mesh = createBeam(p0, p1, width, depth, mat);
    trackGeo(mesh.geometry);
    group.add(mesh);
    return mesh;
  };

  const addBox = (size, pos, mat) => {
    const geo = trackGeo(new THREE.BoxGeometry(size[0], size[1], size[2]));
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(pos[0], pos[1], pos[2]);
    group.add(mesh);
    return mesh;
  };

  // --- Sedan Cabin Reference Frame (pillars, roof, floor/tub, mirrors, cluster ONLY) ---
  // Upper A-, B-, and C-pillars from beltline to roof
  for (const spec of Object.values(pillars)) {
    addBeam(spec.bottom, spec.top, spec.width, spec.depth, pillarMat);
    // Lower pillar continuations anchoring cleanly down to floor/rocker level
    addBeam(
      [spec.bottom[0], floor.y, spec.bottom[2]],
      spec.bottom,
      spec.width,
      spec.depth,
      pillarMat
    );
  }

  // Roof rails & windshield/rear headers connecting pillar tops
  const aL = pillars.aLeft.top;
  const aR = pillars.aRight.top;
  const bL = pillars.bLeft.top;
  const bR = pillars.bRight.top;
  const cL = pillars.cLeft.top;
  const cR = pillars.cRight.top;

  addBeam(aL, aR, 0.044, 0.048, pillarMat);
  addBeam(cL, cR, 0.044, 0.048, pillarMat);
  addBeam(aL, bL, 0.042, 0.044, pillarMat);
  addBeam(aR, bR, 0.042, 0.044, pillarMat);
  addBeam(bL, cL, 0.042, 0.044, pillarMat);
  addBeam(bR, cR, 0.042, 0.044, pillarMat);

  // Solid cabin roof (headliner) closing the ceiling between front header, side rails, and rear header
  addBox(
    [roof.maxX - roof.minX, roof.thickness, roof.maxZ - roof.minZ],
    [(roof.minX + roof.maxX) * 0.5, roof.y, (roof.minZ + roof.maxZ) * 0.5],
    roofMat
  );

  // Beltline & windshield/rear sills connecting pillar bases
  const aLb = pillars.aLeft.bottom;
  const aRb = pillars.aRight.bottom;
  const bLb = pillars.bLeft.bottom;
  const bRb = pillars.bRight.bottom;
  const cLb = pillars.cLeft.bottom;
  const cRb = pillars.cRight.bottom;

  addBeam(aLb, aRb, 0.042, 0.056, pillarMat);
  addBeam(cLb, cRb, 0.042, 0.056, pillarMat);
  addBeam(aLb, bLb, 0.040, 0.040, pillarMat);
  addBeam(aRb, bRb, 0.040, 0.040, pillarMat);
  addBeam(bLb, cLb, 0.040, 0.040, pillarMat);
  addBeam(bRb, cRb, 0.040, 0.040, pillarMat);

  // Solid cabin floor pan
  addBox(
    [floor.maxX - floor.minX, floor.thickness, floor.maxZ - floor.minZ],
    [(floor.minX + floor.maxX) * 0.5, floor.y, (floor.minZ + floor.maxZ) * 0.5],
    floorMat
  );

  // Left & right lower door/rocker panels below beltline (blocks road bleed-through)
  addBox([0.036, 0.65, 2.82], [-0.805, 0.605, 0.21], lowerTubMat);
  addBox([0.036, 0.65, 2.82], [+0.805, 0.605, 0.21], lowerTubMat);

  // Minimal dash/cowl top shelf & slanted front firewall bulkhead
  addBox([1.60, 0.032, 0.42], [0.0, 0.905, -1.00], lowerTubMat);
  const fwY0 = 0.90;
  const fwZ0 = -0.80;
  const fwY1 = floor.y;
  const fwZ1 = -1.16;
  const fwLen = Math.hypot(fwY0 - fwY1, fwZ0 - fwZ1);
  const fwGeo = trackGeo(new THREE.BoxGeometry(1.60, fwLen, 0.036));
  const fwMesh = new THREE.Mesh(fwGeo, lowerTubMat);
  fwMesh.position.set(0.0, (fwY0 + fwY1) * 0.5, (fwZ0 + fwZ1) * 0.5);
  fwMesh.quaternion.setFromUnitVectors(
    UP,
    new THREE.Vector3(0, fwY0 - fwY1, fwZ0 - fwZ1).normalize()
  );
  group.add(fwMesh);

  // Minimal rear parcel shelf & rear bulkhead
  addBox([1.58, 0.032, 0.42], [0.0, 0.935, 1.41], lowerTubMat);
  addBox([1.58, 0.66, 0.036], [0.0, 0.61, 1.62], lowerTubMat);

  // Slim cluster mounting base on top of the dash shelf
  addBox([0.34, 0.018, 0.14], [cluster.pos[0], 0.922, cluster.pos[2]], pillarMat);

  // --- 3 Live WebGLRenderTarget Mirrors ---
  const mirrors = [];

  function addMirror({
    pos,
    width,
    height,
    rtWidth,
    rtHeight,
    camPos,
    camTarget,
    fov,
    stemFrom,
    stemLocalAnchor,
  }) {
    const rt = new THREE.WebGLRenderTarget(rtWidth, rtHeight, {
      minFilter: THREE.LinearFilter,
      magFilter: THREE.LinearFilter,
      depthBuffer: true,
    });
    disposables.renderTargets.push(rt);

    const mirrorGroup = new THREE.Group();
    mirrorGroup.position.copy(pos);
    orientPlusZToward(mirrorGroup, pos, driverEyeLocal);
    group.add(mirrorGroup);

    const bezelGeo = trackGeo(new THREE.BoxGeometry(width + 0.018, height + 0.018, 0.018));
    const bezel = new THREE.Mesh(bezelGeo, housingMat);
    bezel.position.set(0, 0, -0.010);
    mirrorGroup.add(bezel);

    const glassGeo = trackGeo(createMirrorPlaneGeometry(width, height));
    const glassMat = trackMat(
      new THREE.MeshBasicMaterial({
        map: rt.texture,
        toneMapped: false,
      })
    );
    const glass = new THREE.Mesh(glassGeo, glassMat);
    glass.position.set(0, 0, 0.001);
    mirrorGroup.add(glass);

    if (stemFrom && stemLocalAnchor) {
      const anchor = stemLocalAnchor.clone().applyQuaternion(mirrorGroup.quaternion).add(pos);
      addBeam(stemFrom, [anchor.x, anchor.y, anchor.z], 0.020, 0.020, housingMat);
    }

    const cam = new THREE.PerspectiveCamera(fov, width / height, 0.15, 360);
    cam.position.copy(camPos);
    orientCameraToward(cam, camPos, camTarget);
    group.add(cam);

    mirrors.push({ rt, cam });
  }

  function addMirrorFromSpec(spec, yawDirSign) {
    const pos = new THREE.Vector3(spec.pos[0], spec.pos[1], spec.pos[2]);
    const camPos = new THREE.Vector3(spec.camPos[0], spec.camPos[1], spec.camPos[2]);
    const yawRad = (spec.yawOutDeg * Math.PI) / 180;
    const camTarget = new THREE.Vector3(
      camPos.x + yawDirSign * 10 * Math.sin(yawRad),
      camPos.y - 0.02,
      camPos.z + 10 * Math.cos(yawRad)
    );
    addMirror({
      pos,
      width: spec.width,
      height: spec.height,
      rtWidth: spec.rtWidth,
      rtHeight: spec.rtHeight,
      camPos,
      camTarget,
      fov: spec.fov,
      stemFrom: spec.stemFrom,
      stemLocalAnchor: new THREE.Vector3(
        spec.stemLocalAnchor[0],
        spec.stemLocalAnchor[1],
        spec.stemLocalAnchor[2]
      ),
    });
  }

  // Overhead rearview mirror
  addMirrorFromSpec(mirrorSpecs.rearview, 0);
  // Left side mirror (forward near A-pillar, angled wider for authentic blind spot)
  addMirrorFromSpec(mirrorSpecs.left, -1);
  // Right side mirror (forward near A-pillar, angled wider for authentic blind spot)
  addMirrorFromSpec(mirrorSpecs.right, +1);

  // --- Speedometer & Turn Signal Cluster (512x160 CanvasTexture) ---
  const clusterCanvas = document.createElement('canvas');
  clusterCanvas.width = 512;
  clusterCanvas.height = 160;
  const ctx = clusterCanvas.getContext('2d');

  const clusterTex = new THREE.CanvasTexture(clusterCanvas);
  clusterTex.colorSpace = THREE.SRGBColorSpace;
  clusterTex.minFilter = THREE.LinearFilter;
  clusterTex.magFilter = THREE.LinearFilter;
  if (renderer?.capabilities?.getMaxAnisotropy) {
    clusterTex.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  }
  disposables.textures.push(clusterTex);

  const clusterPos = new THREE.Vector3(cluster.pos[0], cluster.pos[1], cluster.pos[2]);
  const clusterGroup = new THREE.Group();
  clusterGroup.position.copy(clusterPos);
  orientPlusZToward(clusterGroup, clusterPos, driverEyeLocal);
  group.add(clusterGroup);

  const clusterBackGeo = trackGeo(new THREE.BoxGeometry(cluster.width + 0.015, cluster.height + 0.012, 0.014));
  const clusterBack = new THREE.Mesh(clusterBackGeo, housingMat);
  clusterBack.position.set(0, 0, -0.008);
  clusterGroup.add(clusterBack);

  const clusterPlaneGeo = trackGeo(new THREE.PlaneGeometry(cluster.width, cluster.height));
  const clusterPlaneMat = trackMat(
    new THREE.MeshBasicMaterial({
      map: clusterTex,
      toneMapped: false,
    })
  );
  const clusterPlane = new THREE.Mesh(clusterPlaneGeo, clusterPlaneMat);
  clusterPlane.position.set(0, 0, 0.001);
  clusterGroup.add(clusterPlane);

  let lastSpeed = null;
  let lastGear = null;
  let lastLeftOn = null;
  let lastRightOn = null;

  function drawArrow(cx, cy, dir, active) {
    ctx.save();
    ctx.translate(cx, cy);
    ctx.scale(dir, 1);
    ctx.beginPath();
    ctx.moveTo(26, 0);
    ctx.lineTo(-4, -22);
    ctx.lineTo(-4, -9);
    ctx.lineTo(-26, -9);
    ctx.lineTo(-26, 9);
    ctx.lineTo(-4, 9);
    ctx.lineTo(-4, 22);
    ctx.closePath();

    if (active) {
      ctx.shadowColor = '#22c55e';
      ctx.shadowBlur = 16;
      ctx.fillStyle = '#22c55e';
    } else {
      ctx.fillStyle = '#18261f';
    }
    ctx.fill();
    ctx.restore();
  }

  function updateCluster({ speedMph = 0, gear = 'D', signal = 'none', signalFlashOn = false } = {}) {
    const roundedSpeed = Math.round(Math.abs(speedMph));
    const leftOn = signal === 'left' && !!signalFlashOn;
    const rightOn = signal === 'right' && !!signalFlashOn;

    if (
      roundedSpeed === lastSpeed &&
      gear === lastGear &&
      leftOn === lastLeftOn &&
      rightOn === lastRightOn
    ) {
      return;
    }

    lastSpeed = roundedSpeed;
    lastGear = gear;
    lastLeftOn = leftOn;
    lastRightOn = rightOn;

    const w = clusterCanvas.width;
    const h = clusterCanvas.height;

    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = '#090e14';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, w - 4, h - 4);

    drawArrow(66, 74, -1, leftOn);
    drawArrow(w - 66, 74, 1, rightOn);

    const barX = 136;
    const barY = 128;
    const barW = 240;
    const barH = 10;
    const frac = Math.min(1, roundedSpeed / 75);

    ctx.fillStyle = '#16202c';
    ctx.fillRect(barX, barY, barW, barH);

    ctx.fillStyle = roundedSpeed >= 50 ? '#38bdf8' : '#22d3ee';
    ctx.fillRect(barX, barY, Math.round(barW * frac), barH);

    ctx.fillStyle = '#f8fafc';
    ctx.font = '700 72px system-ui, -apple-system, "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(roundedSpeed), w * 0.5 - 20, 66);

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 22px system-ui, -apple-system, "Segoe UI", sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText('MPH', w * 0.5 + 34, 78);

    if (gear === 'R') {
      ctx.fillStyle = '#ef4444';
      ctx.fillRect(w * 0.5 + 36, 26, 36, 30);
      ctx.fillStyle = '#ffffff';
      ctx.font = '800 22px system-ui, -apple-system, "Segoe UI", sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('R', w * 0.5 + 54, 42);
    }

    clusterTex.needsUpdate = true;
  }

  updateCluster({ speedMph: 0, gear: 'D', signal: 'none', signalFlashOn: false });

  function renderMirrors(scene, carGroup) {
    if (!renderer || !scene || !carGroup) return;
    const prevTarget = renderer.getRenderTarget();
    const prevVisible = group.visible;

    carGroup.updateMatrixWorld(true);
    group.visible = false;

    for (let i = 0; i < mirrors.length; i++) {
      const { rt, cam } = mirrors[i];
      renderer.setRenderTarget(rt);
      renderer.clear();
      renderer.render(scene, cam);
    }

    group.visible = prevVisible;
    renderer.setRenderTarget(prevTarget);
  }

  function dispose() {
    for (const g of disposables.geometries) g.dispose();
    for (const m of disposables.materials) m.dispose();
    for (const rt of disposables.renderTargets) rt.dispose();
    for (const t of disposables.textures) t.dispose();
  }

  return {
    group,
    driverEyeLocal,
    updateCluster,
    renderMirrors,
    dispose,
  };
}
