import * as THREE from 'three';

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
  const driverEyeLocal = new THREE.Vector3(-0.38, 1.24, 0.18);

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
      color: 0x1e232a,
      roughness: 0.85,
      metalness: 0.08,
    })
  );

  const housingMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x15181d,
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

  // --- Essential Cabin Reference Frame ONLY (no steering wheel, seats, doors, vents, wipers, clutter) ---
  // A-pillars (slim so forward sightlines stay wide open)
  addBeam([-0.80, 0.94, -0.92], [-0.70, 1.48, -0.58], 0.052, 0.052);
  addBeam([+0.80, 0.94, -0.92], [+0.70, 1.48, -0.58], 0.052, 0.052);

  // B-pillars at z = +0.42 (true shoulder blind-spot check reference)
  addBeam([-0.81, 0.93, +0.42], [-0.70, 1.48, +0.42], 0.050, 0.11);
  addBeam([+0.81, 0.93, +0.42], [+0.70, 1.48, +0.42], 0.050, 0.11);

  // C-pillars around z = +1.35 (angled rear pillars)
  addBeam([-0.80, 0.95, +1.35], [-0.69, 1.47, +0.98], 0.050, 0.12);
  addBeam([+0.80, 0.95, +1.35], [+0.69, 1.47, +0.98], 0.050, 0.12);

  // Minimal slim roof rails & headers
  addBeam([-0.70, 1.48, -0.58], [+0.70, 1.48, -0.58], 0.042, 0.045);
  addBeam([-0.69, 1.47, +0.98], [+0.69, 1.47, +0.98], 0.042, 0.045);
  addBeam([-0.70, 1.48, -0.58], [-0.70, 1.48, +0.42], 0.042, 0.042);
  addBeam([+0.70, 1.48, -0.58], [+0.70, 1.48, +0.42], 0.042, 0.042);
  addBeam([-0.70, 1.48, +0.42], [-0.69, 1.47, +0.98], 0.042, 0.042);
  addBeam([+0.70, 1.48, +0.42], [+0.69, 1.47, +0.98], 0.042, 0.042);

  // Minimal beltline & windshield/rear sills connecting pillars
  addBeam([-0.80, 0.94, -0.92], [+0.80, 0.94, -0.92], 0.040, 0.055);
  addBeam([-0.80, 0.95, +1.35], [+0.80, 0.95, +1.35], 0.040, 0.055);
  addBeam([-0.80, 0.94, -0.92], [-0.81, 0.93, +0.42], 0.038, 0.038);
  addBeam([+0.80, 0.94, -0.92], [+0.81, 0.93, +0.42], 0.038, 0.038);
  addBeam([-0.81, 0.93, +0.42], [-0.80, 0.95, +1.35], 0.038, 0.038);
  addBeam([+0.81, 0.93, +0.42], [+0.80, 0.95, +1.35], 0.038, 0.038);

  // Minimal matte cowl shelf supporting the speedometer cluster
  const cowlGeo = trackGeo(new THREE.BoxGeometry(0.36, 0.026, 0.18));
  const cowlMesh = new THREE.Mesh(cowlGeo, pillarMat);
  cowlMesh.position.set(-0.38, 0.885, -0.84);
  group.add(cowlMesh);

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

  // Overhead rearview mirror (stem attached to top-back of bezel)
  addMirror({
    pos: new THREE.Vector3(0.0, 1.38, -0.64),
    width: 0.26,
    height: 0.075,
    rtWidth: 512,
    rtHeight: 148,
    camPos: new THREE.Vector3(0.0, 1.38, -0.60),
    camTarget: new THREE.Vector3(0.0, 1.35, 10.0),
    fov: 28,
    stemFrom: [0.0, 1.48, -0.58],
    stemLocalAnchor: new THREE.Vector3(0.0, 0.044, -0.012),
  });

  // Left side mirror (~10 deg outward left from +Z, stem attached to inner-back bezel edge)
  const leftYawOut = (10 * Math.PI) / 180;
  addMirror({
    pos: new THREE.Vector3(-0.97, 0.96, -0.56),
    width: 0.19,
    height: 0.11,
    rtWidth: 420,
    rtHeight: 244,
    camPos: new THREE.Vector3(-0.97, 0.96, -0.54),
    camTarget: new THREE.Vector3(
      -0.97 - 10 * Math.sin(leftYawOut),
      0.94,
      -0.54 + 10 * Math.cos(leftYawOut)
    ),
    fov: 34,
    stemFrom: [-0.81, 0.94, -0.66],
    stemLocalAnchor: new THREE.Vector3(+0.100, 0.0, -0.012),
  });

  // Right side mirror (~14 deg outward right from +Z, stem attached to inner-back bezel edge)
  const rightYawOut = (14 * Math.PI) / 180;
  addMirror({
    pos: new THREE.Vector3(+0.97, 0.96, -0.56),
    width: 0.19,
    height: 0.11,
    rtWidth: 420,
    rtHeight: 244,
    camPos: new THREE.Vector3(+0.97, 0.96, -0.54),
    camTarget: new THREE.Vector3(
      +0.97 + 10 * Math.sin(rightYawOut),
      0.94,
      -0.54 + 10 * Math.cos(rightYawOut)
    ),
    fov: 40,
    stemFrom: [+0.81, 0.94, -0.68],
    stemLocalAnchor: new THREE.Vector3(-0.100, 0.0, -0.012),
  });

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

  const clusterPos = new THREE.Vector3(-0.38, 0.94, -0.82);
  const clusterGroup = new THREE.Group();
  clusterGroup.position.copy(clusterPos);
  orientPlusZToward(clusterGroup, clusterPos, driverEyeLocal);
  group.add(clusterGroup);

  const clusterBackGeo = trackGeo(new THREE.BoxGeometry(0.295, 0.10, 0.014));
  const clusterBack = new THREE.Mesh(clusterBackGeo, housingMat);
  clusterBack.position.set(0, 0, -0.008);
  clusterGroup.add(clusterBack);

  const clusterPlaneGeo = trackGeo(new THREE.PlaneGeometry(0.28, 0.0875));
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

    // Panel background
    ctx.fillStyle = '#090e14';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, w - 4, h - 4);

    // Left / Right turn signal indicators
    drawArrow(66, 74, -1, leftOn);
    drawArrow(w - 66, 74, 1, rightOn);

    // Subtle speed bar (0 - 75 mph)
    const barX = 136;
    const barY = 128;
    const barW = 240;
    const barH = 10;
    const frac = Math.min(1, roundedSpeed / 75);

    ctx.fillStyle = '#16202c';
    ctx.fillRect(barX, barY, barW, barH);

    ctx.fillStyle = roundedSpeed >= 50 ? '#38bdf8' : '#22d3ee';
    ctx.fillRect(barX, barY, Math.round(barW * frac), barH);

    // Digital MPH readout
    ctx.fillStyle = '#f8fafc';
    ctx.font = '700 72px system-ui, -apple-system, "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(roundedSpeed), w * 0.5 - 20, 66);

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 22px system-ui, -apple-system, "Segoe UI", sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText('MPH', w * 0.5 + 34, 78);

    // Reverse badge when in R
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

  // Initial draw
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
