import * as THREE from 'three';

/**
 * Create a tapered trapezoidal greenhouse cabin BufferGeometry in local car coordinates
 * (front = -Z, rear = +Z, left = -X, right = +X, ground = +Y).
 */
function createCabinGeometry(bottomHalfW, topHalfW, frontBottomZ, frontTopZ, rearTopZ, rearBottomZ, bottomY, topY) {
  // 8 corners:
  // 0: FL bottom, 1: FR bottom, 2: RR bottom, 3: RL bottom
  // 4: FL top,    5: FR top,    6: RR top,    7: RL top
  const verts = [
    [-bottomHalfW, bottomY, frontBottomZ], // 0
    [bottomHalfW, bottomY, frontBottomZ],  // 1
    [bottomHalfW, bottomY, rearBottomZ],   // 2
    [-bottomHalfW, bottomY, rearBottomZ],  // 3
    [-topHalfW, topY, frontTopZ],          // 4
    [topHalfW, topY, frontTopZ],           // 5
    [topHalfW, topY, rearTopZ],            // 6
    [-topHalfW, topY, rearTopZ],           // 7
  ];

  // Faces wound CCW outward
  const faces = [
    [4, 7, 6, 5], // Roof (+Y)
    [0, 4, 5, 1], // Windshield (-Z)
    [2, 6, 7, 3], // Rear window (+Z)
    [3, 7, 4, 0], // Left side (-X)
    [1, 5, 6, 2], // Right side (+X)
  ];

  const positions = [];
  for (const [a, b, c, d] of faces) {
    const va = verts[a];
    const vb = verts[b];
    const vc = verts[c];
    const vd = verts[d];
    positions.push(...va, ...vb, ...vc, ...va, ...vc, ...vd);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.computeVertexNormals();
  return geo;
}

/**
 * Build a clean low-poly AI car with wheel-arch recesses, Ackermann front steering pivots,
 * rolling spoke wheels, brake lights, and 4 corner amber turn-signal lamps.
 */
export function createAICarMesh(vehicle) {
  const group = new THREE.Group();
  const geometries = [];
  const materials = [];

  const trackGeo = (g) => {
    geometries.push(g);
    return g;
  };
  const trackMat = (m) => {
    materials.push(m);
    return m;
  };

  const archetype = vehicle.archetype || 'sedan';
  const length = vehicle.length || 4.55;
  const width = vehicle.width || 1.88;
  const height = vehicle.height || 1.46;
  const wheelbase = vehicle.wheelbase || 2.74;
  const trackWidth = vehicle.trackWidth || 1.56;
  const wheelR = vehicle.wheelRadius || 0.34;
  const tireW = archetype === 'suv' ? 0.25 : 0.22;

  const halfL = length * 0.5;
  const halfW = width * 0.5;
  const frontAxleZ = -wheelbase * 0.5;
  const rearAxleZ = wheelbase * 0.5;
  const archR = wheelR + 0.08;

  // Proportions by archetype
  const clearanceY = archetype === 'suv' ? 0.24 : 0.18;
  const beltY = archetype === 'suv' ? 0.94 : archetype === 'hatchback' ? 0.80 : 0.78;
  const wheelWellTopY = wheelR * 2 + 0.06;

  // Materials
  const bodyMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: new THREE.Color(vehicle.color || '#c9ced6'),
      roughness: 0.38,
      metalness: 0.28,
    })
  );
  const trimMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1d2024,
      roughness: 0.82,
      metalness: 0.08,
    })
  );
  const glassMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x161f29,
      roughness: 0.16,
      metalness: 0.65,
    })
  );
  const tireMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x1a1c20,
      roughness: 0.88,
      metalness: 0.05,
    })
  );
  const rimMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0xc2c9d4,
      roughness: 0.32,
      metalness: 0.62,
    })
  );
  const spokeMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x363b42,
      roughness: 0.45,
      metalness: 0.4,
    })
  );
  const headlightMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0xfff8e7,
      emissive: 0xfff1cc,
      emissiveIntensity: 0.9,
      roughness: 0.2,
    })
  );
  const taillightMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x8f1414,
      emissive: 0xff1c1c,
      emissiveIntensity: 0.75,
      roughness: 0.25,
    })
  );
  const chmslMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x3b0d0d,
      emissive: 0xff1c1c,
      emissiveIntensity: 0.05,
      roughness: 0.25,
    })
  );
  const leftSignalMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x4a3414,
      emissive: 0xff9b00,
      emissiveIntensity: 0.05,
      roughness: 0.25,
    })
  );
  const rightSignalMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x4a3414,
      emissive: 0xff9b00,
      emissiveIntensity: 0.05,
      roughness: 0.25,
    })
  );

  // Helper to add positioned box mesh
  const addBox = (w, h, l, x, y, z, mat) => {
    const geo = trackGeo(new THREE.BoxGeometry(w, h, l));
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(x, y, z);
    group.add(mesh);
    return mesh;
  };

  // 1. Lower Body with genuine open Wheel-Arch Recesses
  // Dark undercarriage / inner wheel-well spine (narrower than wheels so wheels stick cleanly into wells)
  const coreWidth = Math.max(0.7, trackWidth - tireW - 0.16);
  addBox(coreWidth, wheelWellTopY - clearanceY, length - 0.18, 0, (clearanceY + wheelWellTopY) * 0.5, 0, trimMat);

  // Front nose bumper section (ahead of front wheel arch)
  const frontNoseStart = -halfL + 0.04;
  const frontNoseEnd = frontAxleZ - archR;
  if (frontNoseEnd > frontNoseStart) {
    const noseLen = frontNoseEnd - frontNoseStart;
    addBox(width - 0.06, wheelWellTopY - clearanceY, noseLen, 0, (clearanceY + wheelWellTopY) * 0.5, (frontNoseStart + frontNoseEnd) * 0.5, bodyMat);
  }

  // Center door/sill body section (between front & rear wheel arches)
  const midStart = frontAxleZ + archR;
  const midEnd = rearAxleZ - archR;
  if (midEnd > midStart) {
    const midLen = midEnd - midStart;
    addBox(width - 0.02, wheelWellTopY - clearanceY, midLen, 0, (clearanceY + wheelWellTopY) * 0.5, (midStart + midEnd) * 0.5, bodyMat);
  }

  // Rear bumper section (behind rear wheel arch)
  const rearStart = rearAxleZ + archR;
  const rearEnd = halfL - 0.04;
  if (rearEnd > rearStart) {
    const rearLen = rearEnd - rearStart;
    addBox(width - 0.06, wheelWellTopY - clearanceY, rearLen, 0, (clearanceY + wheelWellTopY) * 0.5, (rearStart + rearEnd) * 0.5, bodyMat);
  }

  // Upper body fender/hood/beltline deck ABOVE the wheel wells (clean continuous body line)
  const upperH = Math.max(0.12, beltY - wheelWellTopY);
  addBox(width - 0.02, upperH, length - 0.06, 0, wheelWellTopY + upperH * 0.5, 0, bodyMat);

  // Front grille & subtle bumper lip
  addBox(width * 0.56, upperH * 0.58, 0.06, 0, beltY - upperH * 0.45, -halfL + 0.02, trimMat);
  addBox(width - 0.04, 0.11, 0.1, 0, clearanceY + 0.055, -halfL + 0.03, trimMat);
  addBox(width - 0.04, 0.12, 0.1, 0, clearanceY + 0.06, halfL - 0.03, trimMat);

  // 2. Sloped Cabin / Greenhouse by Archetype
  let cFrontBotZ, cFrontTopZ, cRearTopZ, cRearBotZ;
  if (archetype === 'suv') {
    cFrontBotZ = -halfL + 1.28;
    cFrontTopZ = -0.38;
    cRearTopZ = halfL - 0.44;
    cRearBotZ = halfL - 0.14;
  } else if (archetype === 'hatchback') {
    cFrontBotZ = -halfL + 1.10;
    cFrontTopZ = -0.25;
    cRearTopZ = halfL - 0.48;
    cRearBotZ = halfL - 0.14;
  } else {
    // sedan
    cFrontBotZ = -halfL + 1.24;
    cFrontTopZ = -0.30;
    cRearTopZ = 0.85;
    cRearBotZ = halfL - 0.56;
  }

  // Painted cabin shell (roof + pillars silhouette)
  const cabinGeo = trackGeo(
    createCabinGeometry(halfW - 0.10, halfW - 0.24, cFrontBotZ, cFrontTopZ, cRearTopZ, cRearBotZ, beltY - 0.01, height)
  );
  group.add(new THREE.Mesh(cabinGeo, bodyMat));

  // Dark tinted window belt slightly proud of cabin faces (recessed from pillar margins)
  const glassGeo = trackGeo(
    createCabinGeometry(halfW - 0.088, halfW - 0.228, cFrontBotZ - 0.012, cFrontTopZ - 0.012, cRearTopZ + 0.012, cRearBotZ + 0.012, beltY + 0.03, height - 0.055)
  );
  group.add(new THREE.Mesh(glassGeo, glassMat));

  // Painted roof cap over the glass top so the roof matches body color
  const roofLen = cRearTopZ - cFrontTopZ + 0.04;
  addBox((halfW - 0.22) * 2, 0.045, roofLen, 0, height - 0.02, (cFrontTopZ + cRearTopZ) * 0.5, bodyMat);

  // Side mirrors (left & right on front doors)
  addBox(0.16, 0.09, 0.12, -halfW - 0.06, beltY + 0.05, cFrontBotZ + 0.18, bodyMat);
  addBox(0.16, 0.09, 0.12, halfW + 0.06, beltY + 0.05, cFrontBotZ + 0.18, bodyMat);

  // 3. Headlights, Brake Lights, CHMSL & 4 Corner Amber Turn Signals
  const lampY = beltY - 0.12;
  // Front headlights (-Z)
  addBox(0.28, 0.11, 0.06, -halfW * 0.64, lampY, -halfL + 0.02, headlightMat);
  addBox(0.28, 0.11, 0.06, halfW * 0.64, lampY, -halfL + 0.02, headlightMat);

  // Rear brake / taillights (+Z)
  addBox(0.32, 0.11, 0.06, -halfW * 0.62, lampY + 0.02, halfL - 0.02, taillightMat);
  addBox(0.32, 0.11, 0.06, halfW * 0.62, lampY + 0.02, halfL - 0.02, taillightMat);

  // Center High-Mounted Stop Light (CHMSL)
  addBox(0.46, 0.045, 0.05, 0, beltY + 0.07, cRearBotZ + 0.01, chmslMat);

  // 4 Corner Amber Turn Signals (wrap around corners so clearly visible from front, rear, and sides)
  addBox(0.14, 0.10, 0.18, -halfW + 0.03, lampY, -halfL + 0.08, leftSignalMat);
  addBox(0.14, 0.10, 0.18, -halfW + 0.03, lampY + 0.02, halfL - 0.08, leftSignalMat);
  addBox(0.14, 0.10, 0.18, halfW - 0.03, lampY, -halfL + 0.08, rightSignalMat);
  addBox(0.14, 0.10, 0.18, halfW - 0.03, lampY + 0.02, halfL - 0.08, rightSignalMat);

  // 4. Four Wheels with dedicated Front Ackermann SteerPivots & Rolling Spokes
  const tireGeo = trackGeo(new THREE.CylinderGeometry(wheelR, wheelR, tireW, 20));
  const rimGeo = trackGeo(new THREE.CylinderGeometry(wheelR * 0.62, wheelR * 0.62, tireW + 0.014, 16));
  const spokeBarGeo = trackGeo(new THREE.BoxGeometry(0.018, wheelR * 1.12, wheelR * 0.16));

  function buildWheel(xPos, zPos, isFront, isLeft) {
    const steerPivot = new THREE.Group();
    steerPivot.position.set(xPos, wheelR, zPos);
    group.add(steerPivot);

    const rollGroup = new THREE.Group();
    steerPivot.add(rollGroup);

    const tire = new THREE.Mesh(tireGeo, tireMat);
    tire.rotation.z = Math.PI / 2;
    rollGroup.add(tire);

    const rim = new THREE.Mesh(rimGeo, rimMat);
    rim.rotation.z = Math.PI / 2;
    rollGroup.add(rim);

    // Cross spokes on outer wheel face so rolling motion is unmistakable
    const outerFaceX = isLeft ? -(tireW * 0.5 + 0.01) : tireW * 0.5 + 0.01;
    for (let s = 0; s < 3; s++) {
      const spoke = new THREE.Mesh(spokeBarGeo, spokeMat);
      spoke.position.x = outerFaceX;
      spoke.rotation.x = (s * Math.PI) / 3;
      rollGroup.add(spoke);
    }

    return { steerPivot, rollGroup, isFront, isLeft };
  }

  const frontLeftWheel = buildWheel(-trackWidth * 0.5, frontAxleZ, true, true);
  const frontRightWheel = buildWheel(trackWidth * 0.5, frontAxleZ, true, false);
  const rearLeftWheel = buildWheel(-trackWidth * 0.5, rearAxleZ, false, true);
  const rearRightWheel = buildWheel(trackWidth * 0.5, rearAxleZ, false, false);

  function update(v) {
    group.position.set(v.x, 0, v.z);
    group.rotation.y = v.yaw;

    // Ackermann front wheel steering (+Y = left turn)
    const leftAngle = v.wheelAngles?.left || 0;
    const rightAngle = v.wheelAngles?.right || 0;
    frontLeftWheel.steerPivot.rotation.y = leftAngle;
    frontRightWheel.steerPivot.rotation.y = rightAngle;

    // Wheel rolling (-X = forward -Z)
    const roll = -(v.wheelRoll || 0);
    frontLeftWheel.rollGroup.rotation.x = roll;
    frontRightWheel.rollGroup.rotation.x = roll;
    rearLeftWheel.rollGroup.rotation.x = roll;
    rearRightWheel.rollGroup.rotation.x = roll;

    // Brake lights
    const braking = Boolean(v.braking);
    taillightMat.emissiveIntensity = braking ? 3.2 : 0.75;
    taillightMat.color.setHex(braking ? 0xff3b3b : 0x8f1414);
    chmslMat.emissiveIntensity = braking ? 3.2 : 0.05;
    chmslMat.color.setHex(braking ? 0xff3b3b : 0x3b0d0d);

    // 4-corner amber turn signals
    const leftActive = v.signal === 'left' && v.signalOn === true;
    const rightActive = v.signal === 'right' && v.signalOn === true;

    leftSignalMat.emissiveIntensity = leftActive ? 3.5 : 0.05;
    leftSignalMat.color.setHex(leftActive ? 0xffb830 : 0x4a3414);

    rightSignalMat.emissiveIntensity = rightActive ? 3.5 : 0.05;
    rightSignalMat.color.setHex(rightActive ? 0xffb830 : 0x4a3414);
  }

  update(vehicle);

  function dispose() {
    for (let i = 0; i < geometries.length; i++) {
      geometries[i].dispose();
    }
    for (let i = 0; i < materials.length; i++) {
      materials[i].dispose();
    }
  }

  return {
    group,
    update,
    dispose,
  };
}
