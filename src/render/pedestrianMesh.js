import * as THREE from 'three';

/**
 * Create a simplistic low-poly humanoid pedestrian mesh with hinged arm/leg
 * stride animation driven by `ped.walkPhase` and `ped.speed`.
 */
export function createPedestrianMesh(ped) {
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

  const skinMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0xd9b391,
      roughness: 0.78,
      metalness: 0.02,
    })
  );
  const shirtMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: ped.shirtColor || '#2563eb',
      roughness: 0.8,
      metalness: 0.04,
    })
  );
  const pantsMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: ped.pantsColor || '#1e293b',
      roughness: 0.88,
      metalness: 0.02,
    })
  );
  const shoeMat = trackMat(
    new THREE.MeshStandardMaterial({
      color: 0x111827,
      roughness: 0.9,
      metalness: 0.05,
    })
  );

  // Torso (y = 0.80 .. 1.38)
  const torsoGeo = trackGeo(new THREE.BoxGeometry(0.38, 0.56, 0.22));
  const torso = new THREE.Mesh(torsoGeo, shirtMat);
  torso.position.set(0, 1.09, 0);
  group.add(torso);

  // Head (y ~ 1.54)
  const headGeo = trackGeo(new THREE.BoxGeometry(0.24, 0.25, 0.24));
  const head = new THREE.Mesh(headGeo, skinMat);
  head.position.set(0, 1.54, 0);
  group.add(head);

  // Hinged arms at shoulder height (y = 1.33)
  const armGeo = trackGeo(new THREE.BoxGeometry(0.11, 0.48, 0.11));
  const leftArmPivot = new THREE.Group();
  leftArmPivot.position.set(-0.255, 1.33, 0);
  const leftArm = new THREE.Mesh(armGeo, shirtMat);
  leftArm.position.set(0, -0.21, 0);
  leftArmPivot.add(leftArm);
  group.add(leftArmPivot);

  const rightArmPivot = new THREE.Group();
  rightArmPivot.position.set(0.255, 1.33, 0);
  const rightArm = new THREE.Mesh(armGeo, shirtMat);
  rightArm.position.set(0, -0.21, 0);
  rightArmPivot.add(rightArm);
  group.add(rightArmPivot);

  // Hinged legs at hip height (y = 0.81)
  const legGeo = trackGeo(new THREE.BoxGeometry(0.14, 0.72, 0.15));
  const shoeGeo = trackGeo(new THREE.BoxGeometry(0.15, 0.09, 0.22));

  function makeLeg(xOffset) {
    const pivot = new THREE.Group();
    pivot.position.set(xOffset, 0.81, 0);
    const leg = new THREE.Mesh(legGeo, pantsMat);
    leg.position.set(0, -0.36, 0);
    pivot.add(leg);

    const shoe = new THREE.Mesh(shoeGeo, shoeMat);
    shoe.position.set(0, -0.765, -0.03);
    pivot.add(shoe);

    group.add(pivot);
    return pivot;
  }

  const leftLegPivot = makeLeg(-0.105);
  const rightLegPivot = makeLeg(0.105);

  function update(p) {
    group.position.set(p.x, 0, p.z);
    group.rotation.y = p.yaw;

    const moving = p.speed > 0.08;
    const swing = moving ? Math.sin(p.walkPhase || 0) * 0.52 : 0;
    leftLegPivot.rotation.x = swing;
    rightLegPivot.rotation.x = -swing;
    leftArmPivot.rotation.x = -swing * 0.72;
    rightArmPivot.rotation.x = swing * 0.72;
  }

  update(ped);

  function dispose() {
    for (let i = 0; i < geometries.length; i++) geometries[i].dispose();
    for (let i = 0; i < materials.length; i++) materials[i].dispose();
  }

  return { group, update, dispose };
}
