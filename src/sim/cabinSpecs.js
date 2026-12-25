/**
 * Shared pure-JS specification for the player sedan cabin POV, mirrors, and
 * blind-spot geometry. Zero Three.js imports so both renderer and Node tests
 * share exact constants.
 */

export const CABIN_SPECS = {
  driverEye: { x: -0.38, y: 1.24, z: 0.18 },
  mainCameraFov: 62,
  pillars: {
    aLeft: { bottom: [-0.80, 0.92, -1.20], top: [-0.67, 1.46, -0.44], width: 0.056, depth: 0.062 },
    aRight: { bottom: [0.80, 0.92, -1.20], top: [0.67, 1.46, -0.44], width: 0.056, depth: 0.062 },
    bLeft: { bottom: [-0.81, 0.93, 0.44], top: [-0.68, 1.46, 0.48], width: 0.052, depth: 0.115 },
    bRight: { bottom: [0.81, 0.93, 0.44], top: [0.68, 1.46, 0.48], width: 0.052, depth: 0.115 },
    cLeft: { bottom: [-0.79, 0.94, 1.62], top: [-0.67, 1.45, 1.08], width: 0.054, depth: 0.145 },
    cRight: { bottom: [0.79, 0.94, 1.62], top: [0.67, 1.45, 1.08], width: 0.054, depth: 0.145 },
  },
  roof: { minX: -0.69, maxX: 0.69, minZ: -0.45, maxZ: 1.10, y: 1.475, thickness: 0.036 },
  floor: { minX: -0.81, maxX: 0.81, minZ: -1.22, maxZ: 1.64, y: 0.28, thickness: 0.04 },
  beltlineY: 0.92,
  cluster: { pos: [-0.38, 0.965, -0.96], width: 0.30, height: 0.094 },
  mirrors: {
    rearview: {
      pos: [0.0, 1.37, -0.55],
      width: 0.25,
      height: 0.072,
      rtWidth: 512,
      rtHeight: 148,
      camPos: [0.0, 1.37, -0.52],
      yawOutDeg: 0,
      fov: 13.0,
      stemFrom: [0.0, 1.46, -0.44],
      stemLocalAnchor: [0.0, 0.042, -0.012],
    },
    left: {
      pos: [-0.94, 0.99, -0.96],
      width: 0.185,
      height: 0.105,
      rtWidth: 420,
      rtHeight: 238,
      camPos: [-0.94, 0.99, -0.94],
      yawOutDeg: 11.0,
      fov: 9.0,
      stemFrom: [-0.80, 0.94, -1.04],
      stemLocalAnchor: [0.098, -0.015, -0.012],
    },
    right: {
      pos: [0.94, 0.99, -0.96],
      width: 0.185,
      height: 0.105,
      rtWidth: 420,
      rtHeight: 238,
      camPos: [0.94, 0.99, -0.94],
      yawOutDeg: 12.2,
      fov: 10.0,
      stemFrom: [0.80, 0.94, -1.04],
      stemLocalAnchor: [-0.098, -0.015, -0.012],
    },
  },
};

/**
 * Returns the A-pillar elevation angle in degrees from horizontal (~35.4 deg for sedan profile).
 */
export function getAPillarSlopeDeg() {
  const { bottom, top } = CABIN_SPECS.pillars.aLeft;
  const dy = top[1] - bottom[1];
  const dz = top[2] - bottom[2];
  return (Math.atan2(dy, dz) * 180) / Math.PI;
}

/**
 * Computes 2D XZ mirror coverage vs straight-ahead driver FOV for an adjacent-lane vehicle.
 * Positive `blindSpotGapMeters` indicates a genuine blind spot where the adjacent vehicle
 * has exited mirror coverage before its front inner corner enters straight-ahead driver FOV.
 */
export function computeAdjacentBlindSpot({
  side = 'left',
  aspect = 16 / 9,
  carLength = 4.5,
  carWidth = 1.86,
  laneOffset = 3.6,
} = {}) {
  const eye = CABIN_SPECS.driverEye;
  const m = CABIN_SPECS.mirrors[side];
  const rv = CABIN_SPECS.mirrors.rearview;

  const xInner = laneOffset - carWidth / 2;
  const xOuter = laneOffset + carWidth / 2;

  const sideMirrorHalfHFovRad = Math.atan((m.width / m.height) * Math.tan((m.fov * Math.PI) / 360));
  const yawOutRad = (m.yawOutDeg * Math.PI) / 180;
  const thetaInner = yawOutRad - sideMirrorHalfHFovRad;
  const thetaOuter = yawOutRad + sideMirrorHalfHFovRad;

  const sideMirrorEndZ =
    m.camPos[2] + (xInner - Math.abs(m.camPos[0])) / Math.tan(thetaOuter) - carLength / 2;

  const rearviewHalfHFovRad = Math.atan((rv.width / rv.height) * Math.tan((rv.fov * Math.PI) / 360));
  const rearviewEndZ = rv.camPos[2] + xInner / Math.tan(rearviewHalfHFovRad) - carLength / 2;

  const mirrorCoverageEndZ = Math.min(sideMirrorEndZ, rearviewEndZ);

  const driverHalfHFovRad = Math.atan(aspect * Math.tan((CABIN_SPECS.mainCameraFov * Math.PI) / 360));
  const dxEye = side === 'left' ? xInner - Math.abs(eye.x) : xInner + Math.abs(eye.x);
  const driverFovStartZ = eye.z - dxEye / Math.tan(driverHalfHFovRad) + carLength / 2;

  const blindSpotGapMeters = mirrorCoverageEndZ - driverFovStartZ;

  const sideMirrorFarStartZ =
    thetaInner > 0
      ? m.camPos[2] + (xOuter - Math.abs(m.camPos[0])) / Math.tan(thetaInner) + carLength / 2
      : Infinity;

  return {
    thetaInnerDeg: (thetaInner * 180) / Math.PI,
    thetaOuterDeg: (thetaOuter * 180) / Math.PI,
    sideMirrorEndZ,
    rearviewEndZ,
    mirrorCoverageEndZ,
    driverFovStartZ,
    blindSpotGapMeters,
    sideMirrorFarStartZ,
  };
}
