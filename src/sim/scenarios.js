/**
 * Four US Right-Hand-Traffic driving scenario presets, road geometries,
 * traffic light fixtures/phases, AI routes, and rule trackers.
 * Pure ES module (zero Three.js imports).
 */

import {
  LANE_WIDTH,
  MPS_TO_MPH,
  angleDiff,
  distance2D,
  normalizeAngle,
} from './math.js';
import {
  arcPoints,
  cubicBezierPoints,
  joinSegments,
  linePoints,
} from './path.js';

export const SCENARIO_LIST = [
  {
    id: 'right-on-red',
    title: 'Right on Red',
    subtitle: '4-Way Stoplight',
    objective: 'Stop fully behind the stop bar, signal right (E), yield to cross traffic & pedestrians, and turn right into the outer lane.',
    defaultSeed: 4201,
  },
  {
    id: 'unprotected-left',
    title: 'Unprotected Left',
    subtitle: '4-Way Solid Green',
    objective: 'Signal left (Q), enter on green, yield to oncoming Southbound traffic, and turn into the Westbound inner lane.',
    defaultSeed: 4202,
  },
  {
    id: 'multi-lane-roundabout',
    title: 'Roundabout',
    subtitle: '2-Lane Modern CCW',
    objective: 'Yield to circulating traffic, enter CCW in the outer lane, signal right (E), and exit Northbound.',
    defaultSeed: 4203,
  },
  {
    id: 'highway-onramp',
    title: 'Highway Onramp',
    subtitle: 'Parallel Accel & Merge',
    objective: 'Accelerate to highway speed (45+ mph), signal left (Q), and merge cleanly into the right lane before the taper ends.',
    defaultSeed: 4204,
  },
];

/**
 * Helper to create a rounded corner fillet polygon between x = sx*halfW and z = sz*halfL.
 * sx, sz in {-1, +1}.
 */
function cornerFilletPolygon(sx, sz, halfX, halfZ, radius) {
  const cx = sx * (halfX + radius);
  const cz = sz * (halfZ + radius);
  const pts = [{ x: sx * halfX, z: sz * halfZ }];
  const steps = 8;
  // Points along quarter-circle from touching z-axis wall (sx*halfX, sz*(halfZ+radius))
  // to touching x-axis wall (sx*(halfX+radius), sz*halfZ)
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const angle = t * (Math.PI * 0.5);
    const px = cx - sx * radius * Math.cos(angle);
    const pz = cz - sz * radius * Math.sin(angle);
    pts.push({ x: px, z: pz });
  }
  return { points: pts };
}

/**
 * Rotate a 2D point (x, z) by k * (-PI/2) around origin (CCW in XZ: S -> E -> N -> W).
 */
function rotCCW90(x, z, k) {
  const m = ((k % 4) + 4) % 4;
  if (m === 0) return { x, z };
  if (m === 1) return { x: z, z: -x };
  if (m === 2) return { x: -x, z: -z };
  return { x: -z, z: x };
}

function rotPointsCCW90(pts, k) {
  return pts.map((p) => rotCCW90(p.x, p.z, k));
}

// ============================================================================
// PRESET 1: RIGHT ON RED
// ============================================================================
function buildRightOnRedScenario() {
  const nsHalfW = LANE_WIDTH * 2; // 7.2 m (4 lanes: SB -5.4/-1.8, NB +1.8/+5.4)
  const ewHalfW = 9.0; // 9.0 m (5 lanes: WB -7.2/-3.6, center left-turn bay 0.0, EB +3.6/+7.2)
  const stopDistNS = 13.8;
  const stopDistEW = 12.0;
  const roadLen = 240;

  const asphaltRects = [
    { x: 0, z: 0, width: nsHalfW * 2, length: roadLen, yaw: 0 },
    { x: 0, z: 0, width: roadLen, length: ewHalfW * 2, yaw: 0 },
  ];

  const asphaltPolygons = [
    cornerFilletPolygon(1, 1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(-1, 1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(1, -1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(-1, -1, nsHalfW, ewHalfW, 5.0),
  ];

  const lines = [
    // NS center double-yellow (north & south of intersection)
    { type: 'double-yellow', points: [{ x: 0, z: -120 }, { x: 0, z: -stopDistNS }] },
    { type: 'double-yellow', points: [{ x: 0, z: stopDistNS }, { x: 0, z: 120 }] },
    // NS dashed lane dividers (±3.6)
    { type: 'dashed-white', points: [{ x: 3.6, z: -120 }, { x: 3.6, z: -stopDistNS }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: -3.6, z: -120 }, { x: -3.6, z: -stopDistNS }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: 3.6, z: stopDistNS }, { x: 3.6, z: 120 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: -3.6, z: stopDistNS }, { x: -3.6, z: 120 }], dashLength: 3.0, gapLength: 4.5 },

    // West approach (x < -stopDistEW): double-yellow at z = -1.8 separating WB from EB left-turn bay (z = 0.0)
    { type: 'double-yellow', points: [{ x: -120, z: -1.8 }, { x: -stopDistEW, z: -1.8 }] },
    { type: 'solid-white', points: [{ x: -50, z: 1.8 }, { x: -stopDistEW, z: 1.8 }] },
    { type: 'dashed-white', points: [{ x: -120, z: 1.8 }, { x: -50, z: 1.8 }], dashLength: 3.0, gapLength: 4.5 },

    // East approach (x > stopDistEW): double-yellow at z = +1.8 separating EB from WB left-turn bay (z = 0.0)
    { type: 'double-yellow', points: [{ x: stopDistEW, z: 1.8 }, { x: 120, z: 1.8 }] },
    { type: 'solid-white', points: [{ x: stopDistEW, z: -1.8 }, { x: 50, z: -1.8 }] },
    { type: 'dashed-white', points: [{ x: 50, z: -1.8 }, { x: 120, z: -1.8 }], dashLength: 3.0, gapLength: 4.5 },

    // EW through-lane dashed dividers (±5.4)
    { type: 'dashed-white', points: [{ x: -120, z: 5.4 }, { x: -stopDistEW, z: 5.4 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: -120, z: -5.4 }, { x: -stopDistEW, z: -5.4 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: stopDistEW, z: 5.4 }, { x: 120, z: 5.4 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: stopDistEW, z: -5.4 }, { x: 120, z: -5.4 }], dashLength: 3.0, gapLength: 4.5 },

    // Solid white edge lines
    { type: 'solid-white', points: [{ x: 7.05, z: -120 }, { x: 7.05, z: -14.0 }] },
    { type: 'solid-white', points: [{ x: -7.05, z: -120 }, { x: -7.05, z: -14.0 }] },
    { type: 'solid-white', points: [{ x: 7.05, z: 14.0 }, { x: 7.05, z: 120 }] },
    { type: 'solid-white', points: [{ x: -7.05, z: 14.0 }, { x: -7.05, z: 120 }] },
    { type: 'solid-white', points: [{ x: -120, z: 8.85 }, { x: -12.2, z: 8.85 }] },
    { type: 'solid-white', points: [{ x: -120, z: -8.85 }, { x: -12.2, z: -8.85 }] },
    { type: 'solid-white', points: [{ x: 12.2, z: 8.85 }, { x: 120, z: 8.85 }] },
    { type: 'solid-white', points: [{ x: 12.2, z: -8.85 }, { x: 120, z: -8.85 }] },

    // Stop bars behind crosswalks
    { type: 'stop-bar', points: [{ x: 0.2, z: stopDistNS }, { x: 7.0, z: stopDistNS }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: -7.0, z: -stopDistNS }, { x: -0.2, z: -stopDistNS }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: -stopDistEW, z: -1.6 }, { x: -stopDistEW, z: 8.8 }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: stopDistEW, z: -8.8 }, { x: stopDistEW, z: 1.6 }], width: 0.55 },
  ];

  const crosswalks = [
    { id: 'cw-south', x0: -8.0, z0: 11.2, x1: 8.0, z1: 11.2, width: 2.4 },
    { id: 'cw-north', x0: -8.0, z0: -11.2, x1: 8.0, z1: -11.2, width: 2.4 },
    { id: 'cw-east', x0: 9.4, z0: -9.8, x1: 9.4, z1: 9.8, width: 2.4 },
    { id: 'cw-west', x0: -9.4, z0: -9.8, x1: -9.4, z1: 9.8, width: 2.4 },
  ];

  const arrows = [
    { x: 5.4, z: 16.5, yaw: 0, kind: 'straight-right' },
    { x: 1.8, z: 16.5, yaw: 0, kind: 'straight' },
    { x: -5.4, z: -16.5, yaw: Math.PI, kind: 'straight-right' },
    { x: -1.8, z: -16.5, yaw: Math.PI, kind: 'straight' },
    { x: -15.5, z: 7.2, yaw: -Math.PI / 2, kind: 'straight-right' },
    { x: -15.5, z: 3.6, yaw: -Math.PI / 2, kind: 'straight' },
    { x: -15.5, z: 0.0, yaw: -Math.PI / 2, kind: 'left' },
    { x: -28.0, z: 0.0, yaw: -Math.PI / 2, kind: 'left' },
    { x: 15.5, z: -7.2, yaw: Math.PI / 2, kind: 'straight-right' },
    { x: 15.5, z: -3.6, yaw: Math.PI / 2, kind: 'straight' },
    { x: 15.5, z: 0.0, yaw: Math.PI / 2, kind: 'left' },
    { x: 28.0, z: 0.0, yaw: Math.PI / 2, kind: 'left' },
  ];

  const trafficLights = {
    cycleLength: 55.0,
    getInitialOffset(seed) {
      const s = seed >>> 0;
      if (s === 4201) return 12.5; // Default seed starts with EW green + PED_EW walk
      const bucket = s % 5;
      if (bucket === 0 || bucket === 1) return 0.0; // Protected EW left arrow active immediately
      if (bucket === 2) return 3.5; // Midway through protected EW left arrow
      return 12.5; // EW through green + walk
    },
    phases: [
      { duration: 8.5, groups: { EW_LEFT: 'green', EW: 'red', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 2.5, groups: { EW_LEFT: 'yellow', EW: 'red', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 1.5, groups: { EW_LEFT: 'red', EW: 'red', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 8.0, groups: { EW_LEFT: 'red', EW: 'green', NS: 'red', PED_EW: 'walk', PED_NS: 'dont-walk' } },
      { duration: 9.0, groups: { EW_LEFT: 'red', EW: 'green', NS: 'red', PED_EW: 'flashing-dont-walk', PED_NS: 'dont-walk' } },
      { duration: 3.0, groups: { EW_LEFT: 'red', EW: 'yellow', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 1.5, groups: { EW_LEFT: 'red', EW: 'red', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 7.0, groups: { EW_LEFT: 'red', EW: 'red', NS: 'green', PED_EW: 'dont-walk', PED_NS: 'walk' } },
      { duration: 9.0, groups: { EW_LEFT: 'red', EW: 'red', NS: 'green', PED_EW: 'dont-walk', PED_NS: 'flashing-dont-walk' } },
      { duration: 3.0, groups: { EW_LEFT: 'red', EW: 'red', NS: 'yellow', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
      { duration: 2.0, groups: { EW_LEFT: 'red', EW: 'red', NS: 'red', PED_EW: 'dont-walk', PED_NS: 'dont-walk' } },
    ],
    fixtures: [
      {
        id: 'ns-nb-far',
        group: 'NS',
        polePos: { x: 9.4, z: -12.2 },
        armEnd: { x: 0.8, z: -12.2 },
        heads: [
          { x: 5.4, z: -12.2, y: 5.6, facingYaw: Math.PI, type: 'ball-3', group: 'NS' },
          { x: 1.8, z: -12.2, y: 5.6, facingYaw: Math.PI, type: 'ball-3', group: 'NS' },
        ],
      },
      {
        id: 'ns-sb-far',
        group: 'NS',
        polePos: { x: -9.4, z: 12.2 },
        armEnd: { x: -0.8, z: 12.2 },
        heads: [
          { x: -5.4, z: 12.2, y: 5.6, facingYaw: 0, type: 'ball-3', group: 'NS' },
          { x: -1.8, z: 12.2, y: 5.6, facingYaw: 0, type: 'ball-3', group: 'NS' },
        ],
      },
      {
        id: 'ew-eb-far',
        group: 'EW',
        polePos: { x: 10.8, z: 12.0 },
        armEnd: { x: 10.8, z: -1.0 },
        heads: [
          { x: 10.8, z: 7.2, y: 5.6, facingYaw: Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: 10.8, z: 3.6, y: 5.6, facingYaw: Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: 10.8, z: 0.0, y: 5.6, facingYaw: Math.PI / 2, type: 'left-arrow-3', group: 'EW_LEFT' },
        ],
      },
      {
        id: 'ew-wb-far',
        group: 'EW',
        polePos: { x: -10.8, z: -12.0 },
        armEnd: { x: -10.8, z: 1.0 },
        heads: [
          { x: -10.8, z: -7.2, y: 5.6, facingYaw: -Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: -10.8, z: -3.6, y: 5.6, facingYaw: -Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: -10.8, z: 0.0, y: 5.6, facingYaw: -Math.PI / 2, type: 'left-arrow-3', group: 'EW_LEFT' },
        ],
      },
    ],
    pedestrianFixtures: [
      { id: 'ped-se-ew', group: 'PED_EW', x: 10.2, z: 11.8, y: 2.6, facingYaw: Math.PI / 2 },
      { id: 'ped-se-ns', group: 'PED_NS', x: 10.4, z: 11.6, y: 2.6, facingYaw: 0 },
      { id: 'ped-sw-ew', group: 'PED_EW', x: -10.2, z: 11.8, y: 2.6, facingYaw: -Math.PI / 2 },
      { id: 'ped-sw-ns', group: 'PED_NS', x: -10.4, z: 11.6, y: 2.6, facingYaw: 0 },
      { id: 'ped-ne-ew', group: 'PED_EW', x: 10.2, z: -11.8, y: 2.6, facingYaw: Math.PI / 2 },
      { id: 'ped-ne-ns', group: 'PED_NS', x: 10.4, z: -11.6, y: 2.6, facingYaw: Math.PI },
      { id: 'ped-nw-ew', group: 'PED_EW', x: -10.2, z: -11.8, y: 2.6, facingYaw: -Math.PI / 2 },
      { id: 'ped-nw-ns', group: 'PED_NS', x: -10.4, z: -11.6, y: 2.6, facingYaw: Math.PI },
    ],
  };

  // EB outer right turn onto SB outer (-5.4, +Z)
  const ebRightTurnPts = joinSegments([
    linePoints(-115, 7.2, -12.2, 7.2, 2.0),
    arcPoints(-12.2, 14.0, 6.8, -Math.PI / 2, 0, 0.5),
    linePoints(-5.4, 14.0, -5.4, 115, 2.0),
  ]);

  // Protected left turns from center bays (z = 0.0)
  const ebLeftTurnPts = joinSegments([
    linePoints(-115, 0.0, -12.0, 0.0, 2.0),
    arcPoints(-12.0, -13.8, 13.8, Math.PI / 2, 0, 0.5),
    linePoints(1.8, -13.8, 1.8, -115, 2.0),
  ]);

  const wbLeftTurnPts = joinSegments([
    linePoints(115, 0.0, 12.0, 0.0, 2.0),
    arcPoints(12.0, 13.8, 13.8, -Math.PI / 2, -Math.PI, 0.5),
    linePoints(-1.8, 13.8, -1.8, 115, 2.0),
  ]);

  const aiRoutes = [
    {
      id: 'eb-outer-thru',
      points: linePoints(-115, 7.2, 115, 7.2, 2.0),
      speedLimitMps: 15.6, // ~35 mph
      spawnWeight: 3.2,
      lightGroup: 'EW',
      stopLineS: 115 - stopDistEW,
      gapGroup: 'eb-cross',
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'eb-inner-thru',
      points: linePoints(-115, 3.6, 115, 3.6, 2.0),
      speedLimitMps: 16.0,
      spawnWeight: 2.4,
      lightGroup: 'EW',
      stopLineS: 115 - stopDistEW,
      gapGroup: 'eb-cross',
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'eb-right-turn',
      points: ebRightTurnPts,
      speedLimitMps: 13.0,
      spawnWeight: 1.0,
      lightGroup: 'EW',
      stopLineS: 115 - stopDistEW,
      gapGroup: 'eb-cross',
      priority: 7,
      signalWindows: [{ startS: 78, endS: 116, side: 'right' }],
    },
    {
      id: 'eb-left-turn',
      points: ebLeftTurnPts,
      speedLimitMps: 13.4,
      spawnWeight: 1.8,
      lightGroup: 'EW_LEFT',
      stopLineS: 115 - stopDistEW,
      priority: 10,
      signalWindows: [{ startS: 74, endS: 122, side: 'left' }],
    },
    {
      id: 'wb-left-turn',
      points: wbLeftTurnPts,
      speedLimitMps: 13.4,
      spawnWeight: 1.6,
      lightGroup: 'EW_LEFT',
      stopLineS: 115 - stopDistEW,
      priority: 10,
      signalWindows: [{ startS: 74, endS: 122, side: 'left' }],
    },
    {
      id: 'wb-outer-thru',
      points: linePoints(115, -7.2, -115, -7.2, 2.0),
      speedLimitMps: 15.6,
      spawnWeight: 1.8,
      lightGroup: 'EW',
      stopLineS: 115 - stopDistEW,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'wb-inner-thru',
      points: linePoints(115, -3.6, -115, -3.6, 2.0),
      speedLimitMps: 16.0,
      spawnWeight: 1.5,
      lightGroup: 'EW',
      stopLineS: 115 - stopDistEW,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'sb-outer-thru',
      points: linePoints(-5.4, -115, -5.4, 115, 2.0),
      speedLimitMps: 15.0,
      spawnWeight: 1.2,
      lightGroup: 'NS',
      stopLineS: 115 - stopDistNS,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'sb-inner-thru',
      points: linePoints(-1.8, -115, -1.8, 115, 2.0),
      speedLimitMps: 15.0,
      spawnWeight: 1.0,
      lightGroup: 'NS',
      stopLineS: 115 - stopDistNS,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'nb-inner-thru',
      points: linePoints(1.8, 115, 1.8, -115, 2.0),
      speedLimitMps: 15.0,
      spawnWeight: 1.0,
      lightGroup: 'NS',
      stopLineS: 115 - stopDistNS,
      priority: 10,
      signalWindows: [],
    },
  ];

  const pedestrianCrossings = [
    { id: 'ror-s-ew', pedGroup: 'PED_EW', start: { x: -9.5, z: 11.2 }, end: { x: 9.5, z: 11.2 }, approachStart: { x: -14.0, z: 11.2 }, exitEnd: { x: 14.0, z: 11.2 }, width: 1.8 },
    { id: 'ror-s-we', pedGroup: 'PED_EW', start: { x: 9.5, z: 11.2 }, end: { x: -9.5, z: 11.2 }, approachStart: { x: 14.0, z: 11.2 }, exitEnd: { x: -14.0, z: 11.2 }, width: 1.8 },
    { id: 'ror-n-ew', pedGroup: 'PED_EW', start: { x: -9.5, z: -11.2 }, end: { x: 9.5, z: -11.2 }, approachStart: { x: -14.0, z: -11.2 }, exitEnd: { x: 14.0, z: -11.2 }, width: 1.8 },
    { id: 'ror-n-we', pedGroup: 'PED_EW', start: { x: 9.5, z: -11.2 }, end: { x: -9.5, z: -11.2 }, approachStart: { x: 14.0, z: -11.2 }, exitEnd: { x: -14.0, z: -11.2 }, width: 1.8 },
    { id: 'ror-e-ns', pedGroup: 'PED_NS', start: { x: 9.4, z: -11.3 }, end: { x: 9.4, z: 11.3 }, approachStart: { x: 9.4, z: -15.8 }, exitEnd: { x: 9.4, z: 15.8 }, width: 1.8 },
    { id: 'ror-e-sn', pedGroup: 'PED_NS', start: { x: 9.4, z: 11.3 }, end: { x: 9.4, z: -11.3 }, approachStart: { x: 9.4, z: 15.8 }, exitEnd: { x: 9.4, z: -15.8 }, width: 1.8 },
    { id: 'ror-w-ns', pedGroup: 'PED_NS', start: { x: -9.4, z: -11.3 }, end: { x: -9.4, z: 11.3 }, approachStart: { x: -9.4, z: -15.8 }, exitEnd: { x: -9.4, z: 15.8 }, width: 1.8 },
    { id: 'ror-w-sn', pedGroup: 'PED_NS', start: { x: -9.4, z: 11.3 }, end: { x: -9.4, z: -11.3 }, approachStart: { x: -9.4, z: 15.8 }, exitEnd: { x: -9.4, z: -15.8 }, width: 1.8 },
  ];

  const targetZone = {
    x: 34.0,
    z: 7.2,
    width: 4.2,
    length: 11.0,
    yaw: -Math.PI / 2,
    headingTolerance: 0.35,
    chevrons: [
      { x: 30.5, z: 7.2, yaw: -Math.PI / 2 },
      { x: 34.0, z: 7.2, yaw: -Math.PI / 2 },
      { x: 37.5, z: 7.2, yaw: -Math.PI / 2 },
    ],
  };

  function createRuleTracker() {
    let stoppedAtStopBar = false;
    let enteredIntersection = false;
    let enteredOnRed = false;
    let enteredDuringProtectedLeft = false;
    let usedRightSignal = false;

    return {
      update(playerState, lightStates) {
        const speedMph = Math.abs(playerState.speed) * MPS_TO_MPH;
        const frontZ = playerState.z - 2.25;

        // Check full stop behind / near stop bar (z = 13.8)
        if (!enteredIntersection && playerState.z <= 22.5 && frontZ >= stopDistNS - 1.0) {
          if (speedMph < 0.5) {
            stoppedAtStopBar = true;
          }
        }

        // Track right signal usage before clearing into EB lane
        if (playerState.signal === 'right' && playerState.x < 20.0) {
          usedRightSignal = true;
        }

        // Detect crossing stop bar into intersection
        if (!enteredIntersection && frontZ < stopDistNS - 0.15) {
          enteredIntersection = true;
          if (lightStates.NS === 'red') {
            enteredOnRed = true;
          }
          if (lightStates.EW_LEFT === 'green') {
            enteredDuringProtectedLeft = true;
          }
        }
      },

      finalize(outcome, collisionTarget = null) {
        const stopPassed = !enteredOnRed || stoppedAtStopBar;
        const stopDetail = enteredOnRed
          ? stoppedAtStopBar
            ? enteredDuringProtectedLeft
              ? 'Stopped behind the stop bar and turned legally during the protected cross-street left arrow.'
              : 'Came to a full stop (< 0.5 mph) behind the stop bar before turning on red.'
            : 'Rolling stop on red — must come to a full stop (< 0.5 mph) before entering.'
          : 'Entered on green signal.';

        const noCollision = outcome !== 'collided';
        const collisionDetail = noCollision
          ? 'Yielded safely to cross traffic and pedestrians.'
          : collisionTarget === 'pedestrian'
            ? 'Collided with a pedestrian in the crosswalk.'
            : 'Collided with another vehicle.';

        return [
          {
            label: 'Full stop on red',
            passed: stopPassed,
            detail: stopDetail,
          },
          {
            label: 'Right turn signal (E)',
            passed: usedRightSignal,
            detail: usedRightSignal
              ? 'Activated right blinker before turning.'
              : 'Did not signal right (E) before turning.',
          },
          {
            label: 'Safe gap & yielded to traffic/pedestrians',
            passed: noCollision,
            detail: collisionDetail,
          },
        ];
      },

      getLiveHints() {
        const hints = [];
        if (!enteredIntersection && !stoppedAtStopBar) {
          hints.push('Stop completely (< 0.5 mph) behind the stop bar.');
        } else if (!enteredIntersection) {
          hints.push(
            usedRightSignal
              ? 'Check cross traffic, signals, and crosswalk pedestrians, then turn right.'
              : 'Signal right (E) and check cross traffic & pedestrians.'
          );
        } else {
          hints.push('Yield to any pedestrians in the East crosswalk and merge into the outer lane.');
        }
        return hints;
      },
    };
  }

  return {
    id: 'right-on-red',
    title: 'Right on Red',
    subtitle: '4-Way Stoplight',
    objective: SCENARIO_LIST[0].objective,
    defaultSeed: 4201,
    prewarmSeconds: 14,
    playerSpawn: { x: 5.4, z: 23.0, yaw: 0 },
    targetZone,
    trafficLights,
    roadSpec: {
      asphaltRects,
      asphaltPolygons,
      asphaltRings: [],
      islands: [],
      lines,
      crosswalks,
      arrows,
      yieldLines: [],
      goreChevrons: [],
    },
    aiRoutes,
    pedestrianCrossings,
    createRuleTracker,
  };
}

// ============================================================================
// PRESET 2: UNPROTECTED LEFT
// ============================================================================
function buildUnprotectedLeftScenario() {
  const nsHalfW = 9.0; // 5 lanes: SB (-7.2, -3.6), center left-turn bay (0.0), NB (+3.6, +7.2)
  const ewHalfW = 7.2; // 4 lanes: WB (-5.4, -1.8), EB (+1.8, +5.4)
  const stopDistNS = 12.0;
  const stopDistEW = 13.8;
  const roadLen = 250;

  const asphaltRects = [
    { x: 0, z: 0, width: nsHalfW * 2, length: roadLen, yaw: 0 },
    { x: 0, z: 0, width: roadLen, length: ewHalfW * 2, yaw: 0 },
  ];

  const asphaltPolygons = [
    cornerFilletPolygon(1, 1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(-1, 1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(1, -1, nsHalfW, ewHalfW, 5.0),
    cornerFilletPolygon(-1, -1, nsHalfW, ewHalfW, 5.0),
  ];

  const lines = [
    // South approach: double-yellow separating SB (-1.8) from center NB left-turn bay (0.0)
    { type: 'double-yellow', points: [{ x: -1.8, z: stopDistNS }, { x: -1.8, z: 125 }] },
    // Solid white separating NB left-turn bay (0.0) from NB inner through (+3.6)
    { type: 'solid-white', points: [{ x: 1.8, z: stopDistNS }, { x: 1.8, z: 50 }] },
    { type: 'dashed-white', points: [{ x: 1.8, z: 50 }, { x: 1.8, z: 125 }], dashLength: 3.0, gapLength: 4.5 },

    // North approach: double-yellow separating SB (-1.8) from NB (+1.8) with painted median bay closed to SB
    { type: 'double-yellow', points: [{ x: -1.8, z: -125 }, { x: -1.8, z: -stopDistNS }] },
    { type: 'double-yellow', points: [{ x: 1.8, z: -125 }, { x: 1.8, z: -stopDistNS }] },

    // Through lane dashed dividers
    { type: 'dashed-white', points: [{ x: -5.4, z: -125 }, { x: -5.4, z: -stopDistNS }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: -5.4, z: stopDistNS }, { x: -5.4, z: 125 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: 5.4, z: -125 }, { x: 5.4, z: -stopDistNS }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: 5.4, z: stopDistNS }, { x: 5.4, z: 125 }], dashLength: 3.0, gapLength: 4.5 },

    // EW center double-yellow & dashed dividers
    { type: 'double-yellow', points: [{ x: -125, z: 0 }, { x: -stopDistEW, z: 0 }] },
    { type: 'double-yellow', points: [{ x: stopDistEW, z: 0 }, { x: 125, z: 0 }] },
    { type: 'dashed-white', points: [{ x: -125, z: 3.6 }, { x: -stopDistEW, z: 3.6 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: -125, z: -3.6 }, { x: -stopDistEW, z: -3.6 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: stopDistEW, z: 3.6 }, { x: 125, z: 3.6 }], dashLength: 3.0, gapLength: 4.5 },
    { type: 'dashed-white', points: [{ x: stopDistEW, z: -3.6 }, { x: 125, z: -3.6 }], dashLength: 3.0, gapLength: 4.5 },

    // Solid white edge lines
    { type: 'solid-white', points: [{ x: 8.85, z: -125 }, { x: 8.85, z: -12.2 }] },
    { type: 'solid-white', points: [{ x: -8.85, z: -125 }, { x: -8.85, z: -12.2 }] },
    { type: 'solid-white', points: [{ x: 8.85, z: 12.2 }, { x: 8.85, z: 125 }] },
    { type: 'solid-white', points: [{ x: -8.85, z: 12.2 }, { x: -8.85, z: 125 }] },
    { type: 'solid-white', points: [{ x: -125, z: 7.05 }, { x: -14.0, z: 7.05 }] },
    { type: 'solid-white', points: [{ x: -125, z: -7.05 }, { x: -14.0, z: -7.05 }] },
    { type: 'solid-white', points: [{ x: 14.0, z: 7.05 }, { x: 125, z: 7.05 }] },
    { type: 'solid-white', points: [{ x: 14.0, z: -7.05 }, { x: 125, z: -7.05 }] },

    // Stop bars behind crosswalks
    { type: 'stop-bar', points: [{ x: -1.6, z: stopDistNS }, { x: 8.8, z: stopDistNS }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: -8.8, z: -stopDistNS }, { x: -2.0, z: -stopDistNS }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: -stopDistEW, z: 0.2 }, { x: -stopDistEW, z: 7.0 }], width: 0.55 },
    { type: 'stop-bar', points: [{ x: stopDistEW, z: -7.0 }, { x: stopDistEW, z: -0.2 }], width: 0.55 },
  ];

  const crosswalks = [
    { id: 'ul-cw-south', x0: -9.8, z0: 9.4, x1: 9.8, z1: 9.4, width: 2.4 },
    { id: 'ul-cw-north', x0: -9.8, z0: -9.4, x1: 9.8, z1: -9.4, width: 2.4 },
    { id: 'ul-cw-east', x0: 11.2, z0: -8.0, x1: 11.2, z1: 8.0, width: 2.4 },
    { id: 'ul-cw-west', x0: -11.2, z0: -8.0, x1: -11.2, z1: 8.0, width: 2.4 },
  ];

  const arrows = [
    { x: 0.0, z: 15.5, yaw: 0, kind: 'left' },
    { x: 0.0, z: 29.0, yaw: 0, kind: 'left' },
    { x: 3.6, z: 15.5, yaw: 0, kind: 'straight' },
    { x: 7.2, z: 15.5, yaw: 0, kind: 'straight-right' },
    { x: -3.6, z: -15.5, yaw: Math.PI, kind: 'straight' },
    { x: -7.2, z: -15.5, yaw: Math.PI, kind: 'straight-right' },
    { x: -17.0, z: 5.4, yaw: -Math.PI / 2, kind: 'straight-right' },
    { x: -17.0, z: 1.8, yaw: -Math.PI / 2, kind: 'straight' },
    { x: 17.0, z: -5.4, yaw: Math.PI / 2, kind: 'straight-right' },
    { x: 17.0, z: -1.8, yaw: Math.PI / 2, kind: 'straight' },
  ];

  const trafficLights = {
    cycleLength: 53.5,
    phases: [
      { duration: 10.0, groups: { NS: 'green', NS_LEFT: 'permissive', EW: 'red', PED_NS: 'walk', PED_EW: 'dont-walk' } },
      { duration: 9.0, groups: { NS: 'green', NS_LEFT: 'permissive', EW: 'red', PED_NS: 'flashing-dont-walk', PED_EW: 'dont-walk' } },
      { duration: 3.0, groups: { NS: 'yellow', NS_LEFT: 'yellow', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 1.0, groups: { NS: 'red', NS_LEFT: 'red', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 7.5, groups: { NS: 'red', NS_LEFT: 'red', EW: 'green', PED_NS: 'dont-walk', PED_EW: 'walk' } },
      { duration: 9.0, groups: { NS: 'red', NS_LEFT: 'red', EW: 'green', PED_NS: 'dont-walk', PED_EW: 'flashing-dont-walk' } },
      { duration: 3.0, groups: { NS: 'red', NS_LEFT: 'red', EW: 'yellow', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 1.0, groups: { NS: 'red', NS_LEFT: 'red', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 6.5, groups: { NS: 'red', NS_LEFT: 'green', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 2.5, groups: { NS: 'red', NS_LEFT: 'yellow', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
      { duration: 1.0, groups: { NS: 'red', NS_LEFT: 'red', EW: 'red', PED_NS: 'dont-walk', PED_EW: 'dont-walk' } },
    ],
    fixtures: [
      {
        id: 'ns-nb-far',
        group: 'NS',
        polePos: { x: 12.0, z: -12.2 },
        armEnd: { x: -1.4, z: -12.2 },
        heads: [
          { x: 0.0, z: -12.2, y: 5.7, facingYaw: Math.PI, type: 'left-protected-permissive', group: 'NS', leftGroup: 'NS_LEFT' },
          { x: 3.6, z: -12.2, y: 5.6, facingYaw: Math.PI, type: 'ball-3', group: 'NS' },
          { x: 7.2, z: -12.2, y: 5.6, facingYaw: Math.PI, type: 'ball-3', group: 'NS' },
        ],
      },
      {
        id: 'ns-sb-far',
        group: 'NS',
        polePos: { x: -12.0, z: 12.2 },
        armEnd: { x: -2.2, z: 12.2 },
        heads: [
          { x: -3.6, z: 12.2, y: 5.6, facingYaw: 0, type: 'ball-3', group: 'NS' },
          { x: -7.2, z: 12.2, y: 5.6, facingYaw: 0, type: 'ball-3', group: 'NS' },
        ],
      },
      {
        id: 'ew-eb-far',
        group: 'EW',
        polePos: { x: 12.2, z: 9.4 },
        armEnd: { x: 12.2, z: 1.0 },
        heads: [
          { x: 12.2, z: 5.4, y: 5.6, facingYaw: Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: 12.2, z: 1.8, y: 5.6, facingYaw: Math.PI / 2, type: 'ball-3', group: 'EW' },
        ],
      },
      {
        id: 'ew-wb-far',
        group: 'EW',
        polePos: { x: -12.2, z: -9.4 },
        armEnd: { x: -12.2, z: -1.0 },
        heads: [
          { x: -12.2, z: -5.4, y: 5.6, facingYaw: -Math.PI / 2, type: 'ball-3', group: 'EW' },
          { x: -12.2, z: -1.8, y: 5.6, facingYaw: -Math.PI / 2, type: 'ball-3', group: 'EW' },
        ],
      },
    ],
    pedestrianFixtures: [
      { id: 'ul-ped-se-ew', group: 'PED_EW', x: 11.8, z: 10.2, y: 2.6, facingYaw: Math.PI / 2 },
      { id: 'ul-ped-se-ns', group: 'PED_NS', x: 11.6, z: 10.4, y: 2.6, facingYaw: 0 },
      { id: 'ul-ped-sw-ew', group: 'PED_EW', x: -11.8, z: 10.2, y: 2.6, facingYaw: -Math.PI / 2 },
      { id: 'ul-ped-sw-ns', group: 'PED_NS', x: -11.6, z: 10.4, y: 2.6, facingYaw: 0 },
      { id: 'ul-ped-ne-ew', group: 'PED_EW', x: 11.8, z: -10.2, y: 2.6, facingYaw: Math.PI / 2 },
      { id: 'ul-ped-ne-ns', group: 'PED_NS', x: 11.6, z: -10.4, y: 2.6, facingYaw: Math.PI },
      { id: 'ul-ped-nw-ew', group: 'PED_EW', x: -11.8, z: -10.2, y: 2.6, facingYaw: -Math.PI / 2 },
      { id: 'ul-ped-nw-ns', group: 'PED_NS', x: -11.6, z: -10.4, y: 2.6, facingYaw: Math.PI },
    ],
  };

  const sbRightTurnPts = joinSegments([
    linePoints(-7.2, -120, -7.2, -12.2, 2.0),
    arcPoints(-14.0, -12.2, 6.8, 0, Math.PI / 2, 0.5),
    linePoints(-14.0, -5.4, -120, -5.4, 2.0),
  ]);

  const aiRoutes = [
    {
      id: 'sb-inner-thru',
      points: linePoints(-3.6, -120, -3.6, 120, 2.0),
      speedLimitMps: 15.6,
      spawnWeight: 3.2,
      lightGroup: 'NS',
      stopLineS: 120 - stopDistNS,
      gapGroup: 'sb-oncoming',
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'sb-outer-thru',
      points: linePoints(-7.2, -120, -7.2, 120, 2.0),
      speedLimitMps: 15.4,
      spawnWeight: 3.0,
      lightGroup: 'NS',
      stopLineS: 120 - stopDistNS,
      gapGroup: 'sb-oncoming',
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'sb-right-turn',
      points: sbRightTurnPts,
      speedLimitMps: 12.8,
      spawnWeight: 0.9,
      lightGroup: 'NS',
      stopLineS: 120 - stopDistNS,
      gapGroup: 'sb-oncoming',
      priority: 7,
      signalWindows: [{ startS: 80, endS: 118, side: 'right' }],
    },
    {
      id: 'nb-inner-thru',
      points: linePoints(3.6, 120, 3.6, -120, 2.0),
      speedLimitMps: 15.6,
      spawnWeight: 1.8,
      lightGroup: 'NS',
      stopLineS: 120 - stopDistNS,
      priority: 9,
      signalWindows: [],
    },
    {
      id: 'nb-outer-thru',
      points: linePoints(7.2, 120, 7.2, -120, 2.0),
      speedLimitMps: 15.6,
      spawnWeight: 1.6,
      lightGroup: 'NS',
      stopLineS: 120 - stopDistNS,
      priority: 9,
      signalWindows: [],
    },
    {
      id: 'eb-outer-thru',
      points: linePoints(-120, 5.4, 120, 5.4, 2.0),
      speedLimitMps: 14.5,
      spawnWeight: 1.4,
      lightGroup: 'EW',
      stopLineS: 120 - stopDistEW,
      priority: 8,
      signalWindows: [],
    },
    {
      id: 'eb-inner-thru',
      points: linePoints(-120, 1.8, 120, 1.8, 2.0),
      speedLimitMps: 14.5,
      spawnWeight: 1.2,
      lightGroup: 'EW',
      stopLineS: 120 - stopDistEW,
      priority: 8,
      signalWindows: [],
    },
    {
      id: 'wb-outer-thru',
      points: linePoints(120, -5.4, -120, -5.4, 2.0),
      speedLimitMps: 14.5,
      spawnWeight: 1.4,
      lightGroup: 'EW',
      stopLineS: 120 - stopDistEW,
      priority: 8,
      signalWindows: [],
    },
  ];

  const pedestrianCrossings = [
    { id: 'ul-s-ew', pedGroup: 'PED_EW', start: { x: -11.3, z: 9.4 }, end: { x: 11.3, z: 9.4 }, approachStart: { x: -15.8, z: 9.4 }, exitEnd: { x: 15.8, z: 9.4 }, width: 1.8 },
    { id: 'ul-s-we', pedGroup: 'PED_EW', start: { x: 11.3, z: 9.4 }, end: { x: -11.3, z: 9.4 }, approachStart: { x: 15.8, z: 9.4 }, exitEnd: { x: -15.8, z: 9.4 }, width: 1.8 },
    { id: 'ul-n-ew', pedGroup: 'PED_EW', start: { x: -11.3, z: -9.4 }, end: { x: 11.3, z: -9.4 }, approachStart: { x: -15.8, z: -9.4 }, exitEnd: { x: 15.8, z: -9.4 }, width: 1.8 },
    { id: 'ul-n-we', pedGroup: 'PED_EW', start: { x: 11.3, z: -9.4 }, end: { x: -11.3, z: -9.4 }, approachStart: { x: 15.8, z: -9.4 }, exitEnd: { x: -15.8, z: -9.4 }, width: 1.8 },
    { id: 'ul-e-ns', pedGroup: 'PED_NS', start: { x: 11.2, z: -9.5 }, end: { x: 11.2, z: 9.5 }, approachStart: { x: 11.2, z: -14.0 }, exitEnd: { x: 11.2, z: 14.0 }, width: 1.8 },
    { id: 'ul-e-sn', pedGroup: 'PED_NS', start: { x: 11.2, z: 9.5 }, end: { x: 11.2, z: -9.5 }, approachStart: { x: 11.2, z: 14.0 }, exitEnd: { x: 11.2, z: -14.0 }, width: 1.8 },
    { id: 'ul-w-ns', pedGroup: 'PED_NS', start: { x: -11.2, z: -9.5 }, end: { x: -11.2, z: 9.5 }, approachStart: { x: -11.2, z: -14.0 }, exitEnd: { x: -11.2, z: 14.0 }, width: 1.8 },
    { id: 'ul-w-sn', pedGroup: 'PED_NS', start: { x: -11.2, z: 9.5 }, end: { x: -11.2, z: -9.5 }, approachStart: { x: -11.2, z: 14.0 }, exitEnd: { x: -11.2, z: -14.0 }, width: 1.8 },
  ];

  const targetZone = {
    x: -34.0,
    z: -1.8,
    width: 4.2,
    length: 11.0,
    yaw: Math.PI / 2,
    headingTolerance: 0.35,
    chevrons: [
      { x: -30.5, z: -1.8, yaw: Math.PI / 2 },
      { x: -34.0, z: -1.8, yaw: Math.PI / 2 },
      { x: -37.5, z: -1.8, yaw: Math.PI / 2 },
    ],
  };

  function createRuleTracker() {
    let usedLeftSignal = false;
    let enteredIntersection = false;
    let enteredOnRed = false;

    return {
      update(playerState, lightStates) {
        const frontZ = playerState.z - 2.25;
        if (playerState.signal === 'left' && playerState.x > -18.0) {
          usedLeftSignal = true;
        }
        if (!enteredIntersection && frontZ < stopDistNS - 0.2) {
          enteredIntersection = true;
          const nsLegal = lightStates.NS === 'green' || lightStates.NS === 'yellow';
          const leftLegal = lightStates.NS_LEFT === 'green' || lightStates.NS_LEFT === 'yellow';
          if (!nsLegal && !leftLegal) {
            enteredOnRed = true;
          }
        }
      },

      finalize(outcome, collisionTarget = null) {
        const noCollision = outcome !== 'collided';
        const yieldDetail = noCollision
          ? 'Yielded safely to Southbound oncoming traffic and crosswalk pedestrians.'
          : collisionTarget === 'pedestrian'
            ? 'Collided with a pedestrian in the crosswalk.'
            : 'Collided with another vehicle.';

        return [
          {
            label: 'Left turn signal (Q)',
            passed: usedLeftSignal,
            detail: usedLeftSignal
              ? 'Signaled left before turning.'
              : 'Did not activate left turn signal (Q).',
          },
          {
            label: 'Entered on green/yellow',
            passed: !enteredOnRed,
            detail: !enteredOnRed
              ? 'Entered intersection legally on green/yellow or protected arrow.'
              : 'Entered intersection past stop bar on red.',
          },
          {
            label: 'Yielded to oncoming traffic',
            passed: noCollision,
            detail: yieldDetail,
          },
        ];
      },

      getLiveHints() {
        const hints = [];
        if (!usedLeftSignal) {
          hints.push('Activate left turn signal (Q).');
        }
        if (!enteredIntersection) {
          hints.push('Creep forward on green and yield to oncoming Southbound traffic.');
        } else {
          hints.push('Wait for a clean gap in Southbound lanes & West crosswalk pedestrians, then turn left.');
        }
        return hints;
      },
    };
  }

  return {
    id: 'unprotected-left',
    title: 'Unprotected Left',
    subtitle: '4-Way Solid Green',
    objective: SCENARIO_LIST[1].objective,
    defaultSeed: 4202,
    prewarmSeconds: 14,
    playerSpawn: { x: 0.0, z: 22.5, yaw: 0 },
    targetZone,
    trafficLights,
    roadSpec: {
      asphaltRects,
      asphaltPolygons,
      asphaltRings: [],
      islands: [],
      lines,
      crosswalks,
      arrows,
      yieldLines: [],
      goreChevrons: [],
    },
    aiRoutes,
    pedestrianCrossings,
    createRuleTracker,
  };
}

// ============================================================================
// PRESET 3: MULTI-LANE ROUNDABOUT
// ============================================================================
function buildRoundaboutScenario() {
  const innerCircR = 14.6;
  const outerCircR = 18.2;
  const outerCurbR = 20.2;
  const innerLaneOffset = 2.6;
  const outerLaneOffset = 6.2;
  const legHalfW = 8.4; // asphalt half-width of each leg [-8.4, +8.4]
  const yieldDist = 22.8;

  const asphaltRings = [{ cx: 0, cz: 0, innerR: 12.2, outerR: 20.6 }];

  // 4 legs extending from d = 24 to d = 115, plus flared throat polygons into ring
  const asphaltRects = [
    { x: 0, z: 69.5, width: legHalfW * 2, length: 91, yaw: 0 },   // South leg
    { x: 69.5, z: 0, width: 91, length: legHalfW * 2, yaw: 0 },   // East leg
    { x: 0, z: -69.5, width: legHalfW * 2, length: 91, yaw: 0 },  // North leg
    { x: -69.5, z: 0, width: 91, length: legHalfW * 2, yaw: 0 },  // West leg
  ];

  // Smooth flared throat polygon on South leg connecting z=26 (±8.4) into ring outerR=20.4
  const southThroatPts = [
    { x: -12.5, z: 16.0 },
    { x: -10.8, z: 20.0 },
    { x: -8.4, z: 25.0 },
    { x: 8.4, z: 25.0 },
    { x: 10.8, z: 20.0 },
    { x: 12.5, z: 16.0 },
  ];

  const asphaltPolygons = [
    { points: rotPointsCCW90(southThroatPts, 0) },
    { points: rotPointsCCW90(southThroatPts, 1) },
    { points: rotPointsCCW90(southThroatPts, 2) },
    { points: rotPointsCCW90(southThroatPts, 3) },
  ];

  // Central island + truck apron + 4 triangular splitter islands
  const southSplitterPts = [
    { x: -1.5, z: 21.6 },
    { x: 1.5, z: 21.6 },
    { x: 0.75, z: 33.0 },
    { x: 0.25, z: 44.0 },
    { x: -0.25, z: 44.0 },
    { x: -0.75, z: 33.0 },
  ];

  const islands = [
    { type: 'circle', cx: 0, cz: 0, radius: 10.0, apronRadius: 12.5 },
    { type: 'polygon', points: rotPointsCCW90(southSplitterPts, 0) },
    { type: 'polygon', points: rotPointsCCW90(southSplitterPts, 1) },
    { type: 'polygon', points: rotPointsCCW90(southSplitterPts, 2) },
    { type: 'polygon', points: rotPointsCCW90(southSplitterPts, 3) },
  ];

  // Markings: circulating dashed lane divider at R = 16.4, outer curb solid line, leg markings
  const lines = [
    {
      type: 'dashed-white',
      points: arcPoints(0, 0, 16.4, 0, Math.PI * 2, 1.2),
      dashLength: 2.4,
      gapLength: 3.2,
    },
    {
      type: 'solid-white',
      points: arcPoints(0, 0, 12.6, 0, Math.PI * 2, 1.2),
    },
  ];

  const yieldLines = [];
  const arrows = [];

  for (let k = 0; k < 4; k++) {
    // Leg lane dividers (dashed white at ±4.4 on entry and exit)
    lines.push({
      type: 'dashed-white',
      points: rotPointsCCW90([{ x: 4.4, z: 23.0 }, { x: 4.4, z: 112 }], k),
      dashLength: 3.0,
      gapLength: 4.5,
    });
    lines.push({
      type: 'dashed-white',
      points: rotPointsCCW90([{ x: -4.4, z: 23.0 }, { x: -4.4, z: 112 }], k),
      dashLength: 3.0,
      gapLength: 4.5,
    });
    // Outer edge lines
    lines.push({
      type: 'solid-white',
      points: rotPointsCCW90([{ x: 8.2, z: 24.5 }, { x: 8.2, z: 112 }], k),
    });
    lines.push({
      type: 'solid-white',
      points: rotPointsCCW90([{ x: -8.2, z: 24.5 }, { x: -8.2, z: 112 }], k),
    });
    // Center yellow beyond splitter (z = 44..112)
    lines.push({
      type: 'double-yellow',
      points: rotPointsCCW90([{ x: 0, z: 44.0 }, { x: 0, z: 112 }], k),
    });

    // Yield line on entry side (from x = 1.6 to x = 8.1 at z = 22.8)
    const yl0 = rotCCW90(1.6, yieldDist, k);
    const yl1 = rotCCW90(8.1, yieldDist, k);
    yieldLines.push({
      x0: yl0.x,
      z0: yl0.z,
      x1: yl1.x,
      z1: yl1.z,
      facingYaw: normalizeAngle(Math.PI - k * (Math.PI / 2)),
    });

    // Entry arrows
    const arrOuter = rotCCW90(outerLaneOffset, 30.0, k);
    const arrInner = rotCCW90(innerLaneOffset, 30.0, k);
    arrows.push({ x: arrOuter.x, z: arrOuter.z, yaw: normalizeAngle(-k * (Math.PI / 2)), kind: 'straight-right' });
    arrows.push({ x: arrInner.x, z: arrInner.z, yaw: normalizeAngle(-k * (Math.PI / 2)), kind: 'straight-left' });
  }

  // Helper to build exact CCW roundabout route from entry leg kIn to exit leg kOut
  // Legs: 0=South, 1=East, 2=North, 3=West.
  // South leg outer entry: (6.2, 110) -> (6.2, 24.5) curving onto R = 18.2 at a = +PI/2 - 0.62
  // Exit at leg kOut: leaves R at aExit + 0.62 curving onto (-laneOffset, 24.5) -> (-laneOffset, 110) in leg kOut local frame!
  function buildRoundaboutRoute(kIn, kOut, useInner) {
    const laneOff = useInner ? innerLaneOffset : outerLaneOffset;
    const ringR = useInner ? innerCircR : outerCircR;
    const joinOffset = useInner ? 0.68 : 0.62;

    // South-local entry points
    const aJoinLocal = Math.PI / 2 - joinOffset;
    const joinPtLocal = { x: ringR * Math.cos(aJoinLocal), z: ringR * Math.sin(aJoinLocal) };
    // CCW tangent at aJoinLocal (decreasing angle): (sin(a), -cos(a))
    const joinTanLocal = { x: Math.sin(aJoinLocal), z: -Math.cos(aJoinLocal) };

    const entryPtsLocal = joinSegments([
      linePoints(laneOff, 112, laneOff, 26.0, 2.0),
      cubicBezierPoints(
        { x: laneOff, z: 26.0 },
        { x: laneOff, z: 20.5 },
        { x: joinPtLocal.x - 4.2 * joinTanLocal.x, z: joinPtLocal.z - 4.2 * joinTanLocal.z },
        joinPtLocal,
        18
      ),
    ]);
    const entryPts = rotPointsCCW90(entryPtsLocal, kIn);

    // Circulating angle in global coordinates:
    // Leg k base angle on ring is theta(k) = PI/2 - k*(PI/2)
    const aStart = Math.PI / 2 - kIn * (Math.PI / 2) - joinOffset;
    let turns = (kOut - kIn + 4) % 4;
    if (turns === 0) turns = 4; // full loop if same leg
    const aEnd = Math.PI / 2 - (kIn + turns) * (Math.PI / 2) + joinOffset;

    const circPts = arcPoints(0, 0, ringR, aStart, aEnd, 0.7);

    // Exit points in kOut local frame (exit side is negative x: -laneOff, going +z outward)
    const aLeaveLocal = Math.PI / 2 + joinOffset;
    const leavePtLocal = { x: ringR * Math.cos(aLeaveLocal), z: ringR * Math.sin(aLeaveLocal) };
    const leaveTanLocal = { x: Math.sin(aLeaveLocal), z: -Math.cos(aLeaveLocal) };

    const exitPtsLocal = joinSegments([
      cubicBezierPoints(
        leavePtLocal,
        { x: leavePtLocal.x + 4.2 * leaveTanLocal.x, z: leavePtLocal.z + 4.2 * leaveTanLocal.z },
        { x: -laneOff, z: 20.5 },
        { x: -laneOff, z: 26.0 },
        18
      ),
      linePoints(-laneOff, 26.0, -laneOff, 112, 2.0),
    ]);
    const exitPts = rotPointsCCW90(exitPtsLocal, kOut);

    const pts = joinSegments([entryPts, circPts, exitPts]);

    // Calculate approximate path length & signal window before exit
    let entryLen = 0;
    for (let i = 1; i < entryPts.length; i++) {
      entryLen += distance2D(entryPts[i - 1].x, entryPts[i - 1].z, entryPts[i].x, entryPts[i].z);
    }
    const circLen = Math.abs(aEnd - aStart) * ringR;
    const exitStartS = entryLen + circLen;

    return {
      points: pts,
      yieldAtS: 112 - yieldDist,
      entryLeg: kIn,
      exitLeg: kOut,
      turns,
      useInner,
      signalWindows: [
        { startS: Math.max(entryLen + 2, exitStartS - 14), endS: exitStartS + 16, side: 'right' },
      ],
    };
  }

  // Build FHWA-compliant 2-lane roundabout AI routes (NO South-outer entry so player isn't rear-ended!)
  // Outer lane = 1st (right) or 2nd (straight) exit only; inner lane = 2nd (straight) or 3rd (left) exit only.
  // Legs: 0=S, 1=E, 2=N, 3=W
  const routeDefs = [
    { id: 'rb-w-e-outer', built: buildRoundaboutRoute(3, 1, false), weight: 3.2, priority: 10, speedLimitMps: 11.2, extra: { gapGroup: 'rb-west' } },
    { id: 'rb-w-s-outer', built: buildRoundaboutRoute(3, 0, false), weight: 1.0, priority: 10, speedLimitMps: 10.5, extra: { gapGroup: 'rb-west' } },
    { id: 'rb-w-n-inner', built: buildRoundaboutRoute(3, 2, true), weight: 2.0, priority: 10, speedLimitMps: 9.4, extra: { gapGroup: 'rb-west' } },
    { id: 'rb-w-e-inner', built: buildRoundaboutRoute(3, 1, true), weight: 2.0, priority: 10, speedLimitMps: 9.4, extra: { gapGroup: 'rb-west' } },
    { id: 'rb-n-s-outer', built: buildRoundaboutRoute(2, 0, false), weight: 1.4, priority: 10, speedLimitMps: 11.2 },
    { id: 'rb-n-s-inner', built: buildRoundaboutRoute(2, 0, true), weight: 1.5, priority: 10, speedLimitMps: 9.4 },
    { id: 'rb-n-e-inner', built: buildRoundaboutRoute(2, 1, true), weight: 2.0, priority: 10, speedLimitMps: 9.4 },
    { id: 'rb-e-w-outer', built: buildRoundaboutRoute(1, 3, false), weight: 1.8, priority: 10, speedLimitMps: 11.2 },
    { id: 'rb-e-n-outer', built: buildRoundaboutRoute(1, 2, false), weight: 1.0, priority: 10, speedLimitMps: 10.5 },
    { id: 'rb-e-s-inner', built: buildRoundaboutRoute(1, 0, true), weight: 1.4, priority: 10, speedLimitMps: 9.4 },
    { id: 'rb-s-n-inner', built: buildRoundaboutRoute(0, 2, true), weight: 1.1, priority: 10, speedLimitMps: 9.4 },
  ];

  function getConflictCheckRoutes(entryLeg, selfId) {
    return routeDefs
      .filter((other) => {
        if (other.id === selfId) return false;
        const rel = (entryLeg - other.built.entryLeg + 4) % 4;
        return rel > 0 && rel < other.built.turns;
      })
      .map((other) => other.id);
  }

  const aiRoutes = routeDefs.map((def) => ({
    id: def.id,
    points: def.built.points,
    speedLimitMps: def.speedLimitMps,
    spawnWeight: def.weight,
    priority: def.priority,
    signalWindows: def.built.signalWindows,
    yieldRules: [
      {
        yieldAtS: def.built.yieldAtS,
        checkRoutes: getConflictCheckRoutes(def.built.entryLeg, def.id),
        circleRadiusMax: 25.0,
        minTimeToYield: def.built.useInner ? 4.2 : 3.9,
      },
    ],
    ...(def.extra ?? {}),
  }));

  // Note: North exit outer lane is at x = +6.2, z < -25 (moving North -Z, yaw = 0)
  // Verify: in rotCCW90(-laneOff, +Z, k=2): rotCCW90(-6.2, 42, 2) = (+6.2, -42)!
  const targetZone = {
    x: 6.2,
    z: -42.0,
    width: 4.2,
    length: 11.0,
    yaw: 0,
    headingTolerance: 0.35,
    chevrons: [
      { x: 6.2, z: -38.5, yaw: 0 },
      { x: 6.2, z: -42.0, yaw: 0 },
      { x: 6.2, z: -45.5, yaw: 0 },
    ],
  };

  function createRuleTracker() {
    let yieldedProperly = true;
    let enteredRing = false;
    let stayedCCWOuter = true;
    let signaledRightExit = false;
    let seenCloseThreatWhileSlow = false;

    return {
      update(playerState, _lightStates, _dt, vehicles = []) {
        const speedMph = Math.abs(playerState.speed) * MPS_TO_MPH;
        const r = Math.hypot(playerState.x, playerState.z);

        // Check yield at South entry yield line (z ~ 22.8)
        if (!enteredRing && playerState.z < yieldDist + 0.5) {
          enteredRing = true;
          // Check if any AI vehicle is approaching from SW/W inside the ring near South entry
          for (let i = 0; i < vehicles.length; i++) {
            const v = vehicles[i];
            const vr = Math.hypot(v.x, v.z);
            if (vr >= 12.0 && vr <= 21.0) {
              // Threat zone: SW quadrant approaching South entry (x < 6, z > 0)
              if (v.x > -19.0 && v.x < 6.0 && v.z > 2.0 && v.speed > 2.0) {
                const d = distance2D(playerState.x, playerState.z, v.x, v.z);
                if (d < 14.5 && speedMph > 7.0 && !seenCloseThreatWhileSlow) {
                  yieldedProperly = false;
                }
              }
            }
          }
        } else if (!enteredRing && playerState.z <= yieldDist + 8.0 && speedMph < 3.5) {
          seenCloseThreatWhileSlow = true;
        }

        // Check CCW circulation & outer lane discipline inside ring
        if (enteredRing && r < 21.0 && playerState.z < 19.0) {
          if (playerState.x < -3.0 || r < 11.8) {
            stayedCCWOuter = false;
          }
        }

        // Check right signal before taking North exit (NE quadrant or exit throat)
        if (playerState.signal === 'right' && playerState.z < 8.0 && playerState.x > 0.0) {
          signaledRightExit = true;
        }
      },

      finalize(outcome) {
        return [
          {
            label: 'Yielded at entry',
            passed: yieldedProperly,
            detail: yieldedProperly
              ? 'Yielded cleanly to circulating traffic.'
              : 'Entered directly in front of close circulating traffic.',
          },
          {
            label: 'CCW circulation',
            passed: stayedCCWOuter,
            detail: stayedCCWOuter
              ? 'Circulated counter-clockwise in the outer lane.'
              : 'Strayed across the central island or wrong-way.',
          },
          {
            label: 'Right exit signal (E)',
            passed: signaledRightExit,
            detail: signaledRightExit
              ? 'Signaled right before exiting Northbound.'
              : 'Did not signal right (E) before taking North exit.',
          },
          {
            label: 'No collision',
            passed: outcome !== 'collided',
            detail:
              outcome !== 'collided'
                ? 'Completed roundabout safely without collision.'
                : 'Collided with another vehicle.',
          },
        ];
      },

      getLiveHints() {
        if (!enteredRing) {
          return ['Yield at the white triangles to traffic circulating from your left.'];
        }
        if (!signaledRightExit) {
          return ['Stay CCW in the outer lane and signal right (E) before the North exit.'];
        }
        return ['Exit Northbound into the marked target zone.'];
      },
    };
  }

  return {
    id: 'multi-lane-roundabout',
    title: 'Roundabout',
    subtitle: '2-Lane Modern CCW',
    objective: SCENARIO_LIST[2].objective,
    defaultSeed: 4203,
    prewarmSeconds: 18,
    playerSpawn: { x: outerLaneOffset, z: 34.0, yaw: 0 },
    targetZone,
    trafficLights: {
      cycleLength: 60,
      phases: [{ duration: 60, groups: {} }],
      fixtures: [],
      pedestrianFixtures: [],
    },
    roadSpec: {
      asphaltRects,
      asphaltPolygons,
      asphaltRings,
      islands,
      lines,
      crosswalks: [],
      arrows,
      yieldLines,
      goreChevrons: [],
    },
    aiRoutes,
    pedestrianCrossings: [],
    createRuleTracker,
  };
}

// ============================================================================
// PRESET 4: HIGHWAY ONRAMP
// ============================================================================
function buildHighwayOnrampScenario() {
  // 3-lane Northbound highway:
  //   Left lane: x = -5.4, Center lane: x = -1.8, Right lane: x = +1.8
  // Parallel acceleration lane: x = +5.4 from z = +110 to z = -40 (150 m)
  // Merge taper: z = -40 to z = -80 (40 m)

  const asphaltRects = [
    // Main 3-lane highway (x from -8.2 to +4.6 -> center -1.8, width 12.8; z from +220 to -320 -> center -50, length 540)
    { x: -1.8, z: -50, width: 12.8, length: 540, yaw: 0 },
    // Parallel acceleration lane asphalt strip (x from +3.6 to +7.8 -> center +5.7, width 4.2; z from +110 to -40 -> center +35, length 150)
    { x: 5.7, z: 35, width: 4.2, length: 150, yaw: 0 },
  ];

  // Merge taper polygon (z = -40 to -80)
  const taperPolygon = {
    points: [
      { x: 3.6, z: -40.0 },
      { x: 7.8, z: -40.0 },
      { x: 4.6, z: -80.0 },
      { x: 3.6, z: -80.0 },
    ],
  };

  // Curved SE Onramp centerline points -> build flared asphalt polygon along ramp
  const rampCenterPts = joinSegments([
    linePoints(34.0, 185.0, 22.0, 158.0, 2.0),
    cubicBezierPoints(
      { x: 22.0, z: 158.0 },
      { x: 14.0, z: 140.0 },
      { x: 5.4, z: 128.0 },
      { x: 5.4, z: 110.0 },
      28
    ),
  ]);

  // Offset ramp centerline by ±2.6 m perpendicular to build clean ramp asphalt ribbon
  const leftEdge = [];
  const rightEdge = [];
  const rampHalfW = 2.6;
  for (let i = 0; i < rampCenterPts.length; i++) {
    const pPrev = rampCenterPts[Math.max(0, i - 1)];
    const pNext = rampCenterPts[Math.min(rampCenterPts.length - 1, i + 1)];
    const dx = pNext.x - pPrev.x;
    const dz = pNext.z - pPrev.z;
    const len = Math.hypot(dx, dz) || 1;
    // Right-hand perpendicular to (dx, dz) when moving North (-Z): (-dz, dx)/len
    const rx = -dz / len;
    const rz = dx / len;
    leftEdge.push({ x: rampCenterPts[i].x - rx * rampHalfW, z: rampCenterPts[i].z - rz * rampHalfW });
    rightEdge.push({ x: rampCenterPts[i].x + rx * rampHalfW, z: rampCenterPts[i].z + rz * rampHalfW });
  }
  const rampRibbonPts = [...leftEdge, ...rightEdge.slice().reverse()];

  // Gore fill polygon connecting highway right edge (x = +3.6) and ramp left edge from z = 132 to 110
  const goreFillPts = [
    { x: 3.6, z: 110.0 },
    { x: 3.6, z: 134.0 },
    { x: 10.0, z: 134.0 },
    { x: 5.4, z: 110.0 },
  ];

  const asphaltPolygons = [taperPolygon, { points: rampRibbonPts }, { points: goreFillPts }];

  const lines = [
    // Left yellow edge line (highway left shoulder)
    { type: 'solid-yellow', points: [{ x: -7.2, z: 220 }, { x: -7.2, z: -320 }] },
    // Lane dividers between Left (-5.4), Center (-1.8), Right (+1.8)
    { type: 'dashed-white', points: [{ x: -3.6, z: 220 }, { x: -3.6, z: -320 }], dashLength: 3.0, gapLength: 9.0 },
    { type: 'dashed-white', points: [{ x: 0.0, z: 220 }, { x: 0.0, z: -320 }], dashLength: 3.0, gapLength: 9.0 },
    // Highway right edge: solid below gore (z = 220..110), dashed along accel lane (z = 110..-40), solid after taper (z = -80..-320)
    { type: 'solid-white', points: [{ x: 3.6, z: 220 }, { x: 3.6, z: 110 }] },
    { type: 'dashed-white', points: [{ x: 3.6, z: 110 }, { x: 3.6, z: -40 }], dashLength: 3.0, gapLength: 6.0 },
    { type: 'solid-white', points: [{ x: 3.6, z: -80 }, { x: 3.6, z: -320 }] },
    // Accel lane outer right line + taper edge
    {
      type: 'solid-white',
      points: [
        ...rightEdge,
        { x: 7.4, z: -40.0 },
        { x: 3.8, z: -80.0 },
      ],
    },
    // Ramp left edge solid white through gore
    { type: 'solid-white', points: leftEdge },
  ];

  const goreChevrons = [
    { x: 4.5, z: 121.0, yaw: 0, width: 2.2, length: 16.0, spacing: 2.8 },
  ];

  const arrows = [
    { x: 5.4, z: 40.0, yaw: 0, kind: 'left' },
    { x: 5.4, z: -15.0, yaw: 0, kind: 'left' },
    { x: 5.4, z: -48.0, yaw: 0, kind: 'left' },
    { x: 1.8, z: -90.0, yaw: 0, kind: 'straight' },
    { x: -1.8, z: -90.0, yaw: 0, kind: 'straight' },
    { x: -5.4, z: -90.0, yaw: 0, kind: 'straight' },
  ];

  const aiRoutes = [
    {
      id: 'hwy-left-thru',
      points: linePoints(-5.4, 215, -5.4, -315, 3.0),
      speedLimitMps: 29.1, // ~65 mph
      spawnWeight: 2.4,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'hwy-center-thru',
      points: linePoints(-1.8, 215, -1.8, -315, 3.0),
      speedLimitMps: 26.8, // ~60 mph
      spawnWeight: 2.6,
      priority: 10,
      signalWindows: [],
    },
    {
      id: 'hwy-right-thru',
      points: linePoints(1.8, 215, 1.8, -315, 3.0),
      speedLimitMps: 24.6, // ~55 mph
      spawnWeight: 3.0,
      gapGroup: 'hwy-right',
      priority: 10,
      signalWindows: [],
    },
  ];

  // Player spawns on the onramp approaching the parallel acceleration lane
  // Tangent at (15.5, 143.5) heading NW toward (5.4, 110)
  const spawnYaw = normalizeAngle(Math.atan2(-(5.4 - 18.0), -(110.0 - 150.0)));
  const playerSpawn = { x: 16.2, z: 146.5, yaw: spawnYaw };

  const targetZone = {
    x: 1.8,
    z: -125.0,
    width: 4.2,
    length: 16.0,
    yaw: 0,
    headingTolerance: 0.28,
    chevrons: [
      { x: 1.8, z: -119.5, yaw: 0 },
      { x: 1.8, z: -125.0, yaw: 0 },
      { x: 1.8, z: -130.5, yaw: 0 },
    ],
  };

  function createRuleTracker() {
    let signaledLeftBeforeMerge = false;
    let merged = false;
    let mergeSpeedMph = 0;
    let mergeZ = 0;
    let crossedGore = false;

    return {
      update(playerState) {
        const speedMph = Math.abs(playerState.speed) * MPS_TO_MPH;

        // Check if player cuts across gore area (z in [111, 134], x < 5.0 && x > 3.2)
        if (playerState.z > 111.0 && playerState.z < 134.0 && playerState.x < 4.5) {
          crossedGore = true;
        }

        if (!merged && playerState.signal === 'left' && playerState.x > 3.2 && playerState.z < 130.0) {
          signaledLeftBeforeMerge = true;
        }

        if (!merged && playerState.z < 110.0 && playerState.x <= 3.35) {
          merged = true;
          mergeSpeedMph = speedMph;
          mergeZ = playerState.z;
        }
      },

      finalize(outcome) {
        const speedPassed = merged && mergeSpeedMph >= 45;
        const mergeClean = merged && mergeZ >= -80.0 && !crossedGore;

        return [
          {
            label: 'Left merge signal (Q)',
            passed: signaledLeftBeforeMerge,
            detail: signaledLeftBeforeMerge
              ? 'Signaled left before merging onto the highway.'
              : 'Did not signal left (Q) before merging.',
          },
          {
            label: 'Matched highway speed (45+ mph)',
            passed: speedPassed,
            detail: merged
              ? `Merged at ${Math.round(mergeSpeedMph)} mph (target >= 45 mph).`
              : 'Did not complete highway merge.',
          },
          {
            label: 'Merged cleanly before taper',
            passed: mergeClean,
            detail: crossedGore
              ? 'Crossed the painted gore area early.'
              : mergeClean
                ? 'Merged cleanly before the acceleration lane taper ended.'
                : 'Merged past the end of the acceleration taper.',
          },
          {
            label: 'No collision',
            passed: outcome !== 'collided',
            detail:
              outcome !== 'collided'
                ? 'Merged safely without collision.'
                : 'Collided with highway traffic.',
          },
        ];
      },

      getLiveHints() {
        if (!merged) {
          return [
            signaledLeftBeforeMerge
              ? 'Accelerate to 45+ mph and merge into the right highway lane before the taper.'
              : 'Accelerate along the ramp, signal left (Q), and match highway speed (45+ mph).',
          ];
        }
        return ['Maintain highway speed to the target zone.'];
      },
    };
  }

  return {
    id: 'highway-onramp',
    title: 'Highway Onramp',
    subtitle: 'Parallel Accel & Merge',
    objective: SCENARIO_LIST[3].objective,
    defaultSeed: 4204,
    prewarmSeconds: 20,
    playerSpawn,
    targetZone,
    trafficLights: {
      cycleLength: 60,
      phases: [{ duration: 60, groups: {} }],
      fixtures: [],
      pedestrianFixtures: [],
    },
    roadSpec: {
      asphaltRects,
      asphaltPolygons,
      asphaltRings: [],
      islands: [],
      lines,
      crosswalks: [],
      arrows,
      yieldLines: [],
      goreChevrons,
    },
    aiRoutes,
    pedestrianCrossings: [],
    createRuleTracker,
  };
}

const SCENARIO_FACTORIES = {
  'right-on-red': buildRightOnRedScenario,
  'unprotected-left': buildUnprotectedLeftScenario,
  'multi-lane-roundabout': buildRoundaboutScenario,
  'highway-onramp': buildHighwayOnrampScenario,
};

/**
 * Build and return a fresh scenario definition object by ID.
 * @param {string} [id='right-on-red']
 */
export function getScenario(id = 'right-on-red') {
  const factory = SCENARIO_FACTORIES[id];
  if (!factory) {
    throw new Error(`Unknown scenario id: ${id}`);
  }
  return factory();
}
