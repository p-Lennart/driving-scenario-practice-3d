import { SCENARIO_LIST } from './sim/scenarios.js';
import { createSession } from './sim/session.js';
import { createSceneManager } from './render/sceneManager.js';

const FIXED_DT = 1 / 60;

const canvas = document.getElementById('sim-canvas');
const scenarioBtnsEl = document.getElementById('scenario-buttons');
const densityBtnsEl = document.getElementById('density-buttons');
const btnReplaySame = document.getElementById('btn-replay-same');
const btnReplayNew = document.getElementById('btn-replay-new');
const seedBadgeEl = document.getElementById('seed-badge');
const objectiveEl = document.getElementById('scenario-objective');
const liveHintEl = document.getElementById('live-hint');
const hudHintEl = document.getElementById('hud-hint');

const overlayEl = document.getElementById('result-overlay');
const resultBadgeEl = document.getElementById('result-badge');
const resultTitleEl = document.getElementById('result-title');
const statTimeEl = document.getElementById('stat-time');
const statClearanceEl = document.getElementById('stat-clearance');
const resultRulesEl = document.getElementById('result-rules');
const overlayReplaySameBtn = document.getElementById('overlay-replay-same');
const overlayReplayNewBtn = document.getElementById('overlay-replay-new');
const overlayNextBtn = document.getElementById('overlay-next-scenario');

const session = createSession({
  scenarioId: SCENARIO_LIST[0]?.id || 'right-on-red',
  density: 'dense',
});

const sceneManager = createSceneManager(canvas);

// Populate scenario buttons from SCENARIO_LIST if present so IDs always match
if (Array.isArray(SCENARIO_LIST) && SCENARIO_LIST.length > 0) {
  scenarioBtnsEl.innerHTML = '';
  for (const item of SCENARIO_LIST) {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'hud-btn';
    btn.dataset.scenario = item.id;
    btn.textContent = item.title;
    scenarioBtnsEl.appendChild(btn);
  }
}

const keyInput = {
  gas: false,
  brake: false,
  left: false,
  right: false,
};

let programmaticInput = null;
let lastStatus = 'running';

function getMergedInput() {
  if (programmaticInput) {
    return {
      gas: !!(programmaticInput.gas || keyInput.gas),
      brake: !!(programmaticInput.brake || keyInput.brake),
      left: !!(programmaticInput.left || keyInput.left),
      right: !!(programmaticInput.right || keyInput.right),
    };
  }
  return { ...keyInput };
}

function updateHud(state) {
  for (const btn of scenarioBtnsEl.querySelectorAll('[data-scenario]')) {
    btn.classList.toggle('active', btn.dataset.scenario === state.scenarioId);
  }
  for (const btn of densityBtnsEl.querySelectorAll('[data-density]')) {
    btn.classList.toggle('active', btn.dataset.density === state.density);
  }

  seedBadgeEl.textContent = `Seed #${state.seed}`;
  objectiveEl.textContent = state.scenario?.objective || '';

  const hintText = Array.isArray(state.liveHints) && state.liveHints.length > 0
    ? state.liveHints[0]
    : '';
  if (hintText && state.status === 'running') {
    liveHintEl.textContent = hintText;
    liveHintEl.classList.remove('hidden');
  } else {
    liveHintEl.textContent = '';
    liveHintEl.classList.add('hidden');
  }
}

function showResultOverlay(state) {
  const isCompleted = state.status === 'completed';
  const passedAll = isCompleted && state.result?.passedAll !== false;
  if (!isCompleted) {
    resultBadgeEl.textContent = 'COLLISION';
    resultBadgeEl.className = 'result-badge fail';
    resultTitleEl.textContent = 'Collision Detected';
  } else if (passedAll) {
    resultBadgeEl.textContent = 'PASSED';
    resultBadgeEl.className = 'result-badge pass';
    resultTitleEl.textContent = `${state.scenario?.title || 'Scenario'} Complete`;
  } else {
    resultBadgeEl.textContent = 'COMPLETED • NOTES';
    resultBadgeEl.className = 'result-badge warn';
    resultTitleEl.textContent = `${state.scenario?.title || 'Scenario'} Complete`;
  }

  statTimeEl.textContent = `${state.simTime.toFixed(1)}s`;
  statClearanceEl.textContent = Number.isFinite(state.minClearance)
    ? `${state.minClearance.toFixed(2)} m`
    : '-- m';

  resultRulesEl.innerHTML = '';
  const checks = state.result?.checks || [];
  for (const item of checks) {
    const li = document.createElement('li');
    li.className = `rule-item ${item.passed ? 'passed' : 'note'}`;

    const icon = document.createElement('span');
    icon.className = 'rule-icon';
    icon.textContent = item.passed ? '✓' : '!';

    const textWrap = document.createElement('div');
    textWrap.className = 'rule-text';

    const label = document.createElement('span');
    label.className = 'rule-label';
    label.textContent = item.label;

    const detail = document.createElement('span');
    detail.className = 'rule-detail';
    detail.textContent = item.detail || '';

    textWrap.appendChild(label);
    if (item.detail) textWrap.appendChild(detail);

    li.appendChild(icon);
    li.appendChild(textWrap);
    resultRulesEl.appendChild(li);
  }

  overlayEl.classList.remove('hidden');
}

function hideResultOverlay() {
  overlayEl.classList.add('hidden');
}

function handleStatusTransition(state) {
  if (state.status !== lastStatus) {
    lastStatus = state.status;
    if (state.status === 'completed' || state.status === 'collided') {
      sceneManager.exitPointerLock();
      showResultOverlay(state);
    } else {
      hideResultOverlay();
    }
  }
}

function resetRunUI(reloadWorld = false) {
  const state = session.getState();
  lastStatus = state.status;
  hideResultOverlay();
  if (reloadWorld) {
    sceneManager.loadScenario(state.scenario);
  } else {
    sceneManager.resetLook();
  }
  updateHud(state);
  sceneManager.render(state);
}

function setScenario(id) {
  session.setScenario(id);
  resetRunUI(true);
}

function setDensity(d) {
  session.setDensity(d);
  resetRunUI(false);
}

function replaySame() {
  session.replaySame();
  resetRunUI(false);
}

function replayNew() {
  session.replayNew();
  resetRunUI(false);
}

function nextScenario() {
  const currentId = session.getState().scenarioId;
  const idx = SCENARIO_LIST.findIndex((s) => s.id === currentId);
  const next = SCENARIO_LIST[(idx + 1) % SCENARIO_LIST.length];
  if (next) setScenario(next.id);
}

// Button listeners
scenarioBtnsEl.addEventListener('click', (e) => {
  const btn = e.target.closest('[data-scenario]');
  if (btn) {
    btn.blur();
    setScenario(btn.dataset.scenario);
  }
});

densityBtnsEl.addEventListener('click', (e) => {
  const btn = e.target.closest('[data-density]');
  if (btn) {
    btn.blur();
    setDensity(btn.dataset.density);
  }
});

btnReplaySame.addEventListener('click', () => {
  btnReplaySame.blur();
  replaySame();
});

btnReplayNew.addEventListener('click', () => {
  btnReplayNew.blur();
  replayNew();
});

overlayReplaySameBtn.addEventListener('click', () => {
  overlayReplaySameBtn.blur();
  replaySame();
});
overlayReplayNewBtn.addEventListener('click', () => {
  overlayReplayNewBtn.blur();
  replayNew();
});
overlayNextBtn.addEventListener('click', () => {
  overlayNextBtn.blur();
  nextScenario();
});

// Pointer lock visual cue
document.addEventListener('pointerlockchange', () => {
  hudHintEl.classList.toggle('dimmed', sceneManager.isPointerLocked());
});

// Keyboard controls
window.addEventListener('keydown', (e) => {
  const code = e.code;

  if (code === 'KeyW' || code === 'ArrowUp') {
    keyInput.gas = true;
  } else if (code === 'KeyS' || code === 'ArrowDown') {
    keyInput.brake = true;
  } else if (code === 'KeyA' || code === 'ArrowLeft') {
    keyInput.left = true;
  } else if (code === 'KeyD' || code === 'ArrowRight') {
    keyInput.right = true;
  } else if (code === 'KeyQ' && !e.repeat) {
    session.toggleSignal('left');
  } else if (code === 'KeyE' && !e.repeat) {
    session.toggleSignal('right');
  } else if ((code === 'KeyC' || code === 'Space') && !e.repeat) {
    e.preventDefault();
    sceneManager.resetLook();
  } else if (code === 'KeyR' && !e.repeat) {
    replaySame();
  } else if (code === 'KeyN' && !e.repeat) {
    replayNew();
  }
});

window.addEventListener('keyup', (e) => {
  const code = e.code;
  if (code === 'KeyW' || code === 'ArrowUp') {
    keyInput.gas = false;
  } else if (code === 'KeyS' || code === 'ArrowDown') {
    keyInput.brake = false;
  } else if (code === 'KeyA' || code === 'ArrowLeft') {
    keyInput.left = false;
  } else if (code === 'KeyD' || code === 'ArrowRight') {
    keyInput.right = false;
  }
});

window.addEventListener('blur', () => {
  keyInput.gas = false;
  keyInput.brake = false;
  keyInput.left = false;
  keyInput.right = false;
});

// Initial load
resetRunUI(true);

// Fixed-timestep simulation loop
let prevTime = performance.now();
let accumulator = 0;

function tick(now) {
  const frameDt = Math.min(0.1, Math.max(0, (now - prevTime) / 1000));
  prevTime = now;

  let state = session.getState();
  if (state.status === 'running') {
    accumulator += frameDt;
    const input = getMergedInput();
    while (accumulator >= FIXED_DT && session.getState().status === 'running') {
      session.step(input, FIXED_DT);
      accumulator -= FIXED_DT;
    }
    state = session.getState();
    handleStatusTransition(state);
    updateHud(state);
  } else {
    accumulator = 0;
  }

  sceneManager.render(state);
  requestAnimationFrame(tick);
}

requestAnimationFrame(tick);

// Test automation API
window.__simApp = {
  getState: () => session.getState(),
  setScenario,
  setDensity,
  replaySame,
  replayNew,
  setLook: (yaw, pitch = 0) => {
    sceneManager.setLookAngles(yaw, pitch);
    sceneManager.render(session.getState());
  },
  setInput: (input) => {
    programmaticInput = input ? { ...input } : null;
  },
  toggleSignal: (side) => {
    session.toggleSignal(side);
    const state = session.getState();
    updateHud(state);
    sceneManager.render(state);
    return state;
  },
  stepFrames: (count = 1, inputOverride) => {
    const input = inputOverride || getMergedInput();
    for (let i = 0; i < count; i++) {
      if (session.getState().status !== 'running') break;
      session.step(input, FIXED_DT);
    }
    const state = session.getState();
    handleStatusTransition(state);
    updateHud(state);
    sceneManager.render(state);
    return state;
  },
};
