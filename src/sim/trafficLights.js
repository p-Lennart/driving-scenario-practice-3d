/**
 * Deterministic cyclic traffic light phase controller.
 * Supports vehicle light groups ('green'|'yellow'|'red'|'permissive')
 * and pedestrian signal groups ('walk'|'flashing-dont-walk'|'dont-walk').
 * Zero external dependencies.
 */

/**
 * Create a traffic light controller from { cycleLength, phases: [{ duration, groups }], initialOffset? }.
 * @param {{ cycleLength?: number, initialOffset?: number, phases: Array<{ duration: number, groups: Record<string, string> }> }} config
 * @param {{ timeOffset?: number }} [options]
 */
export function createTrafficLightController(config, options = {}) {
  const phases = config?.phases ?? [];
  if (phases.length === 0) {
    throw new Error('createTrafficLightController requires at least one phase');
  }

  const totalDuration = phases.reduce((sum, p) => sum + p.duration, 0);
  const cycleLength = config.cycleLength ?? totalDuration;
  const timeOffset = options.timeOffset ?? config.initialOffset ?? 0;

  function getActivePhase(timeSec) {
    const phaseTime = (((timeSec + timeOffset) % cycleLength) + cycleLength) % cycleLength;
    let elapsed = 0;
    for (let i = 0; i < phases.length; i++) {
      elapsed += phases[i].duration;
      if (phaseTime < elapsed || i === phases.length - 1) {
        return { phase: phases[i], phaseTime };
      }
    }
    return { phase: phases[phases.length - 1], phaseTime };
  }

  function getStateAt(timeSec) {
    const { phase, phaseTime } = getActivePhase(timeSec);
    return {
      ...phase.groups,
      phaseTime,
      cycleLength,
    };
  }

  function getGroupState(timeSec, groupName) {
    const { phase } = getActivePhase(timeSec);
    return phase.groups[groupName] ?? 'red';
  }

  return {
    getStateAt,
    getGroupState,
  };
}
