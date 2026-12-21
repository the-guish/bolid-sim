// Engine parameter spaces: values <-> points in the unit box the optimiser
// works in. A parameter is { name, init, min, max, log, stages }; one whose
// stages list is empty is never tuned.

export function toUnit(spec, value) {
  if (spec.max === spec.min) return 0.5;
  const u = spec.log
    ? (Math.log(value) - Math.log(spec.min)) / (Math.log(spec.max) - Math.log(spec.min))
    : (value - spec.min) / (spec.max - spec.min);
  return Math.min(1, Math.max(0, u));
}

export function fromUnit(spec, u) {
  const c = Math.min(1, Math.max(0, u));
  return spec.log
    ? Math.exp(Math.log(spec.min) + c * (Math.log(spec.max) - Math.log(spec.min)))
    : spec.min + c * (spec.max - spec.min);
}

/** The parameters a stage may move ('final' moves every tunable one). */
export function stageParameters(space, stage) {
  return space.filter((p) => p.stages.length && (stage === 'final' || p.stages.includes(stage)));
}

export function initialValues(space) {
  return Object.fromEntries(space.map((p) => [p.name, p.init]));
}

/** Values with the stage's parameters replaced by those at unit point u. */
export function withUnit(values, specs, u) {
  const out = { ...values };
  specs.forEach((p, i) => { out[p.name] = fromUnit(p, u[i]); });
  return out;
}
