// Which bolid-sim model features the bench fits, from the BOLID_FEATURES
// environment variable: "all" (the default), "none", or a comma list of
// features to turn on ("wheel_spin,tyre_curve"), or "all-camber,-relaxation"
// to turn some off. BOLID_LABEL names the variant in the results
// (results/bolid-sim@<label>/); without it a non-default set is named by its
// features.
export const FEATURES = [
  'wheel_spin', 'tyre_curve', 'load_sensitivity', 'combined_slip', 'anti_roll', 'link_geometry',
  'converter', 'couplings', 'relaxation', 'steer_compliance', 'camber',
];

export function parseFeatures(spec = 'all') {
  const on = new Set();
  for (const part of spec.split(',').map((s) => s.trim()).filter(Boolean)) {
    const [head, ...rest] = part.split('-');
    const add = (name) => {
      if (!FEATURES.includes(name)) throw new Error(`unknown bolid-sim feature "${name}"`);
      on.add(name);
    };
    if (head === 'all') FEATURES.forEach((f) => on.add(f));
    else if (head === 'none') on.clear();
    else if (head) add(head);
    for (const off of rest) {
      if (!FEATURES.includes(off)) throw new Error(`unknown bolid-sim feature "${off}"`);
      on.delete(off);
    }
  }
  return Object.fromEntries(FEATURES.map((f) => [f, on.has(f)]));
}

export const features = parseFeatures(process.env.BOLID_FEATURES || 'all');

export function variantName() {
  const label = process.env.BOLID_LABEL;
  if (label) return `bolid-sim@${label}`;
  const off = FEATURES.filter((f) => !features[f]);
  if (!off.length) return 'bolid-sim';
  const on = FEATURES.filter((f) => features[f]);
  return `bolid-sim@${on.length ? on.join('+') : 'none'}`;
}
