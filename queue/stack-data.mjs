// A synthetic inventory can supply additional stack families at test time.
// Entries are [family, units in this item, family capacity].
export const stacks = Object.create(null);
export const agents = new Set();
export const vials = new Set();
