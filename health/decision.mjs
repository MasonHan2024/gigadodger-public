// Standalone form of the Auto Drink decision. The caller supplies a snapshot
// and candidate doses in preference order. There is no inventory transport.
export function orderHealth({
  layer, now, lastRequest, predictedHp, confirmedHp, escapeHp, maxHp,
  doses = [], pending = [], recentRequests = [], enabled = true,
  safeMap = false, sick = false, full = false, backoff = false
}) {
  const result = (reason, order = []) => ({ reason, order, covered: false, heal: 0 });
  if (!enabled || safeMap || sick || backoff) return result('unavailable');
  if (![now, predictedHp, confirmedHp, escapeHp, maxHp].every(Number.isFinite) ||
      confirmedHp <= 0 || maxHp <= 0 || confirmedHp > maxHp ||
      escapeHp < 0 || predictedHp > escapeHp) return result('ineligible');
  if (lastRequest != null && (!Number.isFinite(lastRequest) || now - lastRequest < 80))
    return result('recent order');
  if (layer !== 'hit-guard' && full) return result('full');

  // Reservations reduce duplicate orders. The escape decision always uses the
  // original health estimate, even if the inventory confirms consumption.
  const windowMs = layer === 'confirmed-health' || layer === 'nearby' ? 520 : 700;
  let requested = 0;
  for (const { at, amount, ignored } of pending) {
    if (!ignored && Number.isFinite(at) && now >= at && now - at < windowMs &&
        Number.isFinite(amount) && amount > 0) requested += amount;
  }
  const need = escapeHp + 1 - predictedHp - requested;
  if (need <= 0) return result('already requested');
  if (maxHp - confirmedHp - requested < need) return result('insufficient room');
  const budget = 8 - recentRequests.filter(t => t > now - 1000).length;
  if (budget <= 0) return result('budget exhausted');

  const available = doses.filter(d => Number.isFinite(d.amount) && d.amount > 0);
  const total = rows => rows.reduce((sum, d) => sum + d.amount, 0);
  if (total(available.slice(0, budget)) < need) available.sort((a, b) => b.amount - a.amount);
  const order = [];
  let sum = 0;
  for (const dose of available.slice(0, budget)) {
    order.push(dose);
    sum += dose.amount;
    if (sum >= need) return result('request', order);
  }
  return result('insufficient inventory');
}
