import { test } from 'node:test';
import assert from 'node:assert/strict';
import { orderHealth } from '../health/decision.mjs';

const hp = { amount: 100 };
const stronger = { amount: 150 };
const sample = {
  now: 1000, layer: 'hit-guard', escapeHp: 146, maxHp: 970, confirmedHp: 511,
  predictedHp: 128, doses: [hp, hp, stronger, stronger]
};
const check = options => {
  const answer = orderHealth({ ...sample, ...options });
  assert.equal(answer.covered, false);
  assert.equal(answer.heal, 0);
  return answer;
};

test('a pending order cannot veto any crossing in a burst', () => {
  const pending = [{ at: 462, amount: 100 }];
  for (const predictedHp of [128, 4, -120, -244, -345, -446]) {
    const result = check({ predictedHp, pending });
    if (predictedHp === 128) assert.equal(result.reason, 'already requested');
  }
});
test('a completed reservation permits another order', () => {
  assert.deepEqual(check({ pending: [{ at: 462, amount: 0 }] }).order, [hp]);
});
test('partial effects and expiry change quantities only', () => {
  assert.deepEqual(check({ predictedHp: 45 }).order, [hp, hp]);
  assert.deepEqual(check({ predictedHp: 45, pending: [{ at: 400, amount: 100 }] }).order, [hp]);
  assert.deepEqual(check({ predictedHp: 45, pending: [{ at: 300, amount: 100 }] }).order, [hp, hp]);
});
test('prefer stronger doses when the time budget is tight', () => {
  assert.deepEqual(check({ predictedHp: 45, recentRequests: Array(7).fill(900) }).order, [stronger]);
  assert.deepEqual(check({ recentRequests: Array(8).fill(900) }).order, []);
});
test('cooldown coalesces repeated calls but permits a new order at the boundary', () => {
  assert.equal(check({ lastRequest: 921 }).order.length, 0);
  assert.equal(check({ lastRequest: 920 }).order.length, 1);
});
for (const condition of [{ sick: true }, { safeMap: true }, { enabled: false }, { backoff: true },
  { predictedHp: NaN }, { confirmedHp: 0 }, { doses: [] }, { layer: 'forecast', full: true }]) {
  test('no order on ' + Object.keys(condition)[0], () => assert.deepEqual(check(condition).order, []));
}
