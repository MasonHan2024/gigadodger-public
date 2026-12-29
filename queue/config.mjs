// Edit BEFORE starting the script. Restrict destinations to a subset as desired.
export const config = {
  // Full client only. 'party' waits for your in-game join, 'nexus' seeks local portals.
  startMode: 'party',
  destinations: null, // null = all listed in policy.mjs, e.g. ['The Nest','Lost Halls']
  betweenRunsMs: 10000, // local delay AFTER arriving back in Nexus
  portalRadius: 24,
  minHealth: 0.95,
  collectWhite: true,
  followGroup: true,
  groupAbsentMs: 45000,
  maxRunMs: 20 * 60000,
  // Party mode only. Null selects any server and measures maxed stats at runtime.
  routeLoot:true, party: { joinDungeon:true, allowUnnamed:true, listingTitle: null, enabled: true, serverIndex: null, statsMaxed: null, leaveIdle:true, idleMs:300000 }
};
