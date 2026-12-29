// Offline defaults. Hosts may supply already observed data as pure function arguments.
export const localServices = Object.freeze({
  blacklist: () => new Set(),
  announcements: () => [],
  sleepy: () => undefined,
  readStats: async () => null
});
