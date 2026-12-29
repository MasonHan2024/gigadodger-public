import {localServices} from './services.mjs';

export function host(client, world, panel, services = localServices) {
  const canJoin = () => typeof client.party?.getDungeonCall === 'function' &&
    typeof client.party?.joinDungeon === 'function';
  return {client, world, panel, services, canJoin};
}
