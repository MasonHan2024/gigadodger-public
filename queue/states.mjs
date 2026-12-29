// [long-term objective, only permitted intent, required adapter capability]
export const states = Object.freeze({
  STOP:         ['protect session', 'idle'],
  SYNC:         ['establish session', 'idle'],
  QUEUED:       ['await admission', 'idle'],
  REFUSED:      ['respect server refusal', 'idle'],
  BUSY:         ['yield control', 'idle'],
  OBSERVE:      ['respect manual play', 'idle'],
  PREPARE:      ['prepare for a run', 'idle'],
  COOLDOWN:     ['respect entry deadlines', 'idle'],
  WAIT_GROUP:   ['wait for an in-game party', 'idle'],
  WAIT_CALL:    ['wait for a verified party caller', 'idle'],
  VERIFY_GROUP: ['verify a party member on arrival', 'idle'],
  WAIT_PORTAL:  ['find eligible run', 'idle'],
  FIND_PARTY:   ['find group', 'finder', 'party'],
  APPROACH:     ['reach entrance', 'move', 'navigate'],
  ENTER:        ['request admission', 'enter', 'portal'],
  LOCAL_ACTION: ['verified dungeon interaction','local','localAction'],
  GATE:         ['reach next dungeon stage','enter','portal'],
  TRANSFER:     ['confirm arrival', 'idle'],
  MANUAL_RUN:   ['yield dungeon controls', 'idle'],
  REGROUP:      ['locate group', 'idle'],
  FOLLOW:       ['stay with group', 'move', 'navigate'],
  HOLD:         ['hold position', 'idle'],
  LOOT_APPROACH:['approach a selected reward','move','navigate'],
  PICKUP:       ['collect reachable reward', 'loot', 'pickup'],
  SETTLE:       ['wait for inventory', 'idle'],
  LEAVE:        ['end expedition', 'return', 'escape'],
  RETURNING:    ['confirm return', 'idle']
});

export const norm = s => typeof s==='string' ? s.trim().replace(/\s+/g,' ').toLowerCase() : '';
const capabilities = {
  sdk: new Set(['party','navigate','portal','pickup','escape','localAction']),
  companion: new Set(['portal','pickup'])
};
export function observe(s) {
  const map=norm(s.map), enough=s.hp>0 && s.max>0;
  const place=!map?'unknown':map==='nexus'?'nexus':map==='vault'?'vault':
    map==='guild hall'?'guild':map==='realm'?'realm':'other map';
  return {
    adapter:s.headless?'companion':'sdk', session:s.phase || 'unknown',
    place,map,generation:s.generation,
    social:s.members?.length?'roster':s.players?.length?'players visible':'unknown',
    boss:s.bossVisible===true?'visible':'unknown',
    health:!enough?'unknown':s.hp/s.max<0.65?'low':'above pursuit floor',
    inventory:!Number.isInteger(s.free)?'unknown':s.free>0?'space':'full',
    credit:'unknown'
  };
}
export function intent(state,reason,fields={}) {
  if (!Object.hasOwn(states,state)) throw Error('Unknown state '+state);
  const [objective,kind]=states[state];
  return {...fields,state,objective,kind,reason};
}
export function authorize(context,owned,a) {
  const [,kind,capability]=states[a.state];
  if (a.kind!==kind || (capability && !capabilities[context.adapter]?.has(capability)))
    throw Error('Unsupported intent '+a.state);
  if (!capability) return;
  if(a.state==='GATE' && context.adapter!=='sdk')throw Error('Dungeon gates need the full client');
  if(a.state==='FIND_PARTY'){
    if(owned || context.session!=='loaded' || !context.map || context.place==='unknown' ||
       !Number.isInteger(context.generation))throw Error('Loaded session required');
  } else if (['APPROACH','ENTER'].includes(a.state)) {
    if (context.place!=='nexus' || !['loaded','entry-refused'].includes(context.session))
      throw Error('Nexus required');
  } else if (!owned || context.place==='nexus' || context.session!=='loaded') {
    throw Error('No owned run');
  }
}
