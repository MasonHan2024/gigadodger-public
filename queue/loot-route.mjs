import {stacks} from './stack-data.mjs';
import {intent} from './states.mjs';

// SDK indices 0-3 are equipment. getAll also includes inaccessible slots.
export function inventorySnapshot(inventory,mainFree) {
  const fallback={free:mainFree,slots:null};
  const all=inventory.getAll?.(), tier=inventory.getBackpack?.();
  const end=({1:12,2:20,3:28})[tier];
  if(!end || !Array.isArray(all) || all.length<end)return fallback;
  const slots=all.slice(4,end);
  for(const n of slots)if(!Number.isInteger(n)||n===0||n< -1)return fallback;
  return {slots,free:slots.filter(x=>x===-1).length};
}
export function fits(inv,id) {
  return inv.free>0||hasStackSpace(inv,id);
}
export function hasStackSpace({slots},id) {
  const incoming=stacks[id];
  return !!(incoming && slots?.some(other=>{
    const held=stacks[other];
    return held && held[0]===incoming[0] && held[1]+incoming[1]<=held[2];
  }));
}
function count(slots,id) {
  if(!slots)return null;
  const row=stacks[id];
  return slots.reduce((n,t)=>n+(row ? (stacks[t]?.[0]===row[0]?stacks[t][1]:0) : Number(t===id)),0);
}
const point=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y);
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
export function stillThere(bags,t) {
  const matches=bags.filter(b=>b?.objectId===t.bag);
  if(matches.length!==1)return false;
  const b=matches[0];
  if(b.bagType!==t.type||b.rarity!==t.rarity||!point(b.position)||distance(b.position,t.goal)>.05||
      !Array.isArray(b.items))return false;
  const slots=b.items.filter(i=>i?.slotIndex===t.slot);
  return slots.length===1 && slots[0].objectType===t.id;
}

// Only requests a waypoint. The installed Auto Loot plugin owns all transfers.
export function route(loop,s,rank) {
  const now=s.now, inv=s.lootSnapshot, bags=s.bags;
  const r=loop.routeState??={skip:new Map()};
  if(!loop.c.routeLoot || !loop.c.followGroup || s.hp/s.max<.80 || !Array.isArray(bags) || !inv.slots){
    r.target=null;return;
  }
  for(const [k,until] of r.skip)if(now>=until)r.skip.delete(k);
  let t=r.target;
  function finish(reason){
    r.skip.set(t.key,now+10000);
    r.target=null;
    loop.lootReport=reason+' · bag '+t.bag+' slot '+t.slot+' item '+t.id;
  }
  if(t && !stillThere(bags,t)){
    const gain=count(inv.slots,t.id)-t.before;
    if(t.arrived!=null && gain>=(stacks[t.id]?.[1]??1))finish('Bag changed and inventory increased');
    else if(t.arrived!=null && now-(t.missing??=now)<650)return intent('SETTLE','checking inventory');
    else finish('Bag changed · pickup unconfirmed');
    return;
  }
  if(!t){
    const choices=[];
    for(const b of bags){
      if(b?.ownerName&&String(b.ownerName).trim().toLowerCase()!==s.name?.toLowerCase())continue;
      if(!Number.isSafeInteger(b?.objectId)||b.objectId<=0||!point(b.position)||!Array.isArray(b.items))continue;
      const d=distance(s.pos,b.position);
      if(d>8)continue;
      for(const i of b.items){
        if(!Number.isInteger(i?.slotIndex)||i.slotIndex<0||i.slotIndex>=8)continue;
        const id=i.objectType, priority=rank(b,i,false,inv);
        if(!priority||s.blockedLoot?.has(id)||!fits(inv,id))continue;
        const key=[b.objectId,i.slotIndex,id].join('/');
        if(!r.skip.has(key))choices.push({key,bag:b.objectId,type:b.bagType,rarity:b.rarity,
          goal:{x:b.position.x,y:b.position.y},slot:i.slotIndex,id,d,priority});
      }
    }
    choices.sort((a,b)=>b.priority-a.priority||a.d-b.d||a.bag-b.bag||a.slot-b.slot);
    t=choices.find(x=>stillThere(bags,x));
    if(!t)return;
    r.target=t; t.start=t.progress=now; t.before=count(inv.slots,t.id);
  }
  const d=distance(s.pos,t.goal);
  if(s.blockedLoot?.has(t.id)||d>8||now-t.start>=10000)return finish('Reward detour ended');
  if(d<=.60 || (t.arrived!=null && d<=.65)){
    t.arrived??=now;
    if(now-t.arrived>=5500)return finish('Pickup timeout');
    return intent('SETTLE','waiting for Auto Loot');
  }
  if(!fits(inv,t.id)||t.arrived!=null)return finish('No room or moved away');
  if(d<t.d-.15){t.d=d;t.progress=now;}
  if(now-t.progress>=2000||now-t.start>=6500)return finish('No timely path to reward');
  return intent('LOOT_APPROACH','reward '+t.id,{goal:t.goal,reward:t});
}

// A full inventory can become non-full after Auto Loot consolidates held
// stacks. Never assume it will do so or grant this delay indefinitely.
export function mergeRoom(slots) {
  if(!slots)return false;
  const smallest=new Map();
  for(const id of slots){
    const item=stacks[id];
    if(!item)continue;
    const [family,count,limit]=item,prev=smallest.get(family)??Infinity;
    if(prev+count<=limit)return true;
    if(prev>count)smallest.set(family,count);
  }
  return false;
}

// emptySlotCount covers only slots 4 through 11. Trust backpack space
// only when the complete unlocked range has valid item cells.
export function entryFree(main,snapshot) {
  if(!Number.isInteger(main)||main<0||main>8)return 0;
  const slots=snapshot?.slots;
  if(!Array.isArray(slots))return main;
  const mainSeen=slots.slice(0,8).filter(v=>v===-1).length;
  return Math.min(mainSeen,main)+slots.slice(8).filter(v=>v===-1).length;
}
