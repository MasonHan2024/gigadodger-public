import {route as rewardRoute} from './loot-route.mjs';
import {Corridor} from './corridor.mjs';
import {special} from './special.mjs';
import {norm,intent} from './states.mjs';

// Destination and portal type must agree. Never infer a gate from a name alone.
export const profiles=new Map([
 ["oryx's sanctuary",['realm',"oryx's castle","oryx's chamber",'wine cellar',"oryx's sanctuary"]],
 ['the void',['lost halls','the void']],
 ['cultist hideout',['lost halls','cultist hideout']],
 ['crystal cavern',['fungal cavern','crystal cavern']],
 ...['the nest','plagued nest','the shatters','spectral penitentiary','moonlight village',
     'kogbold steamworks','advanced kogbold steamworks','lost halls','fungal cavern',
     'ice citadel','primordial cavern'].map(name=>[name,[name]])
]);
const edges=new Map([
 ["oryx's castle",[0xd89]],
 ["oryx's chamber",[3451,1588]],['wine cellar',[578]],["oryx's sanctuary",[6218,6219]],
 ['cultist hideout',[0xb063,0x4c03]],['the void',[0xb013]],['crystal cavern',[0x273a,0x65ee]]
]);
export const canonical=m=>norm(m).replace(/^oryx s (castle|chamber|sanctuary)$/, "oryx's $1").replaceAll('’',"'").replace(/^realm of the mad god$/,'realm');
export const onRoute=(target,map)=>profiles.get(target)?.includes(canonical(map))===true;
export function nextMap(target,map){
 const path=profiles.get(target),i=path?.indexOf(canonical(map))??-1;
 return i<0?undefined:path[i+1];
}
const xy=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y);
const d=(a,b)=>xy(a)&&xy(b)?Math.hypot(a.x-b.x,a.y-b.y):Infinity;
export function available(p,now){
 return p && Number.isSafeInteger(p.objectId)&&p.objectId>0 && p.isOpen===true &&
   p.availability==='available' && xy(p.position) && (p.retryAt==null||
     (Number.isFinite(p.retryAt)&&p.retryAt>=0&&now>=p.retryAt));
}
export function gate(portals,next,now){
 const valid=portals.filter(p=>available(p,now)&&p.isRealm===false&&
   edges.get(next)?.includes(p.objectType)&&canonical(p.destination)===next);
 return valid.length===1?valid[0]:null;
}
export function realmGate(portals,now){
 const options=portals.filter(p=>available(p,now)&&p.isRealm===true&&canonical(p.destination)==='realm'
    &&Number.isInteger(p.playerCount)&&p.playerCount>0&&[0x0704,0x070e].includes(p.objectType));
 return options.length===1?options[0]:null;
}
const cell=p=>Math.floor(p.x)+','+Math.floor(p.y);
const nearby=(pos,other)=>d(pos,other)<=10;
// Only steer along a known floor corridor, one straight section at a time.
// Unknown space may bound a partial route toward a distant group, never a gate or bag.
export function nextStep(from,to,tiles,objects,allowPartial=false){
 if(!xy(from)||!xy(to)||!Array.isArray(tiles)||!Array.isArray(objects)||
    tiles.length>512||objects.length>4096)return null;
 const walls=new Set(objects.filter(o=>o?.blocksMovement&&xy(o.position)).map(o=>cell(o.position)));
 const cells=new Map(),bad=new Set();
 for(const t of tiles){
  if(!xy(t?.position)||!nearby(from,t.position))continue;
  const k=cell(t.position);
  if(walls.has(k)||t.isBlocking!==false||t.damaging!==false||t.hasConditionEffect!==false||
     !(t.speedMultiplier>0)||!Number.isInteger(t.type)||t.type<=0){bad.add(k);continue}
  cells.set(k,{x:Math.floor(t.position.x)+.5,y:Math.floor(t.position.y)+.5});
 }
 for(const key of bad)cells.delete(key);
 const a=cell(from),b=cell(to);
 if(!cells.has(a))return null;
 if(a===b)return to;
 const queue=[a],parent=new Map([[a,null]]);
 let best=a;
 for(let i=0;i<queue.length;i++){
  const k=queue[i],p=cells.get(k);
  if(k===b){best=k;break}
  if(allowPartial&&d(p,to)<d(cells.get(best),to))best=k;
  for(const [dx,dy] of [[1,0],[-1,0],[0,1],[0,-1]]){
   const j=cell({x:p.x+dx,y:p.y+dy});
   if(cells.has(j)&&!parent.has(j)){parent.set(j,k);queue.push(j)}
  }
 }
 if(best===a || (best!==b&&(!allowPartial||d(cells.get(best),to)>d(from,to)-.5)))return null;
 const back=[];
 for(let k=best;k!==a;k=parent.get(k))back.push(cells.get(k));
 let step=back.pop(),start=cells.get(a);
 while(back.length&&d(start,step)<3){
  const next=back.at(-1);
  if(next.x!==start.x&&next.y!==start.y)break;
  step=back.pop();
 }
 return step;
}
export function bagAim(s,rank,ignored){
 const choices=[];
 for(const b of s.bags){
  if(!Number.isSafeInteger(b?.objectId)||b.objectId<=0||!Array.isArray(b.items)||d(s.pos,b.position)>4||
     ignored.has(b.objectId)||b.ownerName&&norm(b.ownerName)!==norm(s.name))continue;
  for(const item of b.items){
   if(s.blockedLoot===null||s.blockedLoot?.has(item?.objectType))continue;
   const score=rank(b,item);
   if(score>0&&Number.isInteger(item.slotIndex)&&item.slotIndex>=0&&item.slotIndex<8)
    choices.push({score,b,item});
  }
 }
 return choices.sort((a,b)=>b.score-a.score||d(s.pos,a.b.position)-d(s.pos,b.b.position))[0];
}
// Reviewed TeleportingPortal objects only. Never use the return pad, locked gates or exits.
export const padTypes=new Map([
 ['spectral penitentiary',[0x5ddf,0x5f72,0x5d62,0x5d63,0x5d64]],
 ['moonlight village',[0x5166]],['the shatters',[0x733a]],['primordial cavern',[0x8e8b]]
]);
export function verifiedPad(s,lead){
 const types=padTypes.get(canonical(s.map));
 if(!types||!lead)return null;
 const valid=s.portals.filter(p=>types.includes(p.objectType)&&available(p,s.now)&&p.isRealm===false&&
   d(s.pos,p.position)<=(canonical(s.map)==='spectral penitentiary'?24:9)&&d(lead.position,p.position)<=2&&
   new Set(s.players.filter(q=>q.hp>0&&norm(q.name)&&norm(q.name)!=='?'&&norm(q.name)!==norm(s.name)&&
    s.now>=q.lastUpdate&&s.now-q.lastUpdate<2000&&d(q.position,p.position)<=2).map(q=>norm(q.name))).size>=2);
 return valid.length===1?valid[0]:null;
}
function nearByFloor(from,to,floor,objects){
 if(cell(from)===cell(to))return true;
 const probe=new Corridor();
 return !!probe.step('near',0,from,to,floor,objects,false)&&probe.length<=4;
}
// Only a witnessed pad can become a destination. Remember the approach briefly
// if the cluster moves on. The remembered point never authorizes entry.
function penApproach(loop,s,group,pad){
 const old=loop.penTarget;
 loop.penTarget=null;
 if(!group||s.bossVisible!==false||!(s.hp>=loop.c.minHealth*s.max)||
    loop.padRequest||s.phase!=='loaded'||!Array.isArray(s.members))return;
 const roster=JSON.stringify(s.members.map(m=>[m.playerName,m.playerId]).sort());
 const id=pad?.objectId??old?.id;
 if(!id||loop.usedPads.has(id))return;
 const same=s.portals.filter(p=>p.objectId===id);
 const p=same[0];
 if(same.length!==1||!available(p,s.now)||p.isRealm!==false||d(s.pos,p.position)>24||
    !padTypes.get('spectral penitentiary').includes(p.objectType))return;
 if(pad){
   loop.penTarget={id,at:s.now,roster,gen:s.generation,type:p.objectType,pos:{...p.position}};
   return;
 }
 if(old && old.gen===s.generation && old.roster===roster && old.type===p.objectType &&
    d(old.pos,p.position)<.05 && s.now>=old.at && s.now-old.at<=3000 &&
    s.portals.every(q=>q===p||!padTypes.get('spectral penitentiary').includes(q.objectType)||
      !available(q,s.now)||d(q.position,p.position)>4)){
   loop.penTarget=old;
   return d(s.pos,p.position)>.65 ? intent('FOLLOW','group teleporter',{goal:p.position}):
     intent('HOLD','waiting for group at teleporter');
 }
}
export function followRoute(loop,s,rank,group,pad){
 const {now,pos}=s;
 if(loop.routeTransfer){
  if(now>loop.routeTransfer.until){loop.routeTransfer=null;loop.active=false;return intent('OBSERVE','transfer unconfirmed')}
  return intent('TRANSFER','waiting for '+loop.routeTransfer.map);
 }
 const pen=canonical(s.map)==='spectral penitentiary';
 if(!pen||loop.context.health==='low'||!group||s.bossVisible!==false||!(s.hp>=loop.c.minHealth*s.max)){
   loop.penTarget=null;
   if(pen)loop.padSeen=null;
 }
 if(loop.context.health==='low')return intent('HOLD','low HP · yield to Dodge');
 const task=special(loop,s,group);
 if(task)return task;
 const next=nextMap(loop.route,s.map);
 const nearBoss=s.bossVisible!==false;
 if(s.lootSnapshot?.slots && loop.c.collectWhite && !nearBoss && s.hp>=loop.c.minHealth*s.max){
   const reward=rewardRoute(loop,s,rank);
   if(reward)return reward;
 }else loop.routeState=null;
 const bag=!s.lootSnapshot?.slots && loop.c.collectWhite && !nearBoss && s.hp>=loop.c.minHealth*s.max &&
   bagAim(s,rank,loop.ignoredBags);
 if(bag){
  const {b,item}=bag;
  if(loop.bagVisit?.id!==b.objectId)loop.bagVisit={id:b.objectId,at:now};
  if(now-loop.bagVisit.at>=4500){loop.ignoredBags.add(b.objectId);loop.bagVisit=null}
  else if(d(pos,b.position)<=.65)
   return intent('SETTLE','waiting for Auto Loot · '+item.objectType,{observeItem:item.objectType});
  else return intent('FOLLOW','approach loot',{goal:b.position,observeItem:item.objectType});
 }
 if(!bag)loop.bagVisit=null;
 const p=next&&gate(s.portals,next,now);
 if(p && !nearBoss && loop.c.collectWhite && loop.c.routeLoot && s.lootSnapshot?.slots){
   const wanted=s.bags.some(b=>b&&d(pos,b.position)<=8&&
     (!b.ownerName||norm(b.ownerName)===norm(s.name))&&b.items?.some(i=>
       !s.blockedLoot?.has(i?.objectType)&&rank(b,i,false,s.lootSnapshot)>0));
   if(wanted||s.blockedLoot===null)return intent('HOLD','Check transit reward before entering');
 }
 if(p && !nearBoss && s.hp>=loop.c.minHealth*s.max && d(pos,p.position)<=24 && now>=loop.nextUse && (d(pos,p.position)<=9 || (() => {
  const v=s.routeView?.();
  return v && new Corridor().step('gate',now,pos,p.position,v.tiles,v.objects,false);
 })())){
  if(d(pos,p.position)>.95)return intent('FOLLOW','gate to '+next,{goal:p.position});
  loop.routeTransfer={map:next,generation:s.generation,until:now+30000};
  loop.nextUse=now+8000;
  return intent('GATE',next,{portal:p});
 }
 if(group)loop.lastGroup=now;
 if(loop.padRequest){
   const a=loop.padRequest;
   if(d(a.from,pos)>=3||now-a.at>=3500)loop.padRequest=null;
   else return intent('HOLD','waiting for pad movement');
 }
 if(!pad||loop.padSeen?.id!==pad.objectId||loop.padSeen.type!==pad.objectType||
   d(loop.padSeen.position,pad.position)>.05||d(pos,pad.position)>.65)loop.padSeen=null;
 if(pen){
   const approach=penApproach(loop,s,group,pad);
   if(approach)return approach;
   if(!loop.penTarget)pad=null;
 }
 if(!group&&loop.c.followOnly&&s.raidWalk){
   const dest=s.raidWalk.position;
   if(d(pos,dest)<=2.5){
     const v=s.routeView?.();
     if(!v||nearByFloor(pos,dest,v.tiles,v.objects))return intent('HOLD','near raid group');
   }
   return intent('FOLLOW','raid group',{goal:dest});
 }
 if(!group&&(loop.hadParty||s.members?.some(m=>norm(m.playerName)!==norm(s.name))))return intent('REGROUP','waiting for party positions');
 if(!group&&now-loop.lastGroup>=loop.c.groupAbsentMs && !nearBoss && !next)
  return loop.exit('group absent');
 if(!group)return intent('REGROUP',next?'waiting for group or '+next:'no fresh group');
 if(pad && !nearBoss && s.hp>=loop.c.minHealth*s.max && !loop.usedPads.has(pad.objectId)){
   if(d(pos,pad.position)>.65)return intent('FOLLOW','group teleporter',{goal:pad.position});
   loop.padSeen??={id:pad.objectId,type:pad.objectType,position:{...pad.position},at:now};
   if(!loop.c.usePads||now-loop.padSeen.at<(pen?300:1500)||now<loop.nextUse)return intent('HOLD','at group teleporter');
   loop.usedPads.add(pad.objectId);loop.padRequest={at:now,from:{...pos}};
   loop.nextUse=now+8000;
   return intent('GATE','group pad',{portal:pad,padLeader:group});
 }
 if(d(pos,group.position)<=2.5){
   // A player just across a thin wall can be a long walk away.
   const v=s.routeView?.();
   if(!v||nearByFloor(pos,group.position,v.tiles,v.objects))return intent('HOLD','near group');
 }
 return intent('FOLLOW','route group',{goal:group.position});
}
