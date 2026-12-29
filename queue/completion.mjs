// Pure, per-run evidence reducer. Never calls a portal, moves, or requests Nexus.
// A positive result corroborates the local end-of-fight model, not exalt credit.
export const completionProfiles=Object.freeze({
  "oryx's sanctuary":[0xb133],
  'the void':[0xb014],
  'cultist hideout':[0xb0af],
  'crystal cavern':[0x2729],
  'the nest':[0x1093],
  'plagued nest':[0x1093],
  'the shatters':[0x716f],
  'spectral penitentiary':[0x5c81],
  'moonlight village':[0x4fe3,0x500d],
  'kogbold steamworks':[0xc4d7],
  'advanced kogbold steamworks':[0xc4d7],
  'lost halls':[0xb011,0xb05c],
  'fungal cavern':[0xb290],
  'ice citadel':[0x9ce6],
  'primordial cavern':[0x8e81],
});
for (const bosses of Object.values(completionProfiles)) Object.freeze(bosses);
const norm=m=>typeof m==='string'?m.trim().toLowerCase().replaceAll('’',"'")
    .replace(/\s+/g,' ').replace(/^oryx s sanctuary$/,"oryx's sanctuary"):'';
const id=v=>Number.isSafeInteger(v)&&v>0;
const xy=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y);
const dist=(a,b)=>xy(a)&&xy(b)?Math.hypot(a.x-b.x,a.y-b.y):Infinity;
const exitType=t=>t===0x703||t===0x70d||t===0x704||t===0x70e;
const crystal=t=>t===0x273a||t===0x65ee;
const branch=t=>t===0xb063||t===0x4c03||t===0xb013||t===0xb062;
const moonMark=t=>t===0x50b2||t===0xc0bb;
const uid=o=>o.objectType+'/'+o.objectId;
const response=(state,phase,reason)=>({state,phase,reason,confirmed:phase==='reward'||phase==='ready',ready:phase==='ready'});
const reset=reason=>response(null,'observe',reason);
function dead(check,n){
  try {return check(n)===true;} catch {return false;}
}
function open(p,now){
  const t=p.objectType,realm=t===0x704||t===0x70e;
  return p.isOpen===true&&p.isRealm===realm&&p.availability==='available'&&
    (p.retryAt==null||(Number.isFinite(p.retryAt)&&p.retryAt>=0&&p.retryAt<=now))&&
    (realm?norm(p.destination)==='realm':crystal(t)?norm(p.destination)==='crystal cavern':
      norm(p.destination)===(t===0x703?'portal of cowardice':'glowing portal of cowardice'));
}
// Call on successive snapshots. Use the final requested map for target, never
// a transit map. Caller must clear this state at loss of run ownership.
export function completionStep(previous,s){
  const {map:raw,target,generation,now,pos,portals,enemies,objects}=s??{};
  const map=norm(raw),types=Object.hasOwn(completionProfiles,map)?completionProfiles[map]:null;
  if(!types||norm(target)!==map)return reset('outside terminal map');
  if(s.active!==true||s.phase!=='loaded'||s.dead||s.busy||s.transferPending||
     !Number.isSafeInteger(generation)||generation<0||!Number.isSafeInteger(now)||now<0||
     !xy(pos)||!Array.isArray(enemies)||!Array.isArray(portals)||
     !Array.isArray(objects)||typeof s.isDead!=='function')return reset('missing live evidence');
  const moon=map==='moonlight village',halls=map==='lost halls',fungal=map==='fungal cavern';
  const prev=previous?.map===map&&previous.generation===generation&&now>=previous.now&&
    now-previous.now<=1500?previous:null;
  const state={map,generation,now,seen:new Set(prev?.seen),boss:prev?.boss,killAt:prev?.killAt,
    marker:prev?.marker,exit:prev?.exit,quiet:prev?.quiet};
  const track=t=>exitType(t)||(fungal&&crystal(t))||(moon&&moonMark(t));
  const fresh=o=>id(o.objectId)&&!prev?.seen.has(uid(o));
  let gate=prev?.branchSeen===true,aliveRaw=false;
  const marks=[];
  for(const o of objects){
    if(!o)continue;
    if(halls&&branch(o.objectType))gate=true;
    // A server kill can precede the HP delta. An explicit later positive HP
    // update clears the SDK death marker, so an actual phase revival cancels.
    if(types.includes(o.objectType)&&Number.isFinite(o.hp)&&o.hp>0&&
       (o.objectId!==state.boss?.id||o.objectType!==state.boss?.type||!dead(s.isDead,o.objectId)))aliveRaw=true;
    if(track(o.objectType)&&id(o.objectId)){
      state.seen.add(uid(o));
      if(moon&&moonMark(o.objectType)&&prev&&fresh(o))marks.push(o);
    }
  }
  for(const p of portals){
    if(!p)continue;
    if(halls&&branch(p.objectType))gate=true;
    if(track(p.objectType)&&id(p.objectId))state.seen.add(uid(p));
  }
  state.branchSeen=gate;
  if(state.seen.size>256)return reset('excessive transition churn');
  const alive=enemies.filter(e=>e&&types.includes(e.objectType)&&Number.isFinite(e.hp)&&e.hp>0);
  const another=enemies.some(e=>e?.isBoss===true&&e.hp>0&&!types.includes(e.objectType));
  if(alive.length||aliveRaw){
    state.marker=state.exit=state.killAt=state.quiet=undefined;
    const one=alive[0];
    if(alive.length!==1||!id(one?.objectId)||dist(pos,one?.position)>16){
      state.boss=null;return response(state,'observe','terminal identity ambiguous or remote');
    }
    const before=prev?.boss;
    state.boss={id:one.objectId,type:one.objectType,x:one.position.x,y:one.position.y,last:now,
      first:before?.id===one.objectId&&before.type===one.objectType&&!prev.killAt?before.first:now};
    return response(state,'fight','observed living terminal candidate');
  }
  const b=state.boss;
  if(!b||b.last-b.first<100||dist(pos,b)>15||(!state.killAt&&now-b.last>2000)){
    state.boss=null;state.exit=state.marker=state.killAt=state.quiet=undefined;
    return response(state,'observe','no sustained terminal sighting');
  }
  if(!dead(s.isDead,b.id)||another){
    if(state.killAt!=null||another)state.boss=null;
    state.exit=state.marker=state.killAt=state.quiet=undefined;
    return response(state,'observe','death unconfirmed or encounter continues');
  }
  state.killAt??=now;
  if(moon&&!state.marker&&now-state.killAt<=10000){
    const expected=b.type===0x500d?0xc0bb:0x50b2;
    const hits=marks.filter(o=>o.objectType===expected&&dist(b,o.position)<=10);
    if(hits.length===1)state.marker=uid(hits[0]);
  }
  const near=portals.filter(p=>p&&(exitType(p.objectType)||(fungal&&crystal(p.objectType)))&&
     id(p.objectId)&&dist(b,p.position)<=10&&dist(pos,p.position)<=12);
  if(!state.exit&&now-state.killAt<=10000){
    const hits=near.filter(p=>fresh(p)&&open(p,now));
    if(hits.length===1)state.exit={key:uid(hits[0]),x:hits[0].position.x,y:hits[0].position.y,at:now};
  }
  const same=state.exit&&near.filter(p=>uid(p)===state.exit.key);
  if(!state.exit||same.length!==1||!open(same[0],now)||dist(same[0].position,state.exit)>.1||
     gate||(moon&&!state.marker)){
    state.quiet=undefined;
    if(state.exit&&(!same?.length||same.length!==1||!open(same[0],now)||dist(same[0].position,state.exit)>.1))
      state.exit=undefined;
    return response(state,'observe',gate?'branch unresolved':'await fresh local exit and end signals');
  }
  if(s.rewardBusy!==false)state.quiet=undefined;
  else state.quiet??=now;
  if(state.quiet==null||now-state.quiet<4000||
     now-state.exit.at<(moon?18000:halls?20000:8000))
    return response(state,'reward','terminal death and exit observed, allow time for rewards');
  return response(state,'ready','terminal death, stable fresh exit and reward grace');
}
