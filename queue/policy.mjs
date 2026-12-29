import {skipPots} from './excluded.mjs';
import {vials,agents,stacks} from './stack-data.mjs';
import {route as rewardRoute,mergeRoom} from './loot-route.mjs';
import {partyPool} from './special.mjs';
import {verifiedPad,onRoute,nextMap,canonical,followRoute,realmGate} from './routes.mjs';
import {itemCategories} from './items.mjs';
import {norm,observe,intent,authorize} from './states.mjs';
export {norm};
export const destinations = new Map([
  [0x727e,'The Shatters'], [0x5c8b,'Spectral Penitentiary'],
  [0xc119,'Kogbold Steamworks'], [0x7096,'Advanced Kogbold Steamworks'],
  [0x10a3,'The Nest'], [0x44a2,'Plagued Nest'], [0xb024,'Lost Halls'],
  [0xb013,'The Void'], [0xb063,'Cultist Hideout'], [0x4c03,'Cultist Hideout'],
  [0x184a,"Oryx's Sanctuary"], [0x184b,"Oryx's Sanctuary"],
  [0x4fdf,'Moonlight Village'], [0xb26f,'Fungal Cavern'],
  [0x273a,'Crystal Cavern'], [0x65ee,'Crystal Cavern'], [0x9cfd,'Ice Citadel'], [0x8e85,'Primordial Cavern']
]);
export const bagTypes = new Set([0x50c,0x510]);
export const id = n => Number.isSafeInteger(n) && n > 0;
export const xy = p => Number.isFinite(p?.x) && Number.isFinite(p?.y);
export const dist = (p,q) => xy(p) && xy(q) ? Math.hypot(p.x-q.x,p.y-q.y) : Infinity;
const elapsed = (t,now) => t == null || (Number.isFinite(t) && t <= now);
const ready = (s,c) => s.level === 20 && s.hp >= c.minHealth*s.max && (s.free > 0 || (c.followOnly && s.free===0));
const targetKey = p => p.objectId + '/' + p.objectType;

export {partyChoice} from './party.mjs';

// Choose an observed player in the densest local group. Never steer toward
// a synthetic centroid that could be inside a wall. Peers break density ties.
export function cluster(s,limit=24) {
  const party=new Set((s.members||[]).map(m=>norm(m.playerName)));
  const seen=new Set(), pool=[];
  for(const p of s.players){
    const name=norm(p?.name);
    if(!name || seen.has(name) || name===norm(s.name) || !(p.hp>0) ||
       dist(s.pos,p.position)>limit || (p.lastUpdate!=null && !(s.now>=p.lastUpdate && s.now-p.lastUpdate<3000)))continue;
    if(name==='?' || (dist(s.pos,p.position)>24 && !Number.isFinite(p.lastUpdate)))continue;
    seen.add(name);pool.push(p);
    if(pool.length===100)break;
  }
  let best=null,score=-Infinity;
  for(const p of pool){
    const count=pool.reduce((n,q)=>n+(dist(p.position,q.position)<=4),0);
    const peer=party.has(norm(p.name));
    if(count<2 && !peer)continue;
    const rank=count*10000+(peer?1000:0)-dist(s.pos,p.position);
    if(rank>score){score=rank;best=p;}
  }
  return best;
}

// Fallback for movement in an already entered dungeon. Never used for entry,
// party verification, loot, map transfers, or player teleports.
function raidGroup(s){
 const view={...s,members:[]};
 const players=partyPool(view,2000);
 const center=cluster({...view,players},3000);
 if(!center)return null;
 const count=players.filter(p=>dist(p.position,center.position)<=4).length;
 return count>=3?{position:center.position,count}:null;
}
const leader=s=>cluster(s);
const pads=new Set([0x5ddf,0x5f72,0x5d62,0x5d63,0x5d64]);
function groupPad(s,p){
  if(norm(s.map)!=='spectral penitentiary' || !p || s.phase!=='loaded')return;
  const near=(s.portals||[]).filter(t=>pads.has(t.objectType) && id(t.objectId) &&
    t.isOpen===true && t.isRealm===false && t.availability==='available' && elapsed(t.retryAt,s.now) &&
    dist(p.position,t.position)<=2 && dist(s.pos,t.position)<=16 &&
    new Set(s.players.filter(q=>q.hp>0 && norm(q.name) && norm(q.name)!==norm(s.name) &&
      s.now>=q.lastUpdate && s.now-q.lastUpdate<2000 && dist(q.position,t.position)<=2).map(q=>norm(q.name))).size>=2);
  return near.length===1?near[0]:null;
}
const pickupBags=new Set([1280,1281,1283,1286,1287,1288,1289,1291,1292,1294,1295,1296,1708,1709,1710,1722,1723,1724,1725,1726,1727,1728]);
// Ability slot types from every Player in the same objects.xml as items.mjs.
const t6RingIds=new Set([2979, 2980, 2981, 2982, 2983, 2984, 2985, 2986, 38281]);
const t6AbilityIds=new Set([2850, 2851, 2852, 2853, 2854, 2855, 2856, 2857, 2858, 2859, 2860, 2861, 2867, 3161, 6832, 14409, 14614, 31601, 37949, 37953, 37957, 37961, 37965, 37969, 37973, 37977, 37981, 37985, 37989, 37993, 37997, 38261, 38265, 38269, 38273, 38277, 40905, 53239]);
export function lootRank(b,i,headless=false,inv){
  if(!pickupBags.has(b.bagType) || !id(i?.objectType))return 0;
  if([1826,10022,10023,10024].includes(i.objectType)||skipPots.has(i.objectType))return 0;
  if(!headless && vials.has(i.objectType))return 110;
  if(!headless && agents.has(i.objectType))return 75;
  if(t6AbilityIds.has(i.objectType)||t6RingIds.has(i.objectType))return 0; // Also applies to white bags.
  const category=itemCategories.get(i.objectType);
  if(category==='T12'||category==='T13')return 0;
  if(!headless && stacks[i.objectType] && !category)return 60;
  if(!headless && stacks[i.objectType] && !bagTypes.has(b.bagType) && b.rarity!=='white')return 60;
  if(bagTypes.has(b.bagType))return b.rarity==='white'?100:0;
  if(headless || b.rarity==='white')return 0;
  const kind=category;
  // The installed SDK supplies no per-roll Divine evidence. Do not infer
  // quality from the bag colour, item tier, location or display text.
  return ({T14:90,core:85,'ST gear':80,'ST token or shard':75,enchantment:70,schematic:60})[kind]||0;
}

export class Loop {
  constructor(c) {
    this.c=c;
    this.allowed=new Set((c.destinations ?? [...destinations.values()]).map(norm));
    if (!this.allowed.size || [...this.allowed].some(n=>![...destinations.values()].some(x=>norm(x)===n)) ||
        !Number.isFinite(c.minHealth) || c.minHealth <= 0 || c.minHealth > 1 ||
        [c.betweenRunsMs,c.portalRadius,c.groupAbsentMs,c.maxRunMs].some(x=>!Number.isFinite(x)||x<0))
      throw Error('Check the dungeon list and numeric limits');
    this.after=0; this.nextUse=0; this.nextJoin=0; this.retry=0;
    this.attempts=new Map(); this.sent=new Set();
  }
  setSource(mode, target='*') {
    if (!['party','nexus','combined'].includes(mode) || (target!=='*' && !this.allowed.has(norm(target))))
      throw Error('Unknown entry selection');
    if (this.active || this.pending || this.verifying || this.watch?.viaDungeonCall) return false;
    this.raidWait=null;this.source=mode;this.visit=null;this.hadParty=false;
    this.penTarget=null;this.usedPads=new Set();this.padSeen=null;this.padRequest=null;this.route=null;this.routeTransfer=null;this.ignoredBags=new Set();this.bagVisit=null;
    this.target=target==='*'?'*':norm(target);
    this.watch=null;
    this.walk=null;
    return true;
  }
  accepts(map) {
    return !(this.skipNest && !(this.pipeline&&this.c.nestEvent) && (map==='the nest'||(this.pipeline&&map==='plagued nest'))) && this.allowed.has(map) && (!this.target || this.target==='*' || this.target===map);
  }
  canStart(map) {
    if(this.accepts(map))return true;
    if(this.c.cycle&&this.pipeline&&this.target==='*'&&this.accepts("oryx's sanctuary")&&
       ["oryx's castle","oryx's chamber","wine cellar"].includes(canonical(map)))return true;
    return !!this.pipeline && this.target!=='*' && this.accepts(this.target) &&
      onRoute(this.target,map) && (map==='realm'||map.startsWith('oryx')||canonical(map)==='wine cellar'||this.allowed.has(map));
  }
  watchParty(s) {
    const peers=new Set((Array.isArray(s.members)?s.members:[]).map(m=>norm(m?.playerName)).filter(n=>n && n!==norm(s.name)));
    if (!peers.size) {
      if (norm(s.name) && this.c.party.enabled && Array.isArray(s.members) && s.members.length===0 && s.now>=this.nextJoin)
        return intent('FIND_PARTY','public listings');
      return intent('WAIT_GROUP','Join your in-game party first');
    }
    if(!this.watch?.viaDungeonCall)this.watch={peers,until:s.now+60000};
    return intent('WAIT_CALL','Waiting for a current party call');
  }
  tick(s) {
    if(this.gen!==s.generation||this.map!==norm(s.map)||s.phase!=='loaded'||!this.active)this.routeState=null;
    this.context=observe(s);
    const a=this.choose(s);
    authorize(this.context,this.active,a);
    this.context.ownedRun=!this.stopped && !!this.active && this.context.session==='loaded' &&
      this.gen===s.generation && this.map===this.context.map;
    if (this.context.ownedRun) this.context.place='requested dungeon';
    this.state=a.state;
    return a;
  }
  choose(s) {
    const {now,phase,generation}=s, map=norm(s.map);
    if(s.skipNest!=null)this.skipNest=s.skipNest;
    if(this.pipeline && phase==='entry-refused' && this.routeTransfer){
      this.active=false;this.routeTransfer=null;this.route=null;
    }
    if(this.routeTransfer && phase==='queued' && this.routeTransfer.until>=now-1000)this.routeTransfer.until=now+30000;
    if (phase==='entry-refused' && s.retryAt!==this.refusedAt) {this.pending=null; this.refusedAt=s.retryAt;}
    if (phase==='disconnected') {
      this.active=false; this.pending=null; this.watch=null; this.verifying=null;
      this.route=null;this.routeTransfer=null;this.walk=null;this.attempts.clear();
    }
    if (s.dead || phase==='dead' || phase==='terminal') this.stopped=true;
    if (this.stopped) return intent('STOP','stopped');
    if (!Number.isFinite(now) || now<this.last) {this.stopped=true; return intent('STOP','clock error');}
    this.last=now;
    if (phase==='entry-refused' && Number.isFinite(s.retryAt)) this.retry=Math.max(this.retry,s.retryAt);
    if (phase==='queued' && this.pending && this.pending.until>=now-1000) this.pending.until=now+30000;
    if (phase!=='loaded' && !(phase==='entry-refused' && Number.isFinite(s.retryAt) && now>=s.retryAt))
      return intent(phase==='queued'?'QUEUED':phase==='entry-refused'?'REFUSED':'SYNC','waiting for admission');
    if (!map || !Number.isInteger(generation) || !xy(s.pos) || !Number.isFinite(s.hp) ||
        !Number.isFinite(s.max) || s.hp<=0 || s.max<=0 || !Number.isInteger(s.free))
      return intent('SYNC','waiting for player');
    if (this.gen!==generation && this.map===map && map!=='nexus') {
      this.active=false; this.verifying=null;this.route=null;this.routeTransfer=null;this.pending=null;
    }
    if(this.pipeline && this.map==='nexus'&&map==='nexus'&&this.gen!==generation){
      this.pending=null;this.walk=null;this.attempts.clear();
    }
    if (map!==this.map || this.gen!==generation) {
      this.raidWait=null;
      if (map==='nexus' && this.map && this.map!=='nexus') this.after=now+this.c.betweenRunsMs;
      if (this.map!==map) {
        const continued=this.pipeline && this.active && this.route && nextMap(this.route,this.map)===canonical(map) &&
          ((this.routeTransfer?.map===canonical(map)&&now<=this.routeTransfer.until) ||
           (this.map==='realm' && canonical(map)==="oryx's castle"));
        this.routeTransfer=null;this.ignoredBags=new Set();this.bagVisit=null;
        this.penTarget=null;this.usedPads=new Set();this.padSeen=null;this.padRequest=null; if(!continued){this.route=null;this.hadParty=false;this.committedBranch=null}
        this.callerSeen=false;this.callerMissed=false;
        const watched=this.watch;
        // A submitted entry is a request, not evidence of arriving at the caller.
        if(watched?.viaDungeonCall && watched.dungeon && watched.dungeon!==map &&
           !onRoute(watched.dungeon,map))this.callerMissed=true;
        this.watch=null; this.verifying=null;
        if (!s.headless && ['party','combined'].includes(this.source) && (this.map==='nexus'||(watched?.viaDungeonCall&&watched.origin===this.map)) && phase==='loaded' &&
            watched && (!watched.dungeon || watched.dungeon===map || (this.pipeline&&onRoute(watched.dungeon,map))) &&
            now<=watched.until && (this.canStart(map)||(this.pipeline && this.target==='*' && this.accepts(watched.dungeon)&&onRoute(watched.dungeon,map))) &&
            (!watched.requireCaller || (watched.caller && (watched.departed ||
              (now>=watched.calledAt && now-watched.calledAt<=15000))))) {
          this.verifying={route:this.pipeline&&this.target==='*'&&this.accepts(watched.dungeon)?watched.dungeon:null,peers:watched.peers,caller:watched.caller,until:now+20000};
        }
        this.attempts.clear(); this.sent.clear(); this.walk=null;
        if (map!=='nexus') {
          this.active=!!continued || (!!this.pending && this.pending.map===map && now<=this.pending.until);
          if(this.pipeline && this.active && !continued)this.route=this.target==='*'?map:this.target;
          this.pending=null; this.refusedAt=null; this.started=now; this.lastGroup=now; this.leaving=false;
        } else this.active=false;
      }
      this.map=map; this.gen=generation;
    }
    if (map==='nexus' && !this.watch?.viaDungeonCall)this.watch=null;
    if(this.c.cycle&&map==='nexus'&&s.phase!=='loaded')return intent('SYNC','waiting for loaded Nexus');
    if(this.pipeline && map==='nexus' && s.leavePending)return intent('WAIT_GROUP','verify departure');
    if (s.busy) return intent('BUSY','external action pending');
    if (this.context.place==='nexus') return this.nexus(s);
    if (this.verifying && phase==='loaded') {
      const candidate=this.verifying;
      if (now>=candidate.until) {this.callerMissed=!!candidate.caller;this.verifying=null;}
      else if ((!candidate.caller || s.players.filter(p=>norm(p.name)===candidate.caller).length===1) &&
        s.players.some(p=>(candidate.caller?norm(p.name)===candidate.caller:candidate.peers.has(norm(p.name))) && p.hp>0 &&
          dist(s.pos,p.position)<=16 && ((!candidate.caller && p.lastUpdate==null) ||
            (Number.isFinite(p.lastUpdate) && p.lastUpdate<=now && now-p.lastUpdate<3000)))) {
        this.callerSeen=!!candidate.caller;
        if(candidate.route){
          this.route=candidate.route;
          if(['cultist hideout','the void'].includes(candidate.route))this.committedBranch=candidate.route;
        }
        this.active=true; this.lastGroup=now; this.verifying=null;
      } else return intent('VERIFY_GROUP',candidate.caller?'Looking for the party caller':'Looking for a member of the Nexus roster');
    }
    if (!this.active && s.adopt && !s.headless && this.canStart(map) && phase==='loaded' &&
        !this.pending && !this.verifying && !this.callerMissed && ready(s,this.c) && this.c.followGroup &&
        (this.pipeline?(cluster({...s,players:partyPool(s)},3000)||(this.c.followOnly&&raidGroup(s))):leader({...s,players:s.players.filter(p=>Number.isFinite(p.lastUpdate))}))) {
      this.active=true;this.started=now;this.lastGroup=now;this.leaving=false;
    }
    // Membership only. Never adopt a manual run or change its movement on a social signal.
    if(!this.pipeline && !this.active && !s.adopt && !s.headless && !this.pending && !this.verifying &&
       phase==='loaded' && ['party','combined'].includes(this.source) && this.c.party.enabled &&
       !['unknown','loading','?'].includes(map) && ready(s,this.c) && norm(s.name) &&
       Array.isArray(s.members) && !s.members.length && s.stableEmpty && !s.joinPending && !s.leavePending &&
       now>=Math.max(this.after,this.nextJoin,this.retry) && elapsed(s.retryAt,now) &&
       (this.source==='party' || s.searchDue))
      return intent('FIND_PARTY','public party membership only');
    if (!this.active || phase!=='loaded') return intent('OBSERVE','unmanaged map');
    if(this.c.cycle&&s.routeProfile&&!this.routeTransfer&&this.target==='*'&&
       (!this.route || this.route===map || !onRoute(this.route,map)))
      this.route=s.routeProfile;
    if(this.pipeline&&!this.route)this.route=this.target==='*'?map:this.target;
    if(this.pipeline && this.routeTransfer)
      return followRoute(this,s,lootRank,null,null);
    if (this.leaving) return intent('RETURNING','return requested');
    if (!s.headless && now-this.started>=this.c.maxRunMs) return this.exit('time limit');
    if(!s.headless && !this.pipeline && this.c.collectWhite && s.lootSnapshot?.slots){
      const reward=rewardRoute(this,s,lootRank);
      if(reward)return reward;
    }
    if(!s.headless && this.c.followGroup && !this.c.followOnly && s.free<=0){
      if(s.hp>=.8*s.max && mergeRoom(s.lootSnapshot?.slots)){
        this.mergeWait??=now;
        if(now-this.mergeWait<3000)return intent('SETTLE','waiting for consolidation');
      }
      return this.exit('inventory full');
    }
    this.mergeWait=null;
    if(this.pipeline && !s.headless){
      if(!onRoute(this.route,map)){this.active=false;return intent('OBSERVE','off route')}
      const hasParty=s.members?.some(m=>norm(m.playerName)&&norm(m.playerName)!==norm(s.name));
      if(hasParty)this.hadParty=true;
      const fresh=this.hadParty&&!hasParty?[]:partyPool(s);
      const partyGroup=cluster({...s,players:fresh},3000);
      // Never promote a visible stranger to a party member. Give the roster
      // first refusal, then make a separate walking-only goal.
      if(partyGroup||!this.c.followOnly||!this.hadParty||!Array.isArray(s.members)){
        this.raidWait=null;
      }else{
        this.raidWait??=s.now;
        if(s.now-this.raidWait>=2000)s.raidWalk=raidGroup(s);
      }
      s.followSample={members:s.members?.length??0,located:fresh.length,party:!!partyGroup,raid:s.raidWalk?.count??0};
      return followRoute(this,s,lootRank,partyGroup,verifiedPad({...s,players:fresh},partyGroup));
    }
    if ((s.headless||!s.lootSnapshot) && this.c.collectWhite && s.free>0) {
      const choices=[];
      for(const b of s.bags){
        if(!id(b.objectId)||dist(s.pos,b.position)>0.65||!Array.isArray(b.items))continue;
        for(const i of b.items){
          const rank=lootRank(b,i,s.headless);
          if(rank && Number.isInteger(i.slotIndex) && i.slotIndex>=0 && i.slotIndex<8)
            choices.push({b,i,rank});
        }
      }
      choices.sort((a,b)=>b.rank-a.rank || dist(s.pos,a.b.position)-dist(s.pos,b.b.position));
      for(const {b,i} of choices){
        const key=[b.objectId,i.slotIndex,i.objectType].join('/');
        if (this.sent.has(key)) continue;
        if (now<this.lootAfter) return intent('SETTLE','pickup cooldown');
        this.lootAfter=now+1500; this.sent.add(key);
        return intent('PICKUP','white bag',{bag:b,index:i.slotIndex,itemType:i.objectType});
      }
    }
    if (s.headless || !this.c.followGroup) return intent('MANUAL_RUN','manual dungeon');
    const p=leader(s);
    if (p) this.lastGroup=now;
    if (!p && now-this.lastGroup>=this.c.groupAbsentMs) return this.exit('group absent');
    if (!p) return intent('REGROUP','waiting for group');
    const pad=groupPad(s,p);
    if(pad && this.context.health!=='low'){
      if(dist(s.pos,pad.position)<=0.65)return intent('HOLD','at group teleporter');
      return intent('FOLLOW','group teleporter',{goal:pad.position});
    }
    if (dist(s.pos,p.position)<=2.5 || this.context.health==='low') return intent('HOLD','hold');
    return intent('FOLLOW','group',{goal:p.position});
  }
  exit(reason) {this.leaving=true; return intent('LEAVE',reason);}
  nexus(s) {
    const {now}=s;
    if (this.pending && now>this.pending.until) this.pending=null;
    if (!ready(s,this.c)||(this.c.cycle&&s.free<1)) return intent('PREPARE','need level 20, health and space');
    if (now<Math.max(this.after,this.nextUse,this.retry) || !elapsed(s.retryAt,now)) return intent('COOLDOWN','cooldown');
    if (!s.headless && this.source==='party') return this.watchParty(s);
    if(this.pipeline && !this.pending){
      if(!norm(s.name))return intent('SYNC','waiting for player name');
      if(s.phase!=='loaded'||!Array.isArray(s.members))return intent('SYNC','waiting for roster');
      if(s.callPending || s.members.length || s.joinPending || s.leavePending || now<s.callConflictUntil){
        this.walk=null;
        return s.joinPending||s.leavePending||now<s.callConflictUntil?
          intent('WAIT_GROUP','party action pending'):this.watchParty(s);
      }
      if(!s.stableEmpty)return intent('WAIT_GROUP','waiting for stable empty roster');
      if(s.searchDue && this.c.party.enabled && now>=this.nextJoin && norm(s.name)){
        this.walk=null;return intent('FIND_PARTY','Sleepybot then Finder');
      }
    }
    if (!s.headless && this.source==='combined' && !this.pending) {
      if (s.callPending || s.joinPending) return this.watchParty(s);
      if (!this.walk && s.searchDue && s.phase==='loaded' && this.c.party.enabled &&
          Array.isArray(s.members) && !s.members.length && now>=this.nextJoin && norm(s.name))
        return intent('FIND_PARTY','announcements then public listings');
    }
    const portals=s.portals.filter(p=>id(p.objectId)&&(!this.pipeline||s.portals.filter(other=>other.objectId===p.objectId).length===1) && p.isRealm===false &&
      (s.headless ? p.visibleOnly===true : p.isOpen===true && p.availability==='available') && elapsed(p.retryAt,now) && destinations.has(p.objectType) &&
      norm(destinations.get(p.objectType))===norm(p.destination) && this.canStart(norm(p.destination)) &&
      (this.attempts.get(targetKey(p))||0)<(s.headless?1:2) && dist(s.pos,p.position)<=this.c.portalRadius);
    if(this.pipeline && this.target==="oryx's sanctuary"&&this.c.allowRealm&&this.accepts(this.target)&&!portals.length){
      const realm=realmGate(s.portals,now);
      if(realm&&dist(s.pos,realm.position)<=this.c.portalRadius&&(this.attempts.get(targetKey(realm))||0)<2)portals.push(realm);
    }
    // After one locally accepted request, never redirect to a different portal while waiting.
    if (this.pending) return intent('TRANSFER','entry requested');
    const p=portals.find(q=>targetKey(q)===this.walk?.key) ||
      portals.sort((a,b)=>(this.pipeline?Number(norm(b.destination)===this.target)-Number(norm(a.destination)===this.target):0)||dist(s.pos,a.position)-dist(s.pos,b.position) || a.objectId-b.objectId)[0];
    if (!p) {
      this.walk=null;
      if (!s.headless && this.source==='combined'){
        if (s.members?.length || s.leavePending) return this.watchParty(s);
        return intent('WAIT_PORTAL','watching portals until next search');
      }
      if (!s.headless && this.source!=='nexus' && this.c.party.enabled && s.members?.length===0 && now>=this.nextJoin && !this.pendingLive(now))
        return intent('FIND_PARTY','public listings');
      return intent('WAIT_PORTAL','waiting for portal');
    }
    const key=targetKey(p);
    if (!s.headless && dist(s.pos,p.position)>1.1) {
      if (this.walk?.key!==key) this.walk={key,start:now};
      if (now-this.walk.start>=10000) {
        this.attempts.set(key,2); this.walk=null; return intent('WAIT_PORTAL','unreachable portal');
      }
      return intent('APPROACH','portal',{goal:p.position});
    }
    this.walk=null;
    this.attempts.set(key,(this.attempts.get(key)||0)+1);
    this.nextUse=now+8000;
    this.pending={map:this.pipeline?canonical(p.destination):norm(p.destination),until:now+30000};
    return intent('ENTER',p.destination,{portal:p});
  }
  pendingLive(now) {return this.pending && now<=this.pending.until;}
}


// Observational only. An available object can still be the locked Wine Cellar.
const routeName=value=>norm(value).replace(/['’]/g,' ').replace(/\s+/g,' ');
const o3Edges=new Map([
 ['oryx s castle',["Oryx's Chamber",[3451,1588]]],
 ['oryx s chamber',['Wine Cellar',[578]]],
 ['wine cellar',["Oryx's Sanctuary",[6218,6219]]]
]);
export function oryxStage(map,portals=[],now=0){
 const place=routeName(map);
 if(['realm','realm of the mad god'].includes(place))return {state:'wait for automatic transfer',next:"Oryx's Castle"};
 if(place==='oryx s sanctuary')return {state:'Sanctuary reached'};
 const edge=o3Edges.get(place);
 if(!edge)return null;
 const [next,types]=edge;
 const open=portals.filter(p=>p && types.includes(p.objectType)&&routeName(p.destination)===routeName(next)&&
   Number.isInteger(p.objectId)&&p.objectId>0&&p.isRealm===false&&p.isOpen===true&&p.availability==='available'&&
   (p.retryAt==null||(Number.isFinite(p.retryAt)&&p.retryAt>=0&&p.retryAt<=now)));
 if(open.length===1)return {state:'portal observed',next,objectType:open[0].objectType};
 if(open.length>1)return {state:'multiple portals',next};
 if(place==='oryx s chamber'&&portals.some(p=>p?.objectType===1825))return {state:'locked',next};
 return {state:'waiting for portal',next};
}
