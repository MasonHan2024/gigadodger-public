import {completionStep} from './completion.mjs';
import {intent} from './states.mjs';
import {lootRank,dist} from './policy.mjs';
import {fits} from './loot-route.mjs';

// Never infer collection from space, distance travelled, or a timeout.
export function pendingReward(s,bags=s.bags){
 if(!Array.isArray(bags)||s.blockedLoot===null||!s.lootSnapshot?.slots)return 'reward state unknown';
 for(const b of bags){
  if(!b||dist(b.position,s.pos)>8||(b.ownerName&&String(b.ownerName).trim().toLowerCase()!==s.name))continue;
  if(!Array.isArray(b.items))return 'reward contents unknown';
  for(const i of b.items){
   if(!lootRank(b,i,false,s.lootSnapshot)||s.blockedLoot?.has(i.objectType))continue;
   return fits(s.lootSnapshot,i.objectType)?'waiting for loot':'inventory full · make room for reward';
  }
 }
 return '';
}

export function finishRun(d,s,a){
 const l=d.loop, r=d.re;
 if(d.returnAt!=null){
   if(d.returnScope!==d.scope||!l.leaving)d.returnAt=null;
   else if(s.now-d.returnAt>=8000){
     d.returnAt=null;l.active=false;l.leaving=false;d.heldVisit=d.scope;d.finishState=null;
     d.finishNote='Nexus return unconfirmed · manual control';
     d.log(d.finishNote);l.state='OBSERVE';return intent('OBSERVE',d.finishNote);
   }
 }
 if(!l.active || l.route!==s.map || !l.context.ownedRun || l.leaving || s.busy ||
   l.routeTransfer || s.phase!=='loaded' || s.dead || !Array.isArray(s.enemies) || typeof r.world.objects.isDead!=='function'){
   d.finishState=null;
   d.finishNote=l.leaving?'Waiting for Nexus':l.routeTransfer?'Verifying portal':l.active?'Observing route · '+(l.route||s.map):'Waiting for a managed run';
   return a;
 }
 const unclaimed=pendingReward(s);
 const busy=!!unclaimed||l.routeState?.target!=null||d.lootCheck!=null||
   !!l.padRequest||['SETTLE','LOOT_APPROACH','LOCAL_ACTION','GATE','TRANSFER','LEAVE'].includes(a.state);
 const result=completionStep(d.finishState,{...s,target:l.route,active:true,objects:s.routeView().objects,
   isDead:id=>r.world.objects.isDead(id),rewardBusy:busy});
 d.finishState=result.state;
 const note=result.phase+' · '+(unclaimed||result.reason);
 if(note!==d.finishNote && (result.confirmed||result.phase==='fight'))d.log('Clear check · '+note);
 d.finishNote=note;
 if(result.confirmed && unclaimed && ['REGROUP','HOLD','FOLLOW'].includes(a.state)){
   l.state='HOLD';return intent('HOLD',unclaimed);
 }
 if(!result.confirmed || busy || !d.c.returnOnClear || !['HOLD','REGROUP','FOLLOW'].includes(a.state))return a;
 if(result.ready && s.hp>=d.c.minHealth*s.max && !s.bossVisible && typeof r.walking?.nexus==='function'){
   l.leaving=true;l.state='LEAVE';return intent('LEAVE','verified completion',{finished:true});
 }
 l.state='HOLD';return intent('HOLD','reward grace');
}
