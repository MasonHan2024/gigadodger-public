import {challengeMessage,mvContext,nestPad,rallyTarget} from './special.mjs';
import {norm} from './states.mjs';

export class RouteActions {
 constructor(re){
  this.re=re;
  this.unsub=re.chat?.onMessage?.(e=>{
    if(!this.listen||!challengeMessage(e))return;
    this.question={generation:this.listen.generation,sourceObjectId:e.sourceObjectId,timestamp:e.timestamp};
  });
 }
 release(){
  if(this.lock){this.re.combat.stopAiming();this.lock=null}
 }
 stop(){this.release();this.unsub?.();this.listen=null;this.question=null}
 snapshot(s,c){
  const re=this.re,m=norm(s.map);
  if(m==='moonlight village'&&c.petless){
    this.listen={generation:s.generation};s.challenge=this.question;
    // Only consult tracked scene objects during the entry sequence.
    s.landmarks=re.world.objects.getAll?.()||[];
  }else if((m==='cultist hideout'||m==='ice citadel')&&c.minimap){
    s.bosses=re.enemies.getAll().filter(b=>b.hp>0&&b.isBoss);
    s.canJump=re.walking.canTeleport?.()===true && re.walking.teleportCooldownRemainingMs?.()===0;
  }
 }
 act(s,a,driver){
  const r=this.re,t=a.target;
  const live=driver.world.getConnectionStatus();
  if(!driver.pipeline||!driver.loop.active||!t||live?.phase!=='loaded'||s.generation!==live.generation||
    norm(r.world.getName())!==norm(s.map)||r.self.isDead()||r.self.getHP()<driver.c.minHealth*r.self.getMaxHP())return false;
  const pos=r.self.getPosition(),near=(p,d)=>Math.hypot(pos.x-p.x,pos.y-p.y)<=d;
  if(a.task==='nest'){
    const p=nestPad(r.world.objects.getOpenPortals(),s.now);
    return !!(driver.c.usePads&&p&&p.objectId===t.objectId&&p.objectType===t.objectType&&Math.hypot(p.position.x-t.position.x,p.position.y-t.position.y)<.05&&near(p.position,.65)&&p.enter());
  }
  if(a.task==='rally'){
    if(!driver.c.minimap||!r.walking.canTeleport()||r.walking.teleportCooldownRemainingMs()!==0)return false;
    const members=r.party.getPartyMembers();
    if(!Array.isArray(members)||!Array.isArray(s.members)||
      JSON.stringify(members.map(p=>[p.playerName,p.playerId]))!==JSON.stringify(s.members.map(p=>[p.playerName,p.playerId])))return false;
    const players=r.players.getAll(),bosses=r.enemies.getAll();
    const target=players.find(p=>p.objectId===t.objectId&&p.name===t.name);
    if(!target||Math.hypot(target.position.x-t.position.x,target.position.y-t.position.y)>1||
       rallyTarget({...s,pos,members,players,bosses},target)?.objectId!==t.objectId)return false;
    return r.walking.teleportToPlayer(target.name);
  }
  if(!driver.c.petless||norm(s.map)!=='moonlight village')return false;
  const {gate,npc}=mvContext(r.world.objects.getAll(),pos);
  if(!gate)return false;
  if(a.task==='bell'&&gate.objectId===t.objectId&&near(gate.position,4)&&gate.hp!==0){
    if(this.lock===gate.objectId)return true;
    if(r.combat?.aimAt?.(gate.objectId,{includeStructures:true})){this.lock=gate.objectId;return true}
  }
  return false;
 }
}
