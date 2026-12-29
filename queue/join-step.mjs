import {pendingReward} from './run-end.mjs';
const sideOrigins=new Set(["pirate cave", "forest maze", "snake pit", "spider den", "undead lair", "abyss of demons", "mad lab", "sprite world", "parasite chambers", "ancient ruins", "forbidden jungle", "manor of the immortals", "davy jones' locker", "candyland hunting grounds", "haunted cemetery", "puppet master's theatre", "puppet master's encore", "ice cave", "woodland labyrinth", "deadwater docks", "the crawling depths", "toxic sewers", "the hive", "mountain temple", "lair of draconis", "lair of shaitan", "the third dimension", "sulfurous wetlands", "secluded thicket", "high tech terror", "ocean trench", "tomb of the ancients"]);
function freeToJoin(driver,s,place){
 const {re,c,loop}=driver;
 if(!driver.pipeline||!c.party.joinFromUnmanaged||!sideOrigins.has(place)||!s.lootSnapshot?.slots||
    loop.leaving||loop.routeTransfer||driver.heldVisit===driver.scope||driver.lootCheck)return false;
 try{
  const enemies=re.enemies.getAll(), bags=re.loot.getBags();
  return Array.isArray(enemies)&&!enemies.some(e=>e?.isBoss===true&&!(e.hp<=0))&&
   !pendingReward({...s,blockedLoot:driver.services.blacklist()},bags);
 }catch{return false}
}
import {listedDungeon} from './party.mjs';
import {norm} from './states.mjs';

// Script policy lives here. Only the host has access to the original chat envelope.
export function joinStep(driver,s,a) {
  const {session,loop,re,c}=driver;
  const party=re.party;
  if (!c.party.joinDungeon || !c.party.enabled || !['party','combined'].includes(loop.source) ||
      typeof party?.getDungeonCall!=='function' || typeof party?.joinDungeon!=='function')return false;
  const request=driver.dungeonRequest;
  if (request) {
    if (s.phase==='loaded' && norm(s.map)!==request.origin && norm(s.map)) {
      driver.log('After Join Dungeon · loaded '+norm(s.map)+' · caller arrival unverified');
      driver.dungeonRequest=null;
    } else if (s.now-request.at>=8000) {
      driver.log('Join Dungeon unconfirmed · no retry');
      driver.dungeonRequest=null;loop.watch=null;
    } else return true;
  }
  if (driver.scope!==driver.callerScope) {
    driver.callerScope=driver.scope;
    driver.callerReadyAt=s.now;
  }
  const place=norm(s.map);
  if (!(place==='nexus'?a.state==='WAIT_CALL':
        (sideOrigins.has(place)||['realm','realm of the mad god'].includes(place))&&a.state==='OBSERVE') ||
      !session.ready || loop.stopped || loop.active || loop.pending || loop.verifying || driver.off ||
      session.leaveAt!=null || session.pending || s.busy || s.dead || s.phase!=='loaded' ||
      s.level!==20 || !(s.free>0) || !(s.max>0) || !(s.hp>=c.minHealth*s.max) ||
      !Number.isFinite(s.hp) || !Number.isFinite(s.max) || driver.preview || driver.ticket ||
      !Number.isFinite(s.now) || !Number.isFinite(session.rosterSince) || s.generation!==session.generation ||
      s.now<session.ambiguousUntil) return false;
  const call=party.getDungeonCall();
  if (!call || !Number.isSafeInteger(call.serial) || call.serial===driver.usedCall ||
      !Number.isSafeInteger(call.at) || call.at<session.rosterSince || call.at<driver.listenFrom || call.at<driver.callerReadyAt ||
      s.now-call.at<400 || s.now-call.at>3500 || !session.peers?.has(call.name) ||
      session.ids?.get(call.name)!==call.playerId || norm(s.name)===call.name ||
      (session.call && session.call.id!==call.playerId)) return false;
  if(typeof party.getPartyMembers==='function'){
    const latest=party.getPartyMembers();
    if(!Array.isArray(latest)||latest.length!==session.ids.size||
       new Set(latest.map(t=>norm(t?.playerName))).size!==latest.length||
       latest.some(t=>session.ids.get(norm(t?.playerName))!==t?.playerId))return false;
  }
  const named=call.destination?listedDungeon(call.destination):null;
  const expected=session.owned?.dungeon||null;
  if ((call.destination && !named) || (named && expected && named!==expected)) return false;
  const target=named||expected;
  if (target ? !loop.accepts(target) : loop.target!=='*'||!c.party.allowUnnamed) return false;
  if(sideOrigins.has(place)&&!freeToJoin(driver,s,place))return false;
  driver.usedCall=call.serial;
  const sent=party.joinDungeon(call.serial,call.playerId)===true;
  driver.joinNote=sent?'Join Dungeon requested · awaiting map change':'Join Dungeon declined or unconfirmed · no retry';
  driver.log(driver.joinNote);
  if(sent){
    driver.dungeonRequest={origin:place,at:s.now,caller:call.name,target};
    driver.log('Join Dungeon requested · awaiting destination');
    if(sideOrigins.has(place)||place==='nexus'||place==='realm'||place==='realm of the mad god'){
      loop.watch={origin:place,requireCaller:true,peers:new Set(session.peers),caller:call.name,
        calledAt:call.at,until:s.now+15000,dungeon:target,viaDungeonCall:true};
    }
  }
  return true;
}
