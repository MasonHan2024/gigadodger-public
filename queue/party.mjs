import {norm} from './states.mjs';


const nowExpired=(now,at)=>!Number.isFinite(at) || now<at || now-at>15000;

// Only match a single dungeon with a small vocabulary of run descriptions.
// No invite links, obfuscated Discord codes or unrestricted substring matches.
const names=[
  ['the nest','the nests','nest','nests'],['plagued nest','plagued nests','advanced nest','adv nest','adv nests','anest','pnest'],
  ['lost halls','halls','lh'],['cultist hideout','cultist hideouts','cult','cults'],['the void','the voids','void','voids'],
  ['fungal cavern','fungal caverns','fungal','fungals'],['crystal cavern','crystal caverns','crystal','crystals'],
  ['kogbold steamworks','kogbold','kogbolds','kog','kogs','steamworks'],
  ['advanced kogbold steamworks','advanced kog','advanced kogs','adv kog','adv kogs','akog','akogs'],
  ['the shatters','shatters','shatts','shats','shatt'],
  ['spectral penitentiary','spectral penitentiaries','spec pen','specpen','specpens','spectral','spec pens'],
  ['moonlight village','moonlight villages','moonlight','mv','mvs'],
  ['primordial cavern','primordial caverns','pcave','p cave'],
  ["oryx's sanctuary",'oryx s sanctuary','oryxs sanctuary','o3','o 3','oryx 3'],
  ['ice citadel','ice citadels','citadel','citadels','ice cit','ic']
];
export function listedDungeon(label){
  const words=norm(label).replace(/[^a-z0-9]+/g,' ').trim().split(/\s+/)
    .filter(w=>! /^(?:doing|chaining|chain|chains|public|open|runs?|farm|farming|only|keys?|pops?|popping|exalts?|x\d{1,2}|\d{1,2}x)$/.test(w)).join(' ');
  return names.find(group=>group.includes(words))?.[0];
}
// A short mixed letter/digit public title carries no dungeon or organizer proof.
export const shortTitle=t=>typeof t==='string' && !listedDungeon(t) &&
  /^(?=.*[a-z])(?=.*[0-9])[a-z0-9]{2,8}$/i.test(t) && !/^\d+x$|^x\d+$/i.test(t);
export function partyChoice(list,c,allowed,power,previewOnly=false,announcement=null){
  const {enabled,serverIndex,statsMaxed}=c.party;
  if(!enabled || !Number.isInteger(statsMaxed) || statsMaxed<0 || statsMaxed>8 ||
    !Number.isFinite(power) || power<0 || !Array.isArray(list)) return;
  const ids=new Set();
  for(const p of list){
    if(!p || !Number.isInteger(p.partyId) || ids.has(p.partyId))return;
    ids.add(p.partyId);
  }
  // Optional handoff from an announcement. Never select a different public run.
  const title=c.party.listingTitle;
  if(previewOnly && (!shortTitle(title) || allowed.size!==1))return;
  if(title!=null){
    if(!norm(title)) return;
    list=list.filter(p=>p?.privacy===1 && p.activity===0 && norm(p.name)===norm(title) &&
      (serverIndex===null || serverIndex===p.serverIndex));
    if(list.length!==1) return;
  }
  return list.filter(p=>p && p.privacy===1 && p.activity===0 &&
    Number.isInteger(p.partyId) && p.partyId>0 && p.partyId<=0xffffffff &&
    Number.isInteger(p.serverIndex) && p.serverIndex>=0 && p.serverIndex<=255 &&
    (serverIndex===null || serverIndex===p.serverIndex) &&
    Number.isInteger(p.statsMin) && p.statsMin>=0 && p.statsMin<=statsMaxed &&
    Number.isInteger(p.powerLevelMin) && p.powerLevelMin>=0 && p.powerLevelMin<=power &&
    Number.isInteger(p.partySizeMax) && p.partySizeMax<=50 &&
    Number.isInteger(p.partySizeCurrent) && p.partySizeCurrent>0 && p.partySizeCurrent<p.partySizeMax &&
    (previewOnly ? shortTitle(p.name) : allowed.has(announcement && title===announcement.title && norm(p.name)===title ? announcement.dungeon : listedDungeon(p.name))))
    .sort((a,b)=>b.partySizeCurrent-a.partySizeCurrent || a.partyId-b.partyId)[0];
}
// Only public dungeon listings with exact unique titles qualify. The handoff
// records the original post time, not the time a screenshot was inspected.
export function announcedChoice(feed,list,c,allowed,power,now,history=new Map()){
  if(!Array.isArray(feed)||feed.length>30||!Array.isArray(list)||!Number.isSafeInteger(now))return;
  const recent=new Map();
  for(const e of feed){
    const title=norm(e?.title), dungeon=norm(e?.dungeon);
    if(!/^[a-z0-9 _!()+.'-]{2,64}$/.test(title)||!Number.isSafeInteger(e.at)||
       e.at>now || now-e.at>=300000)continue;
    const old=recent.get(title);
    if(!old||old.at<e.at)recent.set(title,{at:e.at,title,dungeon,started:e.status==='started'});
    else if(old.at===e.at && (old.dungeon!==dungeon||e.status!=='started'))old.started=false;
  }
  const priority=n=>Number(["oryx's sanctuary","primordial cavern"].includes(n));
  for(const item of [...recent.values()].sort((a,b)=>priority(b.dungeon)-priority(a.dungeon)||b.at-a.at)){
    const {title,dungeon,started}=item;
    if(!started || !allowed.has(dungeon) || shortTitle(title) ||
        (listedDungeon(title) && listedDungeon(title)!==dungeon))continue;
    const row=partyChoice(list,{party:{...c.party,listingTitle:title}},allowed,power,false,{title,dungeon});
    if(row && !(history.get(row.partyId)>now))return {row,dungeon};
  }
}
export class PartySession {
  constructor(re,log,config){
    this.re=re;this.log=log;this.cfg=config;
    this.reset(); this.history=new Map(); this.info=''; this.listening=false;
  }
  listen(){
    // Passive, aggregate-only signal. An unclassified "j" must never authorize travel.
    if(this.re.chat?.onMessage)this.observe=this.re.chat.onMessage(e=>{
      if(e?.isLocal!==false || !/^(?:party>\s*)?(?:j(?:\s*j){0,31}|join(?: [a-z' ]{2,40})?)!{0,3}$/i.test(norm(e.message)))return;
      const kind=['party','say','tell','guild','system'].includes(e.channel)?e.channel:'other';
      const match=!!this.peers?.has(norm(e.sender));
      const reason=kind+' · roster '+(match?'yes':'no')+' · '+(this.ready?'watching':'inactive');
      const now=Date.now();
      if(this.signal!==reason||now-this.signalAt>=5000){
        this.signal=reason;this.signalAt=now;this.log('Call-shaped chat · '+reason);
      }
    });
    if(!this.re.chat?.onChannelMessage) return;
    this.unsubscribe=this.re.chat.onChannelMessage('party',event=>this.event(event,Date.now()));
    this.listening=typeof this.unsubscribe==='function';
  }
  stop(){this.observe?.();this.unsubscribe?.();this.listening=false;this.peers=null;}
  request(row,now,dungeon=listedDungeon(row.name)){
    this.leaveAt=null;
    this.pending={map:this.place,at:now,peers:row.partySizeCurrent,dungeon};
    this.history.set(row.partyId,now+30*60000);
    this.re.party.join(row.partyId);
    this.info='Requested '+this.pending.dungeon+' · waiting for roster';
    this.log(this.info);
  }
  invalidateCall(reason){
    this.call=null;
    if(this.watch&&!this.watch.viaDungeonCall)delete this.watch.caller;
    if(reason)this.info=reason;
  }
  event(e,now){
    if(!this.listening || !this.peers || e?.channel!=='party' ||
       !Number.isFinite(now) || !Number.isFinite(e.timestamp) ||
       now-e.timestamp<0 || now-e.timestamp>2500)return;
    // Even an unattributed party message is evidence against an idle leave.
    this.idle=0; this.previous=null;
    const sender=norm(e.sender);
    if(e.isLocal!==false || !this.peers.has(sender))return;
    const msg=norm(e.message).replace(/^party>\s*/,'').replace(/!{1,3}$/,'');
    const dungeon=msg.startsWith('join ')?listedDungeon(msg.slice(5)):null;
    if(!this.ready || (!/^(?:j(?:\s*j){0,31}|join)$/.test(msg) && (!dungeon || !this.accept?.(dungeon))))return;
    if(!/^[a-z0-9_]{1,20}$/i.test(e.sender) || !this.ids?.has(sender) ||
       now<this.observedAt || now-this.observedAt>1500 || e.timestamp<this.rosterSince)return;
    if(now<this.ambiguousUntil)return;
    if(this.call && now-this.call.at<=15000){
      if(norm(this.call.name)!==sender || (dungeon && this.call.dungeon && this.call.dungeon!==dungeon)){
        this.ambiguousUntil=now+15000;
        this.invalidateCall('Conflicting calls. Check party chat manually.');
        return;
      }
      // Collapse spam, without extending the evidence lifetime indefinitely.
      if(dungeon && !this.call.dungeon){
        this.call.dungeon=dungeon;if(this.watch)this.watch.dungeon=dungeon;
      }
      return;
    }
    this.call={dungeon,at:now,name:e.sender,id:this.ids.get(sender),generation:this.generation};
    if(this.watch?.peers.has(sender)){
      this.watch.dungeon=dungeon||this.watch.expected;this.watch.caller=sender;this.watch.calledAt=now;
    }
    // No outbound chat, local chat injection, synthetic click or teleport.
    this.info='Party call · '+e.sender+(dungeon?' · '+dungeon:'');
    this.log('Party '+(dungeon?'Join '+dungeon:'j')+' recognized. Checking caller and destination.');
  }
  reset(){
    this.observedAt=null;this.rosterSince=null;this.generation=null;this.ids=null;
    this.ambiguousUntil=0;this.leaveAt=null;this.watch=null;this.pending=null;this.owned=null;this.call=null;this.previous=null;
    this.peers=null;this.idle=0;this.ready=false;this.info='';
  }
  update(s,loop,a){
    this.ready=false;this.watch=null;
    if(loop.watch && s.phase==='loaded' && norm(s.map)==='nexus')loop.watch.requireCaller=true;
    if(!this.cfg.enabled){
      this.pending=null;this.owned=null;this.idle=0;this.previous=null;
    }
    if(!['party','combined'].includes(loop.source) || loop.stopped || s.phase==='disconnected'){
      const leaveAt=this.leaveAt;
      this.reset();this.leaveAt=leaveAt;return;
    }
    const here=norm(s.map), outside=here!=='nexus';
    const valid=s.phase==='loaded' && !!here && Array.isArray(s.members);
    if(!valid || outside){
      if(loop.watch && loop.watch.requireCaller && !loop.watch.departed &&
         !(loop.watch.viaDungeonCall&&s.phase==='loaded'&&loop.watch.origin===here)){
        if(!loop.watch.caller || nowExpired(s.now,loop.watch.calledAt) ||
           !['queued','loading','connecting'].includes(s.phase))loop.watch=null;
        else loop.watch.departed=true;
      }
      if(loop.callerSeen && loop.active && s.phase==='loaded' && !this.info.startsWith('Caller seen')){
        this.info='Caller seen in loaded dungeon. Entry method unknown.';
        this.log(this.info);
      } else if(loop.verifying?.caller){
        this.info='Waiting to see the caller in the dungeon.';
      } else if(loop.callerMissed && !this.info.startsWith('Caller unseen')){
        this.info='Caller unseen. Dungeon unmanaged.';
        this.log(this.info);
      }
      if(!valid){
        this.previous=null;this.idle=0;this.peers=null;this.call=null;this.pending=null;
        this.owned=null;this.ids=null;this.observedAt=null;this.place=null;
        return;
      }
    }
    if(this.place && this.place!==here){
      this.invalidateCall();this.owned=null;this.ids=null;this.previous=null;this.idle=0;
      if(this.pending?.map!==here)this.pending=null;
    }
    this.place=here;
    if(!outside && (this.info.startsWith('Caller ') || this.info.startsWith('Waiting to see the caller')))this.info='';
    const now=s.now, me=norm(s.name);
    const ids=new Map(), usedIds=new Set();
    if(!me || !Number.isInteger(s.generation) || s.members.some(m=>{
      const name=norm(m?.playerName), id=m?.playerId;
      if(!name || ids.has(name) || usedIds.has(id) || !Number.isInteger(id) || id<0 || id>=65535)return true;
      usedIds.add(id);ids.set(name,id);return false;
    })){
      this.invalidateCall('Incomplete or ambiguous roster. Party actions paused.');
      this.owned=null;this.pending=null;this.previous=null;this.idle=0;
      this.ids=null;this.peers=null;loop.watch=null;return;
    }
    if(this.ids && (ids.size!==this.ids.size||[...ids].some(([n,id])=>this.ids.get(n)!==id)))
      this.invalidateCall();
    if(this.generation!=null && this.generation!==s.generation){
      this.invalidateCall();this.owned=null;this.pending=null;this.previous=null;this.idle=0;
    }
    if(!this.ids || this.generation!==s.generation || ids.size!==this.ids.size ||
        [...ids].some(([n,id])=>this.ids.get(n)!==id))this.rosterSince=now;
    this.observedAt=now;this.ids=ids;this.generation=s.generation;
    const local=s.members.find(m=>me && norm(m.playerName)===me);
    const peers=new Set(s.members.map(m=>norm(m.playerName)).filter(n=>n && n!==me));
    this.peers=peers;
    if(this.leaveAt!=null){
      this.info=s.members.length?'Roster visible again. Leave unconfirmed. Automatic leave paused.':
          'Local roster empty after leave request. Verify departure in game before resuming.';
      // The SDK clears its cache on send. Its empty roster is not an acknowledgement.
      this.log(this.info);
    }
    this.accept=name=>loop.pipeline?loop.canStart(name):loop.accepts?.(name)===true;
    // A party message is evidence for the panel, never a travel request.
    const observing=outside && !!local && !s.dead && !s.busy && s.hp>0 &&
      !['SYNC','STOP','LEAVE','RETURNING','BUSY','TRANSFER'].includes(a.state);
    this.ready=!!local && (observing || a.state==='WAIT_CALL' || (loop.source==='combined' && a.state==='APPROACH')) && this.leaveAt==null;
    if(this.call && (now-this.call.at>15000 || !this.ready ||
       this.call.generation!==s.generation || ids.get(norm(this.call.name))!==this.call.id))
      this.invalidateCall('Call expired or roster changed. Waiting for a fresh j.');
    if(!outside && this.ready && loop.watch && !loop.watch.viaDungeonCall){
      this.watch=loop.watch;
      if(loop.pipeline)this.watch.expected=this.owned?.dungeon;
      if(this.call){this.watch.dungeon=this.call.dungeon||this.watch.expected;this.watch.caller=norm(this.call.name);this.watch.calledAt=this.call.at;}
    }
    if(this.pending && now-this.pending.at>20000){
      this.info=peers.size?'Party visible · automatic leave unconfirmed':'Join unconfirmed. Waiting before next search.';
      this.pending=null;
    }
    const haveLocal=!!local && Number.isInteger(local.playerId) && local.playerId>=0 && local.playerId<65535;
    if(this.pending && peers.size){
      const fits=Math.abs(this.pending.peers-peers.size)<=2;
      if(haveLocal && fits){
        this.owned={id:local.playerId,peers:new Map([...peers].map(n=>[n,ids.get(n)])),dungeon:this.pending.dungeon};
        this.pending=null;this.idle=0;
        this.info='Party roster appeared after join · '+this.owned.dungeon;
      } else {
        this.info='Roster visible · '+peers.size+' peers · '+(haveLocal?'size differs from listing':'own party ID missing')+' · auto-leave paused';
      }
      this.log(this.info);
    }
    if(!haveLocal){
      if(this.owned) {
        this.owned=null; this.previous=null; this.idle=0;
        this.info='Own party ID unavailable · auto-leave paused';
      }
      return;
    }
    const signature=JSON.stringify([...ids].sort());
    if(!this.owned) return;
    if(this.owned.id!==local.playerId || (peers.size && ![...peers].some(n=>this.owned.peers.get(n)===ids.get(n)))){
      this.owned=null; this.previous=null; this.idle=0; this.info='Roster changed · auto-leave paused';return;
    }
    // A solo roster is handled separately. Never leave during transfer, in a run or on stale evidence.
    if(outside || !this.listening || !this.cfg.leaveIdle || !['WAIT_CALL','WAIT_GROUP'].includes(a.state) || s.busy){
      this.previous=null;this.idle=0;return;
    }
    if(this.previous && this.previous.sig===signature && this.previous.gen===s.generation &&
      now-this.previous.at>=0 && now-this.previous.at<=2000) this.idle+=now-this.previous.at;
    else this.idle=0;
    this.previous={sig:signature,at:now,gen:s.generation};
    const limit=peers.size?this.cfg.idleMs:60000;
    if(!Number.isFinite(limit) || limit<60000 || this.idle<limit) return;
    if(this.re.party.getPartyMembers){
      const latest=this.re.party.getPartyMembers();
      if(!Array.isArray(latest) || JSON.stringify(latest.map(m=>[norm(m?.playerName),m?.playerId]).sort())!==signature){
        this.previous=null;this.idle=0;this.owned=null;return;
      }
    }
    this.re.party.leave();
    this.reset(); this.leaveAt=now; loop.watch=null;loop.nextJoin=Infinity;
    this.info='Leave requested for inactive roster. Waiting for refresh.';
    this.log(this.info);
  }
}
