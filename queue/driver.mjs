import {joinStep} from './join-step.mjs';
import {inventorySnapshot,stillThere,entryFree} from './loot-route.mjs';
import {finishRun,pendingReward} from './run-end.mjs';
import {targetFor} from './plan.mjs';
import {Corridor} from './corridor.mjs';
import {RouteActions} from './route-actions.mjs';
import {partyPool} from './special.mjs';
import {localServices} from './services.mjs';
import {padTypes,verifiedPad,available,canonical,gate,realmGate} from './routes.mjs';

import {PartySession,listedDungeon,shortTitle,announcedChoice} from './party.mjs';
import {lootRank,Loop,dist,norm,partyChoice,cluster,oryxStage} from './policy.mjs';

// The local NameStat can arrive first as a plain name and then with a
// comma-separated suffix. Preserve a full identity pin once it is seen.
function identity(raw){
 const name=norm(raw);
 const match=/^([a-z]{1,20}),[a-z0-9]{4},[a-z0-9]{3}$/.exec(name);
 return {key:match?match[1]:name,tag:match?name:null};
}
const scopeKey=s=>[s.generation,norm(s.map),s.name,s.phase].join('|');

export class Driver {
  announcements(){return this.services.announcements()}
  sleepy(now){return this.services.sleepy(now)}
  constructor(re,world,c,services=localServices) {
    this.services=services;
    this.listenFrom=Date.now();this.actions=new RouteActions(re);this.re=re; this.world=world; this.c=c; this.loop=new Loop(c);
    this.nextPoll=0; this.epoch=0; this.session=new PartySession(re,msg=>this.log(msg),c.party);
  }
  log(text) {
    if (text!==this.lastLine) this.re.log.info('[Exalt] '+text);
    this.lastLine=text;
  }
  clear() {
    if (this.owner) this.re.dodge.clearWaypoint();
    this.owner=null;this.progress=null;
  }
  cancelListing(){
    if(this.preview)this.session.info='Preview cancelled. Verify a fresh listing.';
    this.preview=null;this.ticket=null;this.epoch++;this.rows=null;
  }
  armListing(value,now){
    const t=norm(value);
    if(!this.announced || this.off || !this.c.party.enabled || !this.finding ||
       !Number.isFinite(now) || !Number.isFinite(this.lastStep) || now<this.lastStep ||
       now-this.lastStep>1500 || now<this.nextPoll || this.ticket || this.preview || this.session.leaveAt!=null ||
       this.loop.target==='*' || (listedDungeon(t)!==this.loop.target && !shortTitle(value)) ||
       (this.c.party.listingTitle!=null && norm(this.c.party.listingTitle)!==t) ||
       !/^[a-zA-Z0-9 _!()+.-]{1,64}$/.test(value))return false;
    this.ticket={title:t,issued:now};
    this.session.info='Checking a single advertised listing.';
    return true;
  }
  confirmTitle(now){
    const p=this.preview;
    if(!p || p.confirmed || this.off || !this.announced || !this.finding ||
       !Number.isFinite(now) || now<this.lastStep || now-this.lastStep>1500 ||
       now-p.at>=5000 || this.epoch!==p.epoch || this.loop.target!==p.target)return false;
    // Button clicks are local only. Check again in the next game observation.
    p.confirmed=true;return true;
  }
  confirmDeparture(now){
    if(this.off || this.session.leaveAt==null || !Number.isFinite(now) ||
       now-this.session.leaveAt<30000 || !this.emptyAt || now<this.emptyAt || now-this.emptyAt>1500 ||
       !['party','combined'].includes(this.loop.source) || this.loop.state!=='WAIT_GROUP')return false;
    this.session.leaveAt=null;this.loop.nextJoin=now;
    this.session.info='Departure manually confirmed. Waiting for next search.';
    return true;
  }
  select(mode,target) {
    if (this.off || !this.loop.setSource(mode==='pipeline'?'combined':['announced','sleepy'].includes(mode)?'party':mode,target)) return false;
    this.pipeline=this.loop.pipeline=mode==='pipeline';this.listenFrom=Date.now();
    this.sourceCheck=0;this.nextPoll=0;this.settled=true;this.feedKey=null;
    this.sleepyOnly=mode==='sleepy';this.announced=mode==='announced';
    this.cancelListing();this.finding=false;
    this.session.invalidateCall();this.session.ready=false;this.session.watch=null;
    this.session.pending=null;this.session.owned=null;
    this.clear();
    return true;
  }
  stop() {this.off=true;this.actions.stop(); this.cancelListing(); this.session.stop();this.clear();}
  finder(s) {
    const r=this.re;
    if(s.phase!=='loaded' || this.session.leaveAt!=null || !norm(s.name)) return;
    let feed;
    if(this.pipeline){
      if(!s.stableEmpty||norm(s.map)!=='nexus')return;
      feed=this.sleepy(s.now)||[];
    }
    if(this.sleepyOnly){
      if(!s.stableEmpty)return;
      if(s.now<(this.feedNext||0)&&!this.rows)return;
      this.feedNext=s.now+1500;feed=this.sleepy(s.now);
      if(!feed?.some(x=>x.status==='started'&&x.dungeon)){
        this.rows=null;
        this.session.info=feed?'Sleepybot · no fresh start':'Sleepybot · waiting for channel reader';
        if(this.sleepyNote!==this.session.info){this.sleepyNote=this.session.info;this.log(this.session.info)}
        return;
      }
    }
    if(this.announced && this.preview){
      const p=this.preview;
      if(s.now<p.at || s.now-p.at>=5000 || p.epoch!==this.epoch || p.target!==this.loop.target){
        this.cancelListing();return;
      }
      if(!p.confirmed)return;
      this.preview=null;
      const members=r.party.getPartyMembers();
      const power=r.self.getPowerLevel();
      if(!this.loop.accepts(p.target) || !this.c.party.enabled || !Array.isArray(members) || members.length ||
         !Number.isFinite(power) || power<p.row.powerLevelMin ||
         this.session.history.get(p.row.partyId)>s.now){
        this.session.info='Request cancelled. Party or eligibility changed.';return;
      }
      this.loop.nextJoin=s.now+120000;
      return this.session.request(p.row,s.now,p.target);
    }
    if(this.announced){
      if(!this.ticket)return;
      if(s.now-this.ticket.issued>5000 || s.now<this.ticket.issued){
        this.cancelListing();this.session.info='Lookup expired. Verify the current listing before trying again.';return;
      }
    }
    const cfg=this.announced?{...this.c.party,listingTitle:this.ticket.title}:this.c.party;
    if (this.rows) {
      const {list,at,count}=this.rows; this.rows=null;this.settled=true;
      if(this.announced)this.ticket=null;
      if (s.now-at>=0 && s.now-at<5000 && s.members.length===0) {
        const statsMaxed=cfg.statsMaxed??count??0;
        const power=r.self.getPowerLevel();
        // Check title collisions before excluding previously requested parties.
        const announcedTitles=new Set((feed||[]).map(e=>norm(e.title)));
        const candidates=cfg.listingTitle==null?list.filter(p=>p && !(this.session.history.get(p.partyId)>s.now) && (!this.pipeline||!announcedTitles.has(norm(p.name)))):list;
        const previewOnly=this.announced && shortTitle(cfg.listingTitle);
        const preferred=(this.sleepyOnly||this.loop.source==='combined') && cfg.listingTitle==null ?
          announcedChoice(feed??this.announcements(),list,{party:{...cfg,statsMaxed}},
            new Set([...this.loop.allowed].filter(n=>this.loop.accepts(n))),power,s.now,this.session.history) : null;
        const pick=this.sleepyOnly?preferred?.row:preferred?.row ?? partyChoice(candidates,
          {party:{...cfg,statsMaxed}},
          new Set([...this.loop.allowed].filter(n=>this.loop.accepts(n))),power,previewOnly);
        const publicRows=list.filter(p=>p?.privacy===1 && p.activity===0);
        this.session.summary=publicRows.slice(0,20).map(row=>String(row.name||'unnamed')
          .replace(/[^a-zA-Z0-9 +_/.!()-]/g,' ').slice(0,38)+' ('+row.partySizeCurrent+'/'+row.partySizeMax+', '+row.statsMin+'/8, PL '+row.powerLevelMin+')').join(' | ');
        this.session.info=list.length+' listings · '+publicRows.length+' public dungeon · '+
          publicRows.filter(p=>listedDungeon(p.name)).length+' recognized · '+(count==null && cfg.statsMaxed==null?'unknown':statsMaxed)+'/8 · power '+power;
        this.log(this.session.info);
        if(this.sleepyOnly){
          const exact=publicRows.filter(p=>feed.some(x=>x.status==='started'&&norm(p.name)===norm(x.title))).length;
          this.session.info='Sleepybot · '+exact+' exact public rows / '+list.length+' listings · '+(preferred?.dungeon||'no eligible match');
          this.log(this.session.info);
          if(norm(s.map)!=='nexus'||!s.stableEmpty||['the nest','plagued nest'].includes(preferred?.dungeon))return;
        }
        if (pick && !(this.session.history.get(pick.partyId)>s.now)) {
          const members=r.party.getPartyMembers();
          if(!Array.isArray(members) || members.length!==0)return;
          if(previewOnly){
            this.preview={at,row:{...pick},target:this.loop.target,epoch:this.epoch,confirmed:false};
            this.session.info='Public '+pick.name+' · server index '+pick.serverIndex+' · '+pick.partySizeCurrent+
              '/'+pick.partySizeMax+' · ID '+pick.partyId+'. Verify '+this.loop.target+' and host in game before confirming.';
            return;
          }
          const current=this.world.getConnectionStatus();
          if(this.pipeline && (current?.phase!=='loaded'||current.generation!==s.generation||
             norm(r.world.getName())!=='nexus'||this.session.call||this.session.leaveAt!=null||
             identity(r.self.getName()).key!==s.name||r.self.isDead()||r.self.getHP()<r.self.getMaxHP()*this.c.minHealth||
             entryFree(r.inventory.emptySlotCount(),inventorySnapshot(r.inventory,0))<1))return;
          this.loop.nextJoin=s.now+120000;
          if(preferred)this.log('Exact announced public title matched · '+preferred.dungeon);
          return this.session.request(pick,s.now,preferred?.dungeon);
        }
        if(this.announced)this.session.info='No unique, eligible, fresh listing. Check the announced run.';
      }
      if(this.announced)return;
    }
    if (s.now<this.nextPoll) return;
    this.polledAt=s.now;this.settled=false;
    this.nextPoll=s.now+45000;
    const token=++this.epoch;
    Promise.resolve(r.party.getPartyList()).then(list=>{
      if (token!==this.epoch || this.off || !Array.isArray(list)) return;
      if (cfg.statsMaxed!=null) this.rows={list,at:s.now};
      else {
        const at=s.now;
        return this.services.readStats(r.self.getClass()).then(count=>{
          if (token===this.epoch && !this.off) this.rows={list,at,count};
        });
      }
    }).catch(()=>{if(token===this.epoch){this.session.info='Party Finder unavailable'; this.log(this.session.info);}});
  }
  itemCount(type){
    const slots=this.re.inventory.getAll?.();
    if(!Array.isArray(slots)||slots.length<12||slots.slice(0,12).some(n=>!Number.isInteger(n)))return null;
    return slots.slice(4,12).filter(n=>n===type).length;
  }
  requestRun(now,manual=false){
    if(this.off || this.loop.stopped || (!manual&&this.heldVisit===this.scope) || this.loop.state!=='OBSERVE' || !this.loop.canStart(this.loop.map) ||
       !Number.isFinite(now) || !Number.isFinite(this.lastStep) || now<this.lastStep || now-this.lastStep>1000)return false;
    if(manual)this.heldVisit=null;
    this.requested={scope:this.scope,at:now};return true;
  }
  step(now) {
    if (this.off) return;
    const r=this.re, status=this.world.getConnectionStatus();
    const request=this.requested;this.requested=null;
    const s={...status,now,map:'',portals:[],bags:[],players:[]};
    if (status && ['loaded','entry-refused'].includes(status.phase)) {
      s.map=this.c.cycle?canonical(r.world.getName()):r.world.getName();
      if(typeof r.self.getClass==='function'){
        const cls=norm(String(r.self.getClass()??''));
        s.skipNest=!cls || cls==='wizard' || cls==='782' || cls==='0x30e' || cls==='unknown';
        if(this.skipNest!==s.skipNest){
          this.skipNest=s.skipNest;
          this.log(s.skipNest?'The Nest excluded · Wizard or unknown class':'Class eligible for The Nest');
        }
      }
      Object.assign(s,{pos:r.self.getPosition(),level:r.self.getLevel(),name:r.self.getName(),
        hp:r.self.getHP(),max:r.self.getMaxHP(),dead:r.self.isDead(),free:r.inventory.emptySlotCount()});
      if(this.pipeline && typeof r.self.getClass!=='function')s.skipNest=true;
      s.lootSnapshot=inventorySnapshot(r.inventory,s.free);
      if(['nexus','realm','realm of the mad god'].includes(norm(s.map))){
        s.free=entryFree(s.free,s.lootSnapshot);
        this.entrySpace=s.free;
      }else if(this.loop.canStart(norm(s.map)))s.free=s.lootSnapshot.free;
      const who=identity(s.name);
      if(who.key && ((this.character && who.key!==this.character) ||
         (this.tag && who.tag && who.tag!==this.tag))){
        this.stopReason='player identity changed';this.loop.stopped=true;
      }
      if(who.key&&!this.loop.stopped){
        this.character=who.key;if(who.tag)this.tag=who.tag;
        s.name=who.key;
      }
      s.adopt=!!request && request.scope===scopeKey(s) && now>=request.at && now-request.at<=1000;
      if(status.phase==='loaded' && norm(s.map)!=='nexus' && this.loop.allowed.has(norm(s.map)) &&
         !this.loop.stopped && (!this.measured || now-this.measured>=5000)){
        this.measured=now;
        const rows=r.players.getAll();
        const fresh=rows.filter(p=>p.hp>0 && norm(p.name)!==norm(s.name) && Number.isFinite(p.lastUpdate) &&
          now>=p.lastUpdate && now-p.lastUpdate<3000 && Number.isFinite(dist(s.pos,p.position)));
        const far=fresh.filter(p=>dist(s.pos,p.position)>24);
        const center=cluster({...s,players:fresh},3000);
        const size=center?fresh.filter(p=>dist(center.position,p.position)<=4).length:0;
        this.log('Group sample · '+rows.length+' rows · '+fresh.length+' fresh peers · '+far.length+
          ' beyond 24 · densest '+size+(center?' at '+dist(s.pos,center.position).toFixed(1)+' tiles':''));
      }
      if(['combined','party'].includes(this.loop.source) || (this.c.party.enabled && norm(s.map)==='nexus')){
        s.members=r.party.getPartyMembers();
        if(['combined','party'].includes(this.loop.source)){
          const t=this.session;
          s.callPending=!!t.call && now>=t.call.at && now-t.call.at<=15000 && t.generation===s.generation;
          s.joinPending=!!t.pending && now-t.pending.at<=20000 && !s.members?.length;
          s.leavePending=t.leaveAt!=null;
          s.callConflictUntil=t.ambiguousUntil;
          if(this.pipeline && norm(s.map)==='nexus' && now>=(this.sourceCheck||0)){
            this.sourceCheck=now+2000;
            const input=this.sleepy(now);this.feed=input||[];
            const oldSource=this.sourceReport;this.sourceReport=input?'Sleepybot · '+input.length+' fresh records':'Discord stale · using Finder';
            if(oldSource!==this.sourceReport)this.log(this.sourceReport);
            const key=this.feed.filter(x=>x.status==='started').map(x=>[x.at,x.title].join('/')).sort().join('|');
            if(key&&key!==this.feedKey && this.settled && now-this.polledAt>=10000)this.nextPoll=now;
            this.feedKey=key;
          }
          s.searchDue=!s.leavePending && !s.joinPending && (now>=this.nextPoll ||
            (this.finding && now>=this.polledAt && now-this.polledAt<2000 && !this.settled));
        }
      }
      if(norm(s.map)==='nexus'){
        if(this.loop.source!=='party')s.portals=r.world.objects.getOpenPortals();
      } else if (s.adopt || this.loop.active || this.loop.pending?.map===norm(s.map) ||
                 this.loop.watch || this.loop.verifying) {
        if(this.c.collectWhite&&!r.loot?.getBags)s.blockedLoot=null;
        if (this.c.collectWhite && r.loot?.getBags) {
          s.bags=r.loot.getBags();
          if(s.bags.length && now>=(this.readLootAt??0)){
            this.readLootAt=now+2000;
            this.blockedLoot=this.services.blacklist();
          }
          s.blockedLoot=this.blockedLoot;
          if(this.blockedLoot===null)s.bags=[];
        }
        if (this.pipeline || norm(s.map)==='spectral penitentiary')s.portals=r.world.objects.getOpenPortals();
        if(this.c.cycle){s.enemies=r.enemies.getAll();this.sample={scope:scopeKey(s),at:now,seen:s.enemies.some(e=>e.isBoss&&e.hp>0)}}
        else if (this.c.followGroup && (!this.sample || this.sample.scope!==scopeKey(s) || now-this.sample.at>=1000)) {
          this.sample={scope:scopeKey(s),at:now,seen:r.enemies.getAll().some(e=>e.isBoss && e.hp>0)};
        }
        s.bossVisible=this.sample?.seen;
        if (this.c.followGroup || this.loop.source==='party') {s.players=r.players.getAll(); s.members??=r.party.getPartyMembers();}
      }
    }
    if(this.sleepyOnly && s.phase==='loaded' && norm(s.map)!=='nexus' && now>=(this.routeAt||0)){
      this.routeAt=now+1000;
      const portals=r.world.objects.getPortals?.()??r.world.objects.getOpenPortals();
      const stage=oryxStage(s.map,portals,now);
      const detail=stage?[stage.state,stage.next].filter(Boolean).join(' / '):'';
      if(this.oryx!==detail){this.oryx=detail;if(detail)this.log('O3 · '+detail)}
      const report=norm(s.map)+' · '+portals.slice(0,24).map(p=>[p.objectType,String(p.destination||p.name||'?').slice(0,50),p.isOpen,p.availability].join('/')).sort().join(', ');
      if(this.routeNote!==report){this.routeNote=report;this.log('Route observation · '+report)}
    }
    this.lastStep=now;
    this.emptyAt=s.phase==='loaded' && norm(s.map)==='nexus' && s.members?.length===0 ? now : null;
    const scope=scopeKey(s);
    if (scope!==this.scope) {
      this.cancelListing(); this.clear(); this.corridor=null; this.scope=scope;
    }
    // Do not treat an empty cache on map load as an immediate invitation to join.
    if(s.phase!=='loaded' || !norm(s.map) || !norm(s.name) || s.members?.length!==0 ||
       this.emptyScope!==scope || now-this.emptyLast>1500)this.emptySince=undefined;
    if(s.phase==='loaded' && s.members?.length===0 && norm(s.name)){
      this.emptySince??=now;this.emptyScope=scope;this.emptyLast=now;
      s.stableEmpty=now-this.emptySince>=3000;
    }
    this.actions.listen=null;
    if(this.pipeline&&s.phase==='loaded'&&this.loop.active&&this.loop.gen===s.generation&&this.loop.map===norm(s.map)){
      const v=this.loop.visit;
      const observation=this.loop.padRequest||v?.sent;
      if(observation&&!observation.reported){
        const changed=observation.to?dist(s.pos,observation.to)<=5:
          dist(s.pos,observation.from)>(this.loop.padRequest?3:8);
        if(changed||now-observation.at>=3500){
          observation.reported=true;
          this.log((observation.to?'Minimap':'Pad')+(changed?' · position change observed':' · movement unconfirmed'));
        }
      }
    }
    if(this.pipeline&&s.phase==='loaded'&&s.map&&!(this.loop.visit?.done&&this.loop.visit.gen===s.generation&&this.loop.visit.map===norm(s.map))&&(this.loop.active||this.loop.pending||s.adopt||this.loop.verifying||this.loop.watch))
      this.actions.snapshot(s,this.c);
    if(!this.actions.listen)this.actions.question=null;
    let view;
    s.routeView=()=>view??={tiles:r.world.tiles?.getNearby?.(24),objects:r.world.objects.getAll?.()};
    const transfer=this.loop.routeTransfer;
    if(this.c.cycle && s.phase==='loaded'){
      s.routeProfile=targetFor(s.map,s.portals,now);
      if(s.map==='lost halls' && this.loop.target==='*' && !this.loop.routeTransfer && this.loop.active &&
         !this.loop.verifying && !this.loop.committedBranch)this.loop.route=s.routeProfile;

    }
      s.bellConfirmed=this.bellScope===scope && now-this.bellAt>=0 && now-this.bellAt<=1000;
      this.bellScope=null;
    let a=this.loop.tick(s);
    if(this.loop.lootReport){this.log(this.loop.lootReport);this.loop.lootReport=null;}
    if(this.c.cycle)a=finishRun(this,s,a);
    if(this.loop.joinBlock) this.heldVisit=scope;
    if(transfer&&s.phase==='loaded'&&transfer.generation!==s.generation&&canonical(s.map)===transfer.map)
      this.log('Destination observed · '+transfer.map+' · entry source unverified');
    this.nearGate=a.kind==='move'&&a.reason.startsWith('gate to ')&&dist(s.pos,a.goal)<3;
    if(a.task!=='bell')this.actions.release();
    if(this.pipeline){
      if(this.lootCheck){
        const check=this.lootCheck;
        if(scope!==check.scope||now-check.at>5000){
          this.lootStatus='Pickup unconfirmed';this.lootCheck=null;
        }else if(this.itemCount(check.type)>check.count){
          this.lootStatus='Inventory increased · '+check.type;
          this.log(this.lootStatus);this.lootCheck=null;
        }
      }
      if(a.observeItem && !this.lootCheck){
        const count=this.itemCount(a.observeItem);
        if(count!=null){
          this.lootCheck={at:now,scope,count,type:a.observeItem};
          this.lootStatus='Checking inventory · '+a.observeItem;
        }
      }
    }
    if(this.pipeline&&canonical(s.map)==='spectral penitentiary'&&s.phase==='loaded'&&now>=(this.padLogAt??0)){
      this.padLogAt=now+3000;
      const pads=s.portals.filter(p=>padTypes.get('spectral penitentiary').includes(p.objectType));
      const near=pads.map(p=>dist(p.position,s.pos)).filter(Number.isFinite);
      this.log('Spec Pen · forward pads '+pads.length+' · nearest '+(near.length?Math.min(...near).toFixed(1):'none')+
        ' · boss '+String(s.bossVisible)+' · '+a.reason);
    }
    if(s.followSample&&now>=(this.followLogAt??0)){
      this.followLogAt=now+3000;
      const {members,located,party,raid}=s.followSample;
      this.log('Follow · roster '+members+' · matched position rows '+located+' · primary '+(party?'yes':'no')+
        ' · backup group '+raid+' · '+a.reason);
    }
    this.reason=a.state==='PREPARE'&&s.free<1?'No verified inventory or backpack space':a.reason;
    if(this.pipeline&&a.kind==='move'){
      // No straight line extrapolation through unknown terrain.
      const scene=s.routeView();
      const here=s.pos, goal=a.goal;
      this.corridor??=new Corridor();
      const explore=a.reason==='raid group'||a.reason==='route group'||a.reason==='Moonlight shortcut'||a.state==='APPROACH';
      a.goal=this.corridor.step(scope,now,here,goal,scene.tiles,scene.objects,explore);
      // Only divert when the observed component is completely enclosed.
      // Restrict a second choice to the current party when a roster exists.
      if(!a.goal&&a.reason==='route group'&&this.corridor.reached&&
         this.corridor.note.startsWith('no reachable route')&&
         (!this.loop.hadParty||s.members?.some(m=>norm(m.playerName)&&norm(m.playerName)!==norm(s.name)))){
        const reachable=this.corridor.reached;
        const peers=partyPool(s).filter(p=>Number.isFinite(dist(p.position,here))&&
          reachable.has(Math.floor(p.position.x)+65536*Math.floor(p.position.y)));
        const local=cluster({...s,players:peers},3000);
        if(local&&dist(here,local.position)>2.5){
          a.goal=this.corridor.step(scope,now,here,local.position,scene.tiles,scene.objects,false);
          if(a.goal)this.corridor.note='reachable subgroup · '+this.corridor.note;
        }
      }
      if(now>=(this.nextRouteReport??0)){
        this.nextRouteReport=now+2000;
        this.log('Route · '+a.reason+' · '+this.corridor.note+' · target '+dist(here,goal).toFixed(1));
      }
      if(!a.goal){this.clear();this.reason='No known route · '+this.corridor.note+' · '+a.reason}
    }
    if(s.adopt)this.log('Run check '+s.hp+'/'+s.max+' HP '+s.players.length+' visible '+s.members?.length+' roster');if(s.adopt)this.log(this.loop.active?'Current dungeon accepted':'Current dungeon declined · check session, health and nearby group');
    if(s.map && norm(s.map)==='nexus' && this.loop.source==='combined' && s.phase==='loaded'){
      const eligible=s.portals.filter(p=>this.loop.accepts(norm(p.destination)));
      const note=s.portals.length+' open · '+eligible.length+' listed · '+(eligible.slice(0,3).map(p=>
        norm(p.destination)+' '+Number(dist(s.pos,p.position)).toFixed(1)+' tiles '+p.availability).join(', ')||'waiting');
      if(this.portalNote!==note && (!this.reportAt || now-this.reportAt>=3000 || !this.portalNote)){
        this.portalNote=note;this.reportAt=now;this.log('Nexus portals · '+note);
      }
    }
    this.session.update(s,this.loop,a);
    if(joinStep(this,s,a)){this.clear();this.reason='Confirming caller transfer';return;}
    if(this.sleepyOnly && s.phase==='loaded' && now>=(this.sourceCheck||0)){
      this.sourceCheck=now+3000;
      const input=this.sleepy(now);
      const state=input===undefined?'reader unavailable / stale':input.length?
        input.map(x=>x.status+' '+(x.dungeon||'unknown')).join(', '):'no new runs';
      if(state!==this.sourceReport){this.sourceReport=state;this.log('Sleepybot feed · '+state)}
    }
    if(this.sleepyOnly&&s.phase==='loaded'){
      const summary=(Array.isArray(s.members)?s.members.length:'?')+' members · '+
        (this.session.ready?'listening':'inactive')+' · '+(this.loop.stopped?'stopped':a.state);
      if(this.rosterSummary!==summary){this.rosterSummary=summary;this.log('Roster · '+summary)}
    }
    // Existing group: compare one fresh announcement without requesting entry.
    if(this.sleepyOnly && !this.loop.stopped && a.state==='OBSERVE' && s.phase==='loaded' &&
        s.members?.length && now>=Math.max(this.nextPoll,this.auditAt||0)){
      this.auditAt=now+3000;
      const records=this.sleepy(now)||[];
      const fresh=records.filter(x=>x.status==='started' && x.dungeon && this.loop.accepts(x.dungeon) &&
        !records.some(y=>norm(x.title)===norm(y.title)&&y.at>=x.at&&y.status==='stopped'));
      const key=fresh.map(x=>[x.title,x.at].join('@')).sort().join('|');
      if(key && key!==this.auditKey){
        this.auditKey=key;this.nextPoll=now+45000;
        const epoch=this.epoch;
        Promise.resolve().then(()=>r.party.getPartyList()).then(list=>{
          if(this.off || epoch!==this.epoch || this.loop.stopped || !Array.isArray(list))return;
          for(const x of fresh){
            const exact=list.filter(p=>p?.privacy===1 && p.activity===0 && norm(p.name)===norm(x.title));
            this.log('Finder observation only · '+x.dungeon+' · '+exact.length+' exact public / '+list.length+
              ' total'+(exact.length===1?' · size '+exact[0].partySizeCurrent+'/'+exact[0].partySizeMax:''));
          }
        }).catch(()=>{if(!this.off)this.log('Finder observation unavailable')});
      }
    }
    if(this.sleepyOnly&&!this.loop.watch?.viaDungeonCall)this.loop.watch=null;
    if (a.state!==this.previous) {
      this.log(a.state+' / '+a.objective+' / '+a.reason);
      this.previous=a.state;
    }
    if (a.state==='STOP' && this.previousStop==null) {
      this.previousStop=s.phase;
      this.log('Queue halted · '+(s.dead?'death':s.phase==='terminal'?'terminal connection':a.reason==='clock error'?'clock error':this.stopReason || 'identity or session guard')+' · restart script only in a confirmed session');
    }
    if (a.kind!=='finder' && this.finding)this.cancelListing();
    this.finding=a.kind==='finder';
    if (a.kind!=='move') this.clear();
    switch(a.kind) {
      case 'local': {
        const ok=this.actions.act(s,a,this);
        if(!ok&&['answer','bell'].includes(a.task)){
          this.actions.release();this.loop.visit.done=true;
        }
        this.reason=a.reason+(ok?' · requested':' · unavailable');
        return this.log(this.reason);
      }
      case 'finder': return this.finder(s);
      case 'move':
        if(this.pipeline&&!a.goal)return;
        if(a.reward&&!stillThere(r.loot.getBags(),a.reward)){
          this.clear();return this.log('Reward waypoint cancelled · bag or slot changed');
        }
        if(!this.progress || dist(this.progress.goal,a.goal)>1 || now-this.progress.at>3500){
          this.progress={at:now,pos:{x:s.pos.x,y:s.pos.y},goal:{x:a.goal.x,y:a.goal.y},reported:false};
        }else if(!this.progress.reported && now-this.progress.at>=1500){
          this.progress.reported=true;this.progress.stalled=dist(s.pos,this.progress.pos)<.05;
          this.log((dist(s.pos,this.progress.pos)<.05?'No movement':'Position change')+' · moved '+dist(s.pos,this.progress.pos).toFixed(2)+' · remaining '+dist(s.pos,a.goal).toFixed(2)+' tiles');
        }
        const repeat=this.owner&&dist(this.owner.goal,a.goal)<.25;
        if(repeat&&now-this.owner.at<400)return;
        // SDK suppresses identical requests. Renew only an owned point.
        if(this.pipeline&&repeat)r.dodge.clearWaypoint();
        if (r.dodge.navigateToPosition(a.goal)) {
          this.owner={at:now,goal:{x:a.goal.x,y:a.goal.y}};
          if(!repeat && now>=(this.navLogAt||0)){this.navLogAt=now+1200;this.log('Waypoint requested · '+a.reason);}
          return;
        }
        this.clear(); this.reason='Navigation unavailable';return this.log(this.reason);
      case 'enter': {
        if(this.pipeline){
          const list=r.world.objects.getOpenPortals();
          const p=a.portal;
          const found=list.filter(x=>x.objectId===p.objectId);
          const live=found[0];
          const valid=found.length===1&&available(live,now)&&p.objectType===live.objectType&&
            dist(p.position,live.position)<=.05 && !r.self.isDead() && r.self.getHP()>=r.self.getMaxHP()*this.c.minHealth &&
            p.isRealm===live.isRealm&&canonical(live.destination)===canonical(p.destination)&&
            dist(r.self.getPosition(),live.position)<=(a.padLeader&&canonical(s.map)==='spectral penitentiary' ? .65 : a.state==='GATE'&&!a.padLeader ? .95 : 1.1) &&
            (a.padLeader?JSON.stringify(s.members)===JSON.stringify(r.party.getPartyMembers())&&
                verifiedPad({...s,portals:list,players:partyPool({...s,players:r.players.getAll()})},a.padLeader)===live:
             a.state==='GATE'?gate(list,a.reason,now)===live:
             (!s.members?.length && r.party.getPartyMembers()?.length===0 && !this.session.call &&
              (!p.isRealm || (this.c.allowRealm&&realmGate(list,now)===live))));
          const statusNow=this.world.getConnectionStatus();
          const changedLoot=a.state==='GATE'&&!a.padLeader&&this.c.collectWhite && this.c.routeLoot &&
             s.lootSnapshot?.slots && pendingReward(s,r.loot?.getBags?.()??null);
          if(changedLoot){this.loop.routeTransfer=null;return this.log('Entry held · '+changedLoot)}
          if(!valid || (a.state==='GATE'&&r.enemies.getAll().some(e=>e.isBoss&&e.hp>0)) || statusNow?.phase!=='loaded' || statusNow.generation!==s.generation ||
              (this.c.cycle?canonical(r.world.getName()):norm(r.world.getName()))!==norm(s.map) || !live.enter()){
            this.loop.pending=null;this.loop.routeTransfer=null;
            if(this.c.cycle&&a.state==='GATE')this.heldVisit=this.scope;
            if(a.state==='GATE')this.loop.active=false;
            return this.log('Entry cancelled or declined · '+a.reason)
          }
          if(a.padLeader)return this.log('Requested group pad once · waiting for displacement');
          return this.log('Requested portal · '+a.reason+' · waiting for loaded map')
        }
        const ok=a.portal.enter();
        if (!ok) this.loop.pending=null;
        return this.log((ok?'entry requested ':'entry declined locally ')+a.portal.destination);
      }
      case 'return':
        if(a.finished){
          this.clear();
          const current=this.world.getConnectionStatus();
          if(current?.phase!=='loaded'||current.generation!==s.generation||canonical(r.world.getName())!==s.map||
             r.self.isDead()||!this.loop.active||!(r.self.getHP()>=this.c.minHealth*r.self.getMaxHP())||
             pendingReward(s,r.loot?.getBags?.()??null)||r.enemies.getAll().some(e=>e.isBoss&&e.hp>0)){
            this.loop.leaving=false;return this.log('Return cancelled · conditions changed');
          }
          this.returnAt=now;this.returnScope=scope;
          this.log('Terminal evidence matched · requesting Nexus once');
          r.walking.nexus();return;
        }
        if(this.c.cycle){this.clear();this.loop.active=false;this.heldVisit=this.scope;return this.log('Visit released · '+a.reason)} if(this.c.followOnly){this.stop();return this.log('Released '+a.reason)} r.walking.nexus(); return this.log('Nexus requested for '+a.reason);
      default: return;
    }
  }
}
