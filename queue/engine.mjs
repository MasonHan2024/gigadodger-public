import {Driver} from './driver.mjs';
import {config} from './config.mjs';
import {profiles,canonical} from './routes.mjs';
import {targetFor} from './plan.mjs';

export class GigaDodgerEngine {
 constructor(host){this.host=host;}
 start(){
   const {client:r,world, panel:P}=this.host;
   const settings={...config,cycle:true,followOnly:true,collectWhite:true,party:{...config.party,joinFromUnmanaged:true},
     allowRealm:false,nestEvent:false,petless:true,usePads:true,minimap:true,autoManage:true,returnOnClear:true};
   const d=this.d=new Driver(r,world,settings,this.host.services);
   if(!d.select('pipeline','*'))throw Error('Dungeon engine unavailable');
   d.session.listen();
   const widgets=[P.label('Observing session',{id:'state'}),P.label('Waiting for listings',{id:'feed'}),
     P.label('Waiting for party',{id:'call'}),P.label('Waiting for a dungeon',{id:'finish'})];
   if(P.select)widgets.push(P.select({id:'dungeon',label:'Final destination',value:'*',
     options:[{label:'Any eligible run',value:'*'},...[...profiles.keys()].map(value=>({label:value,value}))],
     onChange:v=>{
       if(d.session.pending||d.dungeonRequest||d.session.owned||d.loop.active||d.loop.pending||d.loop.verifying||
          !['*',...profiles.keys()].includes(v)||!d.select('pipeline',v)){
         this.panel?.setValue?.('dungeon',d.loop.target);return;
       }
       d.c.allowRealm=v==="oryx's sanctuary";
     }}));
   const option=(id,label,obj,key)=>{if(P.toggle)widgets.push(P.toggle({id,label,value:obj[key],onChange:on=>{
      obj[key]=on===true;
      if(key==='joinDungeon')d.listenFrom=Date.now();
      if(key==='enabled')d.cancelListing();
      if(key==='petless'&&!on)d.actions.release();
   }}))};
   option('manage','Follow groups on dungeon entry',settings,'autoManage');
   option('autoParty','Find public parties',settings.party,'enabled');
   option('callerJoin','Join verified party caller',settings.party,'joinDungeon');
   option('outside','Also join from eligible unmanaged dungeons',settings.party,'joinFromUnmanaged');
   option('bare','Accept unnamed calls (destination unknown)',settings.party,'allowUnnamed');
   option('leave','Leave inactive queue-owned parties',settings.party,'leaveIdle');
   option('lootRoute','Approach selected bags · Auto Loot collects',settings,'routeLoot');
   option('pads','Use verified pads',settings,'usePads');
   option('minimap','Regroup at Cult or Ice boss',settings,'minimap');
   option('petless','Moonlight shortcut · answer challenge manually',settings,'petless');
   option('return','Return after confirmed clear and loot wait',settings,'returnOnClear');
   widgets.push(P.button({id:'adopt',label:'Follow this dungeon',onClick:()=>d.requestRun(Date.now(),true)}),
     P.button({id:'release',label:'Release this dungeon',onClick:()=>{
       if(!d.loop.active||d.loop.leaving||d.loop.routeTransfer||d.dungeonRequest)return;
       d.loop.active=false;d.loop.state="OBSERVE";d.finishState=null;d.requested=null;d.heldVisit=d.scope;d.actions.release();d.clear();
     }}),
     P.button({id:'bell',label:'I answered Moonlight · aim at bell',onClick:()=>{
       if(d.loop.active&&d.loop.visit?.mv==='confirmation'){d.bellAt=Date.now();d.bellScope=d.scope;}
     }}),
     P.button({id:'resume',label:'Departure verified · resume search',onClick:()=>d.confirmDeparture(Date.now())}));
   this.panel=r.ui.panel.define({title:'GigaDodger Engine',autoOpen:false,width:480,widgets});
   r.log.info('GigaDodger Engine · Sleepybot → Party Finder → Nexus portals');
 }
 stop(){this.d?.stop();this.panel?.close?.()}
 status(now){
   const d=this.d,s=d.session,call=s.call;
   const supported=this.host.canJoin();
   const text=d.dungeonRequest?'Join requested · waiting for destination':
     d.loop.verifying?'Checking for caller in destination':s.leaveAt!=null?'Check departure before resuming':
     now<s.ambiguousUntil?'Conflicting callers · wait for a fresh call':
     call&&now-call.at<=15000&&s.ready&&s.ids?.get(call.name.toLowerCase())===call.id?
       (supported?'Party call · ':'Join manually · ')+call.name+(call.dungeon?' · '+call.dungeon:''):
       !supported?'Join manually · caller SDK unavailable':!d.c.party.joinDungeon?'Manual caller entry':'Waiting for a verified call';
   const fields={state:[d.loop.map,d.loop.state,d.reason,d.progress?.stalled?'No movement observed':null].filter(Boolean).join(' · '),
     feed:d.sourceReport||'Discord checked on Nexus arrival',call:text,
     finish:d.finishNote||'Waiting for clear evidence'};
   for(const [k,v] of Object.entries(fields))if(this[k]!==v){this[k]=v;this.panel?.setText?.(k,v)}
 }
 tick(now){
   const d=this.d,l=d.loop;
   try{
     if(d.off||l.stopped)return 1000;
     const status=this.host.world.getConnectionStatus();
     const loaded=status?.phase==='loaded',map=loaded?canonical(this.host.client.world.getName()):'';
     const key=loaded?status.generation+'|'+map:null;
     if(key&&key!==this.key){this.key=key;this.retry=0}
     const pending=!!l.routeTransfer;
     d.step(now);
     this.status(now);
     if(l.stopped||d.off){d.stop();return 1000}
     if(pending&&!l.routeTransfer&&!l.active)d.heldVisit=d.scope;
     const goal=targetFor(map,[],now)||(map==='realm'&&l.target==="oryx's sanctuary");
     if(d.c.autoManage&&loaded&&goal&&!l.active&&!l.verifying&&!l.pending&&!l.callerMissed&&!d.dungeonRequest&&
        now>=this.retry&&d.requestRun(now))this.retry=now+2000;
     return d.nearGate?50:map==='nexus'?240:150;
   }catch(e){d.stop();throw e}
 }
}
