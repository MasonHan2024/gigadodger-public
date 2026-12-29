import {test} from 'node:test';
import assert from 'node:assert/strict';
import {profiles} from '../queue/routes.mjs';
import {lootRank} from '../queue/policy.mjs';
import {GigaDodgerEngine} from '../queue/engine.mjs';
import {host} from '../queue/host.mjs';
const pos=x=>({x:x+.5,y:.5});
const party=(name,id=11,size=10)=>({partyId:id,name,activity:0,privacy:1,serverIndex:1,powerLevelMin:0,statsMin:0,partySizeCurrent:size,partySizeMax:50});
const members=['me','caller','peer'].map((playerName,playerId)=>({playerName,playerId}));
let n=0;
function run(label,fn){test(label,async()=>{
 const real=Date.now;let now=1798500100000;Date.now=()=>now;
 const s={generation:1,phase:'loaded',map:'Nexus',m:[],listing:[],p:[],doors:[],feed:[],hp:800,name:'me',slots:4,cls:'Wizard',at:0,bags:[]};
 const ev=[],log=[],ui={};let cb;const door=(objectType,destination,x=0)=>({objectType,destination,objectId:objectType+11,position:pos(x),isRealm:false,availability:'available',isOpen:true,enter(){ev.push('enter '+objectType);return true}});
 const re={log:{info:v=>log.push(v)},self:{getClass:()=>s.cls,getName:()=>s.name,getPosition:()=>pos(s.at),isDead:()=>!s.hp,getHP:()=>s.hp,getMaxHP:()=>800,getLevel:()=>20,getPowerLevel:()=>99},
  world:{getName:()=>s.map,objects:{getOpenPortals:()=>s.doors,getAll:()=>s.raw||[],isDead:id=>s.killed===id},tiles:{getNearby:()=>Array.from({length:10},(_,i)=>({position:pos(i),type:1,speedMultiplier:1,damaging:false,isBlocking:false,hasConditionEffect:false}))}},
  party:{getPartyMembers:()=>s.m,getPartyList:async()=>s.listing,join:id=>ev.push('party '+id),leave:()=>ev.push('leave')},
  chat:{onChannelMessage(k,f){assert.equal(k,'party');cb=f;return ()=>cb=null},say:()=>assert.fail('outbound chat')},
  inventory:{emptySlotCount:()=>s.slots,getAll:()=>Array(28).fill(-1),getBackpack:()=>3},enemies:{getAll:()=>s.foes||[]},players:{getAll:()=>s.p.map((name,i)=>({name,hp:500,lastUpdate:now,position:pos(5+i)}))},
  walking:{canTeleport:()=>false,nexus:()=>ev.push('nexus')},
  dodge:{navigateToPosition(p){ev.push('walk '+p.x);return true},clearWaypoint(){}},
  loot:{getBags:()=>s.bags,pickup:()=>assert.fail('duplicate pickup')},ui:{panel:{define:()=>({setText:(k,t)=>ui[k]=t,close(){}})}}};
 globalThis.sdk={re,World:{getConnectionStatus:()=>({phase:s.phase,generation:s.generation})},Panel:{label:()=>0,button:()=>0}};
 const w=new GigaDodgerEngine(host(re,globalThis.sdk.World,globalThis.sdk.Panel));w.start();w.d.c.party.statsMaxed=8;w.d.sleepy=()=>s.feed;
 const tick=async(ms=200)=>{now+=ms;w.tick(now);await Promise.resolve()};
 const enter=async(map)=>{s.map=map;s.at=0;s.generation++;s.doors=[];s.p=['caller','peer','third'];await tick();await tick();await tick()};
 const search=async()=>{for(let i=0;i<6;i++)await tick(1000)};
 const call=(sender='caller',message='j')=>cb({sender,channel:'party',timestamp:now,isLocal:false,message});
 try{await fn({s,ev,log,w,tick,search,call,door,enter,ui})}finally{w.stop();Date.now=real;assert.equal(cb,null)}
})}

import {completionProfiles} from '../queue/completion.mjs';
for (const [name,types] of Object.entries(completionProfiles)) for(const type of types)run('confirmed finish '+name+' '+type,async({s,ev,tick,door,enter,w,log})=>{
  s.cls='Knight';
  assert(w.d.select('pipeline',name));
  await enter(name);
  assert(w.d.loop.active,'no owner '+w.d.reason);
  s.foes=[{objectId:789,objectType:type,position:pos(2),hp:250,isBoss:true}];
  await tick();await tick();
  assert.equal(w.d.finishState?.boss?.type,type,w.d.finishNote+' '+w.d.loop.route);
  s.killed=789;s.foes=[];
  s.doors=[door(0x703,'Portal of Cowardice',2)];
  if(name==='moonlight village')s.raw=[{objectType:type===0x500d?0xc0bb:0x50b2,objectId:514,position:pos(2)}];
  for(let i=0;i<7;i++)await tick(1000);
  assert(!ev.includes('nexus'));
  for(let i=0;i<18;i++)await tick(1000);
  assert.equal(ev.filter(k=>k==='nexus').length,1,w.d.finishNote+' '+w.d.reason+' '+log.slice(-3));
  await enter('Nexus');assert.equal(w.d.loop.active,false);
});
for (const k of ['no death','loading','new boss','reward','no exit','inventory missing','return disabled'])run('no early return '+k,async({s,w,enter,tick,door,ev})=>{
 await enter('Ice Citadel');s.foes=[{objectId:42,objectType:0x9ce6,position:pos(1),hp:3,isBoss:true}];
 await tick();await tick();s.foes=[];
 if(k!=='no death')s.killed=42;
 if(k!=='no exit')s.doors=[door(0x703,'Portal of Cowardice',2)];
 if(k==='new boss')s.foes=[{objectId:56,objectType:14,position:pos(1),hp:1,isBoss:true}];
 if(k==='loading')s.phase='loading';
 if(k==='inventory missing')w.d.re.inventory.getAll=()=>null;
 if(k==='return disabled')w.d.c.returnOnClear=false;
 if(k==='reward')s.bags=[{objectId:623,bagType:1287,rarity:'purple',position:pos(2),items:[{objectType:34634,slotIndex:0}]}];
 for(let i=0;i<15;i++)await tick(1000);
 assert(!ev.includes('nexus'));
 if(k==='reward'){s.bags=[];for(let i=0;i<7;i++)await tick(1000);assert.equal(ev.filter(k=>k==='nexus').length,1,w.d.finishNote)}
});

import {rallyTarget,special} from '../queue/special.mjs';
import {targetFor} from '../queue/plan.mjs';
import {canonical,verifiedPad} from '../queue/routes.mjs';
test('self-only roster, new pad, ambiguous gate, return teleporter',()=>{
const p=(x,y=0)=>({x,y});
const s={now:2000,pos:p(0),name:'me',generation:1,map:'Ice Citadel',members:[{playerName:'me',playerId:1}],players:['alice','bob','candy'].map((name,i)=>({objectId:i+10,name,position:p(24+i),lastUpdate:1950,hp:60})),bosses:[{objectId:4,isBoss:true,hp:300,position:p(32,0)}]};
const untrusted=rallyTarget(s,s.players[1]);
assert.ok(!untrusted);
const portal=(type,id,dest='Teleport')=>({objectType:type,objectId:id,destination:dest,availability:'available',isOpen:true,isRealm:false,position:p(0)});
const loop={c:{usePads:true,minHealth:.95},active:true};
Object.assign(s,{phase:'loaded',map:'Plagued Nest',portals:[portal(0x74e9,55)],hp:60,max:60,free:2});
assert.equal(special(loop,s,s.players[0]).state,'HOLD');
s.now+=1500;s.portals=[portal(0x74e9,56)];
const next=special(loop,s,s.players[0]);assert.equal(next.state,'HOLD');
const branch=targetFor('Lost Halls',[portal(0xb063,2,'Cultist Hideout'),portal(0x4c03,3,'Cultist Hideout'),portal(0xb013,4,'The Void')],s.now);
assert.equal(branch,'lost halls');
assert.equal(targetFor('Realm of the Mad God',[],s.now),null);assert.equal(canonical('Realm of the Mad God'),'realm');
const group=[1,2].map((i)=>({name:'peer'+i,hp:55,position:p(0),lastUpdate:s.now}));
Object.assign(s,{map:'Spectral Penitentiary',players:group,portals:[portal(0x5d61,4)]});
assert.equal(verifiedPad(s,group[0]),null);
s.portals=[portal(0x5d62,5)];assert.equal(verifiedPad(s,group[0]).objectId,5);

});
