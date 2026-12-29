import assert from 'node:assert/strict';
import test from 'node:test';
import {completionProfiles,completionStep} from '../queue/completion.mjs';
const p=(x=40,y=40)=>({x,y});
const living=(type=0x5c81,id=310)=>({objectType:type,objectId:id,hp:100,isBoss:true,position:p(42)});
const gate=(extra={})=>({objectId:590,objectType:0x704,destination:'Realm',isRealm:true,
  isOpen:true,availability:'available',position:p(43),...extra});
const f=(key='spectral penitentiary',bossType=completionProfiles[key][0])=>{
  const boss=living(bossType), exit=gate(),marker={position:p(),objectId:591,objectType:bossType===0x500d?0xc0bb:0x50b2};
  const s={phase:'loaded',map:key,generation:71,active:true,target:key,now:0,pos:p(),
    portals:[],objects:[boss],enemies:[boss],rewardBusy:false,isDead:()=>false};
  let state,last;
  const tick=(extras={},step=500)=>{
    const saved=JSON.stringify(state,(_k,v)=>v instanceof Set?[...v]:v);
    Object.assign(s,extras); s.now+=step;
    last=completionStep(state,s);
    assert.equal(JSON.stringify(state,(_k,v)=>v instanceof Set?[...v]:v),saved);
    state=last.state;return last;
  };
  const ready=(ms=24000)=>{
    for(let i=0;i<ms/500;i++)if(tick().ready)return true;return false;
  };
  const arm=()=>{tick();tick()};
  const kill=(extras={})=>tick({isDead:id=>id===boss.objectId,enemies:[],portals:[exit],
    objects:[exit,...(key==='moonlight village'?[marker]:[])],...extras});
  return {s,tick,ready,arm,kill,boss,exit,marker};
};
test('fifteen terminal profiles',()=>assert.equal(Object.keys(completionProfiles).length,15));
for(const [name,types] of Object.entries(completionProfiles))for(const type of types){
  test(name+' '+type+' requires living sighting, kill, exit and quiet grace',()=>{
    const r=f(name,type);r.arm();
    assert.equal(r.kill().phase,'reward');
    assert(!r.ready(7000));
    assert(r.ready());
  });
  test(name+' '+type+' disappearance and a bag never finish',()=>{
    const r=f(name,type);r.arm();
    r.kill({isDead:()=>false,bags:[{rarity:'white'}]});assert(!r.ready());
  });
}
for(const [name,extra] of Object.entries({
  'non-owner':{active:false},'missing death method':{isDead:undefined},
  'wrong kill identity':{isDead:id=>id===999},'non-boolean kill':{isDead:()=>1},
  'throwing SDK':{isDead:()=>{throw Error('unbound')}},
  'lost generation':{generation:72},'map transfer':{map:'The Void',target:'The Void'},
  'entry refused':{phase:'entry-refused'},'disconnected':{phase:'disconnected'},
  'transfer pending':{transferPending:true},'busy':{busy:true},'dead':{dead:true},
  'unknown target':{target:'*'},'unknown map':{target:'other',map:'other'},
  'missing object view':{objects:undefined},'missing enemy view':{enemies:null},
  'missing portals':{portals:undefined},'missing player position':{pos:{}},
  'remote player':{pos:p(80)},'reward state unknown':{rewardBusy:undefined},
  'still looting':{rewardBusy:true},'other boss still alive':{enemies:[living(0x9999,314)]},
  'terminal reused':{enemies:[living(0x5c81,312)]},
  'terminal type visible only in generic view':{objects:[living(0x5c81,777)]},
  'kill alone':{portals:[]},'distant exit':{portals:[gate({position:p(90)})]},
  'multiple fresh exits':{portals:[gate(),gate({objectId:592})]},
  'portal closed':{portals:[gate({isOpen:false})]},
  'rejected portal':{portals:[gate({retryAt:4e6})]},
  'locked portal':{portals:[gate({availability:'full'})]},
  'unknown identity':{portals:[gate({objectId:-1})]},
  'mismatched portal':{portals:[gate({destination:'The Void'})]},
  'Spec Pen cell pad':{portals:[gate({objectType:0x5d62})]}
})){
 test(name,()=>{const r=f();r.arm();r.kill(extra);assert(!r.ready())});
}
test('kill event before last HP clears can still be corroborated',()=>{
 const r=f();r.arm();r.kill({objects:[r.boss,r.exit]});assert(r.ready());
});
test('a later positive HP update revokes a kill',()=>{
 const r=f();r.arm();r.kill();r.tick({objects:[r.boss],isDead:()=>false});
 r.kill();assert(!r.ready());
});
test('sighting requires distinct frames',()=>{
 const r=f();r.tick();r.kill();assert(!r.ready());
});
test('a preexisting exit is ignored even when it starts locked',()=>{
 const r=f();r.tick({objects:[gate({isOpen:false})]});r.arm();r.kill();assert(!r.ready());
});
test('a stale exit that disappears cannot be reused',()=>{
 const r=f();r.arm();r.kill();r.tick({portals:[]});r.kill();assert(!r.ready());
});
test('exit jump invalidates the witness',()=>{
 const r=f();r.arm();r.kill();r.tick({portals:[gate({position:p(42)})]});assert(!r.ready());
});
test('quiet grace starts over after a late bag',()=>{
 const r=f();r.arm();r.kill();assert(!r.ready(7500));r.tick({rewardBusy:true});
 r.tick({rewardBusy:false});assert(!r.ready(3500));assert(r.tick().ready);
});
test('clock reversal or prolonged sample gap clears pending evidence',()=>{
 for(const step of [-1,1600]){
  const r=f();r.arm();r.kill();r.tick({},step);assert(!r.ready());
 }
});
test('initial Miko result alone cannot terminate while Umi appears',()=>{
 const r=f('moonlight village');r.arm();r.kill();assert(!r.ready(12000));
 r.tick({enemies:[living(0x500d,311)]});r.tick({enemies:[]});assert(!r.ready());
});
test('Moonlight requires matching newly observed final marker',()=>{
 for(const marker of [[],[living(0xc0bb,311)],[living(0x5049,314)]]){
  const r=f('moonlight village');r.arm();r.kill({objects:marker});assert(!r.ready());
 }
 const r=f('moonlight village');r.tick({objects:[r.marker]});r.arm();r.kill();assert(!r.ready());
});
test('the final portal must agree with the requested route',()=>{
 for(const [a,b] of [['fungal cavern','crystal cavern'],['lost halls','the void'],['lost halls','cultist hideout']]){
  const r=f(a);r.s.target=b;r.arm();r.kill();assert(!r.ready());
 }
});
test('Fungal-only run can end on confirmed death with a fresh Crystal portal',()=>{
 const r=f('fungal cavern');r.arm();r.kill({portals:[gate({objectType:0x273a,isRealm:false,destination:'Crystal Cavern'})]});assert(r.ready());
});
test('an unresolved Halls fork blocks a new exit',()=>{
 const r=f('lost halls');r.arm();r.kill({objects:[gate({objectType:0xb013})]});assert(!r.ready());
});
test('an existing dying boss with no living sighting never arms',()=>{
 const r=f();r.kill();assert(!r.ready());
});
test('other stage bosses and chamber, cellar, castle cannot be terminal',()=>{
 for(const name of ["Oryx's Chamber","Oryx's Castle",'Wine Cellar','Realm','Realm of the Mad God','Nexus']){
  const r=f("oryx's sanctuary");r.s.map=name;r.arm();r.kill();assert(!r.ready());
 }
 for(const [map,type] of [['spectral penitentiary',0x5d0b],['spectral penitentiary',0x5e07],['the void',0xb150],['the shatters',0x715d],['cultist hideout',0xb09f],['moonlight village',0x5049]]){
  const r=f(map,type);r.arm();r.kill();assert(!r.ready());
 }
});
test('cowardice exits with exact type, name and availability can corroborate a kill',()=>{
 const r=f();r.arm();r.kill({portals:[gate({objectType:0x703,isRealm:false,destination:'Portal of Cowardice'})]});assert(r.ready());
});
test('vanishing Halls branch does not silently choose an exit',()=>{
  const r=f('lost halls');r.tick({objects:[gate({objectType:0xb013})]});r.arm();r.kill();
  assert(!r.ready());
});
test('incomplete raw objects do not arm a terminal signal',()=>{
  const r=f();r.tick({objects:[{objectType:0x5c81,hp:123}],enemies:[]});r.kill();assert(!r.ready());
});
