import {test} from 'node:test';
import assert from 'node:assert/strict';
import {Corridor} from '../queue/corridor.mjs';
import {partyPool} from '../queue/special.mjs';
import {cluster} from '../queue/policy.mjs';
import {nextStep} from '../queue/routes.mjs';
const p=(x,y=0)=>({x:x+.5,y:y+.5});
const t=(x,y=0,isBlocking=false)=>({position:p(x,y),type:1,speedMultiplier:1,isBlocking,damaging:false,hasConditionEffect:false});
const u=[t(2),t(1),t(0),t(0,1),t(0,2),t(1,2),t(2,2),t(3,2),t(4,2),t(4,1),t(4)];
const start=p(2),goal=p(4);
const step=(c,ts,floor,scope='A',partial=false)=>c.step(scope,ts,start,goal,floor,[],partial);
test('U turn across a wall starts farther away and reaches target',()=>{
 const c=new Corridor();let from=start;
 for(const expected of [p(0),p(0,2),p(3,2),p(4,2),goal]){
  from=c.step('A',0,from,goal,u,[],true);
  assert.deepEqual(from,expected)
 }
});
test('long detour invisible inside old radius',()=>{
 const rows=[];
 for(let y=0;y<=14;y++){rows.push(t(0,y),t(2,y));if(y<14)rows.push(t(1,y,true))}
 rows.push(t(1,14));
 assert.equal(nextStep(p(0),p(2),rows,[],true),null);
 assert.deepEqual(new Corridor().step('a',0,p(0),p(2),rows,[],true),p(0,3))
});
test('memory completes path across a missing distant segment only within one visit',()=>{
 const c=new Corridor();step(c,100,u);
 assert.deepEqual(step(c,200,u.slice(0,3)),p(0));
 assert.equal(step(c,201,u.slice(0,3),'B'),null);
 step(c,300,u);assert.equal(step(c,5301,u.slice(0,3)),null)
});
test('never issue a stale or missing first step',()=>{
 const c=new Corridor();step(c,0,u);assert.equal(step(c,1,[t(2),t(0)]),null)
});
test('live wall, damage, condition, missing tile type and zero speed close route',()=>{
 for(const change of [{isBlocking:true},{damaging:true},{hasConditionEffect:true},{type:0},{speedMultiplier:0}]){
  const c=new Corridor();step(c,1,u);assert.equal(step(c,2,[...u,{...t(1),...change}]),null)
 }
});
test('occupied tile reroutes and no diagonal shortcut',()=>{
 const c=new Corridor();
 assert.deepEqual(c.step('a',0,start,goal,[...u,t(3)],[{blocksMovement:true,position:p(3)}]),p(0));
 assert.equal(c.step('b',0,p(0),p(1,1),[t(0),t(1,1)],[]),null)
});
test('a dead end with unknown goal can backtrack toward a safe opening',()=>{
 const tiles=[t(2),t(1),t(0),t(3,0,true)];
 for(const x of [1,2])tiles.push(t(x,1,true),t(x,-1,true));
 const c=new Corridor();
 assert.equal(c.step('a',0,start,p(40),tiles,[]),null);
 assert.deepEqual(c.step('a',1,start,p(40),tiles,[],true),p(0));
 assert.match(c.note,/frontier/)
});
test('roster wins over larger visible crowd, stale peers excluded',()=>{
 const s={pos:p(0),name:'me',members:[{playerName:'Peer'}],players:['A','B','C','Peer'].map((name,i)=>({name,hp:50,position:p(i===3?850:2),lastUpdate:100})),now:200};
 assert.equal(cluster({...s,players:partyPool(s)},3000).name,'Peer');
 s.now=3100;assert.equal(partyPool(s).length,0)
});
test('loss of position or expired scope never issues blind legs',()=>{
 const c=new Corridor();assert.equal(c.step('a',1,start,undefined,u,[],true),null);assert.equal(step(c,1,u,''),null)
});
