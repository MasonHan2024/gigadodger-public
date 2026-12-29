// Full-client route actions, confined to a single owned map generation.
import {intent,norm} from './states.mjs';
const point=(x,y)=>({x,y});
const dist=(a,b)=>Math.hypot(a?.x-b?.x,a?.y-b?.y);
const near=(a,b,r)=>dist(a,b)<=r;
const id=n=>Number.isSafeInteger(n)&&n>0;
const byType=(list,type)=>list.filter(o=>o?.objectType===type&&id(o.objectId));
const hold=why=>intent('HOLD',why);
const move=(why,goal)=>intent('FOLLOW',why,{goal});
const action=(reason,task,target)=>intent('LOCAL_ACTION',reason,{task,target});
const shrine=point(14.5,132.5);
const back=point(14,140);
const start=point(40.5,86.5);
const western=point(22,87.5);
export function challengeMessage(e){
 if(!e || e.isLocal!==false || e.isEcho!==true || !id(e.sourceObjectId) || !Number.isFinite(e.timestamp) ||
    !['say','yell','system'].includes(e.channel))return false;
 const line=norm(e.message);
 // A tutorial or first-time greeting can enable a different difficulty.
 return line.length<=255 && !/new to|first time|leisure|beginner|tutorial|easy mode|fishing|practice|skip|cancel/.test(line) &&
   /\bchallenge\b/.test(line) && (/\?/.test(line)||/\[yes\]/.test(line));
}
export function mvContext(objects,pos){
 const gate=byType(objects,0x5049),umi=byType(objects,0x5079);
 if(gate.length!==1||!near(gate[0].position,shrine,1.5)||!near(pos,shrine,10))return {};
 const npc=umi.length===1&&near(umi[0].position,shrine,6)?umi[0]:null;
 return {gate:gate[0],npc};
}
function moon(s,v){
 const pos=s.pos,objects=s.landmarks||[];
 const {gate,npc}=mvContext(objects,pos);
 if(v.done)return;
 if(s.now-v.at>55000){v.done=true;return hold('Moonlight · petless route timed out')}
 if(!v.mv){
  if(near(pos,start,6))v.mv='west';
  else if(near(pos,back,10))v.mv='shrine';
  else return;
 }
 if(v.mv==='west'){
  if(near(pos,back,10))v.mv='shrine';
  else{
   if(!near(pos,start,23)||pos.y<80||pos.y>94){v.done=true;return}
   // Match start anchors or the live skip trigger before leaving the group.
   const trigger=byType(objects,0x5045).filter(o=>near(o.position,western,3));
   if(objects.some(o=>near(o.position,point(40.5,84.5),.7)&&[0x5043,0x5045,0x503a,0x5079].includes(o.objectType))||
     trigger.length===1||byType(objects,0x5043).some(o=>near(o.position,start,9)))v.anchor=true;
   if(!v.anchor){
     if(s.now-v.at>3500){v.done=true;return hold('Moonlight · unverified shortcut, yield to group')}
     return hold('Moonlight · shortcut landmark unavailable');
   }
   const goal=trigger.length===1?trigger[0].position:western;
   if(near(pos,goal,.7))return hold('Moonlight · waiting for shrine transfer');
   return move('Moonlight shortcut',goal);
  }
 }
 if(!near(pos,shrine,13)){
  v.done=true;return;
 }
 if(!gate)return hold('Moonlight · checking Challenge Gate');
 if(v.mv==='shrine'){
  const question=s.challenge;
  if(npc && question && question.generation===s.generation && question.sourceObjectId===npc.objectId &&
     question.timestamp>=v.at && s.now>=question.timestamp && s.now-question.timestamp<=3000 &&
     near(pos,npc.position,9) && !v.answered){
    v.mv='confirmation';v.requested=s.now;
    return hold('Moonlight · confirm the challenge yourself, then use the bell control');
  }
  if(near(pos,point(14.5,135),1.25))return hold('Moonlight · awaiting verified challenge question');
  return move('Moonlight shrine',point(14.5,135));
 }
 if(v.mv==='confirmation'){
  if(s.now-v.requested>12000){v.done=true;return hold('Moonlight · confirmation timed out')}
  if(s.bellConfirmed && s.now>=v.requested && near(pos,shrine,4)){
    v.mv='bell';v.aimUntil=s.now+9000;
  }else return hold('Moonlight · waiting for your confirmation');
 }
 if(v.mv==='bell'){
  if(s.now>=v.aimUntil){v.done=true;return hold('Moonlight · verify petless status manually')}
  if(!near(pos,shrine,4))return move('Moonlight bell',point(14.5,135));
  if(gate.hp===0)return hold('Moonlight · check shrine return portal');
  return action('Moonlight · aim at Challenge Gate','bell',gate);
 }
}
export function nestPad(list,now){
 const rooms=byType(list,0x74e9);
 if(rooms.length!==1)return;
 const p=rooms[0];
 if(p.isRealm===false&&p.isOpen===true&&p.availability==='available'&&
   (p.retryAt==null||(Number.isFinite(p.retryAt)&&p.retryAt>=0&&p.retryAt<=now)))return p;
}
function nest(s,v){
 if(v.done||s.now-v.at>12000)return;
 if(v.sent){
  if(dist(s.pos,v.sent.from)>8 || s.now-v.sent.at>3500){v.done=true;return}
  return hold('Nest · waiting for room movement');
 }
 const pad=nestPad(s.portals,s.now);
 if(!pad||!near(s.pos,pad.position,8)){v.stand=null;v.pad=null;return}
 if(v.pad?.id!==pad.objectId||!near(v.pad.pos,pad.position,.05)){
   v.stand=null;v.pad={id:pad.objectId,pos:{...pad.position}};
 }
 if(!near(s.pos,pad.position,.65)){v.stand=null;return move('Nest · event room',pad.position)}
 v.stand??=s.now;
 if(s.now-v.stand<1500)return hold('Nest · waiting for automatic event transfer');
 v.sent={from:{...s.pos},at:s.now};
 return action('Nest · use event room once','nest',pad);
}
export function partyPool(s,age=3000){
 const roster=(s.members||[]).map(m=>norm(m?.playerName)).filter(n=>n&&n!==norm(s.name));
 const names=new Map(), counts=new Map();
 for(const p of s.players)counts.set(norm(p.name),(counts.get(norm(p.name))||0)+1);
 for(const n of roster)names.set(n,(names.get(n)||0)+1);
 return s.players.filter(p=>{
   const n=norm(p.name);
   return p.hp>0&&n&&n!=='?'&&n!==norm(s.name)&&counts.get(n)===1&&(!roster.length||names.get(n)===1)&&
     Number.isFinite(p.lastUpdate)&&s.now>=p.lastUpdate&&s.now-p.lastUpdate<age;
 });
}
const fresh=(p,now)=>id(p?.objectId)&&p.hp>0&&Number.isFinite(p.lastUpdate)&&now>=p.lastUpdate&&now-p.lastUpdate<1500;
export function rallyTarget(s,lead){
 if(!s.members?.some(m=>norm(m?.playerName)&&norm(m.playerName)!==norm(s.name))||!lead||!fresh(lead,s.now)||!(dist(lead.position,s.pos)>14))return;
 const names=s.players.map(p=>norm(p.name));
 const candidates=partyPool(s,1500).filter(p=>fresh(p,s.now)&&norm(p.name)!==norm(s.name)&&
   /^[a-z]{1,20}$/i.test(p.name)&&names.filter(n=>n.includes(norm(p.name))).length===1 &&
   near(p.position,lead.position,4));
 if(new Set(candidates.map(p=>p.objectId)).size<3)return;
 const bosses=(s.bosses||[]).filter(b=>b.hp>0&&b.isBoss&&id(b.objectId)&&near(b.position,lead.position,11));
 if(!bosses.length)return;
 const spread=p=>candidates.reduce((sum,q)=>sum+dist(p.position,q.position),0);
 return candidates.filter(p=>bosses.some(b=>near(b.position,p.position,11))&&
    !bosses.some(b=>near(b.position,p.position,3))&&
    s.players.filter(q=>q.objectId===p.objectId).length===1)
  .sort((a,b)=>spread(a)-spread(b)||a.objectId-b.objectId)[0];
}
export function special(loop,s,group){
 const m=norm(s.map);
 if(!loop.visit||loop.visit.map!==m||loop.visit.gen!==s.generation)
   loop.visit={map:m,gen:s.generation,at:s.now};
 const v=loop.visit;
 if(s.phase!=='loaded'||!loop.active||s.busy||s.dead||s.hp<s.max*loop.c.minHealth||s.free<=0)return;
 if(m==='moonlight village'&&loop.c.petless)return moon(s,v);
 if(['the nest','plagued nest'].includes(m)&&loop.c.usePads)return nest(s,v);
 if(['cultist hideout','ice citadel'].includes(m)&&loop.c.minimap&&!v.done){
   if(v.sent){
    if(near(s.pos,v.sent.to,5)||s.now-v.sent.at>=4000){v.done=true;return}
    return hold('Minimap · waiting for position change');
   }
   const target=rallyTarget(s,group);
   if(!target){v.rally=null;return}
   if(v.rally?.id!==target.objectId||s.now-v.rally.last>500)
     v.rally={id:target.objectId,at:s.now};
   v.rally.last=s.now;
   if(s.now-v.rally.at<750||s.now-v.at<1500||!s.canJump)return;
   v.sent={at:s.now,to:{...target.position}};
   return action('Minimap · regroup by boss','rally',target);
 }
}
