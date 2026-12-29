// Sparse per-visit floor memory. Old observations may guide the search,
// but every tile of a command must be visible and passable on this sample.
const ok=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y)&&Math.max(Math.abs(p.x),Math.abs(p.y))<32767;
const id=p=>Math.floor(p.x)+65536*Math.floor(p.y);
const offsets=[1,-1,65536,-65536];
const dist=(p,q)=>Math.hypot(p.x-q.x,p.y-q.y);
const copy=({x,y})=>({x,y});
export class Corridor {
 constructor(){this.reset()}
 reset(scope){this.prev=null;this.scope=scope;this.cells=new Map();this.last=null;this.visits=new Map();this.note='reset'}
 step(scope,now,from,to,floor,objects,partial=false){
  this.length=Infinity;this.reached=null;this.note='invalid snapshot';
  if(!scope||!Number.isFinite(now)||!ok(from)||!ok(to)||!Array.isArray(floor)||!Array.isArray(objects)||
    floor.length>4096||objects.length>4096)return null;
  if(scope!==this.scope||this.last&&(now<this.last.at||now-this.last.at>5000||dist(this.last,from)>6))this.reset(scope);
  this.last={...copy(from),at:now};
  const a=id(from),b=id(to),seen=new Set(),blocks=new Set();
  for(const o of objects)if(o?.blocksMovement&&ok(o.position))blocks.add(id(o.position));
  for(const t of floor){
   const p=t?.position;
   if(!ok(p))continue;
   const k=id(p);
   if(t.isBlocking!==false||t.damaging!==false||t.hasConditionEffect!==false||
      !Number.isFinite(t.speedMultiplier)||t.speedMultiplier<=0||!Number.isInteger(t.type)||t.type<=0)blocks.add(k);
   seen.add(k);
  }
  for(const k of seen){
   const y=Math.floor((k+32768)/65536),x=k-65536*y;
   this.cells.delete(k);
   this.cells.set(k,{x:x+.5,y:y+.5,at:now,safe:!blocks.has(k)});
  }
  for(const k of blocks)if(this.cells.has(k))this.cells.get(k).safe=false;
  for(const [k,v] of this.cells){
   if(this.cells.size<=16384&&now-v.at<=60000)break;
   this.cells.delete(k);this.visits.delete(k);
  }
  const start=this.cells.get(a);
  if(!seen.has(a)||!start?.safe){this.note='start unconfirmed';return null}
  if(a!==this.prev)this.visits.set(a,now);
  this.prev=a;
  if(a===b){this.note='same tile';return copy(to)}
  // Uniform-cost search, retaining alternatives through bends and backtracks.
  const queue=[a],parents=new Map([[a,null]]),lengths=[0];
  let best=null,score=Infinity;
  for(let i=0;i<queue.length&&i<4096;i++){
   const k=queue[i],p=this.cells.get(k);
   if(k===b){best=k;break}
   let unexplored=false;
   for(const off of offsets){
    const n=k+off;
    if(parents.has(n))continue;
    const cell=this.cells.get(n);
    if(!cell){unexplored=true;continue}
    if(!cell.safe)continue;
    parents.set(n,k);queue.push(n);lengths.push(lengths[i]+1);
   }
   if(partial&&k!==a&&unexplored&&now-(this.visits.get(k)??-Infinity)>8000){
    const cost=dist(p,to)+.25*lengths[i];
    if(cost<score){score=cost;best=k}
   }
  }
  if(best==null){
   this.reached=parents;
   this.note=queue.length>4096?'search limit':'no reachable route · '+queue.length+' known tiles';
   return null;
  }
  const back=[];
  for(let k=best;k!==a;k=parents.get(k))back.push(k);
  this.length=back.length;
  this.note=(best===b?'known':'frontier')+' · '+back.length+' steps';
  const dir=back.at(-1)-a;
  let step=a;
  for(let i=0;i<3&&back.length&&back.at(-1)===step+dir;i++){
   if(!seen.has(step+dir))break;
   step=back.pop();
  }
  if(step===a){this.note='next tile unconfirmed';return null}
  // Finish centering on the bend before turning into a narrow passage.
  const side=Math.abs(dir)===1?65536:1;
  const lateral=Math.abs(dir)===1?from.y-start.y:from.x-start.x;
  if(Math.abs(lateral)>.29){
   const adjacent=a+Math.sign(lateral)*side;
   if(![adjacent,adjacent+dir].every(k=>seen.has(k)&&this.cells.get(k)?.safe))return copy(start);
  }
  return copy(this.cells.get(step));
 }
}
