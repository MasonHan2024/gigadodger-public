import {profiles,canonical,gate} from './routes.mjs';
export function targetFor(raw,portals,now){
 const m=canonical(raw);
 if(!m||m==='realm'||m==='nexus')return null;
 if(m==='fungal cavern')return 'crystal cavern';
 if(["oryx's castle","oryx's chamber","wine cellar"].includes(m))return "oryx's sanctuary";
 if(m==='lost halls'){
  const branches=portals.filter(p=>p&&[0xb063,0x4c03,0xb013].includes(p.objectType));
  if(branches.length!==1)return m;
  const possible=['the void','cultist hideout'].filter(x=>gate(portals,x,now));
  if(possible.length===1)return possible[0];
 }
 return profiles.has(m)?m:null;
}
