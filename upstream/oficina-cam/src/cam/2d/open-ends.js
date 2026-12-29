import {stockMargins} from '../../geometry/stock.js';
import {cadFaceSelection} from '../../geometry/selection-geometry.js';
import {singlePartXYZ} from './future-drill-caps.js';
import {getToolReach} from '../../tools/cutter.js';

// A rectangular floor can end on a stock face without a wall above it.
// Require a shared, oppositely traversed edge with the descending outside
// face over the full width. A naked mesh edge or a projected gap is not air.
export function contourOpenEnds(model,p,selected,z,progress){
 if(p.tool!=='flat'||model.dxf||p.rotaryAngle!==undefined||model.assemblyParts)return null;
 const cad=p.areaMode==='cavity'&&p.cadPocket&&p.areaCavities?.length===1?p.areaCavities[0]:null;
 if(!cad&&p.areaMode!=='faces')return null;
 const floor=cad?cad.planeZ:model.triangles[p.areaFaces?.[0]]?.[2],eps=1e-7;
 if(!(floor<0&&z>=floor+p.allowance-1e-9))return null;
 const faces=cad?null:new Set(p.areaFaces);
 if(faces)for(const id of faces)if([2,5,8].some(k=>Math.abs(model.triangles[id][k]-floor)>eps))return null;
 return pairedEnds(model,p,selected.boundarySegments,floor,faces,progress);
}

function pairedEnds(model,p,segments,floor,faces,progress){
 const eps=1e-7,min=[Infinity,Infinity],max=[-Infinity,-Infinity];
 if(!segments?.length)return null;
 for(const edge of segments)for(const q of edge)for(let i=0;i<2;i++){
  min[i]=Math.min(min[i],q[i]);max[i]=Math.max(max[i],q[i]);
 }
 // The other two walls must be internal. Exclude terraces, holes, split
 // selections and oblique edges rather than widening their projection.
 const margins=stockMargins(p),axis=[0,1].find(i=>margins[i]===0&&
  (Math.abs(min[i])<=eps||Math.abs(max[i]-model.size[i])<=eps)&&min[1-i]>eps&&max[1-i]<model.size[1-i]-eps);
 if(axis===undefined)return null;
 const across=1-axis,lo=min[across],hi=max[across],ends=[];
 for(const [a,b] of segments)if(![0,1].some(i=>[min[i],max[i]].some(v=>Math.abs(a[i]-v)<=eps&&Math.abs(b[i]-v)<=eps)))return null;
 for(const sign of [-1,1]){
  const edge=sign<0?0:model.size[axis];
  if(Math.abs((sign<0?min:max)[axis]-edge)>eps)continue;
  const pairs=new Map();
  for(let id=0;id<model.triangles.length;id++){
   const t=model.triangles[id];
   for(let a=0;a<9;a+=3){
    const b=(a+3)%9,c=(a+6)%9;
    if(Math.abs(t[a+axis]-edge)>eps||Math.abs(t[b+axis]-edge)>eps||
       Math.abs(t[a+2]-floor)>eps||Math.abs(t[b+2]-floor)>eps)continue;
    const u=t[a+across],v=t[b+across],left=Math.min(u,v),right=Math.max(u,v);
    if(right<=lo+eps||left>=hi-eps||left===right)continue;
    // Exact vertex identity, including Z, even when the CAD trim and its
    // tessellation differ slightly. Never weld the two faces by proximity.
    const first=u<v?a:b,last=u<v?b:a;
    const start=t.slice(first,first+3).join(','),end=t.slice(last,last+3).join(','),key=start+'|'+end;
    const pair=pairs.get(key)??{left,right,start,end,base:0,wall:0,count:0};
    pair.count++;
    if((!faces||faces.has(id))&&Math.abs(t[c+2]-floor)<=eps&&sign*(t[c+axis]-edge)<-eps)pair.base=Math.sign(v-u);
    if(Math.abs(t[c+axis]-edge)<=eps&&t[c+2]<floor-eps)pair.wall=Math.sign(v-u);
    pairs.set(key,pair);
   }
  }
  let cursor;
  for(const pair of [...pairs.values()].sort((a,b)=>a.left-b.left)){
   const joined=cursor?pair.start===cursor.end:Math.abs(pair.left-lo)<=eps;
   if(pair.count!==2||!pair.base||pair.base!==-pair.wall||!joined){cursor=null;break;}
   cursor=pair;
  }
  if(cursor&&Math.abs(cursor.right-hi)<=eps)ends.push({edge,sign});
  else progress?.({message:'Abertura do rasgo não confirmada. O percurso permanece contido nessa borda. Confira o material restante.'});
 }
 return ends.length?{axis,across,lo,hi,ends,min,max,length:max[axis]-min[axis]}:null;
}

// Adaptive strategies may replace a closed start only when both the
// selection and the physical floor are unambiguous. The entire cut must
// fit within the flutes, keeping shank and holder above virgin stock.
export function verifiedOpenEnds({model,p,boundary,z,floor,hasFixtures,machine}){
 if(!singlePartXYZ(p)||model.assemblyParts||model.dxf||p.tool!=='flat'||hasFixtures||
    p.restMachining||p.leads?.enabled||
    !['faces','cad-pocket','cavity'].includes(p.areaMode)||!boundary?.boundarySegments?.length)return null;
 // The profile's G53 park limits have no registered G54 translation.
 // Do not infer machine-space room from a work offset or a parking point.
 if(machine?.retractReference?.parkXY)return null;
 const ids=p.areaMode==='faces'?(p.cadFaces!==undefined?cadFaceSelection(model,p.cadFaces).indices:p.areaFaces):null;
 if(p.areaMode==='faces'&&!ids?.length)return null;
 const faces=ids?new Set(ids):null,eps=1e-7;
 floor??=ids?model.triangles[ids[0]]?.[2]:p.cadPocket?.planeZ;
 if(!(floor<0&&z>=floor+p.allowance-1e-9&&Math.min(p.flute,getToolReach(p))>=Math.max(0,p.top)-z+.004))return null;
 if(faces)for(const i of faces)if([2,5,8].some(k=>Math.abs(model.triangles[i][k]-floor)>eps))return null;
 const slot=pairedEnds(model,p,boundary.boundarySegments,floor,faces);
 if(!slot)return null;
 const {min,max,axis,ends}=slot;
 // A rim with gaps, doubled edges, a split selection or a missing end
 // cap is not a certified rectangle. Cover each side exactly once.
 for(const i of [0,1])for(const edge of [min[i],max[i]]){
  const j=1-i,spans=[];
  for(const [a,b] of boundary.boundarySegments){
   if(Math.abs(a[i]-edge)<=eps&&Math.abs(b[i]-edge)<=eps&&a[j]!==b[j])
    spans.push([Math.min(a[j],b[j]),Math.max(a[j],b[j])]);
  }
  let cursor=min[j];
  for(const [a,b] of spans.sort((a,b)=>a[0]-b[0])){
   if(Math.abs(a-cursor)>eps)return null;
   cursor=b;
  }
  if(Math.abs(cursor-max[j])>eps)return null;
 }
 if(ends.length!==Number(Math.abs(min[axis])<=eps)+Number(Math.abs(max[axis]-model.size[axis])<=eps))return null;
 // A raised patch inside the selection invalidates a straight open lane,
 // even when the imported boundary describes only its outer rectangle.
 let floorArea=0;
 for(const [id,t] of model.triangles.entries()){
  if(Math.max(t[2],t[5],t[8])<=floor+eps){
   if((!faces||faces.has(id))&&Math.min(t[2],t[5],t[8])>=floor-eps&&
      [0,3,6].every(i=>t[i]>=min[0]-eps&&t[i]<=max[0]+eps&&t[i+1]>=min[1]-eps&&t[i+1]<=max[1]+eps))
    floorArea+=Math.abs((t[3]-t[0])*(t[7]-t[1])-(t[4]-t[1])*(t[6]-t[0]))/2;
   continue;
  }
  if(Math.max(t[0],t[3],t[6])>min[0]+eps&&Math.min(t[0],t[3],t[6])<max[0]-eps&&
     Math.max(t[1],t[4],t[7])>min[1]+eps&&Math.min(t[1],t[4],t[7])<max[1]-eps)return null;
 }
 // A CAD trim alone cannot certify a missing or duplicated mesh floor.
 const expected=(max[0]-min[0])*(max[1]-min[1]);
 if(Math.abs(expected-floorArea)>eps*(1+max[0]-min[0]+max[1]-min[1]))return null;
 const radius=p.diameter/2;
 const diameter=p.operation==='adaptive2d'?p.adaptive2dHelixDiameter:p.adaptiveHelixDiameter;
 return {...slot,floor,pad:radius+(diameter??radius)+Math.max(.05,radius*.05)+.001};
}
