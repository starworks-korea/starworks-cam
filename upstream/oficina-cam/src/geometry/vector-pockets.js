// @ts-check
import {dxfPaths} from '../importers/dxf.js';
import {vcarveTopology} from '../cam/2d/vector-vcarve.js';

const ambiguous='Selecione um perfil fechado sem cruzamentos ou toques. Clique longe das ilhas.';
const branched='Separe as ramificações do desenho antes de selecionar o bolsão.';
const unclosed='Feche os traços internos como perfis separados antes de selecionar o bolsão.';
const frame='Este perfil contém outros perfis. Clique na borda externa para selecioná-lo ou dentro de um bolsão.';
const catalogues=new WeakMap();

function bounds(chains){
 const min=[Infinity,Infinity];
 const max=[-Infinity,-Infinity];
 for(const chain of chains)for(const point of chain)for(let axis=0;axis<2;axis++){
  min[axis]=Math.min(min[axis],point[axis]);
  max[axis]=Math.max(max[axis],point[axis]);
 }
 return {min,max};
}

// Roughing uses every closed wire, including unfilled SVG paths. A frame
// enclosing several pockets does not change which ring owns each island.
export function vectorPocketRings(model){
 if(catalogues.has(model.dxf))return catalogues.get(model.dxf);
 const rings=vcarveTopology(model.dxf,{profiles:true});
 const byId=new Map(rings.map(r=>[r.id,{...r,islands:[],branched:false}]));
 // A branched DXF component may contain a closed island with a spur.
 // Its individual chains cannot prove a safe interior. An isolated line
 // is still just a construction line, never a new machining boundary.
 const paths=dxfPaths(model.dxf);
 const branches=paths.filter(path=>path.kind==='branched').map(path=>bounds(path.chains));
 // SVG preserves subpaths as authored. Reuse the DXF component check on
 // just the open strokes to detect a hidden cycle, never to invent a profile.
 const segments=model.dxf.vectorPaths?paths.filter(path=>path.kind==='open')
  .flatMap(path=>path.segmentIds.map(i=>model.dxf.segments[i])):[];
 const cycles=segments.length?dxfPaths({segments}).filter(path=>path.kind!=='open').map(path=>bounds(path.chains)):[];
 if(branches.length||cycles.length)for(const ring of byId.values()){
  const box=bounds([ring.points]);
  const overlaps=b=>box.min.every((lo,i)=>lo<=b.max[i]&&box.max[i]>=b.min[i]);
  ring.branched=branches.some(overlaps);
  ring.unclosed=cycles.some(overlaps);
  if(ring.branched||ring.unclosed)ring.invalid=true;
 }
 for(const ring of byId.values()){
  const parent=byId.get(ring.parent);
  if(parent)parent.islands.push(ring.id);
  if(ring.invalid)for(const id of ring.ancestors)byId.get(id).invalid=true;
 }
 catalogues.set(model.dxf,byId);
 return byId;
}

export function pocketContains(loop,xy){
 const [x,y]=xy;
 let inside=false;
 for(let i=0,j=loop.length-1;i<loop.length;j=i++){
  const [a,b]=loop[j];
  const [u,v]=loop[i];
  if((b>y)!==(v>y)&&x<(u-a)*(y-b)/(v-b)+a)inside=!inside;
 }
 return inside;
}

export function vectorPocketAt(model,xy){
 if(!xy)throw Error(ambiguous);
 let pick;
 const [x,y]=xy;
 for(const ring of vectorPocketRings(model).values()){
  const points=ring.points;
  for(let i=1;i<points.length;i++){
   const [a,b]=points[i-1];
   const [u,v]=points[i];
   const t=Math.max(0,Math.min(1,((x-a)*(u-a)+(y-b)*(v-b))/((u-a)**2+(v-b)**2||1)));
   if(Math.hypot(a+(u-a)*t-x,b+(v-b)*t-y)<1e-8)throw Error(ambiguous);
  }
  if(!pocketContains(points,xy))continue;
  if(ring.level===pick?.level)throw Error(ambiguous);
  if(!pick||ring.level>pick.level)pick=ring;
 }
 // The drawing frame needs an explicit edge pick, never an empty-space click.
 if(pick?.branched)throw Error(branched);
 if(pick?.unclosed)throw Error(unclosed);
 if(!pick||pick.invalid)throw Error(ambiguous);
 if(!pick.level&&pick.islands.length)throw Error(frame);
 return pick.id;
}

// Keep the original, independent IDs for legacy jobs. Only explicit new
// selections with children carry a list of protected wire identities.
export function validatePocketGroups(p,model=null){
 const ids=p.dxfProfileIds;
 const groups=p.dxfPocketIslands;
 if(!['adaptive2d','contours2d'].includes(p.operation)||p.areaMode!=='dxf-profile'||!Array.isArray(ids)||
    !Array.isArray(groups)||!groups.length||groups.length>ids.length)throw Error(ambiguous);
 const selected=new Set(ids);
 const used=new Set();
 const rings=model?vectorPocketRings(model):null;
 if(selected.size!==ids.length)throw Error(ambiguous);
 if(rings)for(const id of ids){
  const ring=rings.get(id);
  if(!ring||ring.invalid||ring.ancestors.some(parent=>selected.has(parent)))throw Error(ambiguous);
 }
 const verified=groups.map(group=>{
  const {id,islands}=group??{};
  if(!selected.has(id)||used.has(id)||!Array.isArray(islands)||!islands.length||islands.length>40000)throw Error(ambiguous);
  used.add(id);
  const ring=rings?.get(id);
  if(rings&&(!ring||ring.invalid||ring.islands.length!==islands.length))throw Error(ambiguous);
  for(const [i,value] of islands.entries()){
   if(!Number.isInteger(value)||value<0||value>=40000||selected.has(value)||used.has(value)||
      ring&&ring.islands[i]!==value)throw Error(ambiguous);
   used.add(value);
  }
  return {id,islands:islands.slice()};
 });
 if(rings&&ids.some(id=>rings.get(id).islands.length&&!used.has(id)))throw Error(ambiguous);
 return verified;
}

export function toggleVectorPocket(model,p,id){
 const ids=p.dxfProfileIds;
 const groups=p.dxfPocketIslands??[];
 if(ids.includes(id)){
  const rest=groups.filter(g=>g.id!==id);
  return {dxfProfileIds:ids.filter(value=>value!==id),dxfPocketIslands:rest.length?rest:undefined};
 }
 const rings=vectorPocketRings(model);
 const ring=rings.get(id);
 if(ring?.branched)throw Error(branched);
 if(ring?.unclosed)throw Error(unclosed);
 if(!ring||ring.invalid||ids.some(value=>ring.ancestors.includes(value)||rings.get(value)?.ancestors.includes(id)))
  throw Error(ambiguous);
 const next=ring.islands.length?[...groups,{id,islands:ring.islands.slice()}]:groups;
 const result={dxfProfileIds:[...ids,id],dxfPocketIslands:next.length?next:undefined};
 if(next.length)validatePocketGroups({operation:'adaptive2d',areaMode:'dxf-profile',...result},model);
 return result;
}
