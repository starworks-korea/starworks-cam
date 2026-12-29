// @ts-check
import {compensatedPocketWall} from '../2d/profile-2d.js';
import {getToolReach} from '../../tools/cutter.js';
import {clearedAdaptiveLevel} from '../leads/adaptive-leads.js';
import {leadFingerprint,leadGeometryKey} from '../leads/options.js';
import {coverageLedger,planarCoverageGrid,certifyTransferEngagement} from './adaptive-2d.js';
import {repairPlanarCorners} from './adaptive-2d-corner-repair.js';
import {openEndsCovered} from './adaptive-open-coverage.js';

const invalid='Informe uma reserva de pelo menos 0,001 na unidade do campo, sem ultrapassar a carga radial.';
const unsupported='O acabamento exige um bolsão plano em XYZ, fresa reta e modo híbrido ou exato. Confira a seleção e as ligações.';
const fit='A reserva impede a passagem ou deixa material fora da tolerância. Revise a reserva e a ferramenta.';
const unsafe='Não foi possível verificar a carga ou a folga no acabamento. Revise a reserva e a geometria.';
const reach='Confira a profundidade, o comprimento de corte e o alcance para o acabamento das paredes.';
const changed='O percurso de acabamento mudou. Recalcule antes de exportar.';
const distance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);

export function validateWallFinish(p,draft=false,assembly=false){
 if(p.adaptive2dFinish!==undefined&&typeof p.adaptive2dFinish!=='boolean')throw Error(invalid);
 if(!p.adaptive2dFinish)return;
 if(p.operation!=='adaptive2d'||!p.adaptive2dStrategy)throw Error(unsupported);
 const reserve=p.adaptive2dReserve;
 // Preserve editable drafts, even when a change of machine or step has
 // made the setting incompatible. Never plan or store a completed job that way.
 if(draft&&(reserve===undefined||Number.isFinite(reserve)))return;
 if(p.tool!=='flat'||p.adaptive2dMotion==='continuous'||p.rotaryAngle!==undefined||p.assemblyIds||assembly)
  throw Error(unsupported);
 if(!Number.isFinite(reserve)||reserve<.001||!Number.isFinite(p.step)||reserve>p.step)throw Error(invalid);
}

// Clip a compensated virtual rectangle to the verified free air. Never
// close a missing bank or cross the mouth to get to another wall.
function openWalls(slot,guard,snap,radius,tolerance){
 const {axis,lo,hi,min,max,ends}=slot;
 const left=ends.find(e=>e.sign<0),right=ends.find(e=>e.sign>0);
 const x0=left?left.edge-radius-.01:min[axis]+guard;
 const x1=right?right.edge+radius+.01:max[axis]-guard;
 const xy=(x,y)=>(axis?[y,x]:[x,y]).map(snap);
 const a=xy(x0,lo+guard),b=xy(x1,lo+guard),c=xy(x1,hi-guard),d=xy(x0,hi-guard);
 if(left&&right)return [[a,b],[c,d]];
 // Keep a small chamfer inside the tolerance at both blind corners.
 const s=left?1:-1,x=left?x1:x0;
 const trim=Math.min(.045,tolerance*.5,(hi-lo-2*guard)/5);
 return [[left?a:b,xy(x-s*trim,lo+guard),xy(x,lo+guard+trim),xy(x,hi-guard-trim),xy(x-s*trim,hi-guard),left?d:c]];
}

function wallRows(options,domain,snap){
 const {model,region,p,tolerance}=options;
 if(domain)return openWalls(domain.slot,p.diameter/2+p.allowance+.004+Math.min(.004,tolerance*.2),snap,p.diameter/2,tolerance);
 return [region.outer,...region.islands].map((loop,i)=>{
  const axisAligned=loop.every((a,k)=>{
   const b=loop[(k+1)%loop.length];
   return Math.abs(a[0]-b[0])<1e-8||Math.abs(a[1]-b[1])<1e-8;
  });
  const xy=compensatedPocketWall(model,p,loop,i>0,tolerance);
  // Stay inside the compensated envelope near the four pre-cleared
  // corners. All shortened edges still need clearance and stock proof.
  const trim=point=>{
   if(i||!axisAligned)return point;
   const {min,max}=region.bounds;
   const guard=p.diameter/2+p.allowance+.004;
   // Match the limiting grid row on axis-aligned sides, retaining the
   // common guard after NC rounding. Neighbor checks below remain decisive.
   point=point.map((v,j)=>{
    const sign=v-min[j]<max[j]-v?1:-1;
    const wall=sign>0?min[j]:max[j];
    const limit=wall+sign*guard;
    if(Math.abs(v-limit)>.0051)return v;
    const rounded=snap(limit,j);
    return sign*(rounded-limit)>=-1e-9?rounded:rounded+sign*.001;
   });
   const delta=point.map((v,j)=>Math.min(v-min[j],max[j]-v)-guard);
   const gap=Math.min(.085,tolerance*.9)-delta[0]-delta[1];
   if(gap<=0)return point;
   return point.map((v,j)=>v+(v-min[j]<max[j]-v?1:-1)*gap/2);
  };
  const row=xy.map(point=>trim(point).map(snap)).filter((point,k,all)=>!k||distance(all[k-1],point)>1e-8);
  if(row.length<4||distance(row[0],row.at(-1))>1e-8)throw Error(fit);
  return i?row.reverse():row;
 });
}

// Enter at a previously swept axis, then feed into the seam. Use a
// different seam if either the lead or its return cannot be certified.
function startWall(row,stock,safe,check,radius){
 const last=row.length-1;
 for(let i=0;i<Math.min(last,256);i++){
  const to=row[i];
  for(const sweep of stock.nearbySweeps(to)){
   const start=sweep.a.slice(0,2);
   if(distance(start,to)>radius*2||!stock.coversAxis(start,start)||!safe(start,to))continue;
   if(!check(stock,start,to))continue;
   const cycle=[...row.slice(i,last),...row.slice(0,i+1)];
   return distance(start,to)>1e-8?[start,...cycle,start]:cycle;
  }
 }
 throw Error(unsafe);
}

function finishRows(job,options,domain){
 const {p,region,tolerance,origin,bounds,protect}=options;
 const {layers,engagementLimitDegrees:angle,hybrid}=job.adaptive2d;
 const n=job.paths.length/layers.length;
 if(!Number.isInteger(n)||n<1)throw Error(unsafe);
 const stock=clearedAdaptiveLevel(job,n,bounds);
 const shape=domain??region;
 const radius=p.diameter/2,clearance=radius+p.allowance+.004;
 const snap=(v,i)=>origin.position[i]+Math.round((v-origin.position[i])*1000)/1000;
 const room=(x,y)=>Math.min(shape.boundary.query(x,y).distance,protect.query(x,y).distance);
 const safe=(a,b)=>Math.min(shape.boundary.segmentClearance(a,b),protect.segmentClearance(a,b))>=clearance-1e-9;
 const check=(index,a,b)=>certifyTransferEngagement(index,a,b,radius,angle,p.step);
 const entry={stockBounds:bounds};
 const grid=planarCoverageGrid(shape.bounds,room,entry,radius,clearance,tolerance,origin.position);
 if(!grid)throw Error(fit);
 const margin=tolerance-grid.h*.4-(hybrid?.deviation??0);
 if(!(margin>0&&grid.target.length))throw Error(fit);
 const coverage=coverageLedger(grid,entry,radius,margin);
 const corner=coverageLedger(grid,entry,radius,Math.min(.006,margin));
 for(const row of job.paths.slice(0,n)){
  for(let i=1;i<row.length;i++){
   const a=row[i-1],b=row[i];
   if(a[2]!==layers[0]||b[2]!==layers[0])continue;
   coverage.accept(a,b);
   corner.accept(a,b);
  }
 }
 const rows=[];
 const {min,max}=region.bounds;
 const nearCorner=id=>{
  const q=grid.point(id);
  if(domain?.slot.ends.some(e=>Math.abs(q[domain.slot.axis]-e.edge)<=clearance+radius*.25))return false;
  return q.every((v,i)=>Math.min(v-min[i],max[i]-v)<clearance+radius*.25);
 };
 const fringe=grid.target.filter(id=>nearCorner(id)&&corner.requires(id)===2);
 // Prepare only the sharp corners of the final envelope. All traverses
 // use the same adaptive proof and enter from previously reached axes.
 repairPlanarCorners({bounds:region.bounds,clearance,grid,coverage:{...corner,stranded:()=>fringe},stock,radius,angle,
  tolerance:Math.min(tolerance,.018),snap,safe,check,progress:undefined,emit(row){
   for(let j=1;j<row.length;j++)coverage.accept(row[j-1],row[j]);
   rows.push(row);
  }});
 const prep=rows.length;
 for(const wall of wallRows(options,domain,snap)){
  const row=domain?wall:startWall(wall,stock,safe,check,radius);
  for(let i=1;i<row.length;i++){
   const a=row[i-1],b=row[i];
   if(!safe(a,b)||!stock.coversAxis(a,b)&&!check(stock,a,b))throw Error(unsafe);
   stock.accept(a,b);
   coverage.accept(a,b);
  }
  rows.push(row);
 }
 const areas=coverage.areas();
 if(!coverage.complete()||areas.remainingBeyondTolerance)throw Error(fit);
 return {rows,prep,areas};
}

// Roughing repeats identical horizontal sweeps at each level. Ignore
// descending ramp segments in the proof. Finish in the same stepdowns,
// after all roughing, so no pass is charged the entire wall height.
export function planWallFinish(options,domain,rough,fitErrors){
 const {p,top,bottom,stepdown,region,safe}=options;
 validateWallFinish(p);
 const flatFaces=p.areaMode==='faces'&&p.areaFaces?.length&&p.areaFaces.every(index=>
  [2,5,8].every(axis=>Math.abs(options.model.triangles[index][axis]-region.limitBottom)<1e-7));
 if(!['cad-pocket','cavity','dxf-profile','faces'].includes(p.areaMode)||
    region.source!=='dxf'&&!flatFaces&&!domain&&!Number.isFinite(region.floorZ))throw Error(unsupported);
 const height=(options.limits.assumesClearedAbove?Math.max(top,p.allowance):top)-bottom;
 if(!(height+.004<=Math.min(getToolReach(p),p.flute)))throw Error(reach);
 if(!domain&&region.source!=='dxf'&&region.outer.some(q=>q.some((v,i)=>v<=.001||v>=options.model.size[i]-.001)))
  throw Error(unsupported);
 const roughing={...p,allowance:p.allowance+p.adaptive2dReserve};
 delete roughing.adaptive2dFinish;
 delete roughing.adaptive2dReserve;
 let job;
 try{
  job=rough(roughing);
 }catch(error){
  if(!(error instanceof Error)||!fitErrors.includes(error.message))throw error;
  throw Error(fit,{cause:error});
 }
 const stats=job.adaptive2d;
 if(!!domain!==(stats.entryMode==='stock-edge'))throw Error(unsupported);
 job.p={...job.p,allowance:p.allowance,adaptive2dFinish:true,adaptive2dReserve:p.adaptive2dReserve};
 const {rows,prep,areas}=finishRows(job,options,domain);
 const points=rows.reduce((sum,row)=>sum+row.length,0)*stats.layers.length;
 if(job.paths.reduce((sum,row)=>sum+row.length,points)>2000000)throw Error(fit);
 const start=job.paths.length;
 let upper=top;
 for(const z of stats.layers){
  if(!(upper>z&&upper-z<=stepdown+1e-8&&top-z+.004<=Math.min(getToolReach(p),p.flute)))throw Error(reach);
  for(const row of rows){
   job.paths.push(row.map(([x,y])=>[x,y,z]));
   job.pathFeeds.push(p.feed);
   job.pathSegmentFeeds.push(Array(row.length).fill(p.feed));
   job.pathEntryHeights.push(Math.min(safe,top+.5));
   job.pathContinuations.push(false);
   job.pathRampEnds.push(0);
   if(job.pathExactStops){
    const stops=Array.from({length:row.length-2},(_,i)=>i+1);
    job.pathExactStops.push(stops);
    stats.hybrid.exact+=stops.length;
   }
   stats.cuts+=row.length-1;
   for(let j=1;j<row.length;j++)stats.verifiedLength+=distance(row[j-1],row[j]);
  }
  upper=z;
 }
 if(domain&&!openEndsCovered(domain.slot,job.paths,p.diameter/2,p.allowance,options.tolerance,bottom))throw Error(fit);
 Object.assign(stats,areas);
 stats.finish={start,rows:rows.length,prep,levels:stats.layers.slice(),reserve:p.adaptive2dReserve,allowance:p.allowance};
 return job;
}

function finishStamp(job){
 const {p,paths,pathContinuations,pathSegmentFeeds,pathEntryHeights,pathFeeds,pathRampEnds,pathExactStops,hybridLinks}=job;
 // A program may increase the common clearance. The verified minimum is
 // itself covered by the fingerprint. No horizontal or cutting move may change.
 const safe=Number.isFinite(p.safe)?Math.min(p.safe,job.adaptive2d.finish.safeZ):null;
 return leadFingerprint([p.adaptive2dFinish,p.adaptive2dReserve,p.allowance,p.depth,p.step,p.diameter,p.tool,p.feed,p.plunge,safe,
  p.operation,p.adaptive2dStrategy,p.adaptive2dHelixDiameter,p.adaptive2dRampAngle,p.leads,leadGeometryKey(p),p.dxfPocketIslands,
  job.modelSize,job.orientation,p.margin,p.marginX,p.marginY,p.top,p.bottomMargin,p.contourDepth,p.contourDepthMode,
  p.limitTopRef,p.limitTopOffset,p.limitBottomRef,p.limitBottomOffset,p.originRef,p.originPoint,p.originAxis,p.originZ,
  p.originX,p.originY,p.originZValue,p.cadFaces,p.rotaryAngle,p.assemblyIds,
  p.flute,p.reach,p.shankDiameter,p.holderLength,p.holderDiameter,p.pathControl,p.adaptive2dMotion,p.meshTolerance,
  job.origin,job.limits,job.adaptive2d,paths,pathContinuations,pathSegmentFeeds,pathEntryHeights,pathFeeds,
  pathRampEnds,pathExactStops,hybridLinks,job.pathArcs,job.pathRetractHeights,job.pathMicroLifts]);
}

export function sealWallFinish(job){
 if(!job.adaptive2d?.finish)throw Error(changed);
 job.adaptive2d.finish.safeZ=job.p.safe;
 job.wallFinishStamp=finishStamp(job);
}

export function assertWallFinish(job){
 if(!job.p?.adaptive2dFinish&&!job.adaptive2d?.finish&&job.wallFinishStamp===undefined)return;
 if(!job.p?.adaptive2dFinish||!job.adaptive2d?.finish||job.wallFinishStamp!==finishStamp(job))throw Error(changed);
}
