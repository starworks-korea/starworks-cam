import {leadErrors,leadFingerprint,leadGeometryKey} from '../leads/options.js';
import {stockMargins} from '../../geometry/stock.js';
import {getToolReach} from '../../tools/cutter.js';
import {validatedPathArcs} from '../arc-motion.js';
import {fromWork,toWork,pathDirectLink,pathEntryHeight,pathRetractHeight} from '../engine.js';

// Same radial uncertainty as the whole-cell stock certificates in local-links.
// It covers G54 rounding and the sagitta of posts that linearize G17 arcs.
const guard=.004;
// Additional radial reserve for center/endpoint formatting (including
// inch output). This only shrinks the volume we can claim as cleared.
const arcGuard=.006;

function automaticPosition(result){
 const lead=result.p.leads;
 if(!lead)return !result.leadMarkers?.length;
 const plain=s=>s&&s.length===0&&s.radius===0&&s.vertical===0;
 return lead.entry?.mode==='auto'&&lead.exit?.mode==='auto'&&!lead.reverse&&
  plain(lead.in)&&(lead.match||plain(lead.out))&&!result.pathSegmentFeeds&&
  result.leadMarkers?.every(marker=>marker.matched&&!marker.requested);
}

// Certify only the small regions actually queried by a transfer. A rectangle
// is cleared if a single cutter position encloses it, or if both of its
// children are cleared. Unresolved regions keep the full original stock top.
function removalProof(model,p,top){
 const [mx,my]=stockMargins(p),right=model.size[0]+mx,back=model.size[1]+my;
 const cuts=[],radius=p.diameter/2;
 let budget=12000000;
 function cut(a,b,error=0){
  const r=radius-guard-error;
  // Never infer removal above the flutes, or from an inclined lead.
  if(r<=0||a[2]!==b[2]||a[2]+p.flute<top||a[2]>=top)return;
  if(cuts.length>=100000){budget=-1;return;}
  const dx=b[0]-a[0],dy=b[1]-a[1];
  cuts.push({a,dx,dy,q:dx*dx+dy*dy,r,left:Math.min(a[0],b[0])-r,right:Math.max(a[0],b[0])+r,
   front:Math.min(a[1],b[1])-r,back:Math.max(a[1],b[1])+r});
 }
 function upper(a,b,r,approachZ=null){
  // Any monotone XY G0, in either axis order, lies inside this rectangle.
  const x0=Math.min(a[0],b[0]),x1=Math.max(a[0],b[0]),y0=Math.min(a[1],b[1]),y1=Math.max(a[1],b[1]);
  // For a feed approach restrict the query to the actual straight sweep.
  // Its empty corridor and the already planned vertical cut at B form the
  // only permitted union. This exception must never be used to lower a G0.
  const approach=approachZ!==null,pad=r+guard;
  const dx=b[0]-a[0],dy=b[1]-a[1],len2=dx*dx+dy*dy;
  if(x0-pad< -mx||x1+pad>right||y0-pad< -my||y1+pad>back)return Infinity;
  function cell(l,h,f,t,segments){
   if(Math.max(x0-h,l-x1,0)**2+Math.max(y0-t,f-y1,0)**2>pad*pad)return -Infinity;
   const x=(l+h)/2,y=(f+t)/2,diagonal=Math.hypot(h-l,t-f)/2,near=[];
   if(approach){
    const u=x-a[0],v=y-a[1],k=len2?Math.max(0,Math.min(1,(u*dx+v*dy)/len2)):0;
    if(Math.hypot(u-k*dx,v-k*dy)>radius+diagonal)return -Infinity;
    // Past the end plane the capsule is exactly the plunge disk. A
    // cell touching its rim can therefore also be certified without
    // assuming anything about the material outside the capsule.
    if((u*dx+v*dy-len2)>=diagonal*Math.sqrt(len2)||
       Math.hypot(x-b[0],y-b[1])+diagonal<=radius)return approachZ;
   }
   for(const s of segments){
    if(--budget<0)return Infinity;
    if(approach&&s.a[2]>approachZ)continue;
    if(s.left>h||s.right<l||s.front>t||s.back<f)continue;
    const u=x-s.a[0],v=y-s.a[1],k=s.q?Math.max(0,Math.min(1,(u*s.dx+v*s.dy)/s.q)):0;
    const d2=(u-k*s.dx)**2+(v-k*s.dy)**2;
    if(s.r>diagonal&&d2<=(s.r-diagonal)**2)return s.a[2];
    if(d2<=(s.r+diagonal)**2)near.push(s);
   }
   if(!near.length||diagonal<=guard)return top;
   const splitX=h-l>=t-f;
   const first=splitX?cell(l,x,f,t,near):cell(l,h,f,y,near);
   if(first>=top)return first;
   return Math.max(first,splitX?cell(x,h,f,t,near):cell(l,h,y,t,near));
  }
  return cell(x0-pad,x1+pad,y0-pad,y1+pad,cuts);
 }
 return {cut,upper,limited:()=>budget<0};
}

export function contourTransferHeights(model,result,fixtureObstacles=null){
 const {p,paths,origin,pathEntryHeights,pathRetractHeights}=result;
 if(p.operation!=='contours2d'||p.tool!=='flat'||!automaticPosition(result)||
    p.rotaryAngle!==undefined||p.assemblyIds||model.assemblyParts||!origin||paths.length<2||
    pathEntryHeights?.length!==paths.length||pathRetractHeights?.length!==paths.length||
    fixtureObstacles?.missingComponents?.length)return null;
 let end=paths.length-1;
 while(end>0&&(result.pathContinuations?.[end]||result.pathDirectLinks?.[end]))end--;
 if(!end)return null;
 const top=Math.max(p.top,result.limits?.stockTop??p.top),radius=p.diameter/2,reach=getToolReach(p);
 const tolerance=p.meshTolerance??p.resolution,clearance=tolerance+guard;
 if(![top,radius,p.flute,reach,tolerance,...model.size,...stockMargins(p)].every(Number.isFinite)||
    radius<=guard||tolerance<=0||p.flute<=0||reach<p.flute)return null;
 const returns=[];
 const stock=removalProof(model,p,top),entries=pathEntryHeights.slice(),retracts=pathRetractHeights.slice();
 const round=q=>fromWork(toWork(q,origin).map(x=>Number(x.toFixed(3))),origin),oz=origin.position[2];
 const ceil=z=>oz+Math.ceil((z-oz)*1000-1e-8)/1000;
 const at=(q,z)=>[q[0],q[1],z];
 function bodyClear(a,b,z){
  // An unknown body is harmless only when its lowest face is above all
  // possible stock. Otherwise require the entire shoulder's swept disk.
  for(const [offset,diameter] of [[p.flute,p.shankDiameter],[reach,p.holderDiameter]]){
   if(z+offset>=top+clearance)continue;
   if(!Number.isFinite(diameter)||diameter<=0||stock.upper(a,b,diameter/2)+clearance>z+offset)return false;
  }
  return true;
 }
 // Keep the original plunge XY and the original first offset. A short
 // return at cutting feed can make that XY the end of the preceding level.
 // No change to the new layer's slotting direction or to any ramp/helix.
 function approach(i,a,b){
  if(!p.contourMultiLayer||!result.contours?.layers||!Number.isFinite(p.depth)||
     !(a[2]>b[2]&&a[2]<top&&a[2]-b[2]<=p.depth+1e-8)||
     p.flute+b[2]<top+clearance||result.fixtureAvoidance?.outputPaths!==undefined&&
     !result.fixtureAvoidance.retainedLinks)return;
  const sequence=result.contours.sequence;
  if(sequence){
   const k=sequence.findIndex(s=>s.firstPath===i);
   if(k<1||sequence[k].index!==sequence[k-1].index)return;
  }
  const span=Math.hypot(b[0]-a[0],b[1]-a[1]);
  const landing=at(b,a[2]);
  if(!bodyClear(a,landing,a[2])||!bodyClear(b,b,b[2]))return;
  if(fixtureObstacles&&(!fixtureObstacles.segmentClear(a,landing,0,{vertical:false,kind:'cut'})||
     !fixtureObstacles.segmentClear(landing,b,0,{vertical:true,kind:'cut'})))return;
  if(span>0){
   // Bound the possible skim at the rim of the original entry to a
   // fraction of the tolerance. Every other part of the sweep must be
   // proved empty, including material at the edges of the cutter.
   const rim=Math.min(tolerance/2,radius/50);
   // Do not introduce a feed sweep on a size pass or when the remaining
   // allowance cannot absorb the bounded rim and NC rounding uncertainty.
   if(!(p.allowance>rim+guard))return;
   const core=radius-rim;
   if(stock.upper(b,b,core)>a[2]||stock.upper(a,landing,radius,a[2])>a[2])return;
  }
  returns.push({i,span,z:a[2]});
 }
 function transfer(i,a,b){
  const oldEntry=pathEntryHeight(result,i),oldZ=pathRetractHeight(result,i);
  if(oldEntry!==entries[i]||oldZ!==retracts[i])return false;
  approach(i,a,b);
  const floor=stock.upper(b,b,radius),crossing=stock.upper(a,b,radius);
  if(!Number.isFinite(floor)||!Number.isFinite(crossing))return false;
  // Preserve the existing air gap over intact stock and islands.
  // A deep arrival column alone is not proof of a clear XY crossing.
  if(crossing>=top&&(floor>=top||oldZ<top+clearance))return false;
  const entry=floor>=top?oldEntry:ceil(Math.max(floor,b[2],paths[i][0][2])+clearance);
  const z=crossing>=top?oldZ:Math.max(entry,ceil(Math.max(crossing,a[2],paths[i-1].at(-1)[2])+clearance));
  if(entry>oldEntry||z>oldZ||entry>=oldEntry-.0005&&z>=oldZ-.0005)return false;
  if(!bodyClear(a,a,a[2])||!bodyClear(a,b,z)||!bodyClear(b,b,b[2]))return false;
  if(fixtureObstacles){
   const clear=(u,v,kind)=>fixtureObstacles.segmentClear(u,v,0,{vertical:false,kind});
   if(!clear(a,at(a,z),'rapid')||!clear(at(a,z),at(b,z),'rapid')||
      !clear(at(b,z),at(b,entry),'rapid')||!clear(at(b,entry),b,'cut'))return false;
  }
  entries[i]=entry;retracts[i]=z;
  return true;
 }
 let changed=false,last=null;
 for(let i=0;i<=end;i++){
  const row=paths[i],first=round(row[0]);
  if(pathDirectLink(result,i))stock.cut(last,first);
  else if(i&&!result.pathContinuations?.[i]&&!result.pathDirectLinks?.[i]){
   if(transfer(i,last,first))changed=true;
   if(stock.limited())return null;
  }
  if(i===end)break;
  stock.cut(first,first);last=first;
  const arcs=validatedPathArcs(result,i,origin);
  if(arcs.some(arc=>arc.plane&&arc.plane!=='G17'))return null;
  let turn=0;
  for(let j=1;j<row.length;j++){
   const next=round(row[j]),arc=arcs[turn];
   // arc-motion validates a monotone projection of every rounded source
   // chord onto the emitted arc. Erode its sweep by that deviation, so no
   // material between an arc and its chords is mistaken for cleared stock.
   stock.cut(last,next,arc&&j>arc.start?arc.maxDeviation+arcGuard:0);
   if(stock.limited())return null;
   if(j===arc?.end)turn++;
   last=next;
  }
 }
 return changed||returns.length?{entries,retracts,returns}:null;
}

// Every earlier stroke contributes to the stock proof. Bind it to the
// same rounded path inputs used by the simulator and all NC writers.
// A joint program may raise the common safe plane, never lower it.
function transferKey(r){
 const {p,origin}=r;
 return leadFingerprint([leadGeometryKey(p),p.operation,p.tool,p.diameter,p.flute,p.reach,p.shankDiameter,
  p.holderDiameter,p.holderLength,p.feed,p.plunge,p.depth,p.step,p.top,p.allowance,p.meshTolerance,p.resolution,
  p.pathControl,p.marginX,p.marginY,p.leads,origin.position,origin.axes,r.modelSize,r.limits,r.paths,r.pathArcs,
  r.pathDirectLinks,r.pathEntryHeights,r.pathRetractHeights,r.pathContinuations,r.pathSegmentFeeds,r.pathFeeds]);
}
export function rebindContourTransfers(result){
 result.links.transferProof={...result.links.transferProof,key:transferKey(result)};
}
export function assertContourTransfers(result){
 const proof=result.links?.transferProof;
 if(proof&&(result.p.safe<proof.safe||transferKey(result)!==proof.key))throw Error(leadErrors.changed);
}

// Use the same motion estimator as the simulation. Compare the height-only
// candidate first, then the returns against the winning complete cycle.
// The stock proof never borrows removal from a proposed shortcut.
export function optimizeContourTransfers(model,source,obstacles,duration){
 const {p,paths,contours,links}=source;
 if(!contours||!links||p.smoothPath||contours.wallClearance?.active||
    source.limits?.assumesClearedAbove||source.fixtureAvoidance&&!source.fixtureAvoidance.retainedLinks||
    paths.length>10000||paths.reduce((n,row)=>n+row.length,0)>100000)return source;
 const proof=contourTransferHeights(model,source,obstacles);
 if(!proof)return source;
 let best=source,levelReturns=[];
 const original=duration(source);
 let seconds=original;
 const consider=(candidate,returns)=>{
  const trial=duration(candidate);
  if(Number.isFinite(trial)&&trial<seconds-1e-6){best=candidate;seconds=trial;levelReturns=returns;}
 };
 if(proof.entries.some((value,i)=>value!==source.pathEntryHeights[i]||proof.retracts[i]!==source.pathRetractHeights[i]))
  consider({...source,pathEntryHeights:proof.entries,pathRetractHeights:proof.retracts},[]);
 if(proof.returns.length){
  const rows=paths.slice(),entries=best.pathEntryHeights.slice(),retracts=best.pathRetractHeights.slice();
  for(const {i,span} of proof.returns){
   const z=paths[i-1].at(-1)[2],[x,y]=paths[i][0];
   if(span>0)rows[i-1]=[...paths[i-1],[x,y,z]];
   // The three positioning blocks at the boundary now have zero length.
   // Retain the native writer's usual explicit G1 and axial feed for entry.
   entries[i]=retracts[i]=z;
  }
  consider({...best,paths:rows,pathEntryHeights:entries,pathRetractHeights:retracts},proof.returns);
 }
 if(best===source)return source;
 let localRetracts=0,localEntries=0,fullRetracts=1,savedVerticalDistance=0;
 for(let i=1;i<paths.length;i++){
  const direct=pathDirectLink(best,i),z=direct?Math.max(paths[i-1].at(-1)[2],paths[i][0][2]):pathRetractHeight(best,i);
  savedVerticalDistance+=2*(p.safe-z);
  if(direct)continue;
  if(z>=p.safe-.0005)fullRetracts++;
  else if(z>paths[i-1].at(-1)[2]+.0005)localRetracts++;
  if(pathEntryHeight(best,i)<p.safe-.0005)localEntries++;
 }
 const optimization={...contours.optimization,levelReturns,transferSecondsSaved:original-seconds};
 return {...best,links:{...links,localRetracts,localEntries,fullRetracts,savedVerticalDistance,
  method:'progressive-planar-sweep',clearance:(p.meshTolerance??p.resolution)+guard,
  transferProof:{safe:p.safe,key:transferKey(best)}},
  contours:{...contours,optimization}};
}
