// @ts-check

// Work in integer microns from the two limiting tool-centre lines.
// On each traverse approach one wall and give ground along the other.
// A single sector near the end predicts a promising slope. Only the
// caller's full stock and geometry checks can authorize a chord. Scale
// the step with the diagonal gap, keeping the last micron for rounding.
function traverse(p,axis,probe,radius,limit){
 const step=Math.min(64,p[axis]-1,Math.max(5,Math.floor((p[0]+p[1])/10)));
 if(step<1)return null;
 let best=null;
 let slope=4;
 function propose(dx,dy){
  const q=p.slice();
  q[axis]-=dx;
  q[1-axis]+=dy;
  if(q[1-axis]<0)return false;
  const angle=Math.atan2(dx,dy)-(limit+.5)*Math.PI/180;
  const length=Math.hypot(dx,dy);
  const half=.5/Math.ceil(length/27);
  const sample=q.slice();
  sample[axis]+=dx*half-1000*radius*Math.cos(angle);
  sample[1-axis]-=dy*half+1000*radius*Math.sin(angle);
  if(!probe(sample,2*radius*Math.sin(Math.PI/720)+length*half/1000))return false;
  best=q;
  slope=dy/dx;
  return true;
 }
 let lo=-1;
 let hi=4*step;
 while(hi-lo>1){
  const mid=Math.floor((lo+hi)/2);
  if(propose(step,mid))hi=mid;
  else lo=mid;
 }
 // A shorter chord can realize a shallower slope after output rounding.
 for(let dx=Math.min(8,step-1);dx>0;dx--)propose(dx,Math.ceil(slope*dx-1e-9)-1);
 return best;
}

export function repairPlanarCorners({bounds,clearance,grid,coverage,stock,radius,angle,tolerance,snap,safe,check,emit,progress}){
 const fringe=coverage.stranded(20000);
 if(!fringe.length)return;
 for(const sx of [1,-1])for(const sy of [1,-1]){
  const sign=[sx,sy];
  const origin=sign.map((s,i)=>snap((s>0?bounds.min:bounds.max)[i]+s*clearance,i));
  const local=point=>origin.map((v,i)=>Math.round(1000*sign[i]*(point[i]-v)));
  const world=p=>origin.map((v,i)=>v+sign[i]*p[i]/1000);
  const probe=(p,m)=>stock.certifies(...world(p),m);
  const targets=fringe.filter(id=>local(grid.point(id)).every(x=>x<=radius*250));
  const needed=()=>targets.some(id=>coverage.requires(id)===2);
  if(!needed())continue;
  // Resume at a previously cut endpoint, never at a raster sample.
  let distance=radius*500;
  let start;
  for(const {a,dx,dy} of stock.nearbySweeps(origin)){
   for(const point of [a,[a[0]+dx,a[1]+dy]]){
    const [x,y]=local(point);
    if(x<0||y<0||x+y>=distance)continue;
    const from=world([x,y]).map(snap);
    if(!stock.coversAxis(from,from)||!safe(from,from))continue;
    distance=x+y;
    start=from;
   }
  }
  if(!start)continue;
  const row=[start];
  let p=local(start);
  function cut(q){
   const a=row.at(-1);
   const b=world(q).map(snap);
   if(!safe(a,b)||!check(stock,a,b))return false;
   stock.accept(a,b);
   coverage.accept(a,b);
   row.push(b);
   p=q;
   distance=Math.min(distance,p[0]+p[1]);
   return true;
  }
  // The diagonal can fall between raster samples. In the stopping
  // heuristic reserve the larger of the two planners' wall offsets
  // (4 microns per axis). The ledger still decides completion.
  const done=()=>distance<=1000*tolerance*Math.SQRT2-8&&!needed();
  let stalled=0;
  for(let pass=0;pass<18&&!done();pass++){
   progress?.();
   const prior=distance;
   const axis=pass%2;
   for(let i=0;i<128;i++){
    const q=traverse(p,axis,probe,radius,Math.floor(angle+1e-8));
    if(!q||!cut(q))break;
   }
   // Near a wall a full traverse can stall. Two short opposing cuts
   // can advance the next starting point by one export unit. The
   // return slopes 3/2 and 6/4 keep that approach tangential.
   if(pass<6||p[axis]!==1||p[1-axis]>radius*32)continue;
   for(let i=0;i<32&&!done();i++){
    const next=p.slice();
    next[1-axis]--;
    if(next[1-axis]<7)break;
    const turn=dx=>{
     const q=p.slice();
     q[axis]+=dx;
     q[1-axis]-=1+1.5*dx;
     return cut(q);
    };
    if(!(turn(2)||turn(4))||!cut(next))break;
   }
   stalled=prior===distance?stalled+1:0;
   if(stalled>=3)break;
  }
  if(row.length>1)emit(row);
 }
}
