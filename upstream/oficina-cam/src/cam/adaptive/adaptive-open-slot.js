// The full orbit stays in air. Its first cutting chord and every later
// chord still need the current stock, previous plane and geometry proofs.
export function openSlotEntry(slot,{radius,orbit,clearance,radialEngagement}){
 const {axis,across,lo,hi,ends}=slot;
 const left=lo+clearance+.001,right=hi-clearance-.001;
 if(!(right>left))return null;
 const count=Math.ceil((right-left)/radialEngagement);
 if(!Number.isSafeInteger(count)||count>20000)return null;
 return ({seeds,runCycles,safe,stock,certifiedAir,snap,seedHeading,opening})=>{
  for(const end of ends){
   const {edge,sign}=end;
   const point=(out,v)=>(axis?[v,edge+sign*out]:[edge+sign*out,v]).map(snap);

   if(runCycles&&right-left>=2*orbit){
    const center=point(radius+orbit+Math.max(.05,radius*.05),(lo+hi)/2);
    const pilot=opening(center,orbit);
    if(pilot&&pilot.ring.every(a=>sign*(a[axis]-edge)>radius+.004))
     runCycles(center,orbit,pilot.ring,seeds);
   }
   // Seed both wall tangents even when the trochoidal front traversed
   // the channel. The end of a translated cycle can leave a corner cusp.
   for(let i=0;i<=count;i++){
    const v=left+(right-left)*i/count;
    const a=point(radius+.01,v),b=a.slice();
    b[across]+=i<count/2?1:-1;
    if(safe(a,a)&&certifiedAir(stock,a,a))seeds.push(seedHeading(a,b));
   }
  }
 };
}

// The selection is a single certified rectangle. Only its proved ends
// continue beyond the stock. Closed ends and both banks retain the entire
// cutter and allowance, even for a diagonal link or a hybrid blend.
export function slotBounds(slot,pad,guard){
 const {axis,ends,min,max}=slot;
 const low=min.slice(),high=max.slice();
 for(const {sign,edge} of ends)(sign<0?low:high)[axis]=edge+sign*(pad+guard);
 return {min:low,max:high};
}
export function slotRoom(slot,pad,guard){
 const {min:low,max:high}=slotBounds(slot,pad,guard);
 return (x,y)=>Math.min(x-low[0],high[0]-x,y-low[1],high[1]-y);
}

// Traverse a fully verified flat slot from air, at most one programmed
// stepover into stock per pass. Return along both banks to clear the cusps
// between alternate strokes. Every main layer repeats the same NC corridor.
export function conventionalSlotRow(slot,{radius,step,guard,round,z,safe}){
 const {axis,lo,hi,ends,length}=slot,{edge,sign}=ends[0];
 const pitch=Math.floor(step*1000),inset=guard+.001;
 if(!(hi-lo>2*inset&&length>=2*inset&&pitch>0))return null;
 const point=(x,v)=>round(axis?[v,x,z]:[x,v,z]);
 const left=lo+inset,right=hi-inset;
 const first=point(edge+sign*(radius+.01),left);
 const far=edge-sign*(length+(ends.length===2?.01:-inset));
 const start=first[axis],finish=point(far,left)[axis];
 // Count whole NC increments from the rounded start. Repeated rounding
 // of nominal half-increments can otherwise enlarge a pitch by 0.001 mm.
 const ticks=Math.round(sign*(start-finish)*1000),count=Math.ceil(ticks/pitch);
 if(!(count>0&&count<=20000))return null;
 const row=[first];
 let v=left;
 for(let i=1;i<=count;i++){
  const x=start-sign*Math.min(i*pitch,ticks)/1000;
  const a=point(x,v);
  if(Math.abs(a[axis]-row.at(-1)[axis])>step+1e-8)return null;
  v=v===left?right:left;
  row.push(a,point(x,v));
 }
 row.push(point(start,v));
 v=v===left?right:left;
 row.push(point(start,v),point(finish,v));
 if(row.some(q=>Math.abs(q[2]-z)>1e-8)||!safe(row))return null;
 return row;
}
