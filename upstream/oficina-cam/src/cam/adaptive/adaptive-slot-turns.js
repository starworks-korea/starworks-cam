import {coverageLedger,sweptStock} from './adaptive-2d.js';
import {proveTurn} from './adaptive-trochoidal.js';

// A narrow, straight, closed channel only. Mesh selections can split one
// straight bank into several edges. Reject diagonals, notches and islands.
export function adaptiveSlotDomain(region,center,radius,clearance){
 const {outer,islands,bounds}=region;
 if(!outer?.length||islands?.length||!bounds)return null;
 const {min,max}=bounds,span=max.map((v,i)=>v-min[i]);
 const along=span[0]>=span[1]?0:1,across=1-along;
 const bank=span[across]/2-clearance,tip=span[along]/2-clearance;
 if(bank<.9*radius||bank>1.1*radius||span[along]<3*span[across]||span[along]>12*span[across])return null;
 if(center.some((v,i)=>Math.abs(v-(max[i]+min[i])/2)>.0005))return null;
 let perimeter=0;
 for(let i=0;i<outer.length;i++){
  const a=outer[i],b=outer[(i+1)%outer.length];
  if(![0,1].some(j=>[min[j],max[j]].some(v=>Math.abs(a[j]-v)<1e-7&&Math.abs(b[j]-v)<1e-7)))return null;
  perimeter+=Math.hypot(b[0]-a[0],b[1]-a[1]);
 }
 if(Math.abs(perimeter-2*(span[0]+span[1]))>1e-6)return null;
 return {along,across,bank,tip};
}

// A private blank contains only the completed level orbit and the verified
// opening spiral. Never infer cleared area from the descending helix or from
// the coordinates of the front seeds. Return one continuous row or nothing.
export function planAdaptiveSlotTurns({region,center,ring,spiral,bounds,grid,radius,clearance,radialEngagement,tolerance,snap,safe,check}){
 const domain=adaptiveSlotDomain(region,center,radius,clearance);
 if(!domain||!ring?.length||spiral.length<2||!ring[0].every((v,i)=>v===spiral[0][i]))return null;
 const {along,across,bank,tip}=domain;
 const initial={stockBounds:bounds},stock=sweptStock(radius,initial,bounds);
 const coverage=coverageLedger(grid,initial,radius,tolerance-grid.h*.4);
 const accept=(a,b)=>{stock.accept(a,b);coverage.accept(a,b);};
 for(let i=0;i<ring.length;i++)accept(ring[i],ring[(i+1)%ring.length]);
 for(let i=1;i<spiral.length;i++)accept(spiral[i-1],spiral[i]);
 const row=[spiral.at(-1)];
 // Like the existing trochoidal proof, charge every rounded chord in order.
 // Nothing from a rejected trial enters the blank or the coverage ledger.
 function prove(points){
  if(!proveTurn([row.at(-1),...points],radius,stock,safe,check))return false;
  for(const b of points){accept(row.at(-1),b);row.push(b);}
  return true;
 }
 const step=radialEngagement/32,arcRadius=radius*1.125;
 if(step<.003||step>tolerance)return null;
 const halfAngle=Math.asin(bank/arcRadius),segments=8;
 const samples=Array.from({length:segments+1},(_,i)=>{
  const angle=(1-2*i/segments)*halfAngle;
  return [arcRadius*Math.cos(angle)+(i===segments?6*step:0),arcRadius*Math.sin(angle)];
 });
 let side=1;
 for(const direction of [1,-1]){
  const point=(x,y)=>{
   const b=[];
   b[along]=snap(center[along]+direction*x,along);
   b[across]=snap(center[across]+y,across);
   return b;
  };
  if(direction<0&&!prove([point(-11*step,side*bank)]))return null;
  // The spiral can leave a different shoulder on each side. Start the
  // first bow inside the observed opening. Then translate it down the
  // channel, reducing its pitch until the whole new front is certified.
  const deep=stock.clear(...point(radius+bank,0));
  let station=bank-arcRadius-(deep?9:17)*step;
  let strokes=0;
  while(strokes<160){
   let found=false;
   for(let j=15;j>=1;j--){
    const next=station+j*step;
    const arc=samples.slice(strokes?1:0).map(([x,y])=>point(Math.min(tip,next+x),side*y));
    if(!prove(arc))continue;
    station=next;side=-side;strokes++;found=true;
    break;
   }
   if(!found)break;
  }
  if(strokes<2||strokes===160||station+arcRadius<tip)return null;
  // Stop short of a full-width bite into an untouched square corner.
  // Approach the side and end walls alternately, halving the remaining
  // setback. Each pair must pass the same proof as a cutting stroke.
  const corner=(x,y)=>point(tip-x,side*(bank-y));
  for(const reverse of [false,true]){
   if(reverse)side=-side;
   for(const d of [radius*.19,4*step,2*step,step,step/2,step/4]){
    const pair=[corner(d,0),corner(0,d)];
    if(!prove(reverse?pair.reverse():pair))return null;
   }
  }
  if(direction<0&&!prove([point(-tip+step,side*bank),point(-tip+step,-side*bank),point(tip-step,-side*bank)]))return null;
 }
 return coverage.complete()?row:null;
}
