// Intersect the actual rounded cutter sweeps with each stock face. A narrow
// strip at an opening can fall between grid columns, or inside the permitted
// area fringe. Require the full line between the two wall allowances too.
export function createOpenEndCoverage(slot,radius,allowance,tolerance){
 const {axis,across,lo,hi,ends}=slot,reach=radius+tolerance;
 const sections=ends.map(({edge})=>({edge,gaps:[[lo+allowance,hi-allowance]]}));
 function accept(a,b){
  for(const {edge,gaps} of sections){
   if(!gaps.length)continue;
   const x=a[axis]-edge,y=a[across],u=b[axis]-edge,v=b[across];
   if(Math.min(x,u)>reach||Math.max(x,u)<-reach)continue;
   // A capsule is convex. Its section spans the extreme intersections
   // of the two end disks and the two common tangent segments.
   let left=Infinity,right=-Infinity;
   for(const [offset,center] of [[x,y],[u,v]])if(Math.abs(offset)<=reach){
    const half=Math.sqrt(reach*reach-offset*offset);
    left=Math.min(left,center-half);right=Math.max(right,center+half);
   }
   const dx=u-x,dy=v-y;
   if(dx!==0){
    const scale=reach/Math.hypot(dx,dy);
    for(const s of [-scale,scale]){
     const t=(dy*s-x)/dx;
     if(t<0||t>1)continue;
     const hit=y+dx*s+dy*t;
     left=Math.min(left,hit);right=Math.max(right,hit);
    }
   }
   if(!(left<right))continue;
   for(let j=gaps.length-1;j>=0;j--){
    const [low,high]=gaps[j];
    if(right<=low)continue;
    if(left>=high)break;
    const keepLeft=left>low+1e-9,keepRight=right<high-1e-9;
    if(keepLeft&&keepRight)gaps.splice(j,1,[low,left],[right,high]);
    else if(keepLeft)gaps[j][1]=left;
    else if(keepRight)gaps[j][0]=right;
    else gaps.splice(j,1);
   }
  }
 }
 return {accept,complete:()=>sections.every(section=>!section.gaps.length)};
}

export function openEndsCovered(slot,paths,radius,allowance,tolerance,z){
 const coverage=createOpenEndCoverage(slot,radius,allowance,tolerance);
 for(const row of paths)for(let i=1;i<row.length;i++){
  const a=row[i-1],b=row[i];
  if(a[2]===z&&b[2]===z)coverage.accept(a,b);
 }
 return coverage.complete();
}
