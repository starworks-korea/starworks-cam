// @ts-check
// Exact curve definitions of a DXF are reduced to chords within a proven
// distance. Every other CAM module only receives lines and circular arcs.
const distance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const middle=(a,b)=>a.map((v,i)=>(v+b[i])/2);
const project=([x,y,w])=>[x/w,y/w];
const MAX_POINTS=40000;
const tooMany=()=>Object.assign(Error('O vetor excede o limite de segmentos.'),{limit:true});

function chordDistance(p,a,b){
 const dx=b[0]-a[0],dy=b[1]-a[1],n=dx*dx+dy*dy;
 const t=n?Math.min(1,Math.max(0,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/n)):0;
 return Math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy);
}

// Boehm knot insertion on homogeneous points. It never changes the curve.
function insertKnot(points,knots,degree,value){
 let span=degree;
 while(span<points.length-1&&knots[span+1]<=value)span++;
 const next=[];
 for(let i=0;i<=points.length;i++){
  if(i<=span-degree)next.push(points[i]);
  else if(i>span)next.push(points[i-1]);
  else{
   const width=knots[i+degree]-knots[i],t=width>0?(value-knots[i])/width:0;
   next.push(points[i].map((v,k)=>points[i-1][k]*(1-t)+v*t));
  }
 }
 const position=knots.findIndex(knot=>knot>value);
 const inserted=knots.slice();
 inserted.splice(position<0?knots.length:position,0,value);
 return {points:next,knots:inserted};
}

// With positive weights, a rational Bezier piece stays inside the convex hull
// of its projected control points. Their distance to a chord bounds the error.
function flattenPiece(points,tolerance,output,level=0){
 const flat=points.map(project),a=flat[0],b=flat.at(-1);
 if(flat.every(p=>chordDistance(p,a,b)<=tolerance)){
  if(output.length>=MAX_POINTS)throw tooMany();
  output.push(b);return;
 }
 if(level>40)throw tooMany();
 const left=[points[0]],right=[points.at(-1)];
 for(let row=points;row.length>1;){
  row=row.slice(1).map((p,i)=>middle(row[i],p));
  left.push(row[0]);right.unshift(row.at(-1));
 }
 flattenPiece(left,tolerance,output,level+1);
 flattenPiece(right,tolerance,output,level+1);
}

// Returns null for data that does not define a usable curve.
export function splinePoints({degree,knots,points,weights=[]},tolerance){
 if(!Number.isInteger(degree)||degree<1||degree>12||points.length<=degree||points.length>MAX_POINTS||
    knots.length!==points.length+degree+1||knots.some((v,i)=>!Number.isFinite(v)||i>0&&v<knots[i-1])||
    weights.length&&weights.length!==points.length||weights.some(w=>!(w>0)||!Number.isFinite(w)))return null;
 const start=knots[degree],end=knots[points.length];
 if(!(end>start))return null;
 let curve={knots,points:points.map(([x,y],i)=>{const w=weights[i]??1;return [x*w,y*w,w];})};
 const inside=[...new Set(knots.filter(v=>v>=start&&v<=end))];
 if(inside.length*degree>MAX_POINTS)throw tooMany();
 for(const value of inside){
  // The curve splits at a knot of full multiplicity. An unclamped or
  // periodic definition also needs one at each end of its domain.
  for(let count=curve.knots.filter(v=>v===value).length;count<degree;count++)
   curve=insertKnot(curve.points,curve.knots,degree,value);
 }
 const output=[];
 for(let i=0;i<inside.length-1;i++){
  // The last copy of the opening knot locates the first control point.
  const first=curve.knots.lastIndexOf(inside[i])-degree,piece=curve.points.slice(first,first+degree+1);
  if(first<0||piece.length!==degree+1)return null;
  const from=project(piece[0]);
  if(!output.length)output.push(from);
  else if(distance(output.at(-1),from)>tolerance)return null;
  flattenPiece(piece,tolerance,output);
 }
 return output;
}

// c + u*cos(t) + v*sin(t). The second derivative never exceeds |u| + |v|,
// so a step h leaves a sagitta of at most h*h/8 times that sum.
export function ellipsePoints({c,u,v,t,s},tolerance){
 const reach=Math.hypot(...u)+Math.hypot(...v);
 if(!(reach>0)||!Number.isFinite(reach)||!Number.isFinite(t)||!(Math.abs(s)>0&&Math.abs(s)<=2*Math.PI))return null;
 let steps=Math.max(1,Math.ceil(Math.abs(s)/Math.min(Math.PI/8,Math.sqrt(8*tolerance/reach))));
 // Four equal quarters keep the drawn size exact when the axes are aligned.
 if(Math.abs(s)===2*Math.PI)steps=4*Math.ceil(steps/4);
 if(steps>MAX_POINTS)throw tooMany();
 return Array.from({length:steps+1},(_,i)=>{
  const angle=t+s*i/steps,cos=Math.cos(angle),sin=Math.sin(angle);
  return [c[0]+u[0]*cos+v[0]*sin,c[1]+u[1]*cos+v[1]*sin];
 });
}

// The endpoints of a full turn or of a closed spline may differ by rounding.
export function closePoints(points,epsilon){
 if(points.length>3&&distance(points[0],points.at(-1))<=epsilon){points[points.length-1]=points[0].slice();return true;}
 return false;
}

// Block references. A row holds the linear part and the translation.
export function blockMatrix({base,at,scale,angle}){
 const c=Math.cos(angle),s=Math.sin(angle),[sx,sy]=scale;
 const m=[c*sx,s*sx,-s*sy,c*sy];
 return [...m,at[0]-m[0]*base[0]-m[2]*base[1],at[1]-m[1]*base[0]-m[3]*base[1]];
}
export function composeMatrix(a,b){
 if(!a)return b;
 return [a[0]*b[0]+a[2]*b[1],a[1]*b[0]+a[3]*b[1],a[0]*b[2]+a[2]*b[3],a[1]*b[2]+a[3]*b[3],
  a[0]*b[4]+a[2]*b[5]+a[4],a[1]*b[4]+a[3]*b[5]+a[5]];
}
export const applyMatrix=(m,[x,y])=>[m[0]*x+m[2]*y+m[4],m[1]*x+m[3]*y+m[5]];

// A uniform scale, rotation or mirror keeps a circular arc exact. Any other
// block scale turns it into an ellipse, returned by its two conjugate radii.
export function transformEdge(m,edge){
 const a=applyMatrix(m,edge.a),b=applyMatrix(m,edge.b);
 if(!edge.c)return {edge:{a,b}};
 const {r,t,s,full}=edge,c=applyMatrix(m,edge.c),sx=Math.hypot(m[0],m[1]),sy=Math.hypot(m[2],m[3]);
 const similar=Math.abs(sx-sy)<=1e-12*Math.max(sx,sy)&&Math.abs(m[0]*m[2]+m[1]*m[3])<=1e-12*sx*sy;
 if(!similar)return {ellipse:{c,u:[m[0]*r,m[1]*r],v:[m[2]*r,m[3]*r],t,s}};
 const turn=Math.atan2(m[1],m[0]),mirror=m[0]*m[3]-m[1]*m[2]<0;
 const radius=sx*r,start=mirror?turn-t:turn+t,sweep=mirror?-s:s;
 return {edge:{a,b,c,r:radius,t:start,s:sweep,...(full?{full:true}:{})}};
}
