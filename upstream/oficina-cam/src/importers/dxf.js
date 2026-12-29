import {splinePoints,ellipsePoints,closePoints,blockMatrix,composeMatrix,transformEdge} from './dxf-curves.js';

// Model-space DXF in millimetres. Only endpoints within floating-point noise
// (0.0000001 mm) can meet. Longer gaps remain open.
export const DXF_JOIN_TOLERANCE=1e-7;
export const DXF_ARC_TOLERANCE=.002;
export const DXF_UNITS=Object.freeze({in:25.4,ft:304.8,mm:1,cm:10,m:1000,um:.001,km:1e6,yd:914.4,mil:.0254,uin:.0000254,mi:1609344,angstrom:1e-7,nm:1e-6,dm:100,dam:10000,hm:100000,gm:1e12,au:149597870700000,ly:9.4607304725808e18,pc:3.08567758149137e19,usft:1200000/3937,usin:100000/3937,usyd:3600000/3937,usmi:6336000000/3937});
const unitCodes=['','in','ft','mi','mm','cm','m','km','uin','mil','yd','angstrom','nm','um','dm','dam','hm','gm','au','ly','pc','usft','usin','usyd','usmi'];
const tau=2*Math.PI,epsilon=DXF_JOIN_TOLERANCE,dxfCache=new WeakMap();
const DXF_SAMPLE_LIMIT=500000;
const bad=()=>Error('DXF ASCII inválido ou com geometria 2D malformada.');
const dxfLimit=()=>Object.assign(Error('O vetor excede o limite de segmentos.'),{limit:true});
const pointOK=p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite);
const distance=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const onCircle=(c,r,t)=>[c[0]+r*Math.cos(t),c[1]+r*Math.sin(t)];
const modAngle=v=>((v%tau)+tau)%tau;
function dxfArc(a,b,bulge){
 const chord=distance(a,b);
 if(!Number.isFinite(bulge)||!(chord>0))throw bad();
 if(!bulge)return {a,b};
 const d=chord*(1/bulge-bulge)/4;
 const c=[(a[0]+b[0])/2-(b[1]-a[1])*d/chord,(a[1]+b[1])/2+(b[0]-a[0])*d/chord];
 return {a,b,c,r:distance(a,c),t:Math.atan2(a[1]-c[1],a[0]-c[0]),s:4*Math.atan(bulge)};
}
// Curves are reduced to chords in the unit of the drawing. A file without a
// declared unit is read again with the unit chosen in the import dialog.
export function readDXF(text,assumedUnit){
 if(typeof text!=='string'||text.length>8e6||text.includes('\0'))throw bad();
 const lines=text.replace(/^\uFEFF/,'').trimEnd().split(/\r\n|\n|\r/);
 if(lines.length%2)throw bad();
 const groups=[];
 for(let i=0;i<lines.length;i+=2){
  const key=lines[i].trim(),value=lines[i+1].trim();
  if(!/^\d{1,4}$/.test(key))throw bad();
  if(Number(key)!==999)groups.push([Number(key),value]);
 }
 const segments=[],points=[],skipped={},blocks=new Map();let section='',hasEntities=false,unit='',plane=null,i=0,curves=0,references=0;
 const drawn=[];
 const skip=type=>{const label=/^[A-Z][A-Z0-9_]{0,39}$/.test(type)&&!['CONSTRUCTOR','PROTOTYPE','__PROTO__'].includes(type)?type:'OTHER';skipped[label]=(skipped[label]??0)+1;};
 const field=(items,key)=>items.find(pair=>pair[0]===key)?.[1];
 const num=(items,key,fallback)=>{const value=field(items,key);if(value===undefined)return fallback;if(!value||!Number.isFinite(Number(value)))throw bad();return Number(value);};
 const all=(items,key)=>items.filter(pair=>pair[0]===key).map(pair=>num([pair],key));
 const point=(items,x=10,y=20)=>{const p=[num(items,x),num(items,y)];if(!pointOK(p))throw bad();return p;};
 const entity=()=>{
  const type=groups[i++][1],begin=i;
  while(i<groups.length&&groups[i][0]!==0)i++;
  return {type,items:groups.slice(begin,i)};
 };
 // A sequence owns its following records: the vertices of an old polyline
 // or the attributes of a block reference.
 const record=()=>{
  const item=entity();
  if(item.type==='POLYLINE'){
   item.vertices=[];
   while(groups[i]?.[0]===0&&groups[i][1]==='VERTEX'){
    const v=entity().items;item.vertices.push({p:point(v),z:num(v,30,0),bulge:num(v,42,0)});
   }
   if(groups[i]?.[0]!==0||groups[i][1]!=='SEQEND')throw bad();
   entity();
  }else if(item.type==='INSERT'&&num(item.items,66,0)){
   item.attributes=0;
   while(groups[i]?.[0]===0&&groups[i][1]==='ATTRIB'){entity();item.attributes++;}
   if(groups[i]?.[0]===0&&groups[i][1]==='SEQEND')entity();
  }
  return item;
 };
 // Interpret a block only when the drawing refers to it. Unused definitions
 // can hold content that this importer does not understand.
 function blockItems(block){
  if(block.content!==undefined)return block.content;
  const resume=i;i=block.begin;block.content=[];
  try{while(i<block.end)block.content.push(record());}
  catch{block.content=null;}
  finally{i=resume;}
  return block.content;
 }
 const add=(segment,z)=>{
  if(plane!==null&&plane!==z)throw Error('O DXF contém geometria em mais de um plano Z.');
  plane=z;
  if(segments.length>=40000)throw dxfLimit();
  if(!pointOK(segment.a)||!pointOK(segment.b)||(!segment.full&&distance(segment.a,segment.b)===0)||
     segment.c&&(!pointOK(segment.c)||!(segment.r>0)||!Number.isFinite(segment.r)||!Number.isFinite(segment.t)||!(Math.abs(segment.s)>0&&Math.abs(segment.s)<=tau)))throw bad();
  segments.push(segment);
 };
 const tolerance=()=>DXF_ARC_TOLERANCE/(DXF_UNITS[unit||assumedUnit]??1);
 // A closed curve keeps its own ring, exactly like a closed polyline.
 const chain=(points,z,ring)=>{
  curves++;
  if(ring===undefined&&closePoints(points,epsilon))ring=segments.length;
  for(let j=1;j<points.length;j++){
   if(distance(points[j-1],points[j])===0)continue;
   add({a:points[j-1],b:points[j],approximated:true,...(ring===undefined?{}:{ring})},z);
  }
 };
 const ellipse=(data,z,ring)=>{
  const {c,u,v,t,s}=data,ru=Math.hypot(...u),rv=Math.hypot(...v);
  if(Math.abs(ru-rv)<=1e-12*ru&&Math.abs(u[0]*v[0]+u[1]*v[1])<=1e-12*ru*rv){
   const mirror=u[0]*v[1]-u[1]*v[0]<0,start=Math.atan2(u[1],u[0])+(mirror?-t:t),sweep=mirror?-s:s;
   add({a:onCircle(c,ru,start),b:onCircle(c,ru,start+sweep),c,r:ru,t:start,s:sweep,...(Math.abs(s)===tau?{full:true}:{})},z);return true;
  }
  const points=ellipsePoints(data,tolerance());
  if(!points)return false;
  if(Math.abs(s)===tau)points[points.length-1]=points[0].slice();
  chain(points,z,ring);return true;
 };
 // Without a block reference, every native edge is stored as it was read.
 const place=(segment,z,frame)=>{
  if(!frame){add(segment,z);return;}
  const {edge,ellipse:data}=transformEdge(frame.matrix,segment),depth=frame.z+z*frame.sz;
  if(edge)add({...edge,...(segment.ring===undefined?{}:{ring:segment.ring})},depth);
  else if(!ellipse(data,depth,segment.ring))throw bad();
 };
 const planar=items=>num(items,210,0)===0&&num(items,220,0)===0&&Math.abs(num(items,230,1))===1;
 function spline(items){
  const points=[],fit=num(items,74,0);let current;
  for(const pair of items){
   if(pair[0]===10){current={p:[num([pair],10),undefined],z:0};points.push(current);}
   else if(current&&pair[0]===20)current.p[1]=num([pair],20);
   else if(current&&pair[0]===30)current.z=num([pair],30);
  }
  // A definition by fit points alone does not state which curve joins them.
  if(!points.length&&fit>0||points.some(v=>!pointOK(v.p)||v.z!==points[0].z))return null;
  return {z:points[0]?.z??0,shape:{degree:num(items,71),knots:all(items,40),points:points.map(v=>v.p),weights:all(items,41)}};
 }
 function draw(item,frame,level){
  const {type,items}=item,flags=num(items,70,0);
  let vertices=item.vertices??null;
  if(type==='INSERT'){
   for(let n=0;n<(item.attributes??0);n++)skip('ATTRIB');
   const block=blocks.get(field(items,2)?.toUpperCase()),content=block&&blockItems(block);
   const scale=[num(items,41,1),num(items,42,1)],sz=num(items,43,1);
   if(!content||level>=16||num(items,67,0)||num(items,210,0)!==0||num(items,220,0)!==0||num(items,230,1)!==1||
      !scale.every(v=>v&&Number.isFinite(v))||!sz){skip(type);return;}
   const columns=Math.max(1,num(items,70,1)),rows=Math.max(1,num(items,71,1)),at=point(items);
   const angle=num(items,50,0)*Math.PI/180,step=[num(items,44,0),num(items,45,0)];
   if(!Number.isInteger(columns)||!Number.isInteger(rows))throw bad();
   for(let row=0;row<rows;row++)for(let column=0;column<columns;column++){
    if(++references>20000)throw dxfLimit();
    const x=column*step[0],y=row*step[1],c=Math.cos(angle),s=Math.sin(angle);
    const own=blockMatrix({base:block.base,at:[at[0]+c*x-s*y,at[1]+s*x+c*y],scale,angle});
    const depth=num(items,30,0)-block.z*sz;
    const inner={matrix:composeMatrix(frame?.matrix,own),z:(frame?.z??0)+depth*(frame?.sz??1),sz:sz*(frame?.sz??1)};
    for(const child of content)draw(child,inner,level+1);
   }
   return;
  }
  if(type==='SPLINE'||type==='ELLIPSE'){
   if(num(items,67,0)||num(items,39,0)!==0||!planar(items)){skip(type);return;}
   if(type==='ELLIPSE'){
    const c=point(items),major=point(items,11,21),ratio=num(items,40),z=num(items,30,0);
    if(num(items,31,0)!==0||!(ratio>0)||!(Math.hypot(...major)>0)){skip(type);return;}
    const side=num(items,230,1),t=num(items,41,0),end=num(items,42,tau),s=Math.abs(end-t)>=tau-1e-9?tau:modAngle(end-t);
    if(!(s>0)){skip(type);return;}
    const data={c,u:major,v:[-major[1]*ratio*side,major[0]*ratio*side],t,s};
    if(frame){
     const m=frame.matrix,linear=([x,y])=>[m[0]*x+m[2]*y,m[1]*x+m[3]*y],origin=linear(c);
     data.c=[origin[0]+m[4],origin[1]+m[5]];data.u=linear(data.u);data.v=linear(data.v);
    }
    if(!ellipse(data,frame?frame.z+z*frame.sz:z))skip(type);
    return;
   }
   const curve=spline(items);
   if(curve&&frame)curve.shape.points=curve.shape.points.map(p=>{const m=frame.matrix;return [m[0]*p[0]+m[2]*p[1]+m[4],m[1]*p[0]+m[3]*p[1]+m[5]];});
   const points=curve&&splinePoints(curve.shape,tolerance());
   if(!points||points.length<2||points.every(p=>distance(p,points[0])===0)){skip(type);return;}
   chain(points,frame?frame.z+curve.z*frame.sz:curve.z);return;
  }
  if(type==='POINT'){
   if(num(items,67,0)||num(items,39,0)||!planar(items)){skip(type);return;}
   if(points.length>=40000)throw dxfLimit();
   const [x,y]=point(items),m=frame?.matrix,z=num(items,30,0);
   const xy=m?[m[0]*x+m[2]*y+m[4],m[1]*x+m[3]*y+m[5]]:[x,y];
   points.push({xy,z:frame?frame.z+z*frame.sz:z});
   return;
  }
  if(!['LINE','ARC','CIRCLE','POLYLINE','LWPOLYLINE'].includes(type)||num(items,67,0)||
     num(items,210,0)!==0||num(items,220,0)!==0||num(items,230,1)!==1||num(items,39,0)!==0||type==='POLYLINE'&&(flags&126)){
   skip(type);return;
  }
  if(type==='LINE'){
   if(num(items,30,0)!==num(items,31,0)){skip(type);return;}
   place({a:point(items),b:point(items,11,21)},num(items,30,0),frame);return;
  }
  if(type==='CIRCLE'||type==='ARC'){
   const c=point(items),r=num(items,40),full=type==='CIRCLE',t=full?0:num(items,50)*Math.PI/180,s=full?tau:modAngle(num(items,51)*Math.PI/180-t);
   place({a:onCircle(c,r,t),b:onCircle(c,r,t+s),c,r,t,s,...(full?{full:true}:{})},num(items,30,0),frame);return;
  }
  if(type==='LWPOLYLINE'){
   vertices=[];let v;
   for(const pair of items){
    if(pair[0]===10){v={p:[num([pair],10),undefined],z:0,bulge:0};vertices.push(v);}
    else if(v&&pair[0]===20)v.p[1]=num([pair],20);
    else if(v&&pair[0]===30)v.z=num([pair],30);
    else if(v&&pair[0]===42)v.bulge=num([pair],42);
   }
   if(num(items,90)!==vertices.length)throw bad();
  }
  if(vertices.length<2||vertices.some(v=>!pointOK(v.p)))throw bad();
  if(vertices.some(v=>v.z!==vertices[0].z)){skip(type);return;}
  vertices=vertices.slice();
  // An explicit closed polyline can also repeat its start as the last vertex.
  if((flags&1)&&distance(vertices[0].p,vertices.at(-1).p)===0)vertices.pop();
  const ring=flags&1?segments.length:null;
  for(let j=0,n=vertices.length-(flags&1?0:1);j<n;j++){
   const segment=dxfArc(vertices[j].p,vertices[(j+1)%vertices.length].p,vertices[j].bulge);
   if(ring!==null)segment.ring=ring;
   place(segment,num(items,type==='LWPOLYLINE'?38:30,0)+vertices[j].z,frame);
  }
 }
 let block=null;
 while(i<groups.length){
  const [code,value]=groups[i];
  if(code===0&&value==='SECTION'){
   if(groups[i+1]?.[0]!==2||section)throw bad();
   section=groups[i+1][1];hasEntities||=section==='ENTITIES';i+=2;continue;
  }
  if(code===0&&value==='ENDSEC'){section='';block=null;i++;continue;}
  if(section==='HEADER'&&code===9&&value==='$INSUNITS'){
   if(groups[i+1]?.[0]===70){const id=Number(groups[i+1][1]);unit=unitCodes[id]??'';}i++;continue;
  }
  if(section==='BLOCKS'&&code===0){
   if(value==='BLOCK'){
    const {items}=entity(),name=field(items,2),at=[10,20,30].map(key=>Number(field(items,key)??0));
    block=name&&at.every(Number.isFinite)?{base:at.slice(0,2),z:at[2],begin:i,end:i}:null;
    if(block)blocks.set(name.toUpperCase(),block);
   }else if(value==='ENDBLK'){if(block)block.end=i;block=null;entity();}
   else entity();
   continue;
  }
  if(section!=='ENTITIES'||code!==0){i++;continue;}
  drawn.push(record());
 }
 // Native edges fix the plane of the drawing. A curve or block that does not
 // fit it is left out and listed, without discarding the rest of the file.
 const extended=item=>['SPLINE','ELLIPSE','INSERT'].includes(item.type);
 for(const item of drawn)if(!extended(item))draw(item,null,0);
 for(const item of drawn)if(extended(item)){
  const before={count:segments.length,points:points.length,plane,curves,skipped:{...skipped}};
  try{draw(item,null,0);}
  catch(error){
   if(error.limit)throw error;
   points.length=before.points;
   segments.length=before.count;plane=before.plane;curves=before.curves;
   for(const key of Object.keys(skipped))delete skipped[key];
   Object.assign(skipped,before.skipped);skip(item.type);
  }
 }
 if(!hasEntities||section||groups.at(-1)?.[0]!==0||groups.at(-1)?.[1]!=='EOF')throw bad();
 if(!segments.length)throw Error('O DXF não contém geometria 2D suportada.'+(Object.keys(skipped).length?' Entidades ignoradas: '+Object.keys(skipped).join(', '):''));
 const sketchPoints=[];
 for(const {xy,z} of points){
  if(z===plane&&pointOK(xy))sketchPoints.push(xy);
  else skip('POINT');
 }
 return {segments,unit,skipped,nativeLines:true,...(sketchPoints.length?{sketchPoints}:{}),...(curves?{curves}:{})};
}
export function dxfBounds(segments){
 const min=[Infinity,Infinity],max=[-Infinity,-Infinity];
 const include=p=>p.forEach((v,j)=>{min[j]=Math.min(v,min[j]);max[j]=Math.max(v,max[j]);});
 for(const edge of segments){
  const {a,b,c,r,t,s}=edge;include(a);include(b);
  if(c)for(let i=0;i<4;i++){
   const u=i*Math.PI/2;
   if(modAngle((u-t)*Math.sign(s))<=Math.abs(s)+1e-12)include(onCircle(c,r,u));
  }
 }
 return {min,max,size:max.map((value,i)=>value-min[i])};
}
export function dxfDimensions(parsed,unit){
 const factor=DXF_UNITS[unit];
 if(!factor||!Object.hasOwn(DXF_UNITS,unit))return null;
 return dxfBounds(parsed.segments).size.map(v=>v*factor);
}
export function prepareDXFDrawing(parsed,{unit,thickness,name}){
 const factor=Object.hasOwn(DXF_UNITS,unit)&&DXF_UNITS[unit];
 if(!factor)throw Error('Escolha a unidade do DXF.');
 if(parsed.unit&&parsed.unit!==unit)throw Error('A unidade declarada no DXF deve ser mantida.');
 const {min}=dxfBounds(parsed.segments),place=p=>p.map((v,i)=>(v-min[i])*factor);
 const segments=parsed.segments.map(({a,b,c,r,t,s,full,ring,approximated})=>({
  a:place(a),b:place(b),...(c?{c:place(c),r:r*factor,t,s}:{}),...(full?{full:true}:{}),
  ...(ring===undefined?{}:{ring}),...(approximated?{approximated:true}:{}),
  ...(!c&&!approximated&&parsed.nativeLines===true?{native:true}:{})
 }));
 const vectors=parsed.vectorPaths?{sourceFormat:parsed.sourceFormat,vectorPaths:parsed.vectorPaths}:{};
 const sketchPoints=parsed.sketchPoints?.map(place);
 return validateDXFDrawing({name,unit,thickness,...vectors,originMM:min.map(v=>v*factor),segments,sketchPoints});
}
export function validateDXFDrawing(input){
 if(!input||typeof input.name!=='string'||!input.name.trim()||input.name.length>255||!Object.hasOwn(DXF_UNITS,input.unit)||!pointOK(input.originMM)||
    !Number.isFinite(input.thickness)||input.thickness<.001||input.thickness>2000||!Array.isArray(input.segments)||!input.segments.length||input.segments.length>40000)throw bad();
 const segments=input.segments.map(({a,b,c,r,t,s,full,ring,approximated,native},index)=>{
  if(ring!==undefined&&(!Number.isInteger(ring)||ring<0||ring>index||full))throw bad();
  if(approximated!==undefined&&(approximated!==true||c))throw bad();
  if(native!==undefined&&(native!==true||approximated||c||input.sourceFormat!==undefined))throw bad();
  const identity={...(ring===undefined?{}:{ring}),...(approximated?{approximated:true}:{}),...(native?{native:true}:{})};
  if(!pointOK(a)||!pointOK(b)||[...a,...b].some(v=>Math.abs(v)>2000.001)||(!full&&distance(a,b)===0))throw bad();
  if(!c){if(full)throw bad();return {a:a.slice(),b:b.slice(),...identity};}
  if(!pointOK(c)||!(r>0&&r<=1e8)||!Number.isFinite(t)||!(Math.abs(s)>0&&Math.abs(s)<=tau)||
     (full&&Math.abs(s)!==tau)||distance(a,onCircle(c,r,t))>epsilon||distance(b,onCircle(c,r,t+s))>epsilon)throw bad();
  return {a:a.slice(),b:b.slice(),c:c.slice(),r,t,s,...(full?{full:true}:{}),...identity};
 });
 const {size,min}=dxfBounds(segments);
 if(size.some(v=>!Number.isFinite(v)||v<0||v>2000.000001)||size.every(v=>v<.001)||min.some(v=>Math.abs(v)>epsilon))throw Error('Dimensões DXF fora dos limites do CAM.');
 const drawing={name:input.name,unit:input.unit,thickness:input.thickness,originMM:input.originMM.slice(),segments};
 if(input.sketchPoints!==undefined){
  const list=input.sketchPoints;
  if(!Array.isArray(list)||list.length>40000||input.sourceFormat!==undefined)throw bad();
  drawing.sketchPoints=list.map(p=>{
   if(!pointOK(p)||p.some(v=>Math.abs(v)>1e8))throw bad();
   return p.slice();
  });
 }
 if(input.sourceFormat!==undefined||input.vectorPaths!==undefined){
  if(!['svg','bitmap'].includes(input.sourceFormat)||!Array.isArray(input.vectorPaths)||input.vectorPaths.length>segments.length)throw bad();
  let cursor=0;
  drawing.vectorPaths=input.vectorPaths.map(({first,count,closed,group,rule,approximated})=>{
   if(approximated!==undefined&&approximated!==true||first!==cursor||!Number.isInteger(count)||count<1||first+count>segments.length||typeof closed!=='boolean'||!Number.isSafeInteger(group)||group<0||!['nonzero','evenodd','none'].includes(rule))throw bad();
   for(let i=first+1;i<first+count;i++)if(distance(segments[i-1].b,segments[i].a)>epsilon)throw bad();
   if(closed&&distance(segments[first].a,segments[first+count-1].b)>epsilon)throw bad();
   cursor+=count;return {first,count,closed,group,rule,...(approximated?{approximated:true}:{})};
  });
  if(cursor!==segments.length)throw bad();
  drawing.sourceFormat=input.sourceFormat;
 }
 return drawing;
}
export function dxfStockModel(drawing){
 return {dxf:drawing,triangles:[],size:[...dxfBounds(drawing.segments).size.map(v=>Math.max(.001,v)),drawing.thickness],orientation:[0,0,0]};
}
function dxfArcSteps(r,s){
 const angle=Math.min(.15,4*Math.asin(Math.sqrt(Math.min(1,DXF_ARC_TOLERANCE/(2*r)))));
 return Math.max(1,Math.ceil(Math.abs(s)/angle));
}
function dxfSampleEdge(edge){
 const {a,b,c,r,t,s}=edge;
 if(!c)return [a,b];
 const n=dxfArcSteps(r,s);
 if(n>12000)throw Error('Curva DXF extensa demais.');
 return Array.from({length:n+1},(_,i)=>i===0?a:i===n?b:onCircle(c,r,t+s*i/n));
}
function dxfDrillCircle(arcs){
 const {c,r,s}=arcs[0]?.[0]??{};
 if(!c)return null;
 const direction=Math.sign(s*arcs[0][1]);
 let sweep=0;
 for(const [edge,sign] of arcs){
  if(!edge.c||distance(c,edge.c)>epsilon||Math.abs(r-edge.r)>epsilon||Math.sign(edge.s*sign)!==direction)return null;
  sweep+=Math.abs(edge.s);
 }
 return Math.abs(sweep-2*Math.PI)<=1e-7?{center:c,radius:r}:null;
}
export function dxfPaths(drawing){
 const cached=dxfCache.get(drawing);if(cached)return cached;
 const edges=drawing.segments;
 if(edges.reduce((count,edge)=>count+(edge.c?dxfArcSteps(edge.r,edge.s)+1:2),0)>DXF_SAMPLE_LIMIT)throw Error('O DXF tem curvas demais para visualizar.');
 if(drawing.vectorPaths){
  const paths=drawing.vectorPaths.map(({first,count,closed,group,rule,approximated})=>{
   const segmentIds=Array.from({length:count},(_,i)=>first+i),points=[];
   for(const id of segmentIds)points.push(...dxfSampleEdge(edges[id]).slice(0,-1));
   points.push(closed?points[0]:edges[first+count-1].b);
   const circle=closed&&dxfDrillCircle(segmentIds.map(id=>[edges[id],1]));
   return {id:first,kind:closed?'closed':'open',segmentIds,chains:[points],group,rule,approximated,...(circle?{circle}:{})};
  });
  dxfCache.set(drawing,paths);return paths;
 }
 const nodes=[],buckets=new Map(),links=[],paths=[],visited=new Set(),rings=new Map();
 const nodeFor=p=>{
  const ix=Math.floor(p[0]/epsilon),iy=Math.floor(p[1]/epsilon),hits=[];
  for(let x=ix-1;x<=ix+1;x++)for(let y=iy-1;y<=iy+1;y++)for(const id of buckets.get(x+','+y)??[])if(distance(nodes[id].point,p)<=epsilon)hits.push(id);
  if(hits.length){if(hits.length>1)for(const id of hits)nodes[id].ambiguous=true;return hits[0];}
  const id=nodes.length,key=ix+','+iy;
  nodes.push({point:p,edges:[],ambiguous:false});
  if(!buckets.has(key))buckets.set(key,[]);
  buckets.get(key).push(id);return id;
 };
 edges.forEach((edge,i)=>{
  if(edge.full){visited.add(i);paths.push({id:i,kind:'closed',segmentIds:[i],chains:[dxfSampleEdge(edge)],circle:{center:edge.c,radius:edge.r}});return;}
  // Keep closed polyline entities distinct even if two drawings share a vertex.
  if(edge.ring!==undefined){
   visited.add(i);
   if(!rings.has(edge.ring))rings.set(edge.ring,[]);
   rings.get(edge.ring).push(i);return;
  }
  const a=nodeFor(edge.a),b=nodeFor(edge.b);links[i]=[a,b];nodes[a].edges.push(i);nodes[b].edges.push(i);
 });
 for(const [id,indices] of rings){
  const chains=indices.map(index=>dxfSampleEdge(edges[index]));
  const closed=id===indices[0]&&indices.length>=2&&indices.every((index,i)=>distance(edges[index].b,edges[indices[(i+1)%indices.length]].a)<=epsilon);
  if(!closed){paths.push({id:indices[0],kind:'open',segmentIds:indices,chains});continue;}
  const points=chains.flatMap(chain=>chain.slice(0,-1));
  if(points.length>160000)throw Error('O perfil DXF tem segmentos demais.');
  const drillCircle=dxfDrillCircle(indices.map(index=>[edges[index],1]));
  points.push(points[0]);paths.push({id,kind:'closed',segmentIds:indices,chains:[points],...(drillCircle?{drillCircle}:{})});
 }
 for(let i=0;i<edges.length;i++){
  if(visited.has(i))continue;
  const component=[i],vertexIds=new Set();visited.add(i);
  for(let j=0;j<component.length;j++)for(const node of links[component[j]]){
   if(vertexIds.has(node))continue;
   vertexIds.add(node);
   for(const other of nodes[node].edges)if(!visited.has(other)){visited.add(other);component.push(other);}
  }
  const kind=[...vertexIds].some(id=>nodes[id].edges.length>2||nodes[id].ambiguous)?'branched':[...vertexIds].some(id=>nodes[id].edges.length!==2)?'open':'closed';
  if(kind==='branched'){paths.push({id:i,kind,segmentIds:component,chains:component.map(id=>dxfSampleEdge(edges[id]))});continue;}
  const points=[],arcs=[];let node=kind==='open'?[...vertexIds].find(n=>nodes[n].edges.length===1):links[i][0];
  let id=kind==='open'?nodes[node].edges[0]:i;
  for(let j=0;j<component.length;j++){
   const [a,b]=links[id],samples=dxfSampleEdge(edges[id]);
   if(a!==node)samples.reverse();
   arcs.push([edges[id],a===node?1:-1]);
   points.push(...samples.slice(0,-1));node=a===node?b:a;
   id=nodes[node].edges.find(other=>other!==id);
  }
  if(points.length>160000)throw Error('O perfil DXF tem segmentos demais.');
  if(points.length)points.push(kind==='closed'?points[0]:nodes[node].point);
  const drillCircle=kind==='closed'&&dxfDrillCircle(arcs);
  paths.push({id:i,kind,segmentIds:component,chains:[points],...(drillCircle?{drillCircle}:{})});
 }
 paths.sort((a,b)=>a.id-b.id);
 dxfCache.set(drawing,paths);return paths;
}

const traceCache=new WeakMap();
export function dxfTracePaths(drawing){
 const cached=traceCache.get(drawing);if(cached)return cached;
 const paths=dxfPaths(drawing),segments=[],byId=new Map();
 for(const path of paths){
  if(path.kind!=='branched')byId.set(path.id,path);
  if(path.segmentIds.length===1){segments.push(path);continue;}
  for(const index of path.segmentIds){
   const segment={id:'s'+index,parentId:path.id,kind:'open',chains:[dxfSampleEdge(drawing.segments[index])]};
   segments.push(segment);byId.set(segment.id,segment);
  }
 }
 const result={segments,byId};traceCache.set(drawing,result);return result;
}
