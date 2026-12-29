// @ts-check
import {checkModelSize,checkSTLTriangleCount,MODEL_MAX_TRIANGLES} from './model-limits.js';

// Some exporters append padding. A full nonzero record could hide a facet.
function stlPadding(buffer,end){
 const rest=buffer.byteLength-end;
 return rest>=0&&(rest<50||new Uint8Array(buffer,end).every(value=>value===0));
}

function invalid(){
 throw Error('STL inválido ou vazio.');
}

function binaryTriangles(view,count){
 checkSTLTriangleCount(count);
 const triangles=new Array(count);
 for(let i=0;i<count;i++){
  const triangle=new Array(9);
  for(let j=0;j<9;j++){
   const value=view.getFloat32(96+50*i+4*j,true);
   if(!Number.isFinite(value))invalid();
   triangle[j]=value;
  }
  triangles[i]=triangle;
 }
 return triangles;
}

function asciiTriangles(buffer){
 const triangles=[];
 let count=0,vertices=0,triangle=new Array(9);
 let state='outside';
 const point=/^vertex\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)$/i;
 function line(text){
  text=text.trim();
  if(!text)return;
  if(state==='outside'){
   if(!/^solid(?:\s|$)/i.test(text))invalid();
   state='solid';
   return;
  }
  if(state==='solid'){
   if(/^endsolid(?:\s|$)/i.test(text)){
    if(vertices)throw Error('STL incompleto.');
    state='outside';
    return;
   }
   if(/^facet(?:\s|$)/i.test(text)){
    if(vertices)throw Error('STL incompleto.');
    state='loop';
    return;
   }
   // Some existing imports provide vertex triples without facet wrappers.
  }else if(state==='loop'){
   if(!/^outer\s+loop$/i.test(text))invalid();
   state='facet';
   return;
  }else if(state==='endloop'){
   if(!/^endloop$/i.test(text))invalid();
   state='endfacet';
   return;
  }else if(state==='endfacet'){
   if(!/^endfacet$/i.test(text))invalid();
   state='solid';
   return;
  }
  const match=point.exec(text);
  if(!match)throw Error('STL incompleto.');
  for(let i=0;i<3;i++){
   const value=Number(match[i+1]);
   if(!Number.isFinite(value))invalid();
   triangle[vertices*3+i]=value;
  }
  if(++vertices!==3)return;
  vertices=0;
  if(++count<=MODEL_MAX_TRIANGLES){
   triangles.push(triangle);
   triangle=new Array(9);
  }
  // Continue counting excess facets for an exact diagnostic without storing them.
  if(state==='facet')state='endloop';
 }

 // Keep a partial record across UTF-8 chunks, including a split exponent or CRLF.
 // A malformed file without line breaks must not turn into a whole-file string.
 const block=64*1024;
 const decoder=new TextDecoder();
 let pending='';
 for(let offset=0;offset<buffer.byteLength;offset+=block){
  const length=Math.min(block,buffer.byteLength-offset);
  const stream=offset+length<buffer.byteLength;
  const text=pending+decoder.decode(new Uint8Array(buffer,offset,length),{stream});
  if(/[\u0000-\u0008\u000b\u000c\u000e-\u001f\u007f]/.test(text))invalid();
  const lines=text.split(/\r\n?|\n/);
  pending=stream?(lines.pop()??'').trimStart():'';
  if(pending.length>block)pending=pending.trimEnd()+' ';
  if(pending.length>block)invalid();
  for(const record of lines)line(record);
 }
 if(state!=='outside'||vertices)throw Error('STL incompleto.');
 if(!count)invalid();
 checkSTLTriangleCount(count);
 return triangles;
}

export function readSTLTriangles(buffer){
 checkModelSize(buffer.byteLength,'stl');
 const view=new DataView(buffer);
 const count=buffer.byteLength>=84?view.getUint32(80,true):0;
 // A binary header may start with "solid". Trust the count only when it fits.
 if(count>0&&stlPadding(buffer,84+count*50))return binaryTriangles(view,count);
 return asciiTriangles(buffer);
}
