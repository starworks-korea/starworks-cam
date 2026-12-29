// @ts-check
// Source size is independent of the embedded f64 mesh (96 Base64 bytes per
// triangle). STEP keeps its source data in the project. STL stores only its size.
export const MODEL_MAX_BYTES=25*1024*1024;
export const STL_MAX_BYTES=128*1024*1024;
export const MODEL_MAX_TRIANGLES=500000;
export const OBJ_MAX_TRIANGLES=250000;
export const RELIEF_MAX_TRIANGLES=250000;
export const CAD_MAX_TRIANGLES=250000;

// Local STL sources have no format field. The relief editor also omits
// that field but keeps its own mesh budget.
export function sourceMaxTriangles(source){
 if(source?.reliefEditor||source?.format==='image')return RELIEF_MAX_TRIANGLES;
 if(source?.format==='obj')return OBJ_MAX_TRIANGLES;
 if(source?.step||source?.format==='step'||source?.format==='iges')return CAD_MAX_TRIANGLES;
 return MODEL_MAX_TRIANGLES;
}

export function modelMaxBytes(format){
 return format==='stl'?STL_MAX_BYTES:MODEL_MAX_BYTES;
}

export function checkModelSize(size,format){
 if(size<=modelMaxBytes(format))return;
 if(format==='stl'){
  const error=Error('O STL excede '+STL_MAX_BYTES/1024/1024+' MiB. Exporte em STL binário ou use STEP.');
  throw Object.assign(error,{code:'STL_SIZE_LIMIT'});
 }
 throw Error('Arquivo maior que 25 MB.');
}

export function checkSTLTriangleCount(count){
 if(count<=MODEL_MAX_TRIANGLES)return;
 const number=value=>value.toLocaleString('pt-BR');
 const reason='Este STL contém '+number(count)+' triângulos. O limite é '+number(MODEL_MAX_TRIANGLES)+'.';
 throw Object.assign(Error(reason+' Exporte com tolerância maior ou use STEP.'),{code:'STL_TRIANGLE_LIMIT'});
}
