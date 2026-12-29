// @ts-check

export function verifyContourSpindle(result,spindle='cw'){
 const planned=result?.profile2d?.spindle;
 if(planned!==undefined&&planned!==spindle)
  throw Error('O sentido do spindle mudou. Recalcule o Contorno 2D.');
}

// The upper machining limit may be below the physical stock. Round the rapid
// endpoint in G54 without moving the first point of a ramp or a raised lead.
export function profileRapidHeight(p,oz,start){
 const z=Math.max(p.top+2,start);
 const rounded=oz+Math.ceil((z-oz)*1000-1e-8)/1000;
 return Math.min(p.safe,Math.max(start,rounded));
}
