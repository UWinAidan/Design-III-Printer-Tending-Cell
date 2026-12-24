import * as THREE from 'three';
import fs from 'node:fs';
import assert from 'node:assert/strict';
const source=fs.readFileSync(new URL('../src/printer-cell-3d.html',import.meta.url),'utf8');
const data=JSON.parse(source.match(/<script type="application\/json" data-traces>([\s\S]*?)<\/script>/)[1]);
const motion=source.slice(source.indexOf('    const same='),source.indexOf('    function draw(t)'));
const safety=source.slice(source.indexOf('    // BEGIN printer clearance'),source.indexOf('    // END printer clearance'));
const run=new Function('THREE','data','assert',`
const vec=(x,y,z)=>new THREE.Vector3(x,y,z),ease=t=>{t=Math.max(0,Math.min(1,t));return Math.max(0,Math.min(1,t*t*t*(t*(t*6-15)+10)));};
const lerp=(a,b,t)=>a.clone().lerp(b,ease(t));
const printer=vec(-2.45,.66,-.65),station=vec(2.2,.46,-.65),rackA=vec(-2.5,.19,1.8),rackB=vec(-1,.19,1.8),home=vec(0,1.5,1),shoulder=vec(0,.72,.75),px=printer.x,pz=printer.z;
const labelIds=['253','302','346','401'];
const binPositions=[.8,1.6,2.4,3.2].map(x=>vec(x,.28,2));
const collected=binPositions.map(p=>[0,1,2].map(n=>({position:p.clone().add(vec(n===1?.16:-.16,-.2,n===2?.17:-.17))})));
let current,previous,prevTip,motionPlan,scenario='normal';
${safety}
${motion}
let checked=0,violations=[],maxTipDelta=0,preflightMoves=0;
for(const [name,frames] of Object.entries(data)){
 current=previous=frames[0];prevTip=home.clone();prepareMotion();let end=targetTip(current,1);
 for(let f=1;f<frames.length;f++){
  previous=current;current=frames[f];prevTip=end.clone();prepareMotion();
  assert.equal(validateMotion(),null,name+' preflight rejected frame '+f);preflightMoves++;
  let last=targetTip(current,0);assert(last.distanceTo(end)<1e-5,'Operation boundary jump');
  let first=null;
  for(let k=0;k<=1000;k++){
   const t=k/1000,tip=targetTip(current,t),pose=armPose(tip);
   assert(Math.abs(shoulder.distanceTo(pose.elbow)-1.9)<1e-8,'Upper link length changed');
   assert(Math.abs(tip.distanceTo(pose.elbow)-1.8)<1e-8,'Lower link length changed');
   maxTipDelta=Math.max(maxTipDelta,tip.distanceTo(last));last=tip;
   const hit=collisionAt(t,pose,.02);
   if(hit&&!first)first={name,f,op:current.op,t,hit,elbow:pose.elbow.toArray(),tip:tip.toArray()};
   checked++;
  }
  if(first)violations.push(first);
  end=targetTip(current,1);
 }
}
assert.equal(violations.length,0,'A collision was missed');
const min=vec(0,0,0),max=vec(1,1,1);
assert(segmentBox(vec(-1,.5,.5),vec(2,.5,.5),min,max,0),'Segment must detect a crossing between endpoints');
assert(!segmentBox(vec(-1,1.1,.5),vec(2,1.1,.5),min,max,0));
assert(segmentBox(vec(-1,1.1,.5),vec(2,1.1,.5),min,max,.11),'Link radius must count');
assert(segmentBox(vec(.5,.5,.5),vec(.5,.5,.5),min,max,0),'Stationary overlap');
assert(!segmentBox(vec(2,.5,.5),vec(2,.5,.5),min,max,.1));
previous=data.normal[1];current=data.normal[2];prevTip=home.clone();prepareMotion();scenario='closed';
assert.match(validateMotion(),/door/,'Closed door must reject the proposed move');
scenario='normal';
const sideHit=collisionAt(.5,{tip:printer.clone().add(vec(0,.34,0)),elbow:vec(px+.9,1.3,pz),reachable:true});
assert.match(sideHit,/arm.*side/,'Arm links must be checked even when the tip is clear');
assert.equal(collisionAt(0,armPose(vec(10,1,1))),'Arm reach limit');
assert.equal(collisionAt(0,armPose(vec(NaN,1,1))),'Arm reach limit');
return {checked,preflightMoves,preflightSamples:preflightMoves*2049,maxTipDelta,violations,negativeChecks:'closed door, side-crossing link, swept segment, radius, reach and invalid input rejected'};
`);
console.log(JSON.stringify(run(THREE,data,assert),null,2));
