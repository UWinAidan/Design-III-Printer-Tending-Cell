import fs from 'node:fs';
import vm from 'node:vm';
import assert from 'node:assert/strict';
const html=fs.readFileSync(new URL('./index.html',import.meta.url),'utf8');
const core=html.match(/<script id="kinematics-core">([\s\S]*?)<\/script>/)[1];
const k=vm.runInNewContext(core+'; URK;');
const near=(a,b,tol=1e-9)=>assert(Math.abs(a-b)<tol,`${a} != ${b}`);
let count=0;
// Independent zero-pose closed form for standard DH, including tool rotation.
for(const [model,p] of Object.entries(k.models)){
  const z=k.forward(model,Array(6).fill(0));
  near(z.position[0],p.a[1]+p.a[2]);near(z.position[1],-p.d[3]-p.d[5]);near(z.position[2],p.d[0]-p.d[4]);
  [1,0,0,0,0,-1,0,1,0].forEach((v,i)=>near(z.matrix[Math.floor(i/3)*4+i%3],v));
  // FK rotations must remain orthonormal through varied joint configurations.
  for(let n=0;n<20;n++){
    const q=Array.from({length:6},(_,i)=>Math.sin(n*2+i)*2),t=k.forward(model,q).matrix;
    for(let r=0;r<3;r++)for(let s=0;s<3;s++)near([0,1,2].reduce((v,c)=>v+t[r*4+c]*t[s*4+c],0),r===s?1:0);
    const seed=q.map((v,i)=>v+.12*Math.cos(i+n)),result=k.inversePosition(model,k.forward(model,q).position,seed);
    assert(result.success,`${model} IK failed case ${n}`);assert(result.error<.00005);count++;
  }
}
const unreachable=k.inversePosition('UR5e',[10,10,10],[0,-1,1,-1,-1,0]);assert(!unreachable.success);
assert.throws(()=>k.forward('unknown',[0,0,0,0,0,0]));assert.throws(()=>k.forward('UR5e',[NaN,0,0,0,0,0]));assert.throws(()=>k.inversePosition('UR5e',[NaN,0,0],[0,0,0,0,0,0]));
const data={format:'design3-ur-waypoints-v1',model:'UR5e',waypoints:[{name:'Approach',radians:[0,-1,1,-1,-1,0]}]};
assert.equal(k.validateSequence(data).waypoints.length,1);
assert.throws(()=>k.validateSequence({...data,model:'unknown'}));
assert.throws(()=>k.validateSequence({...data,waypoints:[{name:'Invalid',radians:[9,0,0,0,0,0]}]}));
assert.throws(()=>k.validateSequence({...data,waypoints:Array(201).fill(data.waypoints[0])}));
for(const script of html.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g))new vm.Script(script[1]);
console.log(`PASS: three model zero poses; 60 FK/IK round trips and rotation checks; unreachable/invalid inputs; waypoint validation; browser script syntax.`);
