const fs=require('fs'),assert=require('assert')
const source=[...fs.readFileSync(__dirname+'/Assembly_Demo.html','utf8').matchAll(/<script>(.*?)<\/script>/gs)].map(m=>m[1]).join('\n')
const mock=new Proxy({},{get:()=>()=>true})
function elem(){return {getContext:()=>mock,querySelector:elem,querySelectorAll:()=>[{},{}],classList:{toggle(){}},append(){},click(){this.onclick()}}}
const els={},document={querySelector:k=>els[k]??=elem(),createElement:elem}
class ResizeObserver{observe(){}}
function requestAnimationFrame(){}
eval(source.replace('init().catch','init().then(()=>{test()}).catch(e=>{process.exitCode=1;console.error(e)})//')+`
function test(){
 assert(ready)
 assert.equal(meshes.filter(m=>m.name.startsWith('arm')).length,7)
 assert.equal(steps.length,9)
 for(let i=0;i<=800;i++){
   pos=i/100
   for(const {name} of meshes){
     const off=pose(name)
     if(off)assert(off.every(Number.isFinite))
   }
 }
 pos=6
 assert.deepEqual(pose('guide0'),[0,0,0])
 assert.equal(pose('base')[2],117)
 pos=7
 assert.equal(pose('guide0'),null)
 assert.equal(pose('bolts')[2],0)
 els['#explode'].click()
 for(let t=0;t<1000;t+=20)tick(t)
 assert.equal(spread,1)
 els['#play'].click()
 for(let t=1000;t<20000;t+=20)tick(t)
 assert.equal(pos,8)
 assert(!playing)
 go(0)
 for(let t=20000;t<26000;t+=20)tick(t)
 assert.equal(pos,0)
 els['#play'].click()
 for(let t=26000;t<57000;t+=20)tick(t)
 assert.equal(pos,8)
 assert(!playing)
 console.log('Assembly checks passed')
}`)
