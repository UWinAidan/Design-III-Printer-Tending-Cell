const fs=require('fs'),assert=require('assert')
const source=[...fs.readFileSync(__dirname+'/Mechanism_Demo.html','utf8').matchAll(/<script>(.*?)<\/script>/gs)].map(m=>m[1]).join('\n')
const mock=new Proxy({},{get:()=>()=>true})
function elem(){return {getContext:()=>mock,querySelector:elem,querySelectorAll:()=>[{},{}],classList:{toggle(){}},append(){},click(){this.onclick()}}}
const els={},document={querySelector:k=>els[k]??=elem(),createElement:elem}
class ResizeObserver{observe(){}}
function requestAnimationFrame(){}
eval(source.replace('init().catch','init().then(()=>{test()}).catch(e=>{process.exitCode=1;console.error(e)})//')+`
function test(){
  for(const [name,count] of Object.entries({gearL:16986,gearR:16986,housing:31092}))
   assert.equal(meshes.find(m=>m.name===name).count,count)
 els['#pose'].click()
 for(const [side,x,y,X,Y] of [['L',-84.5,-96,-81.16,-98.97],['R',-38.31,-121.82,-52.66,-115.98]]){
   const [a,b]=pose('jaw'+side).offset
   assert(Math.hypot(x+a-X,y+b-Y)<.08)
 }
 els['#inspect'].click()
 assert(inspect&&focus===0)
 let previous=-1
 for(let i=0;i<=100;i++){
   values[0]=i/100
   const [x,y]=pose('jawL').offset,[X,Y]=pose('jawR').offset
   const gap=30.914+.8660254*(X-x)-.5*(Y-y)
   assert(gap>previous&&gap>0)
   previous=gap
 }
 assert(ready)
 $('#play').click()
 for(let t=0;t<15000;t+=20){
 tick(t)
 
 if(t===1600){assert(values[0]===0);}
 if(t===6400)assert(values[1]===1)
 if(t===11000)assert(values[2]===1)
 }
 assert.deepEqual(values,[1,0,0])
 assert(!playing)
 console.log('pass')
}`)

