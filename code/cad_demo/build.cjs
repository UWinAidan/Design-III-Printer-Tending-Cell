/* Run node build.cjs to regenerate the offline viewer from the repository STLs.
   Component IDs are sorted by descending triangle count for these exports. */
const fs=require('node:fs'), zlib=require('node:zlib')
process.chdir(__dirname)
const groups=require('./december.cjs')()
const assembly=process.argv.includes('--assembly')
for(const [file,count] of Object.entries({awb_10052_body:11,awb_10052_hardware:365,printer_body:28,printer_front_door:2})){
 const b=fs.readFileSync('../ros2_ws/src/cell_description/meshes/'+file+'.stl')
 const vertices=new Map(),parents=[],faces=[]
 function root(i){return parents[i]===i?i:parents[i]=root(parents[i])}
 for(let i=0;i<b.readUInt32LE(80);i++){
   parents.push(i)
   const face=[]
   for(let j=0;j<3;j++){
     const xyz=[0,1,2].map(k=>b.readFloatLE(96+50*i+12*j+4*k)*1000)
     const key=xyz.map(x=>x.toFixed(4)).join()
     if(vertices.has(key))parents[root(i)]=root(vertices.get(key))
     vertices.set(key,i)
     face.push(...xyz)
   }
   faces.push(face)
 }
 const components={}
 faces.forEach((face,i)=>(components[root(i)]??=[]).push(face))
 const sorted=Object.values(components).sort((a,b)=>b.length-a.length)
 if(sorted.length!==count)throw Error('Review changed mesh '+file)
 sorted.forEach((part,i)=>{
   if(file.endsWith('body')&&[1,2].includes(i))return
   if(file.endsWith('hardware')&&[5,6,7,8].includes(i))return
   let group='metal'
   if(file.startsWith('printer')) group=file.endsWith('door')?'door':'printer'
   else if(file.endsWith('body')) group=['base','base','base','idlerL','idlerR','clamp','base','base','jawL','jawR','blade'][i]
   else {
     const ids={
       driveL:[55,60,61,62,64,67,74,77],driveR:[57,63,66,68,72,73,75,76],
       pinsL:[35,84,85,86,137,142,144],pinsR:[33,37,82,83,135,139,143],
       clampPins:[42,46,47,51,53,54,58,59,65,69,70,71]
     }
     for(const [name,list] of Object.entries(ids))if(list.includes(i))group=name
   }
   if(assembly){
     if(file.startsWith('printer'))return
     if(file.endsWith('body')&&[6,7].includes(i))group='brackets'
     if(file.endsWith('hardware')&&group==='metal'){
       const [x,y]=part.reduce(([x,y],f)=>[x+f[0]/part.length,y+f[1]/part.length],[0,0])
       group=[29,30,31,32].includes(i)?'bolts':x>48?'motor':y>27||[0,1,16].includes(i)?'scraperMount':'metal'
     }
   }
   const out=groups[group]??=[]
   if(file.endsWith('hardware')&&[44,45,48,49].includes(i)){
     // Approximate the new M4 x 20 fasteners with the original socket
     // head shape, shortening only the shaft below the seating plane.
     for(const face of part)out.push(...face.map((v,k)=>k%3===2&&v<31.6?31.6+(v-31.6)*.8:v))
   }else for(const face of part)out.push(...face)
 })
}
// Two additional M4 screws through the revised gear bosses. Convert the
// December screw positions to the same zero angle as the drive meshes.
for(const [side,x,y,dx,dy,theta,z,dir] of [
 ['L',-53.025,-63.842,-70.22,-85.31,-.09936,47.05,-1],
 ['R',-28.776,-77.842,-43.37,-101.15,.34601,14.8,1]]){
 const X=x+(dx-x)*Math.cos(theta)-(dy-y)*Math.sin(theta)
 const Y=y+(dx-x)*Math.sin(theta)+(dy-y)*Math.cos(theta)
 const out=groups['drive'+side]
 for(const [r,h,R,H] of [[0,-4,3.5,-4],[3.5,-4,3.5,0],[3.5,0,2,0],[2,0,2,20],[2,20,0,20]]){
   const pt=(i,r,h)=>[X+r*Math.cos(i*Math.PI/16),Y+r*Math.sin(i*Math.PI/16),z+dir*h]
   for(let i=0;i<32;i++){
     if(r)out.push(...pt(i,r,h),...pt(i+1,r,h),...pt(i,R,H))
     if(R)out.push(...pt(i+1,r,h),...pt(i+1,R,H),...pt(i,R,H))
   }
 }
}
if(assembly)require('./arm.cjs')(groups)
const data=Object.entries(groups).map(([name,points])=>{
 const bytes=Buffer.from(Float32Array.from(points).buffer)
 return [name,zlib.gzipSync(bytes).toString('base64')]
})
const viewer=fs.readFileSync('viewer.in','utf8')
if(assembly){
 const renderer=viewer.slice(viewer.indexOf('const $='),viewer.indexOf('</script>')).replace('antialias:true','antialias:true,preserveDrawingBuffer:true')
 const page=fs.readFileSync('assembly.in','utf8').replace('/*RENDERER*/',()=>renderer)
 fs.writeFileSync('Assembly_Demo.html',page.replace('/*MESHES*/',()=>JSON.stringify(data)))
}else fs.writeFileSync('Mechanism_Demo.html',viewer.replace('/*MESHES*/',()=>JSON.stringify(data)))
