// Extract the cached display facets from four specific Inventor 2026 parts.
// Inputs are pinned to the December commit. This is not a general IPT reader.
const revision='a980d9a1ff566ee3fd1405c6596543d036a67d93'
const {execFileSync}=require('node:child_process')
const z=require('node:zlib')
function streams(file){
 const b=execFileSync('git',['show',revision+':cad/'+file],{maxBuffer:8e6})
 const sec=i=>b.subarray(512+i*512,1024+i*512)
 const fat=[]
 for(let i=0;i<b.readUInt32LE(44);i++){
   const table=sec(b.readInt32LE(76+4*i))
   for(let j=0;j<512;j+=4)fat.push(table.readInt32LE(j))
 }
 function chain(i){
   const chunks=[]
   while(i>=0){
     if(chunks.length>fat.length)throw Error('Invalid sector chain')
     chunks.push(sec(i));i=fat[i]
   }
   return Buffer.concat(chunks)
 }
 const d=chain(b.readUInt32LE(48)),out=[]
 for(let i=0;i<d.length;i+=128){
   const n=d.toString('utf16le',i,i+Math.max(0,d.readUInt16LE(i+64)-2)),l=d.readUInt32LE(i+120)
   if(l<4096||!n.startsWith('B'))continue
   const a=chain(d.readInt32LE(i+116)).subarray(0,l)
   out.push(z.zstdDecompressSync(a.subarray(18)))
 }
 return out
}
function extract(file,expected,robot=false){
 const pts=[]
 for(const b of streams(file)){
   for(let p=0;p<b.length-20;p++){
     if(b.readUInt32LE(p)!==0x30000002)continue
     const n=b.readUInt32LE(p+4),k=p+16+12*n
     if(k>b.length-16||b.readUInt32LE(k)!==0x30000002||b.readInt32LE(k+12)!==8)continue
     const m=b.readUInt32LE(k+4)
     for(let j=0;j<m;j++){
       const ix=b.readUInt32LE(k+16+4*j)
       if(ix>=n)throw Error('Bad triangle index')
       pts.push([0,1,2].map(q=>10*b.readFloatLE(p+16+ix*12+q*4)))
     }
   }
 }
 // Reject disconnected construction planes and sketch graphics.
 const v=solid(pts,robot)
 if(robot)return v
 if(v.length!==expected||!v.flat().every(Number.isFinite))throw Error('Check mesh '+file)
 return v
}
function solid(v,robot){
 const p=[],m=new Map()
 function root(i){return p[i]===i?i:p[i]=root(p[i])}
 for(let i=0;i<v.length;i+=3){p[i]=i;for(let j=i;j<i+3;j++){
 let key=v[j].map(x=>Math.round(x*1000)).join()
 if(m.has(key))p[root(i)]=root(m.get(key));m.set(key,i)}}
 let parts={}
 for(let i=0;i<v.length;i+=3)(parts[root(i)]??=[]).push(...v.slice(i,i+3))
 const sorted=Object.values(parts).sort((a,b)=>b.length-a.length)
 if(robot)return sorted.filter(a=>a.length>=900).flat()
 return sorted[0]
}
// STEP occurrence transforms, in mm. The exported full assembly is identical
// in both commits. Normalize rotating components to the viewer's open pose.
function placement(id){
 const rows={
  7805:[0,0,0,.952277861,-.305232493,1],
  7806:[0,28,0,-.990373643,-.138419824,1],
  7923:[68.220694,47.259123,18.8,.906307787,.422618262,-1],
  7812:[80.054010,21.882507,56.05,.982887125,.184208847,1]
 }
 const [a,b,c,u,v,s]=rows[id]
 return ([x,y,z])=>[a+u*x-s*v*y,b+v*x+s*u*y,c+s*z]
}
function world([x,y,z]){return [-.819152044*x+.573576436*y,-.573576436*x-.819152044*y,z-6.5]}
function revised(){
 const dir='ASSY_EE_DESIGN_III,AWB-10052/Design Accelerator/'
 const one=extract(dir+'Spur Gear11.ipt',8304),two=extract(dir+'Spur Gear21.ipt',8682)
 const base=[]
 for(const [file,count,sign] of [['DERIVEN_SS_SS_CLAW,AWB-10075.ipt',13044,1],['PRINTER/DERIVEN_SS_CLAW,AWB-10072.ipt',18048,-1]]){
   for(const [x,y,z] of extract(file,count))base.push(...world([
     74.137355+.422618262*x+sign*.906307787*z,
     34.570816-.906307787*x+sign*.422618262*z,
     (sign===1?57.5:18.5)-sign*y]))
 }
 // Gear2:1 replaces the old upper Gear1:3. Use its December IAM
 // occurrence matrix and undo the saved right drive angle for animation.
 const assembly=streams('ASSY_EE_DESIGN_III,AWB-10052.iam')[1]
 const matrix=Array.from({length:12},(_,j)=>assembly.readDoubleLE(30432+8*j))
 if(Math.abs(matrix[0]+.958716)>.00001)throw Error('Review December pose')
 const rot=.34601,c=Math.cos(rot),s=Math.sin(rot)
 const upper=two.map(([x,y,z])=>{
   const [a,b,h]=[0,4,8].map(i=>matrix[i]*x+matrix[i+1]*y+matrix[i+2]*z)
   return world([10*matrix[3]+c*a-s*b,10*matrix[7]+s*a+c*b,10*matrix[11]+h])
 })
 const lower=(v,id)=>v.map(placement(id)).map(placement(7923)).map(world)
 return {housing:base,
   gearL:[...lower(two,7806),...one.map(placement(7812)).map(world)].flat(),
   gearR:[...lower(one,7805),...upper].flat()}
}
module.exports=revised
module.exports.link=file=>extract('ROBOT/'+file+'.ipt',0,true)
