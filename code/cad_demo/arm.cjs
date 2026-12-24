// Local link frames from UR7e.step, in millimetres. Bend the elbow and
// compensate at wrist 1 so the flange stays normal to the assembly Z axis.
const link=require('./december.cjs').link
module.exports=groups=>{
 // Nonphysical dashed guides through the four CAD screw centres.
 const guide=[]
 for(let i=0;i<4;i++){
   const a=(80+90*i)*Math.PI/180
   const p=(j,z)=>[25*Math.cos(a)+.65*Math.cos(j*Math.PI/4),25*Math.sin(a)+.65*Math.sin(j*Math.PI/4),z]
   for(let j=0;j<8;j++)guide.push(...p(j,0),...p(j+1,0),...p(j,5),...p(j,5),...p(j+1,0),...p(j+1,5))
 }
 for(let i=0;i<12;i++)groups['guide'+i]=guide
 const angle=-1.32,c=Math.cos(angle),s=Math.sin(angle)
 const wristX=-392.2*s,wristY=587.5+392.2*c
 const r=35*Math.PI/180,u=Math.cos(r),v=Math.sin(r)
 const frames=[
  ['1000257',(x,y,z)=>[x,y,z]],
  ['1000248',(x,y,z)=>[x,y,z]],
  ['1000249',(x,y,z)=>[-x,750-y,z]],
  ['1000250',(x,y,z)=>[y,-x+587.5,z+6.6]],
  ['1000251',(x,y,z)=>[508.79-.5*x-Math.sqrt(.75)*y,881.25+Math.sqrt(.75)*x-.5*y,z]],
  ['2007861',(x,y,z)=>[z,1079.4-x,133.3-y]],
  ['2007038',(x,y,z)=>[-u*x-v*y,1079.4-v*x+u*y,232.9-z]]
 ]
 frames.forEach(([id,frame],i)=>{
   const out=groups['arm'+i]=[]
   for(const point of link('C-'+id)){
     let [x,y,z]=frame(...point)
     if(i===3)[x,y]=[c*x-s*(y-587.5),587.5+s*x+c*(y-587.5)]
     if(i>=4){x+=wristX;y+=wristY-979.7}
     out.push(x-wristX,y-wristY-99.7,z-232.9)
   }
   if(!out.length||!out.every(Number.isFinite))throw Error('Missing link '+id)
 })
}
