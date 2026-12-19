// Build from this directory with Node.js 18+ and assembly-review-html v1.0:
// node <skill>/scripts/build.cjs scene.js review.html --cover cover.webp --force
// Body of createReview(T, media). Dimensions in mm. Y up, motor shaft along +Z.
// The flange plane is Z=38. PCB component positions and internal sections are illustrative.
const pi = Math.PI, tau = 2*pi, parts = []
const metal = (color, metalness=.58, roughness=.34) => new T.MeshStandardMaterial({color,metalness,roughness})
const plastic = color => metal(color,.06,.48)
const steel = metal('#c7d1de',.88,.23), alloy = metal('#aebaca',.72,.32), bright = metal('#e0e3e8',.8,.24)
const graphite = metal('#28303e'), dark = metal('#141a22',.4), black = plastic('#101317'), tin = metal('#8996a3')
const enamel = metal('#344356',.54), gold = metal('#ecb44a',.7), copper = metal('#ed7933',.8,.28)
const solder = plastic('#066345'), ivory = plastic('#edece1'), blue = metal('#1264de',.33), red = plastic('#c32c21')
const ink = plastic('#30353c'), accent = plastic('#40afff'), green = plastic('#078e65')
const X = 40, boardX = -43, boardY = -12, axis = [X,0,0], deck = [boardX,boardY,0], origin = [0,0,0]
function attach(parent,child,x=0,y=0,z=0) {
  child.position.set(x,y,z)
  parent.add(child)
  return child
}
function part(id,name,home,anchor,spread,detail,shell=false) {
  const object = new T.Group()
  object.name=id
  object.position.set(...home)
  parts.push({id,name,object,detail,shell,anchor,spread})
  return object
}
const group = (p,...xyz) => attach(p,new T.Group(),...xyz)
const mesh = (p,m,geo,...xyz) => attach(p,new T.Mesh(geo,m),...xyz)
const box = (p,m,x,y,z,w,h,d) => mesh(p,m,new T.BoxGeometry(w,h,d),x,y,z)
function post(p,m,x,y,z,r,h,n=40) {
  return mesh(p,m,new T.CylinderGeometry(r,r,h,n),x,y+h/2,z)
}
function lathe(p,m,profile,x=0,y=0,n=96) {
  const points = profile.map(q=>new T.Vector2(...q))
  return mesh(p,m,new T.LatheGeometry(points,n).rotateX(pi/2),x,y,0)
}
function ring(p,m,ri,ro,z0,z1,x=0,y=0,b=0,n=80) {
  const path=[[ri,z0],[ro-b,z0]]
  if (b) path.push([ro,z0+b],[ro,z1-b])
  path.push([ro-b,z1],[ri,z1],[ri,z0])
  return lathe(p,m,path,x,y,n)
}
function bore(shape,x,y,r) {
  shape.holes.push(new T.Path().absarc(x,y,r,0,tau,true))
}
function plate(w,h,c) {
  const x=w/2, y=h/2
  return new T.Shape([[-x+c,-y],[x-c,-y],[x,-y+c],[x,y-c],[x-c,y],[-x+c,y],[-x,y-c],[-x,-y+c]].map(q=>new T.Vector2(...q)))
}
function extrusion(shape,depth,b=0) {
  return new T.ExtrudeGeometry(shape,{depth:depth-2*b,curveSegments:18,bevelEnabled:!!b,
    bevelSize:b,bevelThickness:b,bevelSegments:3}).translate(0,0,b)
}
function tube(p,m,points,r,steps=44) {
  const curve = new T.CatmullRomCurve3(points.map(v=>new T.Vector3(...v)))
  return mesh(p,m,new T.TubeGeometry(curve,steps,r,10,false))
}
function texture(w,h,draw) {
  const c=document.createElement('canvas');c.width=w;c.height=h
  draw(c.getContext('2d'),w,h)
  const map=new T.CanvasTexture(c);map.colorSpace=T.SRGBColorSpace;map.anisotropy=4
  return Object.assign(plastic('#ffffff'),{map})
}
function text(p,str,x,y,z,w,h,bg='#222830',fg='#ededed',flat=true) {
  const m=texture(512,128,(c,W,H)=>{
    c.fillStyle=bg;c.fillRect(0,0,W,H);c.fillStyle=fg;c.font='bold 90px Arial';c.textAlign='center'
    c.fillText(str,W/2,96,W-25)
  })
  const label=mesh(p,m,new T.PlaneGeometry(w,h),x,y,z)
  if(flat) label.rotation.x=-pi/2
  return label
}
function screw(p,x,y,z,r=1.5) {
  post(p,tin,x,y,z,r,.72,28);post(p,dark,x,y+.72,z,r*.52,.03,6)
}
// Motor envelope and tapped front flange. The four mounting holes stay open.
const front=part('front','安装法兰',axis,[15.5,15.5,38],[0,0,26],'42 × 42，四个 M3 孔位按 31 × 31 排布。定位凸台 Ø25.1，高 3。',true)
const flange=plate(41.2,41.2,4.4)
bore(flange,0,0,7.6)
for(const x of [-15.5,15.5]) for(const y of [-15.5,15.5]) {
  bore(flange,x,y,1.5)
  ring(front,dark,1.37,1.53,29.1,37.75,x,y,0,32)
  ring(front,tin,1.52,2.14,37.94,38.03,x,y,0,36)
}
mesh(front,enamel,extrusion(flange,9,.4),0,0,29)
ring(front,alloy,7.25,12.55,38,41,0,0,.32)
ring(front,steel,7.25,7.84,40.95,41.05)
ring(front,graphite,3.2,7.25,39,40.9)
ring(front,bright,2.55,3.72,39,41.1)
for(const r of [8.25,9.1,11.7])ring(front,tin,r,r+.08,41,41.015)
for(let i=0;i<36;i++) {
  const mark=group(front);mark.rotation.z=i*tau/36
  box(mark,i===0?accent:alloy,0,14,38.04,i%9===0?.64:.25,i%9===0?2.4:1,.07)
}
const shell=part('shell','42EM64 机身',axis,[-20.9,4,10],[0,0,0],'永磁同步电机，4 对极。图纸机身长 76 ± 1，轴伸 22 ± 1。透视可查看内部示意。',true)
function housing(p,m,width,cut,inside,z0,z1,b) {
  const s=plate(width-2*b,width-2*b,cut)
  bore(s,0,0,inside+b)
  mesh(p,m,extrusion(s,z1-z0,b),0,0,z0)
}
housing(shell,graphite,41,5.6,18,-16.5,29,.25)
const rib=plate(41.4,41.4,5.7);bore(rib,0,0,19.9)
const lamination=extrusion(rib,.38,.065)
for(let i=0;i<59;i++) mesh(shell,i%6?graphite:tin,lamination,0,0,-15.3+i*.73)
for(const z of [-16.5,27.6]) housing(shell,steel,41.7,5.6,19,z,z+.68,.1)
housing(shell,blue,41.9,4.4,17.5,28.32,29,.1)
housing(shell,enamel,42,4.5,17.6,-28,-16.5,.36)
const badge=group(shell,-20.82,0,6);badge.rotation.y=-pi/2
box(badge,dark,0,0,0,30,14,.2)
text(badge,'42EM64',0,2.1,.11,25,6,'#101820','#f2f6ff',false)
text(badge,'PMSM    24 V    4 A',0,-3.6,.11,25,3.3,'#101820','#b4c4da',false)
box(badge,blue,-13.8,0,.14,1.5,14,.1)
const back=part('back','编码器后盖',axis,[-18,9,-37],[0,0,-117],'后盖边界按机身总长分配，接缝和固定方式待拆机确认。',true)
housing(back,enamel,42,4.5,18,-36,-28,.35)
mesh(back,graphite,extrusion(plate(41.2,41.2,4.5),2,.4),0,0,-38)
for(const x of [-15,15])for(const y of [-15,15]) {
  ring(back,tin,0,2.25,-38.1,-38,x,y,0,32);ring(back,dark,0,1.15,-38.14,-38.1,x,y,0,6)
}
const stator=part('stator','定子绕组',axis,[-14,8,9],[0,0,-64],'铜色为绕组。槽形、绕组和转子截面仅用于辨认部件。')
const statorSleeve=ring(stator,tin,16.5,17.9,-15,26)
for(let i=0;i<12;i++) {
  const tooth=group(stator); tooth.rotation.z=i*tau/12
  box(tooth,tin,0,14,5.5,2.9,5.6,41)
  box(tooth,graphite,0,11.2,5.5,5,.85,41)
  for(let j=0;j<5;j++) {
    const winding=mesh(tooth,copper,extrusion(plate(5.9,43.5,2.2),.88,.23).rotateX(-pi/2),0,11.8+j*.91,5.5)
    winding.scale.x=1+j*.021
  }
}
const shaft=part('shaft','输出轴与转子',axis,[0,0,59.9],[0,0,98],'Ø5 光轴。蓝线为演示用角度指示，和轴尾磁铁同步转动。')
const rotor=group(shaft)
ring(rotor,bright,0,2.5,-27,60,0,0,.23)
ring(rotor,steel,2.5,9,-14.8,25.8,0,0,.35)
for(let i=0;i<8;i++) {
  const pole=group(rotor);pole.rotation.z=i*tau/8
  box(pole,i%2?blue:red,0,9,5.5,6.7,1.6,39.8)
}
box(rotor,blue,0,2.48,51,.6,.08,16);box(rotor,blue,0,1,60.02,.43,2.2,.05)
const wheel=part('wheel','铝合金手轮',axis,[0,0,58],[0,0,126],'按台架记录选用 Ø40 手轮、Ø5 轴孔。轮厚、轮毂和刻线为示意，未作负载验算。')
const dial=group(wheel)
ring(dial,alloy,2.5,8,43,58,0,0,.45);ring(dial,steel,8,20,49,56,0,0,.55)
ring(dial,graphite,15.5,18.9,56,56.08)
for(let i=0;i<60;i++) {
  const tick=group(dial); tick.rotation.z=i*tau/60
  box(tick,bright,0,17.4,56.1,.24,i%5?1.15:2.25,.07)
}
box(dial,blue,0,11.5,56.1,1.8,7,.14)
const magnet=part('magnet','轴尾磁铁',axis,[0,2,-29],[0,0,-71],'磁铁随轴旋转，磁极着色为示意。实际气隙和同轴度须实测。')
const magnetDisc=group(magnet)
ring(magnetDisc,steel,0,2.5,-27.92,-27)
for(let i=0;i<2;i++)mesh(magnetDisc,i?blue:red,new T.CylinderGeometry(3.2,3.2,2.08,36,1,false,i*pi,pi).rotateX(pi/2),0,0,-28.96)
const encoder=part('encoder','KTH7823 编码板',axis,[0,0,-31],[0,0,-92],'传感器面向磁铁。SPI 用于启动对齐，ABZ 用于运行反馈，二者共用一个传感器。')
ring(encoder,solder,0,16.7,-33.1,-32)
box(encoder,ink,0,0,-31.5,5,5,1)
text(encoder,'7823',0,0,-30.98,4.7,1.55,'#30353c','#eeeeee',false)
for(const side of [-1,1])for(let i=-3;i<=3;i++)box(encoder,steel,side*2.7,i*.61,-31.7,.6,.31,.33)
for(let i=0;i<12;i++) {
  const pad=group(encoder);pad.rotation.z=i*tau/12
  box(pad,gold,0,13,-31.94,1.4,2,.12);box(pad,tin,0,9,-31.72,2,1.1,.6)
  box(pad,ink,0,9,-31.65,1.27,1.16,.61)
}
box(encoder,ivory,-12,0,-34.5,4,10,2.8)

// Driver. One common datum for the solder mask, holes, component pads and plugs.
const pcb=part('pcb','FOC 驱动板',deck,[-8,0,22],[0,-8,0],'板框约 90 × 52，板厚暂取 1.6。丝印、走线和焊盘只用于定位，不能用于制板。',true)
const feet=part('feet','铜柱与紧固件',deck,[-41,-4,22],[0,-22,0],'四角铜柱为展示用支承，孔位和螺纹规格待核对。')
const substrate=plate(90,52,2)
for (const x of [-41,41]) for(const z of [-22,22]) {
  bore(substrate,x,z,1.65)
  post(feet,gold,x,-9,z,3,7.4,6);post(feet,tin,x,-1.6,z,1.4,1.6)
  post(feet,gold,x,0,z,2.96,.13);screw(feet,x,.13,z,2.27)
}
mesh(pcb,solder,extrusion(substrate,1.6).rotateX(-pi/2),0,-1.6,0)
const mask=texture(1800,1040,(c,w,h)=>{
  c.scale(20,20);c.translate(45,26);c.fillStyle='#046344';c.fillRect(-45,-26,90,52)
  c.lineWidth=.16
  for(let i=0;i<28;i++) {
    const x=-38+i*2.54, z=(i*7%15)-7
    c.strokeStyle=i%2?'#167b55':'#02543d';c.beginPath();c.moveTo(x,-21);c.lineTo(x,z);c.lineTo(x+4,z+4);c.lineTo(x+4,19);c.stroke()
    for(let k=0;k<9;k++) {
      const a=x+(k%3)*.5,b=-17+(k*5.1+i*2.6)%35
      c.fillStyle='#afad67';c.beginPath();c.arc(a,b,.23,0,tau);c.fill();c.fillStyle='#123d34';c.fillRect(a-.09,b-.09,.18,.18)
    }
  }
  c.strokeStyle='#c7e4ca';c.fillStyle='#eeeee3';c.textAlign='center';c.font='bold 1.32px Arial'
  for(const [str,x,z] of [['SWD',-33,-19],['UART',-24,-19],['CAN',-15.5,-19],['SPI',-38,-12],['ABZ',-38,9],['PWM',3,2],['GATE',4,15],['DC',32,-11],['GND',33,-4],['24V',33,1],['W',33,6],['V',33,11],['U',33,16],['SIT1050',-14,-8],['U1',-25,1]])c.fillText(str,x,z)
  c.font='bold 2.5px Arial';c.fillText('FOC   /   G431',16,23.9)
  for(const [x,z,a,b] of [[-24,8,9,9],[4,9,9,9],[-26,-23,23,4],[-43,0,3.5,37],[39,6,10,25]])c.strokeRect(x-a/2,z-b/2,a,b)
  for(const x of [-41,41])for(const z of [-22,22]){c.beginPath();c.arc(x,z,3.3,0,tau);c.stroke();c.clearRect(x-2,z-2,4,4)}
})
mask.alphaTest=.5
mesh(pcb,mask,new T.PlaneGeometry(89.2,51.2).rotateX(-pi/2),0,.02,0)
const controlBoard=part('mcu','STM32G431',deck,[-24,1,8],[-4,10,0],'STM32G431CBU6，170 MHz。电流环 20 kHz，速度环 1 kHz。')
const power=part('power','三相功率级',deck,[26,1.2,6],[0,12,0],'FD6288T 驱动六只 BSC0702LS，三路 5 mΩ 下桥采样。')
const caps=part('caps','母线电容',deck,[21,13,-20],[0,21,-6],'母线电容规格 63 V / 100 µF。封装高度和周边净空待测。')
const ports=part('ports','电源与三相端子',deck,[39,10,6],[12,14,0],'电源与 U、V、W 端子靠板边排列。电源线按直流接线端子示意，圆孔座留空。')
const header=part('header','反馈与调试排针',deck,[-42,7,-5],[-9,14,0],'左侧为 SPI 与 ABZ 信号区，后侧为 SWD、UART 与 CAN。仅表示接口分区。')
const can=part('can','CAN 收发器',deck,[-14,1,-13],[-2,10,-4],'SIT1050T。经典 CAN 500 kbps 为规划速率，目标板通信尚待集成。')
function chip(p,x,z,w,d,n,sides=2) {
  box(p,ink,x,.69,z,w,1.25,d)
  for(let j=0;j<sides;j++) {
    const side=group(p,x,0,z);side.rotation.y=j*tau/sides
    for(let i=0;i<n;i++)box(side,steel,w/2+.18,.28,((i+.5)/n-.5)*d,.64,.4,.47*d/n)
  }
  post(p,tin,x-w*.37,1.32,z-d*.36,.26,.03,12)
}
chip(controlBoard,-24,8,7,7,12,4);text(controlBoard,'STM32',-24,1.33,8,6.4,1.7)
chip(power,4,9,5,8,10);text(power,'FD6288',4,1.33,9,4.7,1.25)
chip(can,-14,-13,4,5,4)
for(let i=0;i<6;i++)chip(power,26,-7+i*5.45,5.3,4.6,4)
for(const z of [-4,6,16]) {
  box(power,bright,14,.45,z,7,.82,3.5);box(power,ink,14,.52,z,4.1,.92,3.55)
  text(power,'R005',14,1,z,4,1.4)
}
for(const x of [21,32]) {
  post(caps,black,x,.1,-20,4.8,12.7,64);post(caps,tin,x,1,-20,4.87,.6,64)
  post(caps,bright,x,12.8,-20,4.3,.36,64)
  const score=group(caps,x,13.18,-20);score.rotation.y=.6
  box(score,tin,0,0,0,6,.04,.14);box(score,tin,0,0,0,.14,.04,6)
}
for(const x of [-34,-23,-12,-1]) {
  box(pcb,ink,x,1,22,6,2,5.8);box(pcb,steel,x,2.2,22,6,.4,5.8)
  post(pcb,black,x,2.4,22,1.78,1.6)
  text(pcb,x===-1?'RST':'K'+(1+(x+34)/11),x,.06,17.6,4.3,1.7,'#056345')
}
box(pcb,blue,-34,2.4,-13,6.2,4.8,6.2);screw(pcb,-34,4.8,-13,1.75)
for(const x of [-28,-23,-18]) {
  box(pcb,tin,x,.25,-6,2.8,.5,1.7);box(pcb,x===-28?red:green,x,.65,-6,1.8,.5,1.6)
}
const ceramic=plastic('#bc9968')
for(const [x,z,count] of [[-37,-5,11],[-34,-5,11],[-14,-5,12],[-10,-5,12],[-6,-5,12],[-2,-5,12],[20,-9,15],[9,-8,5],[15,-9,4],[2,-23,9],[6,-23,9],[10,-23,5]]) {
  for(let i=0;i<count;i++) {
    box(pcb,tin,x,.31,z+i*1.95,2.7,.5,1.08)
    box(pcb,i%3?ceramic:ink,x,.39,z+i*1.95,1.67,.56,1.12)
  }
}
for(const [x,z] of [[-25,-13],[-5,-16],[10,-12]])chip(pcb,x,z,4,4.5,4)
const feedbackPins=[-15,-12.46,-9.92,-7.38,-4.84,-2.3,.24,2.78,5.32]
const canPins=[-16.68,-14.14]
for(const [x,z] of [...Array.from({length:14},(_,i)=>[-42,-15+2.54*i]),...Array.from({length:10},(_,i)=>[-37+2.54*i,-23])]) {
  box(header,dark,x,1.3,z,2.5,2.5,2.5);box(header,gold,x,4.5,z,.61,5.6,.61)
}
const terminalZ=[-4,1,6,11,16]
for(const z of terminalZ) {
  box(ports,green,39.5,4.7,z,10.5,9.4,4.94)
  box(ports,dark,44.78,4,z,.12,3.45,3.42)
  post(ports,dark,39,9.4,z,1.87,.08);post(ports,steel,39,9.48,z,1.51,.17)
  box(ports,graphite,39,9.66,z,2.75,.06,.51).rotation.y=.45
}
box(ports,black,39.6,5,-12,10.8,10,9)
const jack=group(ports,45,5,-12);jack.rotation.y=pi/2
ring(jack,ink,2.8,4,0,.75);ring(jack,dark,0,2.8,0,.1);ring(jack,gold,0,1,0,.54)

// Cable endpoints share the terminal and header coordinates above. Free ends face rearward.
const phase=part('phase','U / V / W 三相线',origin,[13.6,0,-6],origin,'黄、绿、蓝分别表示 U、V、W。线长、弯折和出线方向为排布示意。')
const dc=part('dc','24 V 直流线',origin,[6,-7,-18],origin,'红黑两线引至外部直流电源，电源本体省略。')
const feedback=part('feedback','SPI / ABZ 线束',origin,[-38,-3,-39],origin,'从后盖侧面引到驱动板排针。示意同一传感器的两种反馈路径，未标定针序。')
const bus=part('bus','CAN 双绞线',origin,[-58.4,1,-34],origin,'示意预留 CANH、CANL 出线，远端节点和终端电阻未画出。')
const exit=group(shell,-20.8,0,-22);exit.rotation.y=-pi/2
ring(exit,black,0,4.3,0,1.9,0,0,.34)
box(back,black,-21,1,-33,2,8,6)
const terminal=(z)=>[boardX+44.8,boardY+4,z]
for(const [i,color] of ['#1558d4','#0eaf62','#f5b511'].entries()) {
  const z=terminalZ[i+2],y=-2+2*i
  tube(phase,plastic(color),[terminal(z),[7,-8,z],[12+i*1.5,-5,z-3],[12+i*1.7,y,-12],[15.7,y,-22],[19,y,-22]],.91)
}
for(const [i,m] of [black,red].entries()) {
  const z=terminalZ[i],x=5.2+i*2.3
  tube(dc,m,[terminal(z),[x,-8,z],[x+1,-8,z-5],[x,-8,-21],[x+1,-9,-43]],.96)
  ring(dc,steel,0,.57,-46,-43,x+1,-9,0,18)
}
for(const [i,z] of feedbackPins.entries()) {
  const x=boardX-42, d=i-4
  box(feedback,black,x,boardY+6,z,2.48,7,2.48)
  const color=['#8b5536','#9847bd','#2957cb','#09834b','#f68921','#ffd541','#eeeeec','#cd2325','#282c38'][i]
  tube(feedback,plastic(color),[[x,-2.6,z],[x,-.3,z],[x-5,2,z-3],[-93-d,1,-24],[-83,-1,-40-d],[-38,-3,-39-d],[2,-2,-38-d],[13,0,-33-d*.65],[19,1,-33-d*.61]],.46,90)
}
for(const [i,pin] of canPins.entries()) {
  const x=boardX+pin, points=[[x,-2.5,-23],[x,0,-23],[x,1,-25]]
  box(bus,black,x,boardY+6,-23,2.5,7,2.5)
  for(let k=0;k<=60;k++) {
    const t=k/60,a=t*5*tau+(1-i)*pi
    points.push([boardX-15.41+.63*Math.cos(a),1+Math.sin(a)*.63,-27-22*t])
  }
  tube(bus,i?ivory:plastic('#1b76c2'),points,.56,130)
}

const motor=['shaft','wheel','front','shell','stator','magnet','encoder','back']
const driver=['pcb','feet','mcu','power','caps','ports','header','can']
const wires=['dc','phase','feedback','bus']
const angleControl={label:'输出轴角度',unit:'°',min:0,max:360,step:1,value:0,views:['assembly','motor','feedback'],
  set(angle) { for(const o of [rotor,magnetDisc,dial]) o.rotation.z=angle*pi/180 }
}
const views=[
  {id:'assembly',name:'整机',title:'单关节伺服台架',pose:[-31,32],
   description:'左侧为 FOC 驱动板，右侧为 42EM64 电机。拖动角度滑块，观察轴端蓝色标记与轴尾磁铁同步旋转。',
   labels:['mcu','caps','phase','shell','shaft','wheel','feedback'],
   facts:(option,angle)=>[['额定电压 / 电流','24 V  /  4 A'],['电机 / 极对数','42EM64  /  4'],['主控','STM32G431CBU6'],['位置反馈','KTH7823  ·  SPI + ABZ'],['电角度增量',`${angle*4%360}°  (模 360°)`]],
   note:'电机外形按规格图建模。板卡、支承、内部结构及线束为示意。角度为几何演示，未计入电零位。'},
  {id:'motor',name:'电机',title:'电机与轴系',pose:[-52,29],mode:'explode',parts:motor,
   description:'从后盖沿轴线查看编码板、磁铁、定子和转子。切回装配查看配合位置，切到透视查看轴系。',
   labels:['back','encoder','magnet','stator','shell','front','shaft','wheel'],
   facts:[['规格图 · 法兰','42 × 42 mm'],['安装孔 / 孔距','4 × M3  /  31 × 31 mm'],['机身长','76 ± 1 mm'],['轴径 / 轴伸','Ø5  /  22 ± 1 mm'],['定位凸台','Ø25.1 × 3 mm']],
   note:'内部结构、手轮厚度及分解距离为示意。需核实轴端配合、固定方式与旋转净空。'},
  {id:'wiring',name:'接线',title:'功率与反馈路径',pose:[-7,69],
   description:'黄、绿、蓝三线从功率端子通向电机。多色线束从后盖回到反馈排针，蓝白双绞线为 CAN 预留。分解时隐藏所有线束。',
   labels:['feedback','header','bus','dc','phase','ports'],
   facts:[['直流母线','24 V'],['三相 U / V / W','黄 / 绿 / 蓝'],['启动 / 运行反馈','SPI / ABZ'],['经典 CAN · 规划','500 kbps']],
   note:'接线图仅表示连接关系。针序、极性、弯折余量应以实物为准。CAN 通信待集成。'},
  {id:'driver',name:'驱动板',title:'控制与三相逆变',pose:[-8,62],parts:driver,
   description:'左侧为控制与反馈接口，中部为栅极驱动和采样电路，右侧为三相桥与接线端子。',
   labels:['mcu','power','caps','header','can','ports'],
   facts:[['栅极驱动','FD6288T'],['功率器件','6 × BSC0702LS'],['电流采样','3 × 5 mΩ'],['母线电容','63 V / 100 µF'],['估算板框','90 × 52 × 1.6 mm']],
   note:'板形与器件位置按布局图近似还原。安装孔距、端子外伸和电容高度待实测。'},
  {id:'feedback',name:'磁编码',title:'轴尾磁角度检测',pose:[-49,15],parts:['encoder','magnet','back'],mode:'explode',
   description:'芯片感应面朝向轴尾磁铁。装配视图移去后盖，选左侧视角查看间隙。拖动滑块可观察磁极转动。',
   labels:['magnet','encoder','back'],
   facts:[['磁编码器','KTH7823'],['启动角度','SPI 绝对角'],['增量反馈','ABZ · 1024 线'],['四倍频计数','4096 CPR']],
   note:'磁铁、芯片、后盖尺寸仅为示意。磁铁气隙、同轴度、安装方向与电零位待实物核对。'}
]
// Keep the extra controls local to this review. The shared viewer stays unmodified.
const el=id=>document.getElementById(id)
const style=document.createElement('style')
style.textContent=`
:root{--ink:#152337;--gray:#526277;--blue:#155bc8;--light:#eaf2ff;--line:#dfe6ee;--fill:#f3f6fa}
#stage{background:radial-gradient(circle,#819ab02b .82px,transparent 1px) 0 0/22px 22px,radial-gradient(ellipse at 50% 42%,#fff,#eff3f8)}
#brand>svg{color:var(--blue)}#save{background:var(--blue)}#save:hover{background:#08449e}
#version{white-space:nowrap;color:#516884;background:#f3f6f9;border-color:var(--line)}
#save,#options,.pill,#nav button,dl{border-radius:10px}.pill button,#options button{border-radius:7px}
.pill{border:1px solid #dae1ec;background:#ffffffee}.pill .on{background:#233852}
#nav .on{color:var(--blue)}#position{color:var(--blue);font-weight:600;letter-spacing:.06em}
#readout{font-size:16px;font-weight:650;color:var(--blue);margin-left:auto}#adjust .row{gap:12px}
#motion{padding:5px 9px;background:var(--light);color:var(--blue);border-radius:6px;font-size:12px}
#motion[aria-pressed=true]{color:white;background:var(--blue)}
#detail:not(:empty){position:sticky;top:0;padding:10px 12px;margin:8px 0;border-left:3px solid var(--blue);background:var(--light);color:var(--ink)}
#note{margin-top:16px;border:0;padding:10px 13px;background:#fff7e9;border-radius:8px}#note h3,#pending{color:#77450c}
#tip{color:#4a5c71}#marks{filter:drop-shadow(0 1px 2px #20384e14)}
@media(max-width:690px){#version{display:none}#brand{font-size:15px;gap:5px}#save svg{display:none}#save{padding:10px}#stage{height:clamp(364px,49dvh,500px)}#nav button{min-height:58px}.pill button{min-height:38px}#zoom button{min-height:38px}#parts button,#options button,#motion{min-height:40px}#pose button:nth-child(3){display:inline-flex}}
@media(max-width:410px){#pose button:nth-child(5){display:none}.pill button{padding:6px 7px}}
@media(max-width:351px){#brand>svg,#pose button:nth-child(3){display:none}header{padding:10px}#brand{font-size:14px}}
@media(prefers-reduced-motion:reduce){button{transition:none}}
`
document.head.append(style)
el('list').before(el('note'))
el('parts').before(el('detail'))
const play=document.createElement('button'),slider=el('slider')
play.id='motion';play.type='button';el('readout').after(play)
let clock,frame,activeView
function animate(t) {
  if(!clock)clock=t
  if(t-clock>=40) {
    slider.value=(+slider.value+Math.round(Math.min(100,t-clock)*.06))%360
    slider.dispatchEvent(new Event('input'))
    clock=t
  }
  frame=requestAnimationFrame(animate)
}
function playing(on) {
  cancelAnimationFrame(frame);clock=0;frame=on?requestAnimationFrame(animate):0
  play.setAttribute('aria-pressed',String(on));play.textContent=on?'暂停演示':'演示旋转'
}
play.onclick=()=>playing(!frame)
for(const event of ['pointerdown','keydown'])slider.addEventListener(event,()=>playing(false))
for(const id of ['save','toggles','options','mode','nav','extra']) el(id).addEventListener('click',()=>playing(false),true)
document.addEventListener('visibilitychange',()=>{if(document.hidden) playing(false)})
if(matchMedia('(max-width:690px)').matches)views.find(v=>v.id==='motor').pose=[-22,58]
function onState({view,mode}) {
  if(activeView!==view){
    playing(false)
    activeView=view
    el('options').hidden=Boolean(view.parts && !view.parts.includes('wheel'))
  }
  const exploded=mode==='explode'
  statorSleeve.visible=mode==='solid'
  if(view.id==='feedback')back.visible=mode!=='solid'
  for(const p of parts) {
    if(wires.includes(p.id)) p.object.visible= !exploded && !view.parts
    if(!exploded)continue
    // Keep the board and the axial stack in separate lanes when shown together.
    if(!view.parts && motor.includes(p.id))p.object.position.y=58
    if(view.id==='feedback') p.object.position.z={back:-28,encoder:-11,magnet:6}[p.id]
  }
}
return {title:'单关节 FOC 伺服驱动器',version:'装配示意',unit:'mm',parts,views,control:angleControl,onState,
  options:[{name:'裸轴',hidden:['wheel']},{name:'加装手轮',hidden:[]}]}


