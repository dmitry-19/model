const terrainBodies=[];const terrainMeshes=[];
function makeWall(x,z,w,d,h){
const m=BABYLON.MeshBuilder.CreateBox('wall',{width:w,height:h,depth:d},scene);
m.position.set(x,h*0.5,z);
m.material=new BABYLON.StandardMaterial('wm',scene);
m.material.diffuseColor=new BABYLON.Color3(.30,.28,.40);
const a=new BABYLON.PhysicsAggregate(m,BABYLON.PhysicsShapeType.BOX,{mass:0,friction:1,restitution:0,collisionGroup:64,collisionMask:~0},scene);
staticBodyMap.set(a.body,m);walls.push(m);wallGeo.push({cx:x,cz:z,hw:w*0.5,hd:d*0.5});
return m;}
function terrainAgg(m,type){
try{const a=new BABYLON.PhysicsAggregate(m,type,{mass:0,friction:1.2,restitution:0,collisionGroup:64,collisionMask:~0},scene);terrainBodies.push(a);}catch(_){}
m.isPickable=true;terrainMeshes.push(m);return m;}
function block(x,z,w,h,d,c){
const b=BABYLON.MeshBuilder.CreateBox('blk',{width:w,height:h,depth:d},scene);
b.position.set(x,h/2,z);
const m=new BABYLON.StandardMaterial('bm',scene);m.diffuseColor=c;m.specularColor=new BABYLON.Color3(.02,.02,.03);b.material=m;
return terrainAgg(b,BABYLON.PhysicsShapeType.BOX);}
function ramp(name,xl,xh,z,w,tilt){
const span=Math.abs(xh-xl),rad=tilt*Math.PI/180,len=span/Math.cos(rad),rise=span*Math.tan(rad),t=.04;
const g=BABYLON.MeshBuilder.CreateBox(name,{width:len,height:t,depth:w},scene);
const m=new BABYLON.StandardMaterial(name+'m',scene);m.diffuseColor=new BABYLON.Color3(.26,.22,.32);g.material=m;
g.rotation.z=(xh>xl)?rad:-rad;
g.position.set((xl+xh)/2,rise/2-(t/2)/Math.cos(rad)+.001,z);
return terrainAgg(g,BABYLON.PhysicsShapeType.BOX);}
function plateau(name,x,z,w,d,y){
const t=.04;
const g=BABYLON.MeshBuilder.CreateBox(name,{width:w,height:t,depth:d},scene);
const m=new BABYLON.StandardMaterial(name+'m',scene);m.diffuseColor=new BABYLON.Color3(.22,.28,.26);g.material=m;
g.position.set(x,y-t/2+.001,z);
return terrainAgg(g,BABYLON.PhysicsShapeType.BOX);}
let _bi=0;const bumpMats=[];
function bump(x,z,r,h){
const s=BABYLON.MeshBuilder.CreateSphere('bump'+(_bi++),{diameter:r*2,segments:8},scene);
s.position.set(x,h/2-.015,z);s.scaling.y=h/(r*2);s.material=bumpMats[_bi%bumpMats.length];
const hull=BABYLON.PhysicsShapeType.CONVEX_HULL;
return terrainAgg(s,hull!==undefined?hull:BABYLON.PhysicsShapeType.BOX);}
function buildTerrain(){
if(terrainMeshes.length)return;
const bc=[new BABYLON.Color3(.30,.42,.24),new BABYLON.Color3(.42,.34,.24),new BABYLON.Color3(.24,.34,.22),new BABYLON.Color3(.36,.38,.34)];
for(let i=0;i<4;i++){const m=new BABYLON.StandardMaterial('bpm'+i,scene);m.diffuseColor=bc[i];m.emissiveColor=bc[i].scale(.1);bumpMats.push(m);}
block(3,0,.6,.05,3,new BABYLON.Color3(.42,.24,.30));
block(4,0,.6,.10,3,new BABYLON.Color3(.36,.28,.38));
block(5,0,.6,.20,3,new BABYLON.Color3(.28,.34,.46));
block(7,0,.6,.30,3,new BABYLON.Color3(.32,.44,.30));
const RA=15,RR=3*Math.tan(RA*Math.PI/180);
ramp('rampUp',10,13,0,3,RA);plateau('plateau',14,0,2,3,RR);ramp('rampSide',18,21,-4.5,2.4,12);
const CZ=[-2.4,-1.6,-.8,0,.8,1.6,2.4];
for(let r=0;r<16;r++){const t=r/15,xb=16+t*8,hb=Math.max(.05,.6*(1-t*t));
for(let j=0;j<CZ.length;j++)bump(xb+(Math.random()-.5)*.35,CZ[j]+(Math.random()-.5)*.2,.17+Math.random()*.1,Math.max(.02,hb*(.7+Math.random()*.6)));}
log('🏗 полигон: ступени 3..7, рампа 10..13, плато 14, кочки 16..24','#4f8');}
function ensureTerrain(){
for(let i=terrainMeshes.length-1;i>=0;i--)if(terrainMeshes[i].isDisposed())terrainMeshes.splice(i,1);
if($('terrOn')&&$('terrOn').checked===false)return;
buildTerrain();}
function initWorld(){
ground=BABYLON.MeshBuilder.CreateBox('ground',{width:80,depth:40,height:.1},scene);
ground.position.set(14,GROUND_Y-.05,0);
ground.material=new BABYLON.StandardMaterial('gm',scene);
ground.material.diffuseColor=new BABYLON.Color3(.10,.115,.14);
ground.material.specularColor=new BABYLON.Color3(.02,.03,.04);
const ga=new BABYLON.PhysicsAggregate(ground,BABYLON.PhysicsShapeType.BOX,{mass:0,friction:1.2,restitution:0,collisionGroup:64,collisionMask:~0},scene);
groundBody=ga.body;staticBodyMap.set(groundBody,ground);ground.isPickable=true;
for(let i=-38;i<=38;i+=2){
const c=i===0?new BABYLON.Color3(.20,.46,.34):(i%10===0?new BABYLON.Color3(.15,.19,.25):new BABYLON.Color3(.09,.11,.15));
const l1=BABYLON.MeshBuilder.CreateLines('gl',{points:[new BABYLON.Vector3(i,.002,-20),new BABYLON.Vector3(i,.002,20)]},scene);
l1.color=c;l1.isPickable=false;
if(i>=-20&&i<=20){const l2=BABYLON.MeshBuilder.CreateLines('gl',{points:[new BABYLON.Vector3(-38,.002,i),new BABYLON.Vector3(38,.002,i)]},scene);l2.color=c;l2.isPickable=false;}}
makeWall(14,6.5,44,.3,2.5);makeWall(14,-6.5,44,.3,2.5);
makeWall(-8,0,.3,13,2.5);makeWall(36,0,.3,13,2.5);
buildTerrain();
if($('terrOn'))$('terrOn').addEventListener('change',e=>{
if(e.target.checked)buildTerrain();
else{for(const m of terrainMeshes){try{m.dispose();}catch(_){}}terrainMeshes.length=0;log('полигон убран','#fa0');}});
}