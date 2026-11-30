/* Стены: DYN держит солвер (J = ev.impulse), KIN зажимаем сами по реальной полуоси. */
const MASTER_WALL_R=0.34,MIN_IMPACT_J_WALL=18;
function wallRadius(ref){return Math.max(bodyRadius(ref),0.06)+0.02;}
function wallFaceNormal(g,p){
const dx=p.x-g.cx,dz=p.z-g.cz;
if(Math.abs(dx)-g.hw>=Math.abs(dz)-g.hd)return new BABYLON.Vector3(dx>=0?1:-1,0,0);
return new BABYLON.Vector3(0,0,dz>=0?1:-1);}
function pushOutOfWalls(pos,radius){
if(!pos||!wallGeo.length)return pos;
for(let pass=0;pass<3;pass++){
let moved=false;
for(const g of wallGeo){
const dx=pos.x-g.cx,dz=pos.z-g.cz;
const ox=(g.hw+radius)-Math.abs(dx),oz=(g.hd+radius)-Math.abs(dz);
if(ox>0&&oz>0){if(ox<oz)pos.x+=(dx>=0?1:-1)*ox;else pos.z+=(dz>=0?1:-1)*oz;moved=true;}}
if(!moved)break;}
return pos;}
function clampToWallsWithNormal(pos,radius){
if(!pos||!wallGeo.length)return null;
let result=null;
for(let pass=0;pass<2;pass++)for(const g of wallGeo){
const dx=pos.x-g.cx,dz=pos.z-g.cz;
const ox=(g.hw+radius)-Math.abs(dx),oz=(g.hd+radius)-Math.abs(dz);
if(ox>0&&oz>0){
let nx=0,nz=0;
if(ox<oz){nx=dx>=0?1:-1;pos.x+=nx*ox;}else{nz=dz>=0?1:-1;pos.z+=nz*oz;}
result={normalOut:new BABYLON.Vector3(nx,0,nz)};}}
return result;}
function queueWallImpact(ref,normalOut,vn,point,now,solverImpulse){
const key='wall:'+ref.name;
if(now-(proximityCooldown.get(key)||0)<WALL_HIT_COOLDOWN_MS)return;
const recent=recentImpactTimes.filter(t=>now-t<1000);
if(recent.length>=MAX_IMPACTS_PER_SEC)return;
const J=solverImpulse>0?solverImpulse:safeMass(ref.agg.body)*Math.max(vn,0);
if(J<MIN_IMPACT_J_WALL)return;
proximityCooldown.set(key,now);recentImpactTimes.length=0;recentImpactTimes.push(...recent,now);
if(J>=THREAT_J_GLOBAL){lastGlobalWallImpactAt=now;lastGlobalWallImpactJ=J;}
impactQueue.push({boneName:ref.masterBone?.name||ref.bone.name,refName:ref.name,J,
hitDir:normalOut.scale(-1),source:'wall',wasKin:ref._motionType==='KIN',virtual:false,
solver:solverImpulse>0,point:point?point.clone():null,bounceNormal:normalOut.clone(),vn});
collisionStats.impacts++;}
function handleWallBodyContact(ref,otherBody,point,now,solverImpulse){
const wm=staticBodyMap.get(otherBody);if(!wm)return;
const idx=walls.indexOf(wm);if(idx<0)return;
const prev=ref._wallContactMs||0;ref._wallContactMs=now;
const p=point||ref.mesh.getAbsolutePosition(),g=wallGeo[idx];
const n=g?wallFaceNormal(g,p):wallNormalOut(wm,point,ref.mesh.getAbsolutePosition());
if(!n)return;
let v=preStepVelocities.get(ref.agg.body);
if(!v){try{v=ref.agg.body.getLinearVelocity();}catch(_){}}
const vn=v?-BABYLON.Vector3.Dot(v,n):0;
if(!(solverImpulse>0)&&vn<WALL_MIN_SPEED)return;
if(!((now-prev)>WALL_CONTACT_MS)&&vn<WALL_MIN_SPEED*WALL_PRESS_SPEED_MULT)return;
queueWallImpact(ref,n,vn,p,now,solverImpulse||0);}
function resolveMasterWallMove(pos,moveDir,desiredVel,dt,now){
const speed=desiredVel.length(),bx=pos.x,bz=pos.z;
if(speed*dt>1e-6)pos.addInPlace(moveDir.scale(speed*dt));
pushOutOfWalls(pos,MASTER_WALL_R);
if(speed>0.5){
const actual=Math.hypot(pos.x-bx,pos.z-bz)/Math.max(dt,1e-3);
if(actual<speed*MASTER_BLOCK_SPEED_K){masterWallLastHit=now;controllerSpeedCur=lerp(controllerSpeedCur,0,1-Math.exp(-dt*6));}}}
function softPushMasterBody(pos){return pushOutOfWalls(pos,MASTER_WALL_R);}
function softPushMasterAfterLeash(pos){return pushOutOfWalls(pos,MASTER_WALL_R);}
function getMasterLeashRate(d){return d?COM_LEASH_RATE:0;}