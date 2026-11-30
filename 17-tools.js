let stickMesh=null,stickAgg=null;
let stickDrag=false,stickGrabLocal=null,stickFreeSign=1;
let stickDragPlaneNormal=null,stickDragPlanePoint=null;
const STICK_LEN=1.6,STICK_THICK=0.06,STICK_MASS=2.0;
const STICK_GRAB_FORCE=900,STICK_GRAB_DAMP=30,STICK_MAX_FORCE_MULT=1600;
const STICK_MIN_J=14,STICK_HIT_COOLDOWN=220;
function spawnStick(){
if(stickMesh){removeStick();return;}
stickMesh=BABYLON.MeshBuilder.CreateBox('stick',{width:STICK_LEN,height:STICK_THICK,depth:STICK_THICK},scene);
const mt=new BABYLON.StandardMaterial('stickMat',scene);
mt.diffuseColor=new BABYLON.Color3(0.62,0.42,0.22);mt.emissiveColor=new BABYLON.Color3(0.12,0.07,0.02);
stickMesh.material=mt;stickMesh.isPickable=true;stickMesh.alwaysSelectAsActiveMesh=true;stickMesh.isChar=true;
const spawn=camera.position.add(camera.getForwardRay().direction.scale(2));
stickMesh.position.copyFrom(spawn);
stickAgg=new BABYLON.PhysicsAggregate(stickMesh,BABYLON.PhysicsShapeType.BOX,
{mass:STICK_MASS,friction:0.5,restitution:0.05,collisionGroup:64,collisionMask:~0},scene);
try{stickAgg.body.setAngularDamping(0.15);stickAgg.body.setLinearDamping(0.15);}catch(_){}
setupStickCollision();
log('🪵 Палка создана — хватай за конец и маши','#fc8');}
function removeStick(){
if(stickAgg){try{stickAgg.dispose();}catch(_){}}
if(stickMesh){try{stickMesh.dispose();}catch(_){}}
stickMesh=null;stickAgg=null;stickDrag=false;stickGrabLocal=null;}
function stickPointVelocity(worldPoint){
let vcm=BABYLON.Vector3.Zero(),w=BABYLON.Vector3.Zero();
try{vcm=stickAgg.body.getLinearVelocity()||vcm;}catch(_){}
try{w=stickAgg.body.getAngularVelocity()||w;}catch(_){}
return vcm.add(BABYLON.Vector3.Cross(w,worldPoint.subtract(stickMesh.getAbsolutePosition())));}
function startStickDrag(pickedPoint){
if(!stickMesh||!stickAgg)return;
stickDrag=true;camera.detachControl();
const invW=BABYLON.Matrix.Invert(stickMesh.getWorldMatrix());
const local=BABYLON.Vector3.TransformCoordinates(pickedPoint,invW);
stickFreeSign=local.x>=0?-1:1;
stickGrabLocal=new BABYLON.Vector3(-stickFreeSign*STICK_LEN*0.5,0,0);
stickDragPlaneNormal=camera.getForwardRay().direction.clone().normalize();
stickDragPlanePoint=pickedPoint.clone();}
function endStickDrag(){
if(!stickDrag)return;
stickDrag=false;stickGrabLocal=null;camera.attachControl(canvas,true);}
function updateToolDrag(dt){
if(!stickDrag||!stickMesh||!stickAgg||!stickGrabLocal)return;
const ray=scene.createPickingRay(scene.pointerX,scene.pointerY,BABYLON.Matrix.Identity(),camera);
const den=BABYLON.Vector3.Dot(ray.direction,stickDragPlaneNormal);if(Math.abs(den)<1e-6)return;
const t=BABYLON.Vector3.Dot(stickDragPlanePoint.subtract(ray.origin),stickDragPlaneNormal)/den;if(t<=0)return;
const target=ray.origin.add(ray.direction.scale(t));
const cur=BABYLON.Vector3.TransformCoordinates(stickGrabLocal,stickMesh.getWorldMatrix());
let vel=BABYLON.Vector3.Zero();try{vel=stickAgg.body.getLinearVelocity()||vel;}catch(_){}
const m=safeMass(stickAgg.body);
const force=target.subtract(cur).scale(STICK_GRAB_FORCE).subtract(vel.scale(STICK_GRAB_DAMP)).scaleInPlace(m);
clampLength(force,m*STICK_MAX_FORCE_MULT);
try{stickAgg.body.applyForce(force,cur);stickAgg.body.wakeUp();}catch(_){}}
function setupStickCollision(){
if(!stickAgg||!stickAgg.body)return;
try{stickAgg.body.setCollisionCallbackEnabled(true);}catch(_){return;}
let obs=null;try{obs=stickAgg.body.getCollisionObservable();}catch(_){return;}
if(!obs)return;
obs.add((ev)=>{try{
const now=performance.now();
if(now<impactIgnoreUntil||fsmState===FSM.SETTLE)return;
if(!isCollisionStart(ev))return;
const my=stickAgg.body;
let other=ev.collidedAgainst;if(!other||other===my)other=ev.collider;
if(!other||other===my)return;
if(!slaveBodyMap.has(other))return;
const ref=slaveBodyMap.get(other);
const key='stick:'+ref.name;
if(now-(proximityCooldown.get(key)||0)<STICK_HIT_COOLDOWN)return;
const mS=safeMass(my),mB=safeMass(other);
const wasKin=ref._motionType==='KIN';
const raw=ev.impulse||0;
let J=raw;
if(J>0&&wasKin)J*=mB/Math.max(1e-3,mS+mB);
if(!(J>0)){
const pt0=ev.point?ev.point.clone():ref.mesh.getAbsolutePosition();
const rel=stickPointVelocity(pt0).subtract(getBodyVelCached(other));
if(rel.length()<2)return;
J=((mS*mB)/Math.max(1e-3,mS+mB))*rel.length();}
if(J<STICK_MIN_J)return;
proximityCooldown.set(key,now);
const pt=ev.point?ev.point.clone():ref.mesh.getAbsolutePosition();
const rel=stickPointVelocity(pt).subtract(getBodyVelCached(other));
const hitDir=rel.lengthSquared()>1e-6?rel.normalize():new BABYLON.Vector3(0,0,1);
impactQueue.push({boneName:ref.masterBone?.name||ref.bone.name,refName:ref.name,J,hitDir,
source:'stick',wasKin,virtual:false,solver:raw>0,point:pt});
collisionStats.impacts++;
}catch(e){console.error('[stick]',e);}});}
on('stickBtn','click',spawnStick);