/* Инструменты + ANTICIPATION (перевод в DYN до контакта → солвер считает верный обмен).
   Скорость биты приведена к человеческому замаxу: раньше 50 м/с давало J≈25 на любом теле. */
const ANT_TIME=0.28,ANT_HOLD_MS=380,ANT_MIN_SPEED=3.0,ANT_PAD=0.06;
const ANT_MIN_J=22,ANT_MAX_BODIES=6,ANT_COOLDOWN_MS=240,THREAT_MIN_SPEED=1.0;
const BAT_MASS=5,BALL_MASS=60,BAT_DRAG_GAIN=14,BAT_DRAG_MAXV=16;
const antLast=new Map();
function collectThreats(){
const out=[];
if(ballMesh&&ballAgg&&ballAgg.body){
let v=preStepVelocities.get(ballAgg.body);if(!v){try{v=ballAgg.body.getLinearVelocity();}catch(_){}}
if(v&&v.length()>=THREAT_MIN_SPEED)out.push({name:'ball',mesh:ballMesh,body:ballAgg.body,pos:ballMesh.getAbsolutePosition(),vel:v,radius:.5,mass:safeMass(ballAgg.body)});}
if(batMesh&&batAgg&&batAgg.body){
let v=preStepVelocities.get(batAgg.body);if(!v){try{v=batAgg.body.getLinearVelocity();}catch(_){}}
if(v&&v.length()>=THREAT_MIN_SPEED)out.push({name:'bat',mesh:batMesh,body:batAgg.body,pos:batMesh.getAbsolutePosition(),vel:v,radius:.35,mass:safeMass(batAgg.body)});}
if(typeof stickMesh!=='undefined'&&stickMesh&&typeof stickAgg!=='undefined'&&stickAgg&&stickAgg.body){
let v=preStepVelocities.get(stickAgg.body);if(!v){try{v=stickAgg.body.getLinearVelocity();}catch(_){}}
if(v&&v.length()>=THREAT_MIN_SPEED){
const sgn=(typeof stickFreeSign!=='undefined')?stickFreeSign:1;
const len=(typeof STICK_LEN!=='undefined')?STICK_LEN:1.6;
const fw=BABYLON.Vector3.TransformCoordinates(new BABYLON.Vector3(sgn*len*0.5,0,0),stickMesh.getWorldMatrix());
let w=BABYLON.Vector3.Zero();try{w=stickAgg.body.getAngularVelocity()||w;}catch(_){}
const ve=v.add(BABYLON.Vector3.Cross(w,fw.subtract(stickMesh.getAbsolutePosition())));
out.push({name:'stick',mesh:stickMesh,body:stickAgg.body,pos:fw,vel:ve,radius:.14,mass:safeMass(stickAgg.body)});}}
return out;}
function checkAnticipation(){
const now=performance.now();
if(now<impactIgnoreUntil||isDownState()||fsmState===FSM.SETTLE)return;
const threats=collectThreats();if(!threats.length)return;
for(const t of threats){
const speed=t.vel.length();if(speed<ANT_MIN_SPEED)continue;
if(now-(antLast.get(t.name)||0)<ANT_COOLDOWN_MS)continue;
const dir=t.vel.scale(1/speed),maxDist=speed*ANT_TIME;
const cand=[];
for(const ref of refs){
if(!ref.rmBone||ref._motionType!=='KIN')continue;
const toBody=ref.mesh.getAbsolutePosition().subtract(t.pos);
const proj=BABYLON.Vector3.Dot(toBody,dir);
if(proj<-0.05||proj>maxDist)continue;
const perp=toBody.subtract(dir.scale(proj)).length();
if(perp>t.radius+bodyRadius(ref)+ANT_PAD)continue;
const tDir=toBody.lengthSquared()>1e-6?toBody.scale(1/toBody.length()):dir;
const closing=BABYLON.Vector3.Dot(t.vel,tDir);
if(closing<ANT_MIN_SPEED)continue;
const mT=safeMass(ref.agg.body),red=(t.mass*mT)/Math.max(1e-3,t.mass+mT),predJ=red*closing;
if(predJ<ANT_MIN_J)continue;
cand.push({ref,d:proj,J:predJ});}
if(!cand.length)continue;
cand.sort((a,b)=>a.d-b.d);
const set=new Set();
for(const c of cand.slice(0,ANT_MAX_BODIES)){
set.add(c.ref);
if(c.J>=THREAT_J_CHAIN)for(const r of refsOfChain(chainOfRef(c.ref)))set.add(r);}
if(cand[0].J>=THREAT_J_GLOBAL)for(const r of refs)set.add(r);
antLast.set(t.name,now);
requestActivation([...set],ANT_HOLD_MS,'ant:'+t.name);
diagLog('ant',t.name+' J≈'+cand[0].J.toFixed(0)+' → '+set.size+' тел',3);}}
function ensureBat(){if(batMesh)return;
batMesh=BABYLON.MeshBuilder.CreateSphere('bat',{diameter:.5,segments:16},scene);
const bm=new BABYLON.StandardMaterial('bmb',scene);bm.diffuseColor=new BABYLON.Color3(.95,.7,.2);bm.emissiveColor=new BABYLON.Color3(.3,.2,.02);
batMesh.material=bm;batMesh.isPickable=true;batMesh.alwaysSelectAsActiveMesh=true;batMesh.isChar=true;
batAgg=new BABYLON.PhysicsAggregate(batMesh,BABYLON.PhysicsShapeType.SPHERE,{mass:BAT_MASS,restitution:.3,friction:.6,collisionGroup:64,collisionMask:~0},scene);
try{batAgg.body.setAngularDamping(.6);batAgg.body.setLinearDamping(.2);}catch(_){}
try{batAgg.body.setTransformation(new BABYLON.Vector3(3,2,3),IDENTQ());}catch(_){}
batMesh.position.set(3,2,3);}
function teleportBatToCamera(){if(!batMesh||!batAgg){ensureBat();return;}
const cd=camera.getForwardRay().direction.clone().normalize(),pos=camera.position.add(cd.scale(2));
try{batAgg.body.setMotionType(BABYLON.PhysicsMotionType.DYNAMIC);batAgg.body.setTransformation(pos,IDENTQ());
batAgg.body.setLinearVelocity(BABYLON.Vector3.Zero());batAgg.body.setAngularVelocity(BABYLON.Vector3.Zero());batAgg.body.wakeUp();}catch(_){}
batMesh.position.copyFrom(pos);log('🥎 Bat → камера','#fc8');}
function updateBatDrag(dt){if(!batStateDrag||!batMesh||!batAgg)return;
const ray=scene.createPickingRay(scene.pointerX,scene.pointerY,BABYLON.Matrix.Identity(),camera);
const den=BABYLON.Vector3.Dot(ray.direction,batPlaneNormal);if(Math.abs(den)<1e-6)return;
const t=BABYLON.Vector3.Dot(batPlanePoint.subtract(ray.origin),batPlaneNormal)/den;if(t<=0)return;
const target=ray.origin.add(ray.direction.scale(t)),cur=batMesh.getAbsolutePosition();
const v=target.subtract(cur).scale(BAT_DRAG_GAIN);clampLength(v,BAT_DRAG_MAXV);
try{batAgg.body.setLinearVelocity(v);batAgg.body.wakeUp();}catch(_){}}
function ensureBall(){if(ballMesh)return;
ballMesh=BABYLON.MeshBuilder.CreateSphere('ball',{diameter:1,segments:24},scene);
const bm=new BABYLON.StandardMaterial('bm',scene);bm.diffuseColor=new BABYLON.Color3(1,.35,.15);bm.emissiveColor=new BABYLON.Color3(.4,.08,.02);
ballMesh.material=bm;ballMesh.isPickable=false;ballMesh.isChar=true;
ballAgg=new BABYLON.PhysicsAggregate(ballMesh,BABYLON.PhysicsShapeType.SPHERE,{mass:BALL_MASS,restitution:.1,friction:.6,collisionGroup:64,collisionMask:~0},scene);
try{ballAgg.body.setAngularDamping(.4);}catch(_){}}
function launchBall(){if(!rootRef||!refs.length)return;ensureBall();
const COM=getBodyCenterOfMass();
const cd=camera.getForwardRay().direction.clone();cd.y=0;cd.normalize();
const from=camera.position.add(cd.scale(3));from.y=COM.y+0.3;
const speed=Math.max(8,parseFloat(($('ballSpeed')||{}).value)||16);
const dir=COM.subtract(from).normalize();
try{ballAgg.body.setGravityFactor(0);ballAgg.body.setTransformation(from,IDENTQ());
ballAgg.body.setLinearVelocity(dir.scale(speed));ballAgg.body.setAngularVelocity(BABYLON.Vector3.Zero());ballAgg.body.wakeUp();}catch(_){}
ballMesh.position.copyFrom(from);ballHomingActive=true;ballHoming.speed=speed;ballHoming.startedAt=performance.now();
log('🔴 ball × '+speed.toFixed(1)+' m/s','#fc8');}
function updateBallHoming(){if(!ballHomingActive||!ballMesh||!ballAgg)return;
if(performance.now()-ballHoming.startedAt>ballHoming.durationMs){ballHomingActive=false;try{ballAgg.body.setGravityFactor(1);}catch(_){}return;}
const COM=getBodyCenterOfMass(),bp=ballMesh.getAbsolutePosition();
if(COM.subtract(bp).length()<0.65){ballHomingActive=false;try{ballAgg.body.setGravityFactor(1);}catch(_){}return;}
try{ballAgg.body.setLinearVelocity(COM.subtract(bp).normalize().scale(ballHoming.speed));ballAgg.body.wakeUp();}catch(_){}}
function tryImpact(attackerBody,attMesh,attRadius,source,ref,minJ){
if(slaveBodyMap.has(attackerBody))return null;
const rpos=ref.mesh.getAbsolutePosition(),pos=attMesh.getAbsolutePosition(),r=bodyRadius(ref);
const vA=getBodyVelCached(attackerBody),vT=getBodyVelCached(ref.agg.body);
const rel=vA.subtract(vT),rv=rel.length();if(rv<2.0)return null;
const velDir=rel.scale(1/rv);
const contactR=attRadius+r+rv*FIXED_STEP;
const toT=rpos.subtract(pos),d=toT.length();if(d>contactR)return null;
const toTD=d>1e-6?toT.scale(1/d):velDir;
const align=BABYLON.Vector3.Dot(velDir,toTD);if(align<0.5)return null;
const closing=rv*align;
const mA=safeMass(attackerBody),mT=safeMass(ref.agg.body);
const J=((mA*mT)/Math.max(1e-3,mA+mT))*closing*1.1;
if(J<minJ)return null;
const now=performance.now(),key=source+':'+ref.name;
if(now-(proximityCooldown.get(key)||0)<260)return null;
const recent=recentImpactTimes.filter(t=>now-t<1000);if(recent.length>=MAX_IMPACTS_PER_SEC)return null;
proximityCooldown.set(key,now);recentImpactTimes.length=0;recentImpactTimes.push(...recent,now);
return {boneName:ref.masterBone?.name||ref.bone.name,refName:ref.name,J,hitDir:velDir.clone(),source,
wasKin:ref._motionType==='KIN',virtual:false,solver:false,point:rpos.subtract(velDir.scale(r*.8))};}
function detectImpacts(){
if(performance.now()<impactIgnoreUntil||fsmState===FSM.SETTLE)return;
if(batMesh&&batAgg&&batAgg.body)for(const ref of refs){const r=tryImpact(batAgg.body,batMesh,.35,'bat',ref,MIN_IMPACT_J_BAT);if(r)impactQueue.push(r);}
if(ballMesh&&ballAgg&&ballAgg.body)for(const ref of refs){const r=tryImpact(ballAgg.body,ballMesh,.5,'ball',ref,MIN_IMPACT_J_BALL);
if(r){impactQueue.push(r);ballHomingActive=false;try{ballAgg.body.setGravityFactor(1);ballAgg.body.setLinearVelocity(ballAgg.body.getLinearVelocity().scale(.25));}catch(_){}}}}