function startSettle(){
setState(FSM.SETTLE,SETTLE_TIME);
controlLevel=1;stability=1;getupBlend=0;getupCanStand=true;_bothLegsWarned=false;
fallBlend=0;controllerSpeedCur=0;
legInjury.L='OK';legInjury.R='OK';clearActivations();resetChains();
_stiffState.clear();proximityCooldown.clear();recentImpactTimes.length=0;
masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;
const now=performance.now();
for(const r of refs){
try{r.agg.body.setTransformation(r.bindBodyPos,r.bindBodyRot);}catch(_){}
try{r.agg.body.setLinearVelocity(BABYLON.Vector3.Zero());r.agg.body.setAngularVelocity(BABYLON.Vector3.Zero());}catch(_){}
try{r.agg.body.setGravityFactor(0);r.agg.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);r.agg.body.wakeUp();}catch(_){}
r.limbHealth=1;r.limbStrength=1;r._motionType='KIN';r._dynSince=0;r._kinSince=now;
clearRefHistory(r);
r._kinEaseFromPos=r.bindBodyPos.clone();r._kinEaseFromRot=r.bindBodyRot.clone();r._kinEaseStart=now;r._easeDurOverride=0.15;
r._lastGroundMs=0;applyLimbTint(r);}
impactIgnoreUntil=performance.now()+GRACE_TIME_MS;
log('⟲ START (KIN-default)','#8cf');}
function setState(s,t){const old=fsmState;fsmState=s;fsmTimer=t;
log('🎬 '+old+' → '+s,'#8cf');}
function enterFalling(p){
setState(FSM.FALLING,p);
fallBlend=0;controlLevel=1;getupBlend=0;getupCanStand=true;controllerSpeedCur=0;
masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;
clearActivations();
for(const r of refs)sanitizeBodyForFall(r);}
function healAll(dt){for(const r of refs)if(r.limbHealth<1){r.limbHealth=Math.min(1,r.limbHealth+dt*P.healRate);r.limbStrength=0.35+0.65*r.limbHealth;applyLimbTint(r);}}
function stepFSM(dt){
fsmTimer-=dt;
switch(fsmState){
case FSM.SETTLE: if(fsmTimer<=0){log('✅ START → CONTROL','#4f8');setState(FSM.CONTROL,0);} break;
case FSM.CONTROL:
controlLevel=Math.min(1,controlLevel+dt*1.5);fallBlend=0;
stability=Math.min(1,stability+dt*STABILITY_RECOVER);healAll(dt);
break;
case FSM.FALLING:
fallBlend=Math.min(1,fallBlend+dt/FALL_TRANSITION_TIME);
controlLevel=Math.max(0,1-fallBlend);
if(fsmTimer<=0){const py=rootRef?rootRef.mesh.getAbsolutePosition().y:1;
if(py<0.35){applyGroundImpact();fallBlend=1;controlLevel=0;setState(FSM.GROUNDED,GROUNDED_HOLD);}else fsmTimer=0.3;}
break;
case FSM.GROUNDED: controlLevel=0;fallBlend=1;healAll(dt);
if(fsmTimer<=0){
log('⏫ GETUP','#8cf');getupBlend=0;getupCanStand=true;controlLevel=0;
if(masterMesh){const com=getBodyCenterOfMass();
masterMesh.position.x=com.x;masterMesh.position.z=com.z;masterMesh.position.y=Math.max(com.y,GROUND_Y+0.1);
pushOutOfWalls(masterMesh.position,MASTER_WALL_R||0.34);
masterMesh.rotationQuaternion=BABYLON.Quaternion.RotationAxis(UP,masterYaw);masterMesh.computeWorldMatrix(true);}
setState(FSM.GETUP,GETUP_TIMEOUT);}
break;
case FSM.GETUP:{
getupBlend=Math.min(1,getupBlend+dt/GETUP_BLEND_TIME);
fallBlend=Math.max(0,1-getupBlend);
controlLevel=smoothstep01(getupBlend);
healAll(dt);
stability=Math.min(1,stability+dt*STABILITY_GETUP_RECOVER);
if(getupBlend>=1||fsmTimer<=0){
log('✅ GETUP → CONTROL','#4f8');
setState(FSM.CONTROL,0);controlLevel=1;fallBlend=0;getupBlend=0;getupCanStand=true;clearActivations();resetChains();
masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;}
break;}}
}
function snapSlaveToMaster(easeDur=0){
if(!refs.length||!responseMaster||!responseMaster.mesh)return;
const now=performance.now();
for(const r of refs){
if(!r.rmBone)continue;
const t=getRMTarget(r);if(!t)continue;
clearRefHistory(r);
try{r.agg.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);}catch(_){}
try{r.agg.body.setTransformation(t.pos,t.rot);}catch(_){}
try{r.agg.body.setLinearVelocity(BABYLON.Vector3.Zero());r.agg.body.setAngularVelocity(BABYLON.Vector3.Zero());}catch(_){}
try{r.mesh.position.copyFrom(t.pos);if(!r.mesh.rotationQuaternion)r.mesh.rotationQuaternion=t.rot.clone();else r.mesh.rotationQuaternion.copyFrom(t.rot);r.mesh.computeWorldMatrix(true);}catch(_){}
r._motionType='KIN';r._kinSince=now;r._dynSince=0;r.limbHealth=1;r.limbStrength=1;
resetKinEase(r);applyLimbTint(r);}
_stiffState.clear();clearActivations();resetChains();
setState(FSM.CONTROL,0);controlLevel=1;stability=1;getupBlend=0;getupCanStand=true;fallBlend=0;controllerSpeedCur=0;
masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;
impactIgnoreUntil=0;impactQueue=[];wakeAll();log('⟲ Snap','#8df');}
function resetStates(){
clearActivations();resetChains();setState(FSM.CONTROL,0);
controlLevel=1;stability=1;getupBlend=0;getupCanStand=true;fallBlend=0;controllerSpeedCur=0;
impactIgnoreUntil=0;impactQueue=[];masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;
legInjury.L='OK';legInjury.R='OK';proximityCooldown.clear();recentImpactTimes.length=0;_stiffState.clear();
collisionStats.events=0;collisionStats.impacts=0;collisionStats.ground=0;collisionStats.self=0;
snapSlaveToMaster(0);log('🔄 Reset','#8cf');}
function die(){
fallBlend=0;getupBlend=0;getupCanStand=true;clearActivations();controllerSpeedCur=0;
masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;
setState(FSM.FALLING,99999);
controlLevel=1;
for(const r of refs)sanitizeBodyForFall(r);
log('💀 Die (explicit)','#f88');}