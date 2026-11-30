function clearRefHistory(r){
r._prevPos=null;r._prevRot=null;r._prevTime=0;r._kinVel=null;r._kinAngVel=null;
r._rmSmoothPos=null;r._rmSmoothRot=null;
r._stuckTimer=0;r._isStuck=false;r._stuckFactor=1;r._prevErrDist=null;r._wallContactMs=0;
r._longDynamic=false;r._returnHold=0;}
function resetKinEase(r){r._kinEaseFromPos=null;r._kinEaseFromRot=null;r._kinEaseStart=0;r._easeDurOverride=0;}
function toDynamicSmooth(ref,reason,cleanVel){
if(!ref||ref._motionType==='DYN')return;
let lv=ref._kinVel?ref._kinVel.clone():BABYLON.Vector3.Zero();
let av=ref._kinAngVel?ref._kinAngVel.clone():BABYLON.Vector3.Zero();
if(cleanVel){if(lv.y>FALL_UP_CLAMP)lv.y=0;lv.x*=FALL_H_SCALE;lv.z*=FALL_H_SCALE;av.set(0,0,0);}
clampLength(lv,MAX_LIN_VEL*0.5);clampLength(av,MAX_LIN_VEL*0.3);
try{ref.agg.body.setMotionType(BABYLON.PhysicsMotionType.DYNAMIC);}catch(_){}
try{ref.agg.body.setLinearVelocity(lv);ref.agg.body.setAngularVelocity(av);ref.agg.body.wakeUp();}catch(_){}
ref._motionType='DYN';ref._dynSince=performance.now();
clearRefHistory(ref);resetKinEase(ref);
if(reason&&!String(reason).startsWith('wall-prox'))diagLog('kin','KIN→DYN '+ref.name+' ['+reason+']',3);}
function toKinematicEase(ref,now,easeDur){
const cp=ref.mesh.getAbsolutePosition(),cr=ref.mesh.rotationQuaternion||IDENTQ();
clearRefHistory(ref);
ref._kinEaseFromPos=cp.clone();ref._kinEaseFromRot=cr.clone();
ref._kinEaseStart=now;ref._easeDurOverride=easeDur||0;
try{ref.agg.body.setMotionType(BABYLON.PhysicsMotionType.ANIMATED);}catch(_){}
try{ref.agg.body.setTransformation(cp,cr);}catch(_){}
try{ref.agg.body.setLinearVelocity(BABYLON.Vector3.Zero());ref.agg.body.setAngularVelocity(BABYLON.Vector3.Zero());}catch(_){}
ref._motionType='KIN';ref._kinSince=now;}
function sanitizeBodyForFall(ref){
try{ref.agg.body.wakeUp();}catch(_){}
let v=BABYLON.Vector3.Zero();try{v=ref.agg.body.getLinearVelocity()||v;}catch(_){}
if(ref._motionType==='KIN'&&ref._kinVel)v=ref._kinVel.clone();
if(v.y>FALL_UP_CLAMP)v.y=0;
if(v.y<-MAX_LIN_VEL*0.5)v.y=-MAX_LIN_VEL*0.5;
v.x*=FALL_H_SCALE;v.z*=FALL_H_SCALE;
clampLength(v,MAX_LIN_VEL*0.55);
try{ref.agg.body.setMotionType(BABYLON.PhysicsMotionType.DYNAMIC);}catch(_){}
try{ref.agg.body.setLinearVelocity(v);}catch(_){}
try{ref.agg.body.setAngularVelocity(BABYLON.Vector3.Zero());}catch(_){}
try{ref.agg.body.setGravityFactor(FALL_MIN_GRAVITY);}catch(_){}
ref._motionType='DYN';ref._dynSince=performance.now();
clearRefHistory(ref);resetKinEase(ref);}
function kinEaseDuration(kind){return kind==='foot'?KIN_EASE_FOOT:KIN_EASE_DEFAULT;}
function getRMTarget(ref){
if(!ref||!ref.rmBone||!responseMaster||!responseMaster.mesh)return null;
const scaleRM=Math.abs(responseMaster.mesh.scaling.x||1);
let mPos=null,mRot=null;
try{mPos=ref.rmBone.getAbsolutePosition(responseMaster.mesh);
mRot=ref.rmBone.getRotationQuaternion(BABYLON.Space.WORLD,responseMaster.mesh);}catch(_){return null;}
if(!mRot)return null;
return {pos:mPos.add(rotateVecByQuat(ref.bindCenter.scale(scaleRM),mRot)),
rot:mRot.multiply(ref.rotOffset.conjugate()).normalize()};}
/* Расслабленное тело = полный анатомический диапазон; напряжённое = защитный узкий. */
function updateJointStiffness(){
const now=performance.now();
for(const r of refs){
if(r._motionType==='KIN'||!r.rmBone)continue;
const cs=getChain(chainOfRef(r));
const eff=cs.pdWeight*controlLevel;
let st=_stiffState.get(r);
if(!st){st={ang:null,lin:null,lim:'soft'};_stiffState.set(r,st);}
const blend=smoothstep01((STIFF_PD_THRESH-eff)/Math.max(1e-6,STIFF_PD_THRESH));
const tA=lerp(ANG_DRAG,ANG_DRAG*STIFF_ANG_DAMP_SCALE,blend);
const tL=lerp(LIN_DRAG,LIN_DRAG*STIFF_LIN_DAMP_SCALE,blend);
if(st.ang===null||Math.abs(st.ang-tA)>0.02){try{r.agg.body.setAngularDamping(tA);st.ang=tA;}catch(_){}}
if(st.lin===null||Math.abs(st.lin-tL)>0.02){try{r.agg.body.setLinearDamping(tL);st.lin=tL;}catch(_){}}
if(r.constraint&&r.baseLimits){
let next=st.lim;
if(st.lim==='soft'&&eff<STIFF_PD_THRESH-LIMIT_HYST_ENTER)next='stiff';
else if(st.lim==='stiff'&&eff>STIFF_PD_THRESH+LIMIT_HYST_EXIT)next='soft';
if(next!==st.lim){
const ts=next==='stiff'?1.0:0.7;
const con=r.constraint;
if(typeof con.setAxisMinLimit==='function'){
for(const b of r.baseLimits){
if(b.axis===BABYLON.PhysicsConstraintAxis.LINEAR_X||b.axis===BABYLON.PhysicsConstraintAxis.LINEAR_Y||b.axis===BABYLON.PhysicsConstraintAxis.LINEAR_Z)continue;
try{con.setAxisMinLimit(b.axis,b.minLimit*ts);con.setAxisMaxLimit(b.axis,b.maxLimit*ts);}catch(_){}}}
st.lim=next;}}}}
function updateKinematicAll(dt){
if(!responseMaster||!responseMaster.mesh)return;
const enabled=$('feetKin')?$('feetKin').checked!==false:true;
const isDown=isDownState(),isGetup=fsmState===FSM.GETUP;
const pelvisY=rootRef?rootRef.mesh.getAbsolutePosition().y:0;
const kinematicGetupOverride=isGetup&&getupCanStand;
const getupReady=!isGetup||pelvisY>0.45;
const kinematicAllowed=enabled&&!isDown&&(getupReady||kinematicGetupOverride);
const now=performance.now();
_pruneActivations(now);
let kin=0,dyn=0,stuck=0;
for(const ref of refs){
if(!ref.rmBone){dyn++;continue;}
if(ref._isStuck)stuck++;
const activated=isActivated(ref,now);
const currentlyKIN=ref._motionType==='KIN';
const mustBeDynamic=activated||!kinematicAllowed;
if(currentlyKIN&&mustBeDynamic){
toDynamicSmooth(ref,activated?activationReason(ref,now):'kin-off',isDown);dyn++;continue;}
if(!currentlyKIN&&!mustBeDynamic){
const cs=getChain(chainOfRef(ref));
/* мышцы расслаблены — тело ещё летит, в KIN не возвращаем */
if(typeof isRelaxed==='function'&&isRelaxed(cs,now)){dyn++;continue;}
const dynAge=now-(ref._dynSince||0);
let dist=1e9,speed=1e9;
const target=getRMTarget(ref);
if(target){dist=BABYLON.Vector3.Distance(target.pos,ref.mesh.getAbsolutePosition());
let lv=BABYLON.Vector3.Zero();try{lv=ref.agg.body.getLinearVelocity()||lv;}catch(_){}speed=lv.length();}
const nearTarget=dist<RETURN_DIST&&speed<RETURN_SPEED;
const settled=dist<RETURN_DIST*RETURN_SETTLED_DIST_MULT&&speed<RETURN_SETTLED_SPEED&&dynAge>RETURN_SETTLED_MIN_AGE_MS;
const stuckForce=ref._isStuck&&(ref._stuckTimer||0)>STUCK_TIME_FORCE;
ref._longDynamic=dynAge>AUTO_RETURN_MS&&dist>RETURN_DIST*LONG_DYNAMIC_DIST_MULT;
const canReturn=controlLevel>=RETURN_CTRL_MIN&&(nearTarget||settled||stuckForce||kinematicGetupOverride);
if(canReturn&&(kinematicGetupOverride||dynAge>=KIN_COOLDOWN_MS)){
let ease;
if(kinematicGetupOverride)ease=KIN_EASE_GETUP;
else if(stuckForce&&dist>RETURN_DIST*1.5)ease=KIN_EASE_STUCK_RETURN;
else ease=clampF(KIN_EASE_RETURN_MIN+dist*KIN_EASE_RETURN_DIST_GAIN,KIN_EASE_RETURN_MIN,KIN_EASE_RETURN);
toKinematicEase(ref,now,ease);kin++;continue;}
dyn++;continue;}
if(!currentlyKIN){dyn++;continue;}
const target=getRMTarget(ref);
if(!target){kin++;continue;}
const bodyPos=ref.mesh.getAbsolutePosition(),bodyRot=ref.mesh.rotationQuaternion||IDENTQ();
let easeDur=ref._easeDurOverride>0?ref._easeDurOverride:kinEaseDuration(ref.kind);
if(!ref._kinEaseFromPos){
ref._kinEaseFromPos=bodyPos.clone();ref._kinEaseFromRot=bodyRot.clone();
ref._kinEaseStart=now;ref._easeDurOverride=easeDur;}
const easeAge=(now-(ref._kinEaseStart||0))/1000;
let easeK=smoothstep01(Math.min(1,easeAge/easeDur));
const distToRM=BABYLON.Vector3.Distance(target.pos,bodyPos);
if(distToRM>FORCE_KIN_DIST&&easeK>=1){
ref._kinEaseFromPos=bodyPos.clone();ref._kinEaseFromRot=bodyRot.clone();
ref._kinEaseStart=now;ref._easeDurOverride=0.5;easeK=0;
log('⚠️ '+ref.name+' desync '+distToRM.toFixed(2)+'m → ease','#f88');}
let fPos,fRot;
if(easeK>=1||!ref._kinEaseFromPos){fPos=target.pos.clone();fRot=target.rot.clone();}
else{fPos=BABYLON.Vector3.Lerp(ref._kinEaseFromPos,target.pos,easeK);
fRot=BABYLON.Quaternion.Slerp(ref._kinEaseFromRot,target.rot,easeK).normalize();}
if(ref.kind==='foot'&&fPos.y<GROUND_Y+0.02)fPos.y=GROUND_Y+0.02;
const dtEff=Math.max(1e-3,(now-(ref._prevTime||now))/1000);
if(ref._prevPos&&ref._prevRot&&ref._prevTime>0){
ref._kinVel=fPos.subtract(ref._prevPos).scale(1/dtEff);clampLength(ref._kinVel,MAX_KIN_VEL);
const qd=fRot.multiply(ref._prevRot.conjugate()).normalize();if(qd.w<0)qd.scaleInPlace(-1);
ref._kinAngVel=quatToRotVec(qd).scale(1/dtEff);clampLength(ref._kinAngVel,MAX_KIN_VEL);}
ref._prevPos=fPos.clone();ref._prevRot=fRot.clone();ref._prevTime=now;
const wallHit=clampToWallsWithNormal(fPos,wallRadius(ref));
if(wallHit){
const prevContact=ref._wallContactMs||0;ref._wallContactMs=now;
const fresh=(now-prevContact)>WALL_CONTACT_MS;
const vn=ref._kinVel?-BABYLON.Vector3.Dot(ref._kinVel,wallHit.normalOut):0;
if(vn>WALL_MIN_SPEED&&(fresh||vn>WALL_MIN_SPEED*WALL_PRESS_SPEED_MULT))
queueWallImpact(ref,wallHit.normalOut,vn,fPos,now);}
try{ref.agg.body.setTransformation(fPos,fRot);}
catch(_){try{ref.agg.body.setTargetTransform(fPos,fRot);}catch(_e){}}
kin++;}
debugKinCount=kin;debugDynCount=dyn;debugStuckCount=stuck;}
function applyPDToTargets(dt){
if(!responseMaster||!responseMaster.mesh)return;
const down=isDownState();
if(down&&fallBlend>=1){
for(const r of refs){try{r.agg.body.setGravityFactor(1);r.agg.body.wakeUp();}catch(_){}}
return;}
const isGetup=fsmState===FSM.GETUP;
const velScale=down?0.45:(isGetup?0.35:1);
const now=performance.now();
for(const ref of refs){
if(!ref.rmBone)continue;
if(ref._motionType==='KIN'){
try{ref.agg.body.setGravityFactor(down?clampF(fallBlend,FALL_MIN_GRAVITY,1):0);}catch(_){}
continue;}
const cn=chainOfRef(ref),cs=getChain(cn),cfg=CHAINS[cn];
if(!cfg)continue;
/* === ОКНО РАССЛАБЛЕНИЯ: скорости НЕ трогаем, тело летит по физике === */
if(!down&&!isGetup&&typeof isRelaxed==='function'&&isRelaxed(cs,now)){
try{ref.agg.body.setGravityFactor(1);ref.agg.body.wakeUp();}catch(_){}
ref._prevErrDist=null;
continue;}
const gfWeak=down?clampF(fallBlend,FALL_MIN_GRAVITY,1):0.3;
if(cs.pdWeight<0.01){try{ref.agg.body.setGravityFactor(gfWeak);ref.agg.body.wakeUp();}catch(_){}continue;}
const target=getRMTarget(ref);if(!target)continue;
const e=target.pos.subtract(ref.mesh.getAbsolutePosition());
ref.lastErr.copyFrom(e);
const limbMul=isLimb(ref)?(ref.limbStrength??1):1;
const ctrl=cs.pdWeight*limbMul*controlLevel;
if(ctrl<0.001){try{ref.agg.body.setGravityFactor(down?clampF(fallBlend,FALL_MIN_GRAVITY,1):0);}catch(_){}continue;}
const dynAge=now-(ref._dynSince||now),dist=e.length();
const prevDist=ref._prevErrDist??dist,progress=prevDist-dist;
let vNow=BABYLON.Vector3.Zero();try{vNow=ref.agg.body.getLinearVelocity()||vNow;}catch(_){}
const errN=dist>1e-4?e.scale(1/dist):BABYLON.Vector3.Zero();
const vToward=BABYLON.Vector3.Dot(vNow,errN);
const noProgress=progress<0.0005&&dist>0.1;
const wallBlocked=ref._wallContactMs&&(now-ref._wallContactMs)<WALL_CONTACT_MS;
if(noProgress&&(vToward>0.1||wallBlocked)&&ctrl>0.3)ref._stuckTimer=(ref._stuckTimer||0)+dt;
else ref._stuckTimer=Math.max(0,(ref._stuckTimer||0)-dt*2);
ref._prevErrDist=dist;
ref._isStuck=ref._stuckTimer>STUCK_TIME_DETECT;
const tgtSF=ref._isStuck?STUCK_FACTOR_MIN:1;
ref._stuckFactor=lerp(ref._stuckFactor??1,tgtSF,Math.min(1,dt*5));
const stuckBoost=(!isGetup&&!down&&dynAge>STUCK_DYN_TIME_MS&&dist<STUCK_DYN_NEAR_M&&!ref._isStuck)?STUCK_PD_BOOST:1;
const longDynamicBoost=(!isGetup&&!down&&ref._longDynamic)?LONG_DYNAMIC_PD_BOOST:1.0;
const sf=ref._stuckFactor??1;
const posGain=PD_POS_GAIN*P.posForce*ctrl*sf*longDynamicBoost;
const rotGain=PD_ROT_GAIN*P.rotForce*ctrl*sf*longDynamicBoost;
const posDamp=PD_POS_DAMP*P.damp*ctrl,rotDamp=PD_ROT_DAMP*P.damp*ctrl;
const ctrlSoft=Math.max(0.1,ctrl);
const maxV=PD_POS_MAXV*ctrlSoft*Math.sqrt(ctrlSoft)*velScale*stuckBoost*longDynamicBoost;
const maxW=PD_ROT_MAXW*ctrlSoft*Math.sqrt(ctrlSoft)*velScale*stuckBoost*longDynamicBoost;
const gf=down?clampF(fallBlend,FALL_MIN_GRAVITY,1):Math.max(0,1-ctrl);
try{ref.agg.body.setGravityFactor(gf);}catch(_){}
let vCurr=BABYLON.Vector3.Zero();try{vCurr=ref.agg.body.getLinearVelocity();}catch(_){}
const vDes=e.scale(posGain).subtract(vCurr.scale(posDamp));
clampLength(vDes,maxV);
/* квадратичный blend: при слабом ctrl PD почти не вмешивается в полёт */
const lb=Math.min(1,PD_POS_BLEND*ctrl*ctrl*dt);
try{ref.agg.body.setLinearVelocity(BABYLON.Vector3.Lerp(vCurr,vDes,lb));ref.agg.body.wakeUp();}catch(_){}
if(ctrl<0.05)continue;
const qCur=ref.mesh.rotationQuaternion||IDENTQ();
const qCurBone=qCur.multiply(ref.rotOffset||IDENTQ()).normalize();
const qErr=qCurBone.conjugate().multiply(target.rot).normalize();
if(qErr.w<0)qErr.scaleInPlace(-1);
const rvL=quatToRotVec(qErr);
if(rvL.lengthSquared()<1e-8)continue;
const rvW=rotateVecByQuat(rvL,qCurBone);
let wCurr=BABYLON.Vector3.Zero();try{wCurr=ref.agg.body.getAngularVelocity();}catch(_){}
const wDes=rvW.scale(rotGain).subtract(wCurr.scale(rotDamp));
clampLength(wDes,maxW);
const rb=Math.min(1,PD_ROT_BLEND*ctrl*ctrl*dt);
try{ref.agg.body.setAngularVelocity(BABYLON.Vector3.Lerp(wCurr,wDes,rb));ref.agg.body.wakeUp();}catch(_){}}}