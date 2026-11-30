function cacheVelocitiesBeforeStep(){
preStepVelocities.clear();
const grab=(b)=>{if(!b)return;try{const v=b.getLinearVelocity();if(v)preStepVelocities.set(b,v.clone());}catch(_){}};
if(ballAgg&&ballAgg.body)grab(ballAgg.body);
if(batAgg&&batAgg.body)grab(batAgg.body);
if(typeof stickAgg!=='undefined'&&stickAgg&&stickAgg.body)grab(stickAgg.body);
for(const r of refs){
if(r._motionType==='KIN'){if(r._kinVel)preStepVelocities.set(r.agg.body,r._kinVel.clone());}
else grab(r.agg.body);}}
function currentAnimKey(){
if(window.__rmikForceAnim)return window.__rmikForceAnim;
if(typeof __playingGroup!=='undefined'&&__playingGroup)return __playingGroup;
return charState;}
function startSync(){
if(syncObserver)scene.onBeforeRenderObservable.remove(syncObserver);
const mSc=new BABYLON.Vector3(),mRot=new BABYLON.Quaternion(),mPos=new BABYLON.Vector3();
let fc=0,uic=0;
syncObserver=scene.onBeforeRenderObservable.add(()=>{
const frameDt=clampF(engine.getDeltaTime()/1000,1/240,1/15);
controlAccum+=frameDt;let steps=0,tPhys=0;
while(controlAccum>=FIXED_STEP&&steps<MAX_SUBSTEPS){
controlAccum-=FIXED_STEP;simTime+=FIXED_STEP;steps++;const t0=performance.now();
const imps=impactQueue;impactQueue=[];
for(const imp of imps){try{onImpactChain(imp);}catch(err){console.error('[impact]',err);}}
updateChains(FIXED_STEP);
stepFSM(FIXED_STEP);
if(masterMesh&&rootRef){
updateMasterController(FIXED_STEP);
updateMasterAnimation(FIXED_STEP,simTime);
try{masterSkeleton.prepare();masterSkeleton.computeAbsoluteMatrices();}catch(_){}}
updateJointStiffness();
updateResponseMaster(FIXED_STEP);
/* IK по RM: ключ = реально играющая анимация; скорость = факт. */
if(typeof RMIK!=='undefined'&&RMIK.setFrame&&RMIK.apply){
try{RMIK.setFrame(FIXED_STEP,masterYaw,controllerVel,currentAnimKey());RMIK.apply(FIXED_STEP);}
catch(err){console.error('[RMIK sync]',err);}}
updateKinematicAll(FIXED_STEP);
applyPDToTargets(FIXED_STEP);
tPhys+=(performance.now()-t0);}
const ts0=performance.now();
if(!skinnedMesh||!skeletonRef||!rootRef||!syncBoneOrder.length)return;
const rootBox=rootRef.mesh;
const rbq=rootBox.rotationQuaternion||IDENTQ();
const rq=rbq.multiply(rootRef.rotOffset||IDENTQ());
const s=Math.abs(skinnedMesh.scaling.x||1);
const roff=rotateVecByQuat(rootRef.bindCenter.scale(s),rq);
skinnedMesh.position.copyFrom(rootBox.getAbsolutePosition().subtract(roff));
skinnedMesh.computeWorldMatrix(true);
const mw=skinnedMesh.getWorldMatrix();mw.decompose(mSc,mRot,mPos);
const invMW=BABYLON.Matrix.Invert(mw),mRotInv=mRot.conjugate();const tracked=new Map();
for(const bone of syncBoneOrder){
const par=bone.getParent(),Pv=par?tracked.get(par):null,ref=boneToRef.get(bone);
if(ref){const bq=ref.mesh.rotationQuaternion||IDENTQ();
const bqw=bq.multiply(ref.rotOffset||IDENTQ());const off=rotateVecByQuat(ref.bindCenter.scale(s),bqw);
const bw2=ref.mesh.getAbsolutePosition().subtract(off);const bmp=BABYLON.Vector3.TransformCoordinates(bw2,invMW);
const bqm=mRotInv.multiply(bqw);const T=BABYLON.Matrix.Compose(BABYLON.Vector3.One(),bqm,bmp);
const local=Pv?T.multiply(Pv.clone().invert()):T;local.decompose(_sc,_ro,_po);
if(par){const blm=restLocalMatrix.get(bone),bl=blm?blm.getTranslation().length():0,cl=_po.length();
if(bl>1e-6&&cl>1e-6&&Math.abs(cl-bl)>1e-4)_po.scaleInPlace(bl/cl);}
bone.position=_po;bone.setRotationQuaternion(_ro,BABYLON.Space.LOCAL);
try{if(bone.scaling)bone.scaling.copyFrom(_sc);}catch(_){}tracked.set(bone,T);
}else{const mb=boneToMasterBone.get(bone);
if(mb&&masterMesh){const mL=mb.getLocalMatrix();mL.decompose(_sc,_ro,_po);
bone.position=_po;bone.setRotationQuaternion(_ro,BABYLON.Space.LOCAL);
try{if(bone.scaling)bone.scaling.copyFrom(_sc);}catch(_){}
tracked.set(bone,Pv?mL.clone().multiply(Pv):mL.clone());continue;}
const local=restLocalMatrix.get(bone)||BABYLON.Matrix.Identity();
tracked.set(bone,Pv?local.clone().multiply(Pv):local.clone());local.decompose(_sc,_ro,_po);
bone.position=_po;bone.setRotationQuaternion(_ro,BABYLON.Space.LOCAL);
try{if(bone.scaling)bone.scaling.copyFrom(_sc);}catch(_){}}
}
skinnedMesh.computeWorldMatrix(true);
const ts1=performance.now();
perf.physMs=perf.physMs*.9+tPhys*.1;perf.syncMs=perf.syncMs*.9+(ts1-ts0)*.1;
fc++;
if(++uic%10===0){updateChainStatusPanel();updateLegStatusPanel();updateModeInfoPanel();}
if(fc%20===0){updatePerfInfo();updateMSInfo();}});
}
function updateDragSpring(dt){const st=dragState;if(!st)return;
const ray=scene.createPickingRay(scene.pointerX,scene.pointerY,BABYLON.Matrix.Identity(),camera);
const den=BABYLON.Vector3.Dot(ray.direction,st.planeNormal);
if(Math.abs(den)>1e-6){const tt=BABYLON.Vector3.Dot(st.planePoint.subtract(ray.origin),st.planeNormal)/den;if(tt>0)st.targetPoint=ray.origin.add(ray.direction.scale(tt));}
const body=st.ref.agg.body;try{body.wakeUp();}catch(_){}
const cur=BABYLON.Vector3.TransformCoordinates(st.grabLocal,st.ref.mesh.getWorldMatrix());
let vel=BABYLON.Vector3.Zero();try{vel=body.getLinearVelocity();}catch(_){}
const m=safeMass(body),err=st.targetPoint.subtract(cur);
const force=err.scale(600).subtract(vel.scale(40)).scaleInPlace(m);const mf=m*900,fl=force.length();if(fl>mf)force.scaleInPlace(mf/fl);
try{body.applyForce(force,cur);}catch(_){}}
function endDrag(){if(!dragState)return;const st=dragState;dragState=null;
try{st.ref.mesh.material.emissiveColor.copyFrom(st.baseEmissive);}catch(_){}camera.attachControl(canvas,true);}