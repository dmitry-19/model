function createResponseMaster(mMesh,mSkel){
disposeResponseMaster();
if(!mMesh||!mSkel)return;
const rm=mMesh.clone('response_master',null,true,false);
if(!rm)return;
rm.computeWorldMatrix(true);
if(rm.skeleton===mSkel||!rm.skeleton)rm.skeleton=mSkel.clone('response_skeleton');
rm.isPickable=false;
rm.alwaysSelectAsActiveMesh=true;
if(rm.material){
const gm=rm.material.clone('rmMat');
if(gm){gm.alpha=.4;if(gm.emissiveColor!==undefined)gm.emissiveColor=new BABYLON.Color3(.7,.1,1);gm.disableLighting=true;rm.material=gm;}
}
rm.visibility=1;
rm.computeWorldMatrix(true);
responseMaster={mesh:rm,skeleton:rm.skeleton,boneMap:new Map(),masterBoneMap:new Map(),tnMap:new Map()};
for(const b of mSkel.bones)responseMaster.masterBoneMap.set(b.name,b);
for(const b of rm.skeleton.bones){
responseMaster.boneMap.set(b.name,b);
const tn=new BABYLON.TransformNode('rmTn_'+b.name,scene);
b.linkTransformNode(tn);
const mat=b.getLocalMatrix(),tq=IDENTQ();
mat.decompose(tn.scaling,tq,tn.position);
tn.rotationQuaternion=tq;
responseMaster.tnMap.set(b.name,tn);
}
/* Иерархия TN как в glTF: иначе worldQuatOf(node.parent) в IK = Identity. */
for(const b of rm.skeleton.bones){
const tn=responseMaster.tnMap.get(b.name);
const p=b.getParent();
tn.parent=p?(responseMaster.tnMap.get(p.name)||rm):rm;
}
rmBoneOrder=[...responseMaster.boneMap.entries()].sort(([,a],[,b])=>boneDepth(a)-boneDepth(b));
log('🎭 RM создан: '+rm.skeleton.bones.length+' костей (parented TN)','#4f8');
}
function disposeResponseMaster(){
if(!responseMaster)return;
if(responseMaster.tnMap)for(const tn of responseMaster.tnMap.values()){try{tn.dispose();}catch(_){}}
try{responseMaster.mesh.dispose(false,true);}catch(_){}
try{responseMaster.skeleton.dispose();}catch(_){}
responseMaster=null;
refByMasterBone.clear();
rmBoneOrder=[];
}
function updateResponseMaster(dt){
if(!responseMaster||!masterMesh)return;
const rm=responseMaster;
const scaleRM=Math.abs(masterMesh.scaling.x||1);
const now=performance.now();
rm.mesh.position.copyFrom(masterMesh.position);
rm.mesh.rotationQuaternion=(masterMesh.rotationQuaternion||IDENTQ()).clone();
rm.mesh.scaling.copyFrom(masterMesh.scaling);
let rbc=0;
for(const [name,rBone] of rmBoneOrder){
const mBone=rm.masterBoneMap.get(name);
const tn=rm.tnMap.get(name);
if(!mBone||!tn)continue;
let baseQ=mBone.rotationQuaternion?mBone.rotationQuaternion.clone():(mBone.rotation?BABYLON.Quaternion.FromEulerVector(mBone.rotation):IDENTQ());
let basePos=mBone.position.clone();
const baseScale=mBone.scaling.clone();
const cn=boneChainName(name);
const cs=getChain(cn);
/* Визуальные primaryOffset/compMag сняты — RM-реакция через RMIK (прототип).
   Здесь только readback физической позы. */
const ref=refByMasterBone.get(rBone);
if(ref&&ref._motionType==='DYN'){
let blend=1-smoothstep01((cs.pdWeight*controlLevel)/Math.max(1e-6,READBACK_PD_THRESH));
const dynAge=now-(ref._dynSince||0);
const activated=isActivated(ref,now);
const recentHit=cs.lastHit&&(now-cs.lastHit.time)<READBACK_HIT_WINDOW_MS;
if(activated||recentHit||dynAge<260){
const hitFactor=cs.lastHit?clampF(cs.lastHit.tier.flash,0,1):0.35;
const impulseBlend=READBACK_IMPULSE_BASE+(READBACK_IMPULSE_MAX-READBACK_IMPULSE_BASE)*hitFactor;
const fade=dynAge<260?1:Math.exp(-(dynAge-260)/650);
blend=Math.max(blend,impulseBlend*fade);
}
blend=clampF(blend,0,READBACK_IMPULSE_MAX);
if(blend>0.001){
try{
const bPos=ref.mesh.getAbsolutePosition();
const bRot=ref.mesh.rotationQuaternion||IDENTQ();
const rmWR=bRot.multiply(ref.rotOffset||IDENTQ()).normalize();
const rmWP=bPos.subtract(rotateVecByQuat(ref.bindCenter.scale(scaleRM),rmWR));
const parent=rBone.getParent();
let pWQ=IDENTQ(),pWP=BABYLON.Vector3.Zero();
if(parent){
try{pWQ=parent.getRotationQuaternion(BABYLON.Space.WORLD,rm.mesh)||IDENTQ();}catch(_){}
try{pWP=parent.getAbsolutePosition(rm.mesh)||BABYLON.Vector3.Zero();}catch(_){}
}
const rlQ=pWQ.conjugate().multiply(rmWR).normalize();
let rlP=rotateVecByQuat(rmWP.subtract(pWP),pWQ.conjugate());
if(parent){const bl=mBone.position.length();const rl=rlP.length();
if(bl>1e-6&&rl>1e-6)rlP=rlP.scale(bl/rl);else if(bl>1e-6)rlP=mBone.position.clone();}
baseQ=BABYLON.Quaternion.Slerp(baseQ,rlQ,blend);
basePos=BABYLON.Vector3.Lerp(basePos,rlP,blend);
const k=1-Math.exp(-dt/RM_SMOOTH_TAU);
const pP=ref._rmSmoothPos||basePos;
const pQ2=ref._rmSmoothRot||baseQ;
basePos=BABYLON.Vector3.Lerp(pP,basePos,k);
baseQ=BABYLON.Quaternion.Slerp(pQ2,baseQ,k);
if(parent){const bl=mBone.position.length();const cl=basePos.length();
if(bl>1e-6&&cl>1e-6&&Math.abs(cl-bl)>1e-4)basePos=basePos.scale(bl/cl);}
ref._rmSmoothPos=basePos.clone();
ref._rmSmoothRot=baseQ.clone();
rbc++;
}catch(_){}
}else{ref._rmSmoothPos=null;ref._rmSmoothRot=null;}
}
tn.position.copyFrom(basePos);
tn.rotationQuaternion=baseQ;
tn.scaling.copyFrom(baseScale);
try{rBone.updateMatrix(BABYLON.Matrix.Compose(baseScale,baseQ,basePos),false);}catch(_){}
}
debugReadbackCount=rbc;
try{rm.skeleton._markAsDirty();}catch(_){}
try{rm.skeleton.prepare();}catch(_){}
rm.mesh.computeWorldMatrix(true);
try{rm.skeleton.computeAbsoluteMatrices(true);}catch(_){}
const mH=rm.masterBoneMap.get('head');
const rH=rm.boneMap.get('head');
if(mH&&rH){
try{
const mQ=mH.getRotationQuaternion(BABYLON.Space.WORLD,masterMesh);
const rQ=rH.getRotationQuaternion(BABYLON.Space.WORLD,rm.mesh);
if(mQ&&rQ)debugHeadDelta=quatAngle(mQ.conjugate().multiply(rQ))*180/Math.PI;
}catch(_){}
}
rm.mesh.visibility=($('rmVis')&&$('rmVis').checked)?1:0;
if(skinnedMesh)skinnedMesh.visibility=($('showMesh')&&$('showMesh').checked)?1:0;
}