let masterAllGroups=new Map();
let __playingGroup=null;
const MASTER_LEASH_DEADZONE=0.30;
window.__rmikForceAnim=null;window.__rmikForceState=null;window.__rmikCalibMode=false;
function applyMasterVisibility(){
if(!masterMesh)return;
const s=$('masterVis')?.checked;
masterMesh.visibility=s?0.35:0;masterMesh.isPickable=false;masterMesh.isChar=true;}
function disposeMaster(){
if(!masterMesh)return;
if(curGroup){try{curGroup.stop();}catch(_){}}
try{if(masterSkeleton)masterSkeleton.dispose();}catch(_){}
try{masterMesh.dispose(false,true);}catch(_){}
masterMesh=null;masterSkeleton=null;curGroup=null;
masterAllGroups=new Map();__playingGroup=null;
window.__rmikForceAnim=null;window.__rmikForceState=null;window.__rmikCalibMode=false;
disposeResponseMaster();}
function rankGroups(){
const cands={idle:[],walk:[],run:[],fall:[]};
for(const [name,g] of masterAllGroups){
const n=name.toLowerCase();
const dirty=/crouch|stealth|injured|hurt|backwards|female|anime|large|formal|sword/.test(n);
const push=(cat,ex)=>cands[cat].push({g,score:(dirty?2:0),exact:ex});
if(/run|sprint|jog/.test(n))push('run',/^(run|sprint|jog)$/.test(n)?-1:0);
else if(/walk/.test(n))push('walk',/^walk$/.test(n)?-1:0);
else if(/idle|stand|breath|neutral|rest|pose/.test(n))push('idle',/^idle$/.test(n)?-1:0);
else if(/fall|jump|air|float/.test(n))push('fall',0);}
for(const cat of['idle','walk','run','fall']){
cands[cat].sort((a,b)=>(a.score+a.exact)-(b.score+b.exact));
masterGroups[cat]=cands[cat].length?cands[cat][0].g:null;}
log('🎭 выбор: idle='+(masterGroups.idle?masterGroups.idle.name:'—')+' walk='+(masterGroups.walk?masterGroups.walk.name:'—')+' run='+(masterGroups.run?masterGroups.run.name:'—'),'#4f8');}
function createMaster(mesh,skeleton,animGroups){
disposeMaster();
const m=mesh.clone('master_avatar',null,true,false);if(!m)return;
m.computeWorldMatrix(true);
if(m.skeleton===skeleton||!m.skeleton)m.skeleton=skeleton.clone('master_skeleton');
masterMesh=m;masterSkeleton=m.skeleton;m.isPickable=false;m.isChar=true;
/* КОРНЕВОЕ: отвязать кости от унаследованных TN, иначе prepare() затирает позу */
let unlinked=0;
for(const b of masterSkeleton.bones){if(b.getTransformNode()){b.linkTransformNode(null);unlinked++;}}
if(m.material){const gm=m.material.clone('masterMat');if(gm){gm.alpha=.35;if(gm.emissiveColor!==undefined)gm.emissiveColor=new BABYLON.Color3(.10,.85,.35);gm.disableLighting=true;m.material=gm;}}
applyMasterVisibility();
masterRestQuat=new Map();const sc=new BABYLON.Vector3(),q=new BABYLON.Quaternion(),p=new BABYLON.Vector3();
for(const b of masterSkeleton.bones){b.getLocalMatrix().decompose(sc,q,p);masterRestQuat.set(b,q.clone());}
masterBoneOrder=masterSkeleton.bones.slice().sort((a,b)=>boneDepth(a)-boneDepth(b));
masterAnimBones=[];const sL=/_l$|_l[^a-z]|left|\.l$/i,sR=/_r$|_r[^a-z]|right|\.r$/i;
for(const b of masterSkeleton.bones){const nm=b.name;
if(/^(root|pelvis)$/.test(nm))continue;
if(/leaf|thumb|index|middle|ring|pinky|toe|foot|ball|hand|wrist/i.test(nm))continue;
const jt=/upperarm|shoulder/.test(nm)?'shoulder':/lowerarm|forearm|elbow/.test(nm)?'elbow':/thigh|upper_leg/.test(nm)?'hip':/calf|lower_leg|shin|knee/.test(nm)?'knee':/neck/.test(nm)?'neck':/head/.test(nm)?'head':'spine';
let side=sL.test(nm)?'L':sR.test(nm)?'R':null;
if(!side&&(jt==='hip'||jt==='knee'||jt==='shoulder'||jt==='elbow'))side='R';
masterAnimBones.push({bone:b,jt,side,name:nm});}
const byName=new Map();for(const b of masterSkeleton.bones)byName.set(b.name,b);
const norm=s=>String(s||'').toLowerCase().replace(/^mixamorig[:_]?/,'').replace(/[^a-z0-9]/g,'');
const byNorm=new Map();for(const b of masterSkeleton.bones)byNorm.set(norm(b.name),b);
let chT=0,chR=0;
const conv=t=>{chT++;if(!t)return t;const b=byName.get(t.name)||byNorm.get(norm(t.name));if(b){chR++;return b;}return t;};
masterGroups={idle:null,walk:null,run:null,fall:null};
masterAllGroups=new Map();
for(const g of (animGroups||[])){
try{g.stop();}catch(_){}
let ng=g;try{ng=g.clone(g.name,conv);}catch(_){ng=g;}
try{ng.stop();}catch(_){}
masterAllGroups.set(g.name,ng);}
rankGroups();
masterMode=(masterGroups.idle&&(masterGroups.walk||masterGroups.run))?'groups':'procedural';
masterBobY=0;
log('🎭 Master: bones='+masterSkeleton.bones.length+' unlinkedTN='+unlinked+' mode='+masterMode+' groups='+masterAllGroups.size+' retarget='+chR+'/'+chT,'#4f8');
if(unlinked===0)log('⚠ кости мастера НЕ отвязаны от TN — анимация будет затираться','#f44');}
function pickGroupFor(state){
if(state==='RUNNING')return masterGroups.run||masterGroups.walk||masterGroups.idle||null;
if(state==='WALKING')return masterGroups.walk||masterGroups.idle||null;
return masterGroups.idle||masterGroups.walk||masterGroups.run||null;}
function updateMasterController(dt){
if(!masterMesh||!rootRef||!LM)return;
const now=performance.now(),pos=masterMesh.position;
const calib=!!window.__rmikCalibMode;
if(isDownState()&&skinnedMesh){
const com=getBodyCenterOfMass();pos.copyFrom(com);
pos.y=Math.max(GROUND_Y+0.1,pos.y);softPushMasterBody(pos);
masterMesh.rotationQuaternion=BABYLON.Quaternion.RotationAxis(UP,masterYaw);masterMesh.computeWorldMatrix(true);
controllerVel.set(0,0,0);controllerSpeedCur=0;prevMasterPos=pos.clone();return;}
if(fsmState===FSM.GETUP){
const com=getBodyCenterOfMass(),k=1-Math.exp(-dt*GETUP_COM_RATE);
pos.x=lerp(pos.x,com.x,k);pos.z=lerp(pos.z,com.z,k);pos.y=lerp(pos.y,GROUND_Y+0.1,k);
softPushMasterBody(pos);
masterMesh.rotationQuaternion=BABYLON.Quaternion.RotationAxis(UP,masterYaw);masterMesh.computeWorldMatrix(true);
controllerVel.set(0,0,0);controllerSpeedCur=0;prevMasterPos=pos.clone();return;}
const px=pos.x,pz=pos.z;
groundedMaster=true;masterBobY=0;masterFallVel=0;
const K=keys;
const wsad=K.has('KeyW')||K.has('KeyS')||K.has('KeyA')||K.has('KeyD')||K.has('ArrowUp')||K.has('ArrowDown')||K.has('ArrowLeft')||K.has('ArrowRight');
charState=calib?(window.__rmikForceState||'IDLE'):(wsad?((K.has('ShiftLeft')||K.has('ShiftRight'))?'RUNNING':'WALKING'):'IDLE');
const f=(K.has('KeyW')||K.has('ArrowUp')?1:0)-(K.has('KeyS')||K.has('ArrowDown')?1:0);
const s=(K.has('KeyD')||K.has('ArrowRight')?1:0)-(K.has('KeyA')||K.has('ArrowLeft')?1:0);
const dir=new BABYLON.Vector3(s,0,f);if(dir.lengthSquared()>1e-8)dir.normalize();
if(!calib){
const cd=camera.getForwardRay().direction.clone();cd.y=0;if(cd.lengthSquared()<1e-6)cd.set(0,0,-1);cd.normalize();
const tgt=(dir.lengthSquared()>1e-8)?Math.atan2(dir.x,dir.z)+Math.atan2(cd.x,cd.z):masterYaw;
masterYaw=smoothDampAngle(masterYaw,tgt,dt,.35);}
masterMesh.rotationQuaternion=BABYLON.Quaternion.RotationAxis(UP,masterYaw);
const md=BABYLON.Vector3.TransformNormal(BABYLON.Axis.Z,BABYLON.Matrix.RotationY(masterYaw));
const moving=!calib&&(charState==='WALKING'||charState==='RUNNING');
if(moving){
let sp=charState==='RUNNING'?P.walkSpeed*2.2:P.walkSpeed;
controllerSpeedCur=lerp(controllerSpeedCur,sp,1-Math.exp(-dt*MOVE_ACCEL_RATE));
resolveMasterWallMove(pos,md,md.scale(controllerSpeedCur),dt,now);
}else{
controllerSpeedCur=lerp(controllerSpeedCur,0,1-Math.exp(-dt*8));
if(controllerSpeedCur<.02)controllerSpeedCur=0;}
pos.y=GROUND_Y+0.1;
controllerVel.set((pos.x-px)/Math.max(dt,1e-4),0,(pos.z-pz)/Math.max(dt,1e-4));
const distb=debugDynCount>0||activations.some(a=>a.until>now);
if(distb&&!calib){
const com=getBodyCenterOfMass(),dx=com.x-pos.x,dz=com.z-pos.z,d=Math.hypot(dx,dz);
if(d>MASTER_LEASH_DEADZONE){
const pull=Math.min(d-MASTER_LEASH_DEADZONE,d*(1-Math.exp(-dt*COM_LEASH_RATE)));
pos.x+=dx/d*pull;pos.z+=dz/d*pull;softPushMasterAfterLeash(pos);}}
prevMasterPos=pos.clone();}
function updateMasterAnimation(dt,t){
if(!masterMesh||!masterSkeleton)return;
if(isDownState())return;
const forced=window.__rmikForceAnim;
if(masterMode==='groups'||forced){
let want=null;
if(forced&&masterAllGroups.has(forced))want=masterAllGroups.get(forced);
else want=pickGroupFor(charState);
if(want&&curGroup!==want){if(curGroup){try{curGroup.stop();}catch(_){}}try{want.play(true);}catch(_){}curGroup=want;}
__playingGroup=want?want.name:null;
masterBobY=0;return;}
__playingGroup=charState;
const moving=(charState==='WALKING'||charState==='RUNNING');
ampCur=lerp(ampCur,moving?1:0,Math.min(1,dt*6));
const A=ampCur;
walkPhase+=dt*(moving?(charState==='RUNNING'?11:7.5):1.4);
const breath=(1-A)*Math.sin(t*2.6)*1.8*D2R;
const sway=(1-A)*Math.sin(t*1.1)*2.5*D2R;
const headLook=(1-A)*Math.sin(t*.6)*4*D2R;
const adds=new Map();
const yawQ=masterMesh.rotationQuaternion||IDENTQ();
const R=rotateVecByQuat(LM.right,yawQ),U=rotateVecByQuat(LM.up,yawQ);
const ph=walkPhase,br=Math.sin(t*1.7);
const hipA=35*D2R,kneeA=75*D2R,shA=32*D2R,elA=55*D2R;
for(const ab of masterAnimBones){
const ps=ph+(ab.side==='L'?0:Math.PI);
let ang=0,axis=R;
if(ab.jt==='hip')ang=A*Math.sin(ps)*hipA+(1-A)*sway*(ab.side==='L'?1:-1)*.5;
else if(ab.jt==='knee')ang=-A*Math.max(0,Math.sin(ps+.9))*kneeA-3*D2R;
else if(ab.jt==='shoulder')ang=A*Math.sin(ps+Math.PI)*shA+(1-A)*sway*.4;
else if(ab.jt==='elbow')ang=A*Math.max(0,Math.sin(ps+Math.PI-.8))*elA+8*D2R;
else if(ab.jt==='spine'||ab.jt==='neck'||ab.jt==='head'){
const n=ab.name.toLowerCase();
if(/neck/.test(n)){axis=U;ang=-A*Math.sin(ph)*2*D2R+breath*.4;}
else if(/head/.test(n)){axis=U;ang=-A*Math.sin(ph)*2.5*D2R+headLook;}
else if(/chest|spine|back|thorax|abdomen|torso/.test(n)){
adds.set(ab.bone,BABYLON.Quaternion.RotationAxis(U,A*Math.sin(ph)*5*D2R+breath).multiply(BABYLON.Quaternion.RotationAxis(R,br*1.8*D2R*(1-A*.5))));
continue;}else continue;}
else continue;
adds.set(ab.bone,BABYLON.Quaternion.RotationAxis(axis,ang));}
animWorldQ.clear();const IQ=IDENTQ();
for(const bone of masterBoneOrder){
const par=bone.getParent(),qPA=par?(animWorldQ.get(par)||IQ):IQ;
const qR=masterRestQuat.get(bone)||IQ,qB=qPA.multiply(qR),ad=adds.get(bone);
const qW=ad?ad.multiply(qB):qB;animWorldQ.set(bone,qW);
bone.setRotationQuaternion(qPA.conjugate().multiply(qW),BABYLON.Space.LOCAL);}
masterBobY=0;}