const HAS_CONVEX=(BABYLON.PhysicsShapeType.CONVEX_HULL!==undefined);
let charAssets=null;
const CHAR_TARGET_H=1.8,CHAR_MIN_H=0.3,CHAR_MAX_H=4.0;
function worldAABB(list){
const mn=new BABYLON.Vector3(Infinity,Infinity,Infinity),mx=new BABYLON.Vector3(-Infinity,-Infinity,-Infinity);
let n=0;
for(const m of list){
if(!m||!m.getBoundingInfo)continue;
if(m.getTotalVertices&&m.getTotalVertices()===0)continue;
m.computeWorldMatrix(true);
const bb=m.getBoundingInfo().boundingBox;
if(!bb||!bb.minimumWorld||!bb.maximumWorld)continue;
mn.minimizeInPlace(bb.minimumWorld);mx.maximizeInPlace(bb.maximumWorld);n++;}
return n?{min:mn,max:mx}:null;}
function worldScaleOf(node){
const s=new BABYLON.Vector3(),q=new BABYLON.Quaternion(),t=new BABYLON.Vector3();
node.computeWorldMatrix(true);node.getWorldMatrix().decompose(s,q,t);
return Math.abs(s.x||1);}
function disposeCharacterAssets(){
if(!charAssets)return;
const A=charAssets;charAssets=null;
const names=new Set();
for(const g of (A.groups||[])){names.add(g.name);try{g.dispose();}catch(_){}}
for(const g of scene.animationGroups.slice())if(names.has(g.name)){try{g.dispose();}catch(_){}}
for(const s of (A.skeletons||[]).slice()){try{s.dispose();}catch(_){}}
for(const m of (A.meshes||[]).slice()){try{m.dispose(false,true);}catch(_){}}
for(const t of (A.transformNodes||[]).slice()){try{t.dispose(false,true);}catch(_){}}}
function cGroup(k,n){const r=/_r|right|\.r/.test(n.toLowerCase());
if(k==='head'||k==='neck')return CG.HEAD;if(k==='clavicle')return r?CG.RARM:CG.LARM;
if(k==='arm')return r?CG.RARM:CG.LARM;if(k==='leg'||k==='foot')return r?CG.RLEG:CG.LLEG;return CG.TORSO;}
function cMask(k,n){const r=/_r|right|\.r/.test(n.toLowerCase());
if(k==='head'||k==='neck')return CM.HEAD;if(k==='clavicle')return r?CM.RARM:CM.LARM;
if(k==='arm')return r?CM.RARM:CM.LARM;if(k==='leg'||k==='foot')return r?CM.RLEG:CM.LLEG;return CM.TORSO;}
function worldBindVerts(g,ctx){const out=[],tmp=new BABYLON.Vector3();
for(const vi of g.vertexIndices){tmp.set(ctx.positions[vi*3],ctx.positions[vi*3+1],ctx.positions[vi*3+2]);
BABYLON.Vector3.TransformCoordinatesToRef(tmp,ctx.meshBindWorld,tmp);out.push(tmp.clone());}return out;}
function tryHull(g,ctx){if(!HAS_CONVEX)return null;const bone=g.primaryBone,verts=worldBindVerts(g,ctx);if(verts.length<6)return null;
const cw=BABYLON.Vector3.Zero();for(const w of verts)cw.addInPlace(w);cw.scaleInPlace(1/verts.length);
const br=ctx.bindRot.get(bone)||IDENTQ(),bri=br.conjugate(),bp=ctx.bindPos.get(bone);
const hp=[];let mnx=Infinity,mny=Infinity,mnz=Infinity,mxx=-Infinity,mxy=-Infinity,mxz=-Infinity;
for(const w of verts){const p=rotateVecByQuat(w.subtract(cw),bri);hp.push(p.x,p.y,p.z);
mnx=Math.min(mnx,p.x);mny=Math.min(mny,p.y);mnz=Math.min(mnz,p.z);mxx=Math.max(mxx,p.x);mxy=Math.max(mxy,p.y);mxz=Math.max(mxz,p.z);}
const hm=new BABYLON.Mesh('hull_'+g.name,ctx.scene);hm.setVerticesData(BABYLON.VertexBuffer.PositionKind,hp);
hm.position.copyFrom(cw);hm.rotationQuaternion=br.clone();hm.computeWorldMatrix(true);hm.visibility=.35;
const mt=new BABYLON.StandardMaterial('hm_'+g.name,ctx.scene);mt.diffuseColor=new BABYLON.Color3(.55,.95,.6);mt.alpha=.3;mt.wireframe=true;hm.material=mt;
return {mesh:hm,shapeType:BABYLON.PhysicsShapeType.CONVEX_HULL,bindCenter:rotateVecByQuat(cw.subtract(bp),bri).scale(1/ctx.scale),
bindBodyPos:cw.clone(),bindBodyRot:br.clone(),rotOffset:IDENTQ(),size:new BABYLON.Vector3(mxx-mnx,mxy-mny,mxz-mnz)};}
function buildBox(g,ctx){const bone=g.primaryBone,br=ctx.bindRot.get(bone)||IDENTQ(),bri=br.conjugate(),bp=ctx.bindPos.get(bone);
const verts=worldBindVerts(g,ctx);let mnx=Infinity,mny=Infinity,mnz=Infinity,mxx=-Infinity,mxy=-Infinity,mxz=-Infinity;
for(const w of verts){const p=rotateVecByQuat(w.subtract(bp),bri);
mnx=Math.min(mnx,p.x);mny=Math.min(mny,p.y);mnz=Math.min(mnz,p.z);mxx=Math.max(mxx,p.x);mxy=Math.max(mxy,p.y);mxz=Math.max(mxz,p.z);}
const sw=new BABYLON.Vector3(Math.max(.035,mxx-mnx),Math.max(.035,mxy-mny),Math.max(.035,mxz-mnz));
const cl=new BABYLON.Vector3((mnx+mxx)/2,(mny+mxy)/2,(mnz+mxz)/2),cw=bp.add(rotateVecByQuat(cl,br));
const bx=BABYLON.MeshBuilder.CreateBox('col_'+g.name,{width:sw.x,height:sw.y,depth:sw.z},ctx.scene);
bx.position.copyFrom(cw);bx.rotationQuaternion=br.clone();bx.computeWorldMatrix(true);bx.visibility=.35;
const mt=new BABYLON.StandardMaterial('m_'+g.name,ctx.scene);
mt.diffuseColor=g.kind==='foot'?new BABYLON.Color3(.4,1,.5):g.kind==='hand'?new BABYLON.Color3(1,.7,.3):new BABYLON.Color3(.2,.75,1);mt.alpha=.42;bx.material=mt;
return {mesh:bx,shapeType:BABYLON.PhysicsShapeType.BOX,bindCenter:cl.scale(1/ctx.scale),bindBodyPos:cw.clone(),bindBodyRot:br.clone(),rotOffset:IDENTQ(),size:sw};}
function disposeRagdoll(){
if(typeof RMIK!=='undefined'&&RMIK.dispose)RMIK.dispose();
if(syncObserver){scene.onBeforeRenderObservable.remove(syncObserver);syncObserver=null;}
for(const c of constraints){try{c.dispose();}catch(_){}}constraints=[];
for(const r of refs){try{if(r._colObs&&r.agg&&r.agg.body)r.agg.body.setCollisionCallbackEnabled(false);}catch(_){}
try{r.agg.dispose();}catch(_){}try{r.mesh.dispose();}catch(_){}}
for(const [b,tn] of linkedNodeMap){try{b.linkTransformNode(tn);}catch(_){}}
linkedNodeMap.clear();refs=[];boneToRef.clear();boneToMasterBone.clear();rootRef=null;syncBoneOrder=[];slaveBodyMap.clear();
impactQueue=[];refByMasterBone.clear();_stiffState.clear();clearActivations();}
function setupBodyCollision(ref){
if(!ref.agg||!ref.agg.body)return;
try{ref.agg.body.setCollisionCallbackEnabled(true);}catch(_){return;}
let obs=null;try{obs=ref.agg.body.getCollisionObservable();}catch(_){return;}
if(!obs)return;
ref._colEnabled=true;ref._colObs=obs;
obs.add((ev)=>{try{
const now=performance.now();
if(now<impactIgnoreUntil||fsmState===FSM.SETTLE)return;
if(!isCollisionStart(ev))return;
collisionStats.events++;
const my=ref.agg.body;
let other=ev.collidedAgainst;if(!other||other===my)other=ev.collider;
if(!other||other===my)return;
if(slaveBodyMap.has(other)){collisionStats.self++;return;}
if(staticBodyMap.has(other)){
if(other===groundBody){ref._lastGroundMs=now;ref._onGround=true;collisionStats.ground++;return;}
handleWallBodyContact(ref,other,ev.point,now,ev.impulse);return;}
let source=null,minJ=0;
if(batAgg&&other===batAgg.body){source='bat';minJ=MIN_IMPACT_J_BAT;}
else if(ballAgg&&other===ballAgg.body){source='ball';minJ=MIN_IMPACT_J_BALL;}
else return;
const key=source+':'+ref.name;
if(now-(proximityCooldown.get(key)||0)<220)return;
const recent=recentImpactTimes.filter(t=>now-t<1000);
if(recent.length>=MAX_IMPACTS_PER_SEC)return;
const mB=safeMass(my),mA=safeMass(other);
const wasKin=ref._motionType==='KIN';
const raw=ev.impulse||0;
const vA=getBodyVelCached(other),vT=getBodyVelCached(my);
const rel=vA.subtract(vT),rv=rel.length();
let J=raw;
if(J>0&&wasKin)J*=mB/Math.max(1e-3,mA+mB);
if(!(J>0)){if(rv<1.5)return;J=((mA*mB)/Math.max(1e-3,mA+mB))*rv;}
if(J<minJ)return;
proximityCooldown.set(key,now);recentImpactTimes.length=0;recentImpactTimes.push(...recent,now);
collisionStats.impacts++;
const hitDir=rv>1e-6?rel.scale(1/rv):new BABYLON.Vector3(0,0,1);
const pt=ev.point?ev.point.clone():ref.mesh.getAbsolutePosition();
impactQueue.push({boneName:ref.masterBone?.name||ref.bone.name,refName:ref.name,J,hitDir,source,
wasKin,virtual:false,solver:raw>0,point:pt});
}catch(e){console.error('[collision]',e);}});}
function createRagdoll(skeleton,mesh){
disposeRagdoll();
skinnedMesh=mesh;skeletonRef=skeleton;scene.stopAllAnimations();
mesh.isChar=true;mesh.isPickable=false;
mesh.computeWorldMatrix(true);
if(!meshBindWorldMatrix)meshBindWorldMatrix=mesh.getWorldMatrix().clone();
const scale=worldScaleOf(mesh);
const bindLocal=new Map(),bindPos=new Map(),bindRot=new Map();
const dT=new BABYLON.Vector3(),dQ=new BABYLON.Quaternion(),dS=new BABYLON.Vector3();
for(const b of skeleton.bones){let bl;try{bl=BABYLON.Matrix.Invert(b.getAbsoluteInverseBindMatrix());}catch(_){bl=BABYLON.Matrix.Identity();}
bindLocal.set(b,bl);const bw=bl.multiply(meshBindWorldMatrix);bw.decompose(dS,dQ,dT);bindPos.set(b,dT.clone());bindRot.set(b,dQ.clone());}
restLocalMatrix.clear();
for(const b of skeleton.bones){const p=b.getParent(),bl=bindLocal.get(b);
if(p&&bindLocal.has(p))restLocalMatrix.set(b,bl.clone().multiply(BABYLON.Matrix.Invert(bindLocal.get(p))));else restLocalMatrix.set(b,bl.clone());}
for(const b of skeleton.bones){let tn=null;try{tn=b.getTransformNode();}catch(_){}if(tn){linkedNodeMap.set(b,tn);b.linkTransformNode(null);}}
syncBoneOrder=skeleton.bones.slice().sort((a,b)=>boneDepth(a)-boneDepth(b));
const positions=mesh.getVerticesData(BABYLON.VertexBuffer.PositionKind);
const indices=mesh.getVerticesData(BABYLON.VertexBuffer.MatricesIndicesKind);
const weights=mesh.getVerticesData(BABYLON.VertexBuffer.MatricesWeightsKind);
if(!positions||!indices||!weights)throw new Error('Нет skinning');
const bni=new Map();skeleton.bones.forEach((b,i)=>bni.set(b.name,i));
const vc=positions.length/3,bv=Array.from({length:skeleton.bones.length},()=>[]);
for(let i=0;i<vc;i++){let bk=0,bw=weights[i*4];for(let k=1;k<4;k++){const w=weights[i*4+k];if(w>bw){bw=w;bk=k;}}
const bi=Math.round(indices[i*4+bk]);if(bw>.45&&bi>=0&&bi<skeleton.bones.length)bv[bi].push(i);}
const gd=[];
for(const g of GROUPS){const brs=[],vs=[];
for(const nm of g.bones){const bi=bni.get(nm);if(bi===undefined)continue;brs.push(skeleton.bones[bi]);vs.push(...bv[bi]);}
if(!brs.length||vs.length<4)continue;
gd.push({name:g.name,kind:g.kind,mass:g.mass,primaryBone:brs[0],bones:brs,vertices:[...new Set(vs)]});}
const masterByName=new Map();if(masterSkeleton)for(const b of masterSkeleton.bones)masterByName.set(b.name,b);
const rmByName=new Map();if(responseMaster)for(const b of responseMaster.skeleton.bones)rmByName.set(b.name,b);
const ctx={skeleton,mesh,positions,scale,scene,bindPos,bindRot,meshBindWorld:meshBindWorldMatrix};
let colOk=0,massSum=0;
for(const g of gd){
g.vertexIndices=g.vertices;
let body=tryHull(g,ctx)||buildBox(g,ctx);
const cg=cGroup(g.kind,g.name),cm=cMask(g.kind,g.name);
const opt={mass:g.mass,friction:g.kind==='foot'?1.4:.85,restitution:0,linearDamping:LIN_DRAG,angularDamping:ANG_DRAG,collisionGroup:cg,collisionMask:cm};
let agg;
try{agg=new BABYLON.PhysicsAggregate(body.mesh,body.shapeType,opt,scene);}
catch(_){try{body.mesh.dispose();}catch(_){}body=buildBox(g,ctx);agg=new BABYLON.PhysicsAggregate(body.mesh,body.shapeType,opt,scene);}
agg.body.setMotionType(BABYLON.PhysicsMotionType.DYNAMIC);
try{agg.body.setGravityFactor(0);}catch(_){}
massSum+=safeMass(agg.body);
body.mesh.isChar=true;body.mesh.isPickable=false;
const mBone=masterByName.get(g.primaryBone.name)||null,rBone=rmByName.get(g.primaryBone.name)||null;
const ref={name:g.name,kind:g.kind,mesh:body.mesh,agg,bone:g.primaryBone,masterBone:mBone,rmBone:rBone,
bindCenter:body.bindCenter,bindBodyPos:body.bindBodyPos,bindBodyRot:body.bindBodyRot,
rotOffset:body.rotOffset||IDENTQ(),boxSize:body.size,isWelded:(g.kind==='hand'||g.kind==='foot'),
children:[],parentRef:null,isRoot:false,limbHealth:1,limbStrength:1,lastErr:new BABYLON.Vector3(0,0,0),
_motionType:'DYN',_dynSince:0,_kinSince:0,_lastGroundMs:0,_onGround:false,_colEnabled:false,_colObs:null,constraint:null,baseLimits:null};
clearRefHistory(ref);resetKinEase(ref);
refs.push(ref);boneToRef.set(g.primaryBone,ref);slaveBodyMap.set(agg.body,ref);
if(rBone)refByMasterBone.set(rBone,ref);
setupBodyCollision(ref);if(ref._colEnabled)colOk++;}
boneToMasterBone.clear();
for(const b of skeleton.bones){if(boneToRef.has(b))continue;const mb=masterByName.get(b.name);if(mb)boneToMasterBone.set(b,mb);}
rootRef=null;for(const r of refs)if(!rootRef||boneDepth(r.bone)<boneDepth(rootRef.bone))rootRef=r;
if(!rootRef)throw new Error('Нет root');rootRef.isRoot=true;
const L=landmarks(bindPos);LM=L;
for(const r of refs){
if(r===rootRef)continue;
let p=r.bone.getParent(),par=null;while(p){par=boneToRef.get(p);if(par)break;p=p.getParent();}
if(!par)par=rootRef;if(!par||par===r)continue;
r.parentRef=par;par.children.push(r);
const jw=bindPos.get(r.bone);
const iP=BABYLON.Matrix.Invert(par.mesh.getWorldMatrix()),iC=BABYLON.Matrix.Invert(r.mesh.getWorldMatrix());
const pA=BABYLON.Vector3.TransformCoordinates(jw,iP),pB=BABYLON.Vector3.TransformCoordinates(jw,iC);
let aA,aB,qA,qB,lim;
if(r.isWelded){aA=BABYLON.Vector3.TransformNormal(BABYLON.Axis.X,iP).normalize();aB=BABYLON.Vector3.TransformNormal(BABYLON.Axis.X,iC).normalize();
qA=BABYLON.Vector3.TransformNormal(BABYLON.Axis.Y,iP).normalize();qB=BABYLON.Vector3.TransformNormal(BABYLON.Axis.Y,iC).normalize();
lim=[{axis:BABYLON.PhysicsConstraintAxis.LINEAR_X,minLimit:0,maxLimit:0},{axis:BABYLON.PhysicsConstraintAxis.LINEAR_Y,minLimit:0,maxLimit:0},
{axis:BABYLON.PhysicsConstraintAxis.LINEAR_Z,minLimit:0,maxLimit:0},{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_X,minLimit:0,maxLimit:0},
{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_Y,minLimit:0,maxLimit:0},{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_Z,minLimit:0,maxLimit:0}];
}else{const ax=jointAxes(r,L,bindPos);
aA=BABYLON.Vector3.TransformNormal(ax.X,iP).normalize();aB=BABYLON.Vector3.TransformNormal(ax.X,iC).normalize();
qA=BABYLON.Vector3.TransformNormal(ax.Y,iP).normalize();qB=BABYLON.Vector3.TransformNormal(ax.Y,iC).normalize();
lim=limitsFor(r.kind,r.name);}
const con=new BABYLON.Physics6DoFConstraint({pivotA:pA,pivotB:pB,axisA:aA,axisB:aB,perpAxisA:qA,perpAxisB:qB,parentIsFirst:true},lim,scene);
par.agg.body.addConstraint(r.agg.body,con);try{con.isCollisionsEnabled=false;}catch(_){}
constraints.push(con);r.constraint=con;r.baseLimits=lim;}
log('🦴 bodies='+refs.length+' collision='+colOk+'/'+refs.length+' mass='+massSum.toFixed(1)+'кг scale='+scale.toFixed(4),'#8cf');
applyColliderVisibility();ensureBat();startSettle();startSync();
if(typeof ensureTerrain==='function')ensureTerrain();
if(typeof RMIK!=='undefined'&&RMIK.init)RMIK.init();}
async function onFileSelected(e){
const file=e.target.files[0];if(!file)return;
if(dragState)endDrag();
disposeMaster();disposeRagdoll();disposeCharacterAssets();
meshBindWorldMatrix=null;prevMasterPos=null;controllerVel.set(0,0,0);
controllerSpeedCur=0;masterWallLastHit=0;lastGlobalWallImpactAt=0;lastGlobalWallImpactJ=0;fallBlend=0;
_stiffState.clear();clearActivations();
try{
const url=URL.createObjectURL(file);
const res=await BABYLON.SceneLoader.ImportMeshAsync('',url,'',scene,undefined,'.glb');
URL.revokeObjectURL(url);
charAssets={meshes:res.meshes.slice(),transformNodes:(res.transformNodes||[]).slice(),skeletons:(res.skeletons||[]).slice(),groups:(res.animationGroups||[]).slice()};
if(!res.skeletons.length)throw new Error('Нет skeleton');
const skeleton=res.skeletons[0],mesh=res.meshes.find(m=>m.skeleton)||res.meshes[0];
if(!mesh)throw new Error('Нет skinned');
scene.stopAllAnimations();
const root=res.meshes.find(m=>!m.parent)||mesh.parent||mesh;
let kids=(root.getChildren?root.getChildren():[]).filter(c=>c&&c.scaling&&c.position);
if(!kids.length)kids=[mesh];
const b0=worldAABB(res.meshes);
if(!b0)throw new Error('Нет геометрии');
const nativeH=b0.max.y-b0.min.y;
let f=1;
if(nativeH>CHAR_MAX_H||nativeH<CHAR_MIN_H)f=CHAR_TARGET_H/Math.max(nativeH,1e-6);
if(Math.abs(f-1)>1e-6)for(const c of kids)c.scaling.scaleInPlace(f);
root.computeWorldMatrix(true);mesh.computeWorldMatrix(true);
const b1=worldAABB(res.meshes);
const dy=-b1.min.y+0.15;
const invRoot=BABYLON.Matrix.Invert(root.getWorldMatrix());
const ldy=BABYLON.Vector3.TransformNormal(new BABYLON.Vector3(0,dy,0),invRoot);
for(const c of kids)c.position.addInPlace(ldy);
root.computeWorldMatrix(true);mesh.computeWorldMatrix(true);
const b2=worldAABB(res.meshes);
log('📐 meshes='+res.meshes.length+' nativeH='+nativeH.toFixed(3)+' factor='+f.toFixed(4)+' finalH='+(b2.max.y-b2.min.y).toFixed(3),'#8cf');
const lm0=(()=>{const bp=new Map(),dT=new BABYLON.Vector3(),dQ=new BABYLON.Quaternion(),dS=new BABYLON.Vector3();
for(const b of skeleton.bones){let bl;try{bl=BABYLON.Matrix.Invert(b.getAbsoluteInverseBindMatrix());}catch(_){bl=BABYLON.Matrix.Identity();}
const bw=bl.multiply(mesh.getWorldMatrix());bw.decompose(dS,dQ,dT);bp.set(b,dT.clone());}return landmarks(bp);})();
createMaster(mesh,skeleton,res.animationGroups);LM=lm0;
createResponseMaster(masterMesh,masterSkeleton);createRagdoll(skeleton,mesh);
camera.target.copyFrom(new BABYLON.Vector3(mesh.position.x,1,mesh.position.z));camera.radius=6;
controlAccum=0;simTime=0;impactQueue=[];recentImpactTimes.length=0;proximityCooldown.clear();
const st=$('status');if(st)st.textContent='Тел: '+refs.length+' · '+file.name;
log('✅ loaded','#4f4');
}catch(err){console.error('[load]',err);const st=$('status');if(st)st.textContent='Ошибка: '+err.message;}}