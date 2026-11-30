/* IK только по RM.
   CONTROL : движение → прототипный predictive; стояние → фиксация стоп в XZ + Y-опора.
   GETUP   : отдельный проход «только опора» — стопы держатся на земле по мере подъёма,
             XZ не блокируется, таз не сдвигается (его ведёт мастер).
   FALLING/GROUNDED : IK выключен, поза и реакции сбрасываются, чтобы при вставании
             не тянуться к устаревшим координатам. */
const RMIK=(function(){
"use strict";
const $=id=>document.getElementById(id);
const clamp=(x,l,h)=>x>h?h:x<l?l:x;
const D2Rr=Math.PI/180,R2D=180/Math.PI;
const damp=(dt,t)=>1-Math.exp(-dt/Math.max(.001,t));
const nf=(v,d)=>(typeof v==='number'&&isFinite(v))?v.toFixed(d==null?2:d):'—';
const num=(x,f)=>(typeof x==='number'&&isFinite(x))?x:(f==null?0:f);
function sNorm(v,f){const l=v.length();return l>1e-8?v.scale(1/l):(f||new BABYLON.Vector3(1,0,0)).clone();}
function ang(a,b){return Math.acos(clamp(BABYLON.Vector3.Dot(sNorm(a),sNorm(b)),-1,1));}
function rotV(v,q){const x=q.x,y=q.y,z=q.z,w=q.w;
const ix=w*v.x+y*v.z-z*v.y,iy=w*v.y+z*v.x-x*v.z,iz=w*v.z+x*v.y-y*v.x,iw=-x*v.x-y*v.y-z*v.z;
return new BABYLON.Vector3(ix*w+iw*-x+iy*-z-iz*-y,iy*w+iw*-y+iz*-x-ix*-z,iz*w+iw*-z+ix*-y-iy*-x);}
function qAxis(axis,a,o){o=o||new BABYLON.Quaternion();const n=sNorm(axis),h=a*.5,s=Math.sin(h);
o.x=n.x*s;o.y=n.y*s;o.z=n.z*s;o.w=Math.cos(h);o.normalize();return o;}
function qFromTo(f,t,o){o=o||new BABYLON.Quaternion();const a=sNorm(f),b=sNorm(t),d=clamp(BABYLON.Vector3.Dot(a,b),-1,1);
if(d>.999999){o.copyFrom(BABYLON.Quaternion.Identity());return o;}
if(d<-.999999){let ax=BABYLON.Vector3.Cross(BABYLON.Vector3.Up(),a);if(ax.lengthSquared()<1e-6)ax=BABYLON.Vector3.Cross(BABYLON.Vector3.Right(),a);return qAxis(ax,Math.PI,o);}
return qAxis(BABYLON.Vector3.Cross(a,b),Math.acos(d),o);}
function wQuat(n){const q=new BABYLON.Quaternion();n.getWorldMatrix().decompose(undefined,q,undefined);return q;}
const JL={clavicle:{type:'ball',swing:35},upperarm:{type:'ball',swing:175},lowerarm:{type:'hinge',flexMin:0,flexMax:150},hand:{type:'ball',swing:60},thigh:{type:'ball',swing:120},calf:{type:'hinge',flexMin:0,flexMax:145},foot:{type:'ball',swing:60},spine:{type:'ball',swing:18},neck:{type:'ball',swing:40}};
const THIGH_FWD=120,THIGH_BWD=35,THIGH_SIDE=50,CALF_STR=30;
const MIN_AO=.01,MAX_AO=.40;
const PR_RAD=.22,PR_MAX=.30,PR_INF=.85,PR_INF_PLANT=1.0;
const PR_LOCK=.85,PR_EXIT=.55,PR_COMMIT=.70,PR_HYST=.06,PR_RAISE=.04;
const PR_TAU_XZ=.10,PR_TAU_Y=.18,PROBE=3;
const REACT_TH=.15,COM_K=.5,ST_REC=.8,ST_DEC=2.0,HIT_DEC=1.2,PELV_K=.04,TILT_FALL=55;
const STAND_SPEED=0.15,PLANT_DOWN_TOL=0.075,PLANT_RELEASE=0.15,REACH_MAX_DROP=0.30;
const LEG_SUPPORT_J=34,LEG_HOLD_BASE=170,LEG_HOLD_K=6,LEG_HOLD_MAX=900;
const GETUP_IK_MAX=0.85;
const P={latK:2.0,fwdK:1.5,strafeK:2.6,crouchK:3.0,maxTilt:10,poleMix:.35};
const MODE_SPEED={walk:0.8,run:2.2,sprint:4.2,crouch:0.45,strafe:0.8,injured:0.55,idle:0,slide:3.0,dodge:0,jump_land:0,jump_air:0,sit:0,crawl:0,death:0,none:0};
function animMode(n){if(!n)return'none';const s=n.toLowerCase();if(/crawl|climb/i.test(s))return'crawl';if(/slide/i.test(s))return'slide';if(/jump.*air|air.*jump|^fall$|jump.*start|jump.*prep/i.test(s))return'jump_air';if(/jump.*land|jump.*end/i.test(s))return'jump_land';if(/^jump$/i.test(s))return'jump_air';if(/sit/i.test(s))return'sit';if(/dodge/i.test(s))return'dodge';if(/death|lay/i.test(s))return'death';if(/idle/i.test(s))return'idle';if(/injured|hurt/i.test(s))return'injured';if(/crouch|stealth/i.test(s))return'crouch';if(/strafe/i.test(s))return'strafe';if(/sprint/i.test(s))return'sprint';if(/jog|run/i.test(s))return'run';if(/walk/i.test(s))return'walk';return'idle';}
function estimateCycle(s){if(s<0.1)return 1.2;return clamp(1.2/(0.6+s*0.4),0.35,1.6);}
const S={loaded:false,skeleton:null,mesh:null,pelvis:null,legs:{L:null,R:null},yaw:0,
currentAnim:null,predictive:true,profiles:new Map(),pending:null,batch:null,
pelvisDeltaY:0,pelvisDYS:0,pelvisShift:null,reachDrop:0,
tiltLat:0,tiltFwd:0,tiltStrafe:0,tiltCrouch:0,tLatS:0,tFwdS:0,tStrS:0,tCroS:0,
rmReactions:new Map(),legHit:{L:0,R:0},stability:1,balanceState:'STABLE',
rootVel:{x:0,z:0},rootVelS:{x:0,z:0},moveDirS:new BABYLON.Vector3(0,0,1),poleS:new BABYLON.Vector3(0,0,1),
strafeAmt:0,latVelS:0,speedFS:0,ikAuth:1,recover:{x:0,z:0},
standingS:0,gaitCycle:1.2,frames:0,fsm:null,
smooth:{tauTilt:.20,tauStrafe:.24,tauCrouch:.22,tauRecover:.24,tauMove:.20,tauHeelG:.075,tauHeelA:.16,tauBlend:.075,tauPelvisY:.18,tauShift:.22,global:1}};
const tau=x=>Math.max(.001,num(x,.1)*S.smooth.global);
const DBG={};
function setH(id,t){DBG[id]=t;const e=$(id);if(e)e.textContent=t;}
function fwd(){return new BABYLON.Vector3(Math.sin(S.yaw),0,Math.cos(S.yaw));}
function rgt(){const f=fwd();return new BABYLON.Vector3(f.z,0,-f.x);}
function groups(){return (typeof masterAllGroups!=='undefined'&&masterAllGroups)?masterAllGroups:new Map();}
function markScene(){
if(typeof skinnedMesh!=='undefined'&&skinnedMesh){skinnedMesh.isChar=true;skinnedMesh.isPickable=false;}
if(typeof masterMesh!=='undefined'&&masterMesh){masterMesh.isChar=true;masterMesh.isPickable=false;}
if(S.mesh){S.mesh.isChar=true;S.mesh.isPickable=false;}
if(typeof refs!=='undefined')for(const r of refs)if(r.mesh){r.mesh.isChar=true;r.mesh.isPickable=false;}
if(typeof batMesh!=='undefined'&&batMesh)batMesh.isChar=true;
if(typeof stickMesh!=='undefined'&&stickMesh)stickMesh.isChar=true;
if(typeof ballMesh!=='undefined'&&ballMesh)ballMesh.isChar=true;}
function commit(){
if(!S.skeleton)return;
try{S.skeleton._markAsDirty();}catch(_){}
try{S.skeleton.prepare(true);}catch(_){}
try{S.skeleton.computeAbsoluteMatrices(true);}catch(_){}
if(S.mesh)S.mesh.computeWorldMatrix(true);}
function ray(x,y,z,len){
const r=new BABYLON.Ray(new BABYLON.Vector3(x,y,z),new BABYLON.Vector3(0,-1,0),len);
const p=scene.pickWithRay(r,m=>m.isPickable&&!m.isChar);
return(p&&p.hit)?{y:p.pickedPoint.y,mesh:p.pickedMesh}:{y:null,mesh:null};}
const COM_RE=/pelvis|hips|spine|chest|torso|neck|head|thigh|upleg|upper_?leg|calf|shin|lower_?leg|tibia|foot|ankle|upper_?arm|lower_?arm|forearm|hand|clavicle|shoulder/i;
function boneMass(nm){const n=String(nm||'').toLowerCase();
if(/pelvis|hips/.test(n))return 14;if(/spine_01|lower_?back/.test(n))return 8;
if(/spine_02|spine_03|chest|upper_?back/.test(n))return 10;if(/neck/.test(n))return 2;if(/head/.test(n))return 5;
if(/clavicle|shoulder/.test(n))return 2;if(/upper_?arm/.test(n))return 4;
if(/lower_?arm|forearm|elbow/.test(n))return 3;if(/hand/.test(n))return 1.5;
if(/thigh|upleg|upper_?leg/.test(n))return 8;if(/calf|shin|lower_?leg|tibia/.test(n))return 4;
if(/foot|ankle/.test(n))return 2;return 0;}
function computeCOM(){if(!S.skeleton)return null;const a=new BABYLON.Vector3();let m=0;
for(const b of S.skeleton.bones){if(!COM_RE.test(b.name))continue;const t=b.getTransformNode();if(!t)continue;
t.computeWorldMatrix(true);const w=boneMass(b.name);if(w<=0)continue;a.addInPlace(t.getAbsolutePosition().scale(w));m+=w;}
return m<1e-6?null:a.scale(1/m);}
function footPts(leg){const pts=[],ak=leg.chain.nodes[2].getAbsolutePosition();
let toe=null;if(leg.ballTn){leg.ballTn.computeWorldMatrix(true);toe=leg.ballTn.getAbsolutePosition();}
let d;if(toe){d=new BABYLON.Vector3(toe.x-ak.x,0,toe.z-ak.z);d=d.length()<1e-4?fwd():d.normalize();}else d=fwd();
const pp=new BABYLON.Vector3(-d.z,0,d.x),hw=.05,hb=.03;
const heel=new BABYLON.Vector3(ak.x-d.x*hb,0,ak.z-d.z*hb);
const tp=toe?new BABYLON.Vector3(toe.x,0,toe.z):ak.add(d.scale(.14));tp.y=0;
pts.push(heel.add(pp.scale(hw)),heel.subtract(pp.scale(hw)),tp.add(pp.scale(hw)),tp.subtract(pp.scale(hw)));return pts;}
function hullXZ(points){const p=points.map(v=>({x:v.x,z:v.z})).sort((a,b)=>a.x-b.x||a.z-b.z);
if(p.length<3)return p;const cr=(O,A,B)=>(A.x-O.x)*(B.z-O.z)-(A.z-O.z)*(B.x-O.x);
const lo=[];for(const q of p){while(lo.length>=2&&cr(lo[lo.length-2],lo[lo.length-1],q)<=0)lo.pop();lo.push(q);}
const up=[];for(let i=p.length-1;i>=0;i--){const q=p[i];while(up.length>=2&&cr(up[up.length-2],up[up.length-1],q)<=0)up.pop();up.push(q);}
lo.pop();up.pop();return lo.concat(up);}
function inPoly(px,pz,poly){let ins=false;
for(let i=0,j=poly.length-1;i<poly.length;j=i++){const xi=poly[i].x,zi=poly[i].z,xj=poly[j].x,zj=poly[j].z;
if(((zi>pz)!==(zj>pz))&&(px<(xj-xi)*(pz-zi)/(zj-zi)+xi))ins=!ins;}return ins;}
function centroid(p){let x=0,z=0;for(const q of p){x+=q.x;z+=q.z;}const n=p.length||1;return{x:x/n,z:z/n};}
function polyR(p,c){let m=0;for(const q of p){const d=Math.hypot(q.x-c.x,q.z-c.z);if(d>m)m=d;}return m;}
function support(){
if(!S.legs.L||!S.legs.R)return null;
const now=performance.now();
const useL=S.legHit.L<=now,useR=S.legHit.R<=now;
if(!useL&&!useR)return null;
const all=[];
if(useL)for(const p of footPts(S.legs.L))all.push(p);
if(useR)for(const p of footPts(S.legs.R))all.push(p);
const h=hullXZ(all);if(h.length<3)return null;
const c=centroid(h);return{hull:h,center:c,radius:polyR(h,c),oneLeg:(useL!==useR)};}
function balance(){
if(!S.rmReactions.size)return{state:'STABLE',com:null,sup:null,comDist:0,comOffset:0,maxStrength:0,tiltDeg:0};
let mx=0;for(const[,r]of S.rmReactions)if(r.strength>mx)mx=r.strength;
if(mx<REACT_TH)return{state:'STABLE',com:null,sup:null,comDist:0,comOffset:0,maxStrength:mx,tiltDeg:0};
let tilt=0;
if(S.pelvis){const up=BABYLON.Vector3.TransformNormal(new BABYLON.Vector3(0,1,0),S.pelvis.getWorldMatrix());tilt=ang(up,new BABYLON.Vector3(0,1,0))*R2D;}
if(tilt>TILT_FALL)return{state:'FALLING',com:null,sup:null,comDist:0,comOffset:0,maxStrength:mx,tiltDeg:tilt};
const com=computeCOM();
if(!com)return{state:'STABLE',com:null,sup:null,comDist:0,comOffset:0,maxStrength:mx,tiltDeg:tilt};
const sup=support();
if(!sup)return{state:'FALLING',com,sup:null,comDist:9,comOffset:9,maxStrength:mx,tiltDeg:tilt};
const ins=inPoly(com.x,com.z,sup.hull),dx=com.x-sup.center.x,dz=com.z-sup.center.z,off=Math.hypot(dx,dz);
const dist=sup.radius>1e-6?off/sup.radius:0;
const fallDist=1.3+(1-clamp(mx,0,1))*1.7;
return{state:ins?'STABLE':(dist<fallDist?'RECOVER':'FALLING'),com,sup,comDx:dx,comDz:dz,comDist:dist,comOffset:off,maxStrength:mx,tiltDeg:tilt};}
let comMk=null,supLn=null,comLn=null;
function initViz(){
if(comMk){try{comMk.dispose();}catch(_){}}
comMk=BABYLON.MeshBuilder.CreateSphere('rmik_com',{diameter:.1,segments:10},scene);
const m=new BABYLON.StandardMaterial('rmik_comm',scene);m.diffuseColor=new BABYLON.Color3(1,.2,.2);m.emissiveColor=new BABYLON.Color3(1,.3,.3);m.disableLighting=true;
comMk.material=m;comMk.isPickable=false;supLn=null;comLn=null;}
function viz(b){
if(!comMk)return;
const show=$('ikViz')?$('ikViz').checked:false;
if(b.com&&show){comMk.position.copyFrom(b.com);comMk.setEnabled(true);
const c=b.state==='FALLING'?[1,0,0]:b.state==='RECOVER'?[1,.6,0]:[.25,1,.35];comMk.material.emissiveColor.set(c[0],c[1],c[2]);}
else comMk.setEnabled(false);
if(supLn){try{supLn.dispose();}catch(_){}}supLn=null;
if(comLn){try{comLn.dispose();}catch(_){}}comLn=null;
if(!show||!b.sup||b.sup.hull.length<3)return;
const pts=b.sup.hull.map(p=>new BABYLON.Vector3(p.x,.006,p.z));pts.push(pts[0].clone());
supLn=BABYLON.MeshBuilder.CreateLines('rmik_hull',{points:pts},scene);
supLn.color=b.state==='FALLING'?new BABYLON.Color3(1,.3,.3):b.state==='RECOVER'?new BABYLON.Color3(1,.7,.2):new BABYLON.Color3(.24,.9,.45);
supLn.isPickable=false;
if(b.com){comLn=BABYLON.MeshBuilder.CreateLines('rmik_coml',{points:[new BABYLON.Vector3(b.com.x,.008,b.com.z),b.com.clone()]},scene);
comLn.color=new BABYLON.Color3(.9,.35,.35);comLn.isPickable=false;}}
function chainOf(nm){const n=(nm||'').toLowerCase();
if(/head|neck/.test(n))return'HEAD';
if(/clavicle|upperarm|lowerarm|hand/.test(n))return/_r|right/i.test(n)?'ARM_R':'ARM_L';
if(/thigh|calf|foot|ball/.test(n))return/_r|right/i.test(n)?'LEG_R':'LEG_L';return'TORSO';}
function chainBoneNames(chain){
const out=[];if(typeof refs==='undefined')return out;
for(const r of refs){if(!r.rmBone)continue;if(chainOf(r.rmBone.name)===chain)out.push(r.rmBone.name);}
return out;}
function scopeFor(chain,J,hitBone){
if(!S.skeleton)return[];
if(J>=400)return S.skeleton.bones.map(b=>b.name);
if(J>=100){
const p=chainBoneNames(chain);
if(chain!=='TORSO')for(const n of chainBoneNames('TORSO'))if(p.indexOf(n)<0)p.push(n);
return p;}
const hb=S.skeleton.bones.find(x=>x.name.toLowerCase()===String(hitBone||'').toLowerCase());
if(hb){const o=[hb.name],p=hb.getParent();if(p)o.push(p.name);
(hb.getChildren?hb.getChildren():[]).forEach(k=>o.push(k.name));return o;}
const cn=chainBoneNames(chain);
return cn.length?cn.slice(0,3):[];}
function applyHit(bn,J,hd){
if(!S.skeleton)return;
const ts=J<40?.3:J<100?.6:J<200?.9:1.2;
const chain=chainOf(bn),scope=scopeFor(chain,J,bn),dir=hd?sNorm(hd):new BABYLON.Vector3(0,0,1);
let axis=BABYLON.Vector3.Cross(dir,new BABYLON.Vector3(0,1,0));
if(axis.lengthSquared()<1e-6)axis=new BABYLON.Vector3(1,0,0);axis.normalize();
for(const nm of scope){const b=S.skeleton.bones.find(x=>x.name===nm);if(!b)continue;
const t=b.getTransformNode();if(!t)continue;
const tc=chainOf(nm);let fo=1;
if(tc!==chain){const pr=['TORSO','HEAD'];fo=pr.includes(chain)?.5:pr.includes(tc)?.4:.25;}
let a=(5+ts*20)*fo;if(tc==='HEAD')a*=1.3;if(tc==='TORSO'&&chain==='TORSO')a*=1.1;
const off=qAxis(axis,a*D2Rr,new BABYLON.Quaternion()),ex=S.rmReactions.get(nm);
if(ex){ex.offset=off.multiply(ex.offset).normalize();ex.strength=Math.min(1.5,ex.strength+ts*fo);}
else S.rmReactions.set(nm,{offset:off,strength:ts*fo});}
if(S.pelvis&&J>=30){const sm=ts*PELV_K;if(!S.pelvisShift)S.pelvisShift=new BABYLON.Vector3();S.pelvisShift.addInPlace(dir.scale(sm));}
if((chain==='LEG_L'||chain==='LEG_R')&&J>=LEG_SUPPORT_J){
const side=chain==='LEG_L'?'L':'R';
const hold=clamp(LEG_HOLD_BASE+J*LEG_HOLD_K,LEG_HOLD_BASE,LEG_HOLD_MAX);
S.legHit[side]=Math.max(S.legHit[side],performance.now()+hold);
console.log('[RMIK] опора снята '+side+' '+hold.toFixed(0)+'мс (J'+J.toFixed(0)+')');}
console.log('[RMIK] hit '+chain+' J'+J.toFixed(0)+' bones='+scope.length);}
function decayHits(dt){
if(!S.rmReactions.size)return;
const df=Math.exp(-dt*HIT_DEC),rm=[];
for(const[nm,r]of S.rmReactions){r.strength*=df;if(r.strength<.01)rm.push(nm);}
for(const n of rm)S.rmReactions.delete(n);}
function updHits(dt){
if(!S.skeleton)return;
for(const[nm,r]of S.rmReactions){
const b=S.skeleton.bones.find(x=>x.name===nm);if(!b)continue;
const t=b.getTransformNode();if(!t)continue;
const ld=/thigh|calf|foot|ball|toe/i.test(nm)?.55:1;
const cur=t.rotationQuaternion?t.rotationQuaternion.clone():BABYLON.Quaternion.Identity();
const ap=BABYLON.Quaternion.Slerp(BABYLON.Quaternion.Identity(),r.offset,clamp(r.strength*ld,0,1));
t.rotationQuaternion=ap.multiply(cur).normalize();t.computeWorldMatrix(true);}}
function clearHits(){S.rmReactions.clear();S.pelvisShift=null;S.legHit.L=0;S.legHit.R=0;}
/* Полный сброс позы IK: вызывается при падении, чтобы после вставания
   не тянуться к координатам/высотам, актуальным до падения. */
function resetPose(){
S.pelvisShift=null;S.pelvisDeltaY=0;S.pelvisDYS=0;S.reachDrop=0;
S.recover.x=0;S.recover.z=0;S.ikAuth=1;
S.tLatS=0;S.tFwdS=0;S.tStrS=0;S.tCroS=0;
for(const s of['L','R']){const l=S.legs[s];if(!l)continue;
l.idlePlant=null;l.heel=null;l.toeG=null;l.blend=0;l.pitchS=0;l.pitchAxis=null;l.pitchDeg=0;l.toePen=0;l.landing=mkLand();}}
function pelvisLocalQ(wq){const p=S.pelvis.parent?wQuat(S.pelvis.parent):BABYLON.Quaternion.Identity();
return p.conjugate().multiply(wq).multiply(p);}
function addPelvisTilt(wq){if(!S.pelvis)return;
const l=pelvisLocalQ(wq),c=S.pelvis.rotationQuaternion?S.pelvis.rotationQuaternion.clone():BABYLON.Quaternion.Identity();
S.pelvis.rotationQuaternion=l.multiply(c).normalize();S.pelvis.computeWorldMatrix(true);}
function pelvisWorldY(dy){if(!S.pelvis||Math.abs(dy)<1e-6)return;
const p=S.pelvis.parent?wQuat(S.pelvis.parent):BABYLON.Quaternion.Identity();
const m=BABYLON.Matrix.Identity();BABYLON.Matrix.FromQuaternionToRef(p.conjugate(),m);
S.pelvis.position.addInPlace(BABYLON.Vector3.TransformNormal(new BABYLON.Vector3(0,dy,0),m));
S.pelvis.computeWorldMatrix(true);}
function pelvisTilts(hL,hR,bL,bR,dt){
if(!S.pelvis)return;
const w=clamp((bL+bR)*.5,0,1),maxT=P.maxTilt*D2Rr;
const prof=S.profiles.get(S.currentAnim),base=prof?prof.restGroundY:0;
const avg=(hL*bL+hR*bR)/Math.max(.01,bL+bR);
const tLat=w>.02?clamp((hL-hR)*P.latK,-maxT,maxT)*w:0;
const tFwd=w>.02?clamp((avg-base)*P.fwdK,-maxT,maxT)*w:0;
const tStr=clamp(-S.latVelS*P.strafeK*.12,-maxT,maxT)*S.speedFS;
const tCro=S.pelvisDeltaY<0?clamp(-S.pelvisDeltaY*P.crouchK,0,maxT):0;
const kT=damp(dt,tau(S.smooth.tauTilt)),kS=damp(dt,tau(S.smooth.tauStrafe)),kC=damp(dt,tau(S.smooth.tauCrouch));
S.tLatS+=(tLat-S.tLatS)*kT;S.tFwdS+=(tFwd-S.tFwdS)*kT;S.tStrS+=(tStr-S.tStrS)*kS;S.tCroS+=(tCro-S.tCroS)*kC;
const roll=S.tLatS+S.tStrS,pitch=S.tFwdS+S.tCroS;
S.tiltLat=roll*R2D;S.tiltFwd=pitch*R2D;S.tiltStrafe=S.tStrS*R2D;S.tiltCrouch=S.tCroS*R2D;
if(Math.abs(roll)>1e-5||Math.abs(pitch)>1e-5){
const qr=qAxis(fwd(),roll,new BABYLON.Quaternion()),qp=qAxis(rgt(),pitch,new BABYLON.Quaternion());
addPelvisTilt(qp.multiply(qr));}}
function limits(nm){const n=String(nm||'').toLowerCase();
if(n.includes('clavicle')||n.includes('shoulder'))return JL.clavicle;
if(n.includes('forearm')||n.includes('lowerarm'))return JL.lowerarm;
if((n.includes('upperarm')||n.includes('arm'))&&!n.includes('fore')&&!n.includes('lower'))return JL.upperarm;
if(n.includes('hand'))return JL.hand;
if(n.includes('thigh')||n.includes('upleg'))return JL.thigh;
if(n.includes('calf')||n.includes('shin')||n.includes('lowerleg'))return JL.calf;
if(n.includes('foot')||n.includes('ball')||n.includes('toe'))return JL.foot;
if(n.includes('neck')||n.includes('head'))return JL.neck;
if(n.includes('spine')||n.includes('pelvis')||n.includes('hips')||n.includes('chest'))return JL.spine;
return{type:'ball',swing:175};}
const isThigh=n=>/thigh|upleg/i.test(String(n||''));
function cone(rd,d,ma){const r=sNorm(rd),dd=sNorm(d),a=ang(r,dd);
if(a<=ma)return dd;const ax=BABYLON.Vector3.Cross(r,dd);if(ax.lengthSquared()<1e-10)return r.clone();
return rotV(r,qAxis(ax.normalize(),ma,new BABYLON.Quaternion()));}
function thighDir(st,i,dir){
const rest=sNorm(st.restWorldDir[i]),d=sNorm(dir),th=ang(rest,d);if(th<1e-6)return d;
let perp=d.subtract(rest.scale(Math.cos(th))),axis,lim;const f=fwd();
if(perp.lengthSquared()<1e-10){axis=BABYLON.Vector3.Cross(rest,f);
if(axis.lengthSquared()<1e-10)axis=new BABYLON.Vector3(1,0,0);axis.normalize();lim=THIGH_FWD*D2Rr;}
else{perp.normalize();const q=clamp(BABYLON.Vector3.Dot(perp,f),-1,1),sl=THIGH_SIDE*D2Rr;
lim=q>=0?sl+(THIGH_FWD*D2Rr-sl)*q:sl+(THIGH_BWD*D2Rr-sl)*(-q);
axis=sNorm(BABYLON.Vector3.Cross(rest,d));}
return th<=lim?d:rotV(rest,qAxis(axis,lim,new BABYLON.Quaternion()));}
function baseDir(st,i,d){return isThigh(st.names[i])?thighDir(st,i,d):cone(st.restWorldDir[i],d,(limits(st.names[i]).swing||175)*D2Rr);}
function bend(st,i,dd){
const p=sNorm(st.nodes[i].getAbsolutePosition().subtract(st.nodes[i-1].getAbsolutePosition()));
const d=sNorm(dd),b0=ang(st.restWorldDir[i-1],st.restWorldDir[i]),l=limits(st.names[i]);
const bMin=Math.max(.02,b0-CALF_STR*D2Rr),bMax=Math.min(Math.PI-.02,b0+(l.flexMax||150)*D2Rr);
const b=ang(p,d);if(b>=bMin&&b<=bMax)return d;
const bc=clamp(b,bMin,bMax);let perp=d.subtract(p.scale(BABYLON.Vector3.Dot(d,p)));
if(perp.lengthSquared()<1e-10){const h=Math.abs(p.y)<.9?new BABYLON.Vector3(0,1,0):new BABYLON.Vector3(1,0,0);perp=BABYLON.Vector3.Cross(p,h).normalize();}
else perp.normalize();
return p.scale(Math.cos(bc)).add(perp.scale(Math.sin(bc))).normalize();}
function setDir(st,i,dw){
const node=st.nodes[i],l=limits(st.names[i]);let dir=sNorm(dw);
if(l.type==='hinge'&&i>0)dir=bend(st,i,dir);
else if(i===st.cfg.baseIndex)dir=baseDir(st,i,dir);
else dir=cone(st.restWorldDir[i],dir,(l.swing||175)*D2Rr);
const want=qFromTo(st.restWorldDir[i],dir,new BABYLON.Quaternion()).multiply(st.restWorldQuats[i]);
const pq=node.parent?wQuat(node.parent):BABYLON.Quaternion.Identity();
node.rotationQuaternion=pq.conjugate().multiply(want);node.computeWorldMatrix(true);}
function sumLen(a,f,t){let s=0;for(let i=f;i<=t;i++)s+=a[i];return s;}
function solveHinge(st,cfg,target){
const bi=cfg.baseIndex,h=cfg.hinge,eff=st.eff,isLeg=cfg.id.startsWith('leg');
for(let pass=0;pass<2;pass++){
const bp=st.nodes[bi].getAbsolutePosition();
const La=st._seg?st._seg.La:sumLen(st.lengths,bi,h-1),Lb=st._seg?st._seg.Lb:sumLen(st.lengths,h,eff-1);
const v=target.subtract(bp);let d=v.length();
const dir=d>1e-6?v.scale(1/d):st.restWorldDir[bi].clone();
d=clamp(d,Math.abs(La-Lb)+1e-4,(La+Lb)*.98);
const end=bp.add(dir.scale(d)),aa=(La*La-Lb*Lb+d*d)/(2*d),hh=Math.sqrt(Math.max(0,La*La-aa*aa)),mid=bp.add(dir.scale(aa));
let pole;
if(isLeg){
const hint=(S.poleS&&S.poleS.lengthSquared()>1e-8)?S.poleS:fwd();
const hp=hint.subtract(dir.scale(BABYLON.Vector3.Dot(hint,dir)));
let rp=st.restWorldPos[h].subtract(bp);rp=rp.subtract(dir.scale(BABYLON.Vector3.Dot(rp,dir)));
pole=hp.add(rp.scale(.3));
if(pole.lengthSquared()<1e-8){const hl=Math.abs(dir.y)<.9?new BABYLON.Vector3(0,1,0):new BABYLON.Vector3(1,0,0);pole=BABYLON.Vector3.Cross(dir,hl);}}
else{pole=st.restWorldPos[h].subtract(bp);pole=pole.subtract(dir.scale(BABYLON.Vector3.Dot(pole,dir)));
if(pole.lengthSquared()<1e-8){const bk=fwd().scale(-1);pole=bk.subtract(dir.scale(BABYLON.Vector3.Dot(bk,dir)));
if(pole.lengthSquared()<1e-8){const hl=Math.abs(dir.y)<.9?new BABYLON.Vector3(0,1,0):new BABYLON.Vector3(1,0,0);pole=BABYLON.Vector3.Cross(dir,hl);}}}
pole.normalize();
const hinge=mid.add(pole.scale(hh)),dA=sNorm(hinge.subtract(bp)),dB=sNorm(end.subtract(hinge));
for(let i=bi;i<h;i++)setDir(st,i,dA);
for(let i=h;i<=eff-1;i++)setDir(st,i,dB);}}
function snapshot(st){
for(let i=0;i<st.nodes.length;i++){st.nodes[i].computeWorldMatrix(true);
st.restWorldPos[i]=st.nodes[i].getAbsolutePosition().clone();st.restWorldQuats[i]=wQuat(st.nodes[i]);}
for(let i=0;i<st.nodes.length-1;i++)st.restWorldDir[i]=sNorm(st.restWorldPos[i+1].subtract(st.restWorldPos[i]));
const h=st.cfg.hinge;
if(h>=0&&h<=st.eff)st._seg={La:sumLen(st.lengths,st.cfg.baseIndex,h-1),Lb:sumLen(st.lengths,h,st.eff-1)};}
function solveLeg(ls,ty,ay,bl,tx,tz){
const st=ls.chain;if(ty===null||bl<=.001)return bl;
const ap=st.nodes[2].getAbsolutePosition();
const ikY=ap.y+(ty-ap.y)*bl,gx=(tx!==undefined)?tx:ap.x,gz=(tz!==undefined)?tz:ap.z;
const ikX=ap.x+(gx-ap.x)*bl,ikZ=ap.z+(gz-ap.z)*bl;
snapshot(st);
solveHinge(st,st.cfg,new BABYLON.Vector3(ikX,ikY,ikZ));
return bl;}
function reachDrop(ls,target){
const hip=ls.chain.nodes[0].getAbsolutePosition();
const reach=ls.chain.totalLen*0.985;
const d=BABYLON.Vector3.Distance(hip,target);
return d>reach?(d-reach):0;}
function toeGround(ls,raw,dt){if(!raw||raw.y===null)return;
if(ls.toeG===null){ls.toeG=raw.y;return;}
ls.toeG+=(raw.y-ls.toeG)*damp(dt,.06);}
function orientFoot(ls,bl,bro,dt){
const st=ls.chain,ft=st.nodes[2],bt=ls.ballTn;
ls.pitchDeg=0;ls.toePen=0;
if(!bt||bl<=.01){ls.pitchS=0;return;}
ft.computeWorldMatrix(true);bt.computeWorldMatrix(true);
const aw=ft.getAbsolutePosition(),bw=bt.getAbsolutePosition();
const dx=bw.x-aw.x,dz=bw.z-aw.z,hl=Math.hypot(dx,dz),L=Math.hypot(dx,dz,bw.y-aw.y);
if(L<1e-5){ls.pitchS=0;return;}
let hx,hz;if(hl>L*.3){hx=dx/hl;hz=dz/hl;}else{const f=fwd();hx=f.x;hz=f.z;}
let d=L*.9;
for(let i=0;i<PROBE;i++){const r=ray(aw.x+hx*d,aw.y+1.5,aw.z+hz*d,4);
if(r.y===null)break;const dy=aw.y-(r.y+bro),sp=clamp(dy/L,-1,1),cp=Math.sqrt(Math.max(0,1-sp*sp));
const nd=Math.max(L*.3,L*cp);if(Math.abs(nd-d)<.002){d=nd;break;}d=nd;}
toeGround(ls,ray(aw.x+hx*d,aw.y+1.5,aw.z+hz*d,4),dt);
const ty=ls.toeG;if(ty===null){ls.pitchS=0;return;}
ls.toePen=(ty+bro)-bw.y;
const dyn=clamp((ty+bro-aw.y)/L,-1,1),hc=Math.sqrt(Math.max(0,1-dyn*dyn));
const want=new BABYLON.Vector3(hx*hc,dyn,hz*hc),cur=new BABYLON.Vector3(dx/L,(bw.y-aw.y)/L,dz/L);
const pr=ang(cur,want),tp=pr*bl;
if(pr>=1e-5){const ax=BABYLON.Vector3.Cross(cur,want);if(ax.lengthSquared()>1e-10){ax.normalize();ls.pitchAxis=ax.clone();}}
ls.pitchS+=(tp-ls.pitchS)*damp(dt,tau(.09));
ls.pitchDeg=ls.pitchS*R2D;
if(Math.abs(ls.pitchS)<1e-5||!ls.pitchAxis)return;
const dq=qAxis(ls.pitchAxis,ls.pitchS,new BABYLON.Quaternion());
const pq=ft.parent?wQuat(ft.parent):BABYLON.Quaternion.Identity();
const qa=ft.rotationQuaternion?ft.rotationQuaternion.clone():BABYLON.Quaternion.FromEulerVector(ft.rotation.clone());
ft.rotationQuaternion=pq.conjugate().multiply(dq.multiply(pq.multiply(qa)));ft.computeWorldMatrix(true);}
const mkLand=()=>({x:0,z:0,y:0,valid:false,locked:false});
function predict(ls,dt){
const ch=ls.chain,ak=ch.nodes[2].getAbsolutePosition(),bl=ls.blend,L=ls.landing;
if(bl>=PR_LOCK||(L.locked&&bl>=PR_EXIT)){
if(L.valid){const r=ray(L.x,ak.y+1.5,L.z,4);if(r.y!==null)L.y+=(r.y-L.y)*damp(dt,PR_TAU_Y);}
L.locked=true;return L;}
L.locked=false;
if(bl>=PR_COMMIT&&L.valid){const r=ray(L.x,ak.y+1.5,L.z,4);if(r.y!==null)L.y+=(r.y-L.y)*damp(dt,PR_TAU_Y);return L;}
const swing=Math.max(.10,.4*S.gaitCycle),ttl=clamp(1-bl,0,1)*swing,v=S.rootVelS;
let gx=ak.x+v.x*ttl,gz=ak.z+v.z*ttl;
const hip=ch.nodes[0].getAbsolutePosition(),dx=gx-hip.x,dz=gz-hip.z,hz=Math.hypot(dx,dz),mh=ch.totalLen*.85;
if(hz>mh&&hz>1e-6){gx=hip.x+dx/hz*mh;gz=hip.z+dz/hz*mh;}
let bx=gx,bz=gz,by=null;
const br=ray(gx,ak.y+1.5,gz,4);if(br.y!==null)by=br.y;
for(let i=0;i<8;i++){const a=i/8*Math.PI*2,px=gx+Math.cos(a)*PR_RAD,pz=gz+Math.sin(a)*PR_RAD;
const h=ray(px,ak.y+1.5,pz,4);if(h.y===null)continue;
if(by===null||h.y>by+PR_RAISE){by=h.y;bx=px;bz=pz;}}
if(by===null)return L;
if(L.valid&&Math.hypot(bx-L.x,bz-L.z)<PR_HYST){const r=ray(L.x,ak.y+1.5,L.z,4);if(r.y!==null){bx=L.x;bz=L.z;by=r.y;}}
const ox=bx-ak.x,oz=bz-ak.z,ol=Math.hypot(ox,oz);
if(ol>PR_MAX&&ol>1e-6){const k=PR_MAX/ol;bx=ak.x+ox*k;bz=ak.z+oz*k;const r=ray(bx,ak.y+1.5,bz,4);if(r.y!==null)by=r.y;}
if(!L.valid){L.x=bx;L.z=bz;L.y=by;L.valid=true;}
else{const k=damp(dt,PR_TAU_XZ);L.x+=(bx-L.x)*k;L.z+=(bz-L.z)*k;L.y+=(by-L.y)*damp(dt,PR_TAU_Y);}
return L;}
function standingTarget(ls,side,prof){
const ank=ls.chain.nodes[2].getAbsolutePosition();
const minY=prof?(side==='L'?prof.minAnkleYL:prof.minAnkleYR):ank.y;
const down=(ank.y-minY)<PLANT_DOWN_TOL;
if(!ls.idlePlant){
if(!down)return{x:ank.x,z:ank.z,y:ank.y};
ls.idlePlant={x:ank.x,z:ank.z};}
if(Math.hypot(ank.x-ls.idlePlant.x,ank.z-ls.idlePlant.z)>PLANT_RELEASE)ls.idlePlant={x:ank.x,z:ank.z};
const gx=ls.idlePlant.x,gz=ls.idlePlant.z;
const r=ray(gx,ank.y+1.5,gz,4);
return{x:gx,z:gz,y:(r.y!==null)?r.y:ank.y};}
/* ===== GETUP: только опора. XZ следует за стопой, таз не трогаем. ===== */
function getupPass(dt){
const prof=profile();
if(!prof){setH('d_state','GETUP · нет профиля');return;}
const gb=clamp((typeof getupBlend==='number')?getupBlend:1,0,1);
const bl=GETUP_IK_MAX*gb;
for(const side of['L','R']){
const ls=S.legs[side];if(!ls)continue;
const st=ls.chain;
st.nodes[2].computeWorldMatrix(true);
const ank=st.nodes[2].getAbsolutePosition();
ls.idlePlant={x:ank.x,z:ank.z};
ls.landing=mkLand();
const r=ray(ank.x,ank.y+1.5,ank.z,4);
const gy=(r.y!==null)?r.y:ank.y;
ls.heel=(ls.heel===null)?gy:ls.heel+(gy-ls.heel)*damp(dt,tau(0.10));
ls.toeG=null;
const ty=ls.heel+(side==='L'?prof.restAnkleOffsetL:prof.restAnkleOffsetR);
ls.blend=bl;
solveLeg(ls,ty,ank.y,bl,ank.x,ank.z);
orientFoot(ls,bl,side==='L'?prof.ballRestOffsetL:prof.ballRestOffsetR,dt);}
updHits(dt);
setH('d_state','GETUP · опора '+nf(bl,2));
setH('d_dy','0.000 (getup)');
setH('d_hl',nf(bl,2)+' / '+nf(bl,2));}
/* ===== КАЛИБРОВКА ===== */
function calStop(){window.__rmikCalibMode=false;window.__rmikForceAnim=null;window.__rmikForceState=null;}
function calStart(key){
const g=groups().get?groups().get(key):null;
window.__rmikCalibMode=true;
if(g){window.__rmikForceAnim=key;window.__rmikForceState=null;}
else{window.__rmikForceAnim=null;window.__rmikForceState=/RUN|JOG/i.test(key)?'RUNNING':/WALK/i.test(key)?'WALKING':'IDLE';}
const dur=g?Math.max(.1,(g.to-g.from)/60):1.2;
const mf=clamp(Math.round(dur*60),30,120);
S.pending={key,frames:0,max:mf,lastMs:performance.now(),
L:{minA:Infinity,maxA:-Infinity,minG:Infinity,minB:Infinity},
R:{minA:Infinity,maxA:-Infinity,minG:Infinity,minB:Infinity}};
S.currentAnim=key;
setH('d_cst',key+' 0/'+mf);
console.log('[cal] start '+key+' ('+mf+'f)'+(g?'':' [procedural]'));}
function calTick(){
const c=S.pending;if(!c)return;
c.lastMs=performance.now();
for(const s of['L','R']){
const ch=S.legs[s].chain,cc=c[s];
ch.nodes[2].computeWorldMatrix(true);
const p=ch.nodes[2].getAbsolutePosition(),r=ray(p.x,p.y+2,p.z,4);
if(r.y!==null){cc.minA=Math.min(cc.minA,p.y);cc.maxA=Math.max(cc.maxA,p.y);cc.minG=Math.min(cc.minG,r.y);}
const bt=S.legs[s].ballTn;
if(bt){bt.computeWorldMatrix(true);cc.minB=Math.min(cc.minB,bt.getAbsolutePosition().y);}}
c.frames++;
setH('d_cst',c.key+' '+c.frames+'/'+c.max);
const bar=$('calBar');if(bar)bar.style.width=(c.frames/c.max*100).toFixed(0)+'%';
if(c.frames>=c.max)calDone();}
function calDone(){
const c=S.pending;if(!c)return;
if(!isFinite(c.L.minA)||!isFinite(c.L.minG)||!isFinite(c.R.minA)||!isFinite(c.R.minG)){
setH('d_cst',c.key+': нет пола');console.warn('[cal] FAIL '+c.key+': ground not found');S.pending=null;calNext();return;}
let oL=Math.max(MIN_AO,c.L.minA-c.L.minG),oR=Math.max(MIN_AO,c.R.minA-c.R.minG);
if(oL>MAX_AO)oL=.05;if(oR>MAX_AO)oR=.05;
const prof={restAnkleOffsetL:oL,restAnkleOffsetR:oR,minAnkleYL:c.L.minA,minAnkleYR:c.R.minA,
swingAmpL:Math.max(.02,c.L.maxA-c.L.minA),swingAmpR:Math.max(.02,c.R.maxA-c.R.minA),
ballRestOffsetL:isFinite(c.L.minB)?Math.max(0,c.L.minB-c.L.minG):0,
ballRestOffsetR:isFinite(c.R.minB)?Math.max(0,c.R.minB-c.R.minG):0,
restGroundY:Math.min(c.L.minG,c.R.minG)};
S.profiles.set(c.key,prof);
setH('d_cst',c.key+' ✓');
console.log('[cal] DONE '+c.key+' ampL='+prof.swingAmpL.toFixed(3)+' ampR='+prof.swingAmpR.toFixed(3)+' offL='+oL.toFixed(3)+' gnd='+prof.restGroundY.toFixed(3));
if(prof.swingAmpL<.006&&prof.swingAmpR<.006)console.warn('[cal] '+c.key+': лодыжка не двигалась — анимация не играет');
S.pending=null;calNext();}
function calNext(){
const b=S.batch;if(!b){calStop();return;}
b.i++;
if(b.i>=b.q.length){S.batch=null;calStop();setH('d_cst','готово ('+S.profiles.size+')');updProf();
console.log('[cal] batch done, profiles='+S.profiles.size);return;}
calStart(b.q[b.i]);}
function usedKeys(){
const q=[],g=(typeof masterGroups!=='undefined')?masterGroups:{};
for(const k of['idle','walk','run']){const gr=g[k];if(gr&&gr.name&&!q.includes(gr.name))q.push(gr.name);}
if(!q.length)q.push('IDLE','WALKING','RUNNING');
return q;}
function startBatchCalibration(){
if(!S.loaded)return;
const todo=usedKeys().filter(k=>!S.profiles.has(k));
if(!todo.length){setH('d_cst','всё откалибровано');calStop();return;}
S.batch={q:todo,i:0};
console.log('[cal] batch: '+todo.join(', '));
calStart(todo[0]);}
function updProf(){
const el=$('d_pr');if(!el)return;
el.textContent=S.currentAnim||'—';
const pn=$('vProfN');if(pn)pn.textContent=S.profiles.size;
const p=S.profiles.get(S.currentAnim);
if(p){
const vs=$('vSwing');if(vs)vs.textContent=nf(p.swingAmpL,3)+' / '+nf(p.swingAmpR,3);
const vg=$('vGnd');if(vg)vg.textContent=nf(p.restGroundY,3);
const rg=$('d_rg');if(rg)rg.textContent=nf(p.restAnkleOffsetL,3)+' / '+nf(p.restAnkleOffsetR,3);}}
function profile(){const k=S.currentAnim;if(k&&S.profiles.has(k))return S.profiles.get(k);return null;}
function findLegs(sk){if(!sk||!sk.bones)return null;const B=sk.bones;
const isL=n=>/_l$/i.test(n)||/\bleft\b/i.test(n),isR=n=>/_r$/i.test(n)||/\bright\b/i.test(n);
const tP=[/thigh/i,/upper_?leg/i,/upleg/i],sP=[/calf/i,/shin/i,/lower_?leg/i,/tibia/i],fP=[/foot/i,/ankle/i];
const pick=(ps,sc)=>B.find(x=>ps.some(re=>re.test(x.name))&&sc(x.name));
const L={thigh:pick(tP,isL),calf:pick(sP,isL),foot:pick(fP,isL)},R={thigh:pick(tP,isR),calf:pick(sP,isR),foot:pick(fP,isR)};
return{L,R,ok:!!(L.thigh&&L.calf&&L.foot&&R.thigh&&R.calf&&R.foot)};}
function findBall(sk,fn){let side=null;
const m=fn.match(/_([lr])$/i);if(m)side='_'+m[1].toLowerCase();
const ms=sk.bones.filter(b=>/ball|toe/i.test(b.name)&&(!side||b.name.toLowerCase().endsWith(side)));
if(!ms.length)return null;ms.sort((a,b)=>a.name.length-b.name.length);return ms[0].getTransformNode();}
function buildChain(lb,id){
const tn=b=>b?b.getTransformNode():null;
const nodes=[tn(lb.thigh),tn(lb.calf),tn(lb.foot)].filter(Boolean);if(nodes.length<3)return null;
nodes.forEach(n=>{if(!n.rotationQuaternion)n.rotationQuaternion=BABYLON.Quaternion.FromEulerVector(n.rotation.clone());n.computeWorldMatrix(true);});
const st={cfg:{id,baseIndex:0,hinge:1},nodes,names:[lb.thigh.name,lb.calf.name,lb.foot.name],
lengths:[],restWorldPos:[],restWorldDir:[],restWorldQuats:[],restLocalQuats:[],eff:2,totalLen:0,_seg:null};
st.restWorldPos=nodes.map(n=>n.getAbsolutePosition().clone());
st.restWorldQuats=nodes.map(n=>wQuat(n));
st.restLocalQuats=nodes.map(n=>n.rotationQuaternion.clone());
for(let i=0;i<2;i++){st.lengths.push(BABYLON.Vector3.Distance(st.restWorldPos[i],st.restWorldPos[i+1]));
st.restWorldDir.push(sNorm(st.restWorldPos[i+1].subtract(st.restWorldPos[i])));}
st.totalLen=st.lengths[0]+st.lengths[1];return st;}
function mkLeg(ch,ball){return{chain:ch,ballTn:ball,blend:0,toeG:null,pitchDeg:0,pitchS:0,pitchAxis:null,toePen:0,landing:mkLand(),heel:null,idlePlant:null};}
function resetSmooth(){
S.tLatS=S.tFwdS=S.tStrS=S.tCroS=0;S.recover.x=S.recover.z=0;S.reachDrop=0;
S.moveDirS.copyFrom(fwd());S.poleS.copyFrom(fwd());
S.latVelS=0;S.speedFS=0;S.ikAuth=1;S.strafeAmt=0;S.standingS=0;
S.rootVel={x:0,z:0};S.rootVelS={x:0,z:0};
for(const s of['L','R']){const l=S.legs[s];if(l){l.heel=null;l.pitchS=0;l.pitchAxis=null;l.blend=0;l.toeG=null;l.landing=mkLand();l.idlePlant=null;}}}
function init(){
dispose();
if(typeof responseMaster==='undefined'||!responseMaster||!responseMaster.skeleton){console.error('[RMIK] нет responseMaster');return;}
S.skeleton=responseMaster.skeleton;S.mesh=responseMaster.mesh;
const pb=S.skeleton.bones.find(b=>/pelvis|hips/i.test(b.name));
S.pelvis=pb?pb.getTransformNode():null;
const r=findLegs(S.skeleton);
if(!r||!r.ok||!S.pelvis){setH('d_ll','нет цепей');console.error('[RMIK] no legs/pelvis');S.loaded=true;markScene();initViz();return;}
const chL=buildChain(r.L,'leg_l'),chR=buildChain(r.R,'leg_r');
if(!chL||!chR){console.error('[RMIK] chain build failed');S.loaded=true;markScene();initViz();return;}
S.legs.L=mkLeg(chL,findBall(S.skeleton,r.L.foot.name));
S.legs.R=mkLeg(chR,findBall(S.skeleton,r.R.foot.name));
S.loaded=true;S.stability=1;S.balanceState='STABLE';S.frames=0;S.gaitCycle=1.2;
S.fsm=null;
resetSmooth();clearHits();initViz();markScene();
setH('d_ll',r.L.thigh.name+'→'+r.L.foot.name);
setH('d_lr',r.R.thigh.name+'→'+r.R.foot.name);
const p=S.pelvis.getAbsolutePosition();
const probe=ray(p.x,p.y+1,p.z,6);
console.log('[RMIK] init L'+chL.totalLen.toFixed(2)+'m R'+chR.totalLen.toFixed(2)+'m ground='+(probe.mesh?probe.mesh.name+'@'+probe.y.toFixed(2):'NONE'));
if(!probe.mesh)console.warn('[RMIK] raycast НЕ видит пол');
const ac=$('autoCal');
if(!ac||ac.checked)setTimeout(()=>{if(S.loaded&&!S.pending&&!S.batch)startBatchCalibration();},1700);}
function dispose(){
if(comMk){try{comMk.dispose();}catch(_){}}comMk=null;
if(supLn){try{supLn.dispose();}catch(_){}}supLn=null;
if(comLn){try{comLn.dispose();}catch(_){}}comLn=null;
calStop();
S.loaded=false;S.skeleton=null;S.mesh=null;S.pelvis=null;S.legs={L:null,R:null};
S.profiles.clear();S.pending=null;S.batch=null;clearHits();
S.pelvisDeltaY=0;S.pelvisDYS=0;S.standingS=0;S.fsm=null;
resetSmooth();}
function animNameFor(cs){return window.__rmikForceAnim||(typeof __playingGroup!=='undefined'&&__playingGroup)||cs;}
function setFrame(dt,a,b,c,d){
if(!S.loaded)return;
let yaw,vel,anim;
if(a&&typeof a==='object'&&'x' in a){yaw=b;vel=c;anim=d;}
else{yaw=a;vel=b;anim=c;}
S.yaw=yaw;
if(!S.pending&&!S.batch)S.currentAnim=anim;
const vx=vel?vel.x:0,vz=vel?vel.z:0,kv=damp(dt,.10);
S.rootVelS.x+=(vx-S.rootVelS.x)*kv;S.rootVelS.z+=(vz-S.rootVelS.z)*kv;
S.rootVel.x=vx;S.rootVel.z=vz;
const vv=new BABYLON.Vector3(S.rootVelS.x,0,S.rootVelS.z),sp=vv.length();
const raw=sp>.08?vv.scale(1/sp):fwd(),kD=damp(dt,tau(S.smooth.tauMove));
S.moveDirS.x+=(raw.x-S.moveDirS.x)*kD;S.moveDirS.y=0;S.moveDirS.z+=(raw.z-S.moveDirS.z)*kD;
if(S.moveDirS.lengthSquared()<1e-8)S.moveDirS.copyFrom(raw);else S.moveDirS.normalize();
S.strafeAmt+=((sp>.08?Math.abs(BABYLON.Vector3.Dot(S.moveDirS,rgt())):0)-S.strafeAmt)*damp(dt,tau(.18));
S.latVelS+=((sp>.01?BABYLON.Vector3.Dot(vv,rgt()):0)-S.latVelS)*damp(dt,tau(.20));
S.speedFS+=(clamp((sp-.10)/.75,0,1)-S.speedFS)*damp(dt,tau(.20));
const f=fwd(),hint=sNorm(f.scale(1-P.poleMix*S.strafeAmt).add(S.moveDirS.scale(P.poleMix*S.strafeAmt)),f);
S.poleS.x+=(hint.x-S.poleS.x)*kD;S.poleS.y=0;S.poleS.z+=(hint.z-S.poleS.z)*kD;
if(S.poleS.lengthSquared()<1e-8)S.poleS.copyFrom(hint);else S.poleS.normalize();
const mode=animMode(S.currentAnim),base=(mode in MODE_SPEED)?MODE_SPEED[mode]:0.8;
S.gaitCycle=estimateCycle(Math.max(base,sp));
const stT=sp<STAND_SPEED?1:0;
S.standingS+=(stT-S.standingS)*damp(dt,tau(0.2));}
function apply(dt){
try{
if(!S.loaded||!S.skeleton||!S.pelvis||!S.legs.L||!S.legs.R)return;
markScene();
/* смена состояния: сброс устаревшей позы, чтобы вставание не тянуло к старым координатам */
const fs=(typeof fsmState!=='undefined')?fsmState:null;
if(fs!==S.fsm){
if(fs===FSM.FALLING||fs===FSM.GROUNDED){clearHits();resetPose();console.log('[RMIK] сброс позы ('+fs+')');}
if(fs===FSM.CONTROL&&(S.fsm===FSM.SETTLE||S.fsm===null))resetPose();
S.fsm=fs;}
decayHits(dt);
if(fs===FSM.GETUP){getupPass(dt);commit();return;}
if(fs!==FSM.CONTROL){setH('d_state','пауза '+fs);return;}
S.frames++;
if(S.pelvisShift){
const p=S.pelvis.parent?wQuat(S.pelvis.parent):BABYLON.Quaternion.Identity();
const m=BABYLON.Matrix.Identity();BABYLON.Matrix.FromQuaternionToRef(p.conjugate(),m);
S.pelvis.position.addInPlace(BABYLON.Vector3.TransformNormal(S.pelvisShift,m));
S.pelvisShift.scaleInPlace(Math.exp(-dt/tau(S.smooth.tauShift)));
if(S.pelvisShift.length()<.002)S.pelvisShift=null;
S.pelvis.computeWorldMatrix(true);}
for(const s of['L','R']){const st=S.legs[s].chain;
for(let i=0;i<st.nodes.length;i++)st.restLocalQuats[i]=st.nodes[i].rotationQuaternion.clone();}
if(S.pending){
if(performance.now()-S.pending.lastMs>8000){console.warn('[cal] timeout '+S.pending.key);S.pending=null;calNext();}
else{calTick();commit();}
return;}
const prof=profile();
if(!prof){setH('d_state','нет профиля: '+S.currentAnim);
if(!S.batch)calStart(S.currentAnim);
commit();return;}
if($('ikOn')&&!$('ikOn').checked){setH('d_state','IK выключен');updHits(dt);commit();return;}
const cL=S.legs.L.chain,cR=S.legs.R.chain;
cL.nodes[2].computeWorldMatrix(true);cR.nodes[2].computeWorldMatrix(true);
const pL=cL.nodes[2].getAbsolutePosition(),pR=cR.nodes[2].getAbsolutePosition();
const aYL=pL.y,aYR=pR.y,aXL=pL.x,aZL=pL.z,aXR=pR.x,aZR=pR.z;
const rbL=clamp(1-(aYL-prof.minAnkleYL)/prof.swingAmpL,0,1),rbR=clamp(1-(aYR-prof.minAnkleYR)/prof.swingAmpR,0,1);
const kb=damp(dt,tau(S.smooth.tauBlend));
S.legs.L.blend+=(rbL-S.legs.L.blend)*kb;S.legs.R.blend+=(rbR-S.legs.R.blend)*kb;
let bL=S.legs.L.blend,bR=S.legs.R.blend;
const s=clamp(S.standingS,0,1);
let lL=null,lR=null;
if(S.predictive&&s<0.9){lL=predict(S.legs.L,dt);lR=predict(S.legs.R,dt);}
const infl=b=>{const t=clamp(b,0,1);return t<=PR_LOCK?t*t*(3-2*t)*PR_INF:PR_INF+(PR_INF_PLANT-PR_INF)*((t-PR_LOCK)/(1-PR_LOCK));};
let mLX=aXL,mLZ=aZL,mRX=aXR,mRZ=aZR;
if(lL&&lL.valid){const i=infl(bL);mLX=aXL+(lL.x-aXL)*i;mLZ=aZL+(lL.z-aZL)*i;}
if(lR&&lR.valid){const i=infl(bR);mRX=aXR+(lR.x-aXR)*i;mRZ=aZR+(lR.z-aZR)*i;}
let stHeelL=null,stHeelR=null;
if(s<0.001){S.legs.L.idlePlant=null;S.legs.R.idlePlant=null;}
else{
const stL=standingTarget(S.legs.L,'L',prof),stR=standingTarget(S.legs.R,'R',prof);
mLX=lerp(mLX,stL.x,s);mLZ=lerp(mLZ,stL.z,s);
mRX=lerp(mRX,stR.x,s);mRZ=lerp(mRZ,stR.z,s);
stHeelL=stL.y;stHeelR=stR.y;
bL=bL+(1-bL)*s;bR=bR+(1-bR)*s;}
const bal=balance();
const authT=bal.state==='STABLE'?1:(bal.state==='RECOVER'?.78:0);
S.ikAuth+=(authT-S.ikAuth)*damp(dt,tau(.22));
const aL=bL*S.ikAuth,aR=bR*S.ikAuth;
let recX=0,recZ=0;
if(bal.com&&bal.state!=='STABLE'){
recX=bal.comDx*COM_K*S.ikAuth;recZ=bal.comDz*COM_K*S.ikAuth;
const rl=Math.hypot(recX,recZ);if(rl>.18&&rl>1e-6){recX*=.18/rl;recZ*=.18/rl;}}
const kR=damp(dt,tau(S.smooth.tauRecover));
S.recover.x+=(recX-S.recover.x)*kR;S.recover.z+=(recZ-S.recover.z)*kR;
if(Math.hypot(S.recover.x,S.recover.z)<.002){S.recover.x=0;S.recover.z=0;}
mLX+=S.recover.x;mLZ+=S.recover.z;mRX+=S.recover.x;mRZ+=S.recover.z;
const rfL=ray(mLX,aYL+1.5,mLZ,4);
let rawHL=rfL.y!==null?rfL.y:((lL&&lL.valid&&lL.locked)?lL.y:aYL);
const rfR=ray(mRX,aYR+1.5,mRZ,4);
let rawHR=rfR.y!==null?rfR.y:((lR&&lR.valid&&lR.locked)?lR.y:aYR);
if(stHeelL!==null)rawHL=rawHL+(stHeelL-rawHL)*s;
if(stHeelR!==null)rawHR=rawHR+(stHeelR-rawHR)*s;
const tHL=bL>.55?S.smooth.tauHeelG:S.smooth.tauHeelA,tHR=bR>.55?S.smooth.tauHeelG:S.smooth.tauHeelA;
if(S.legs.L.heel===null)S.legs.L.heel=rawHL;else S.legs.L.heel+=(rawHL-S.legs.L.heel)*damp(dt,tau(tHL));
if(S.legs.R.heel===null)S.legs.R.heel=rawHR;else S.legs.R.heel+=(rawHR-S.legs.R.heel)*damp(dt,tau(tHR));
const hL=S.legs.L.heel,hR=S.legs.R.heel;
const tY=hL+prof.restAnkleOffsetL,tYR=hR+prof.restAnkleOffsetR;
const tgtL=new BABYLON.Vector3(mLX,tY,mLZ),tgtR=new BABYLON.Vector3(mRX,tYR,mRZ);
const need=Math.max(reachDrop(S.legs.L,tgtL),reachDrop(S.legs.R,tgtR));
S.reachDrop+=(need-S.reachDrop)*damp(dt,tau(0.12));
const drop=Math.min(S.reachDrop,REACH_MAX_DROP)*Math.max(s,0.35);
let pt=S.pelvisDYS;const planted=[];
if(aL>.7)planted.push(hL-prof.restGroundY);
if(aR>.7)planted.push(hR-prof.restGroundY);
if(planted.length)pt=Math.min.apply(null,planted);
pt=clamp(pt-drop,-0.42,0.55);
S.pelvisDYS+=(pt-S.pelvisDYS)*damp(dt,tau(S.smooth.tauPelvisY));
S.pelvisDeltaY=S.pelvisDYS;
S.pelvis.computeWorldMatrix(true);
pelvisWorldY(S.pelvisDeltaY);
pelvisTilts(hL,hR,aL,aR,dt);
solveLeg(S.legs.L,tY,aYL,aL,mLX,mLZ);
solveLeg(S.legs.R,tYR,aYR,aR,mRX,mRZ);
orientFoot(S.legs.L,aL,prof.ballRestOffsetL,dt);
orientFoot(S.legs.R,aR,prof.ballRestOffsetR,dt);
updHits(dt);
const sb=balance();
const tgt=sb.state==='STABLE'?1:sb.state==='RECOVER'?.5:.1;
const rate=tgt>S.stability?ST_REC:ST_DEC;
S.stability=clamp(S.stability+(tgt-S.stability)*damp(dt,1/rate),0,1);
S.balanceState=sb.state;viz(sb);updProf();
const now=performance.now();
const supTag=(S.legHit.L>now?'L':'')+(S.legHit.R>now?'R':'');
setH('d_an',S.currentAnim||'—');
setH('d_state',S.balanceState+' · auth '+nf(S.ikAuth,2)+(s>0.5?' · STAND':'')+(supTag?' · опора−'+supTag:''));
setH('d_stab',S.stability.toFixed(2));
setH('d_hl',nf(aL,2)+' / '+nf(aR,2));
setH('vHeel',nf(hL,3)+' / '+nf(hR,3));
setH('vPitch',nf(S.legs.L.pitchDeg,1)+'° / '+nf(S.legs.R.pitchDeg,1)+'°');
setH('d_dy',nf(S.pelvisDeltaY,3)+(drop>0.004?' ↓'+nf(drop,3):''));
setH('vTilt',nf(S.tiltLat,1)+'° / '+nf(S.tiltFwd,1)+'°');
setH('d_com',sb.com?nf(sb.com.x,2)+','+nf(sb.com.y,2)+','+nf(sb.com.z,2):'чисто');
setH('d_comoff',sb.com?'off'+nf(sb.comOffset,3)+' r'+nf(sb.comDist,2)+' '+sb.state:'—');
commit();
}catch(e){console.error('[RMIK]',e&&e.message,e&&e.stack);}}
function hit(bn,J,hd){applyHit(bn,J,hd);}
function resetIK(){S.profiles.clear();S.pending=null;S.batch=null;clearHits();resetPose();
resetSmooth();calStop();console.log('[RMIK] reset');startBatchCalibration();}
function exportCalib(){const data={version:5,exportedAt:new Date().toISOString(),profiles:{}};
for(const[n,p]of S.profiles)data.profiles[n]=p;
const u=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));
const a=document.createElement('a');a.href=u;a.download='ik_cal_rm.json';a.click();
setTimeout(()=>URL.revokeObjectURL(u),100);}
function importCalib(d){if(!d||!d.profiles)return 0;let n=0;
for(const[k,p]of Object.entries(d.profiles)){if(!p||typeof p.restAnkleOffsetL!=='number')continue;
S.profiles.set(k,p);n++;}
setH('d_cst','импорт '+n);console.log('[RMIK] imported '+n+' profiles');return n;}
function bindUI(){
const on=(id,ev,fn)=>{const e=$(id);if(e)e.addEventListener(ev,fn);};
on('btnPredToggle','click',()=>{S.predictive=!S.predictive;
const b=$('btnPredToggle');if(b)b.textContent='Predictive: '+(S.predictive?'ON':'OFF');
const c=$('ikPred');if(c)c.checked=S.predictive;
setH('d_pred',S.predictive?'ON':'OFF');});
on('ikPred','change',e=>{S.predictive=e.target.checked;
const b=$('btnPredToggle');if(b)b.textContent='Predictive: '+(S.predictive?'ON':'OFF');
setH('d_pred',S.predictive?'ON':'OFF');});
on('btnBatchCalib','click',()=>{S.profiles.clear();startBatchCalibration();});
on('btnIkReset','click',resetIK);
on('btnExportCalib','click',exportCalib);
const bi=$('btnImportCalib'),cf=$('calibFile');
if(bi&&cf){bi.addEventListener('click',()=>cf.click());
cf.addEventListener('change',async e=>{const f=e.target.files[0];if(!f)return;
try{importCalib(JSON.parse(await f.text()));}catch(err){console.error('[RMIK] import',err);}e.target.value='';});}
document.querySelectorAll('[data-rmhit]').forEach(b=>b.addEventListener('click',()=>{
const hd=camera.getForwardRay().direction.clone();hd.y=0;hd.normalize();
applyHit(b.dataset.rmhit,parseFloat(b.dataset.j)||50,hd);}));
const sl=(id,vid,k,fmt)=>{const e=$(id),v=$(vid);if(!e||!v)return;
const ap=()=>{P[k]=parseFloat(e.value);v.textContent=fmt(P[k]);};e.addEventListener('input',ap);ap();};
sl('slLat','vLat','latK',v=>v.toFixed(1));sl('slFwd','vFwd','fwdK',v=>v.toFixed(1));
sl('slStrafe','vStrafe','strafeK',v=>v.toFixed(1));sl('slCrouch','vCrouch','crouchK',v=>v.toFixed(1));
sl('slMax','vMax','maxTilt',v=>v.toFixed(0));sl('slPole','vPole','poleMix',v=>v.toFixed(2));
const ss=$('slSmooth'),vs=$('vSmooth');
if(ss&&vs){const ap=()=>{S.smooth.global=parseFloat(ss.value)||1;vs.textContent=S.smooth.global.toFixed(1);};ss.addEventListener('input',ap);ap();}
window.addEventListener('keydown',e=>{
if(e.target&&/INPUT|TEXTAREA|SELECT/.test(e.target.tagName))return;
const k=e.key.toLowerCase();
if(k==='h'){document.body.classList.toggle('dgmin');const b=$('tg');if(b)b.textContent=document.body.classList.contains('dgmin')?'▸':'▾';e.preventDefault();}
else if(k==='p'){const c=$('ikPred');if(c){c.checked=!c.checked;c.dispatchEvent(new Event('change'));}e.preventDefault();}});}
return{init,dispose,setFrame,apply,hit,clearHits,resetPose,animNameFor,bindUI,resetIK,startBatchCalibration,exportCalib,importCalib,state:S,P,debug:DBG};
})();