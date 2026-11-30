/* ============================================================================
   21-sword.js — ARM IK · ТОЧКИ · КОНУС · СПИНА/ГРУДЬ
   Оружие вынесено в 22-weapon.js. Здесь только руки и hook-API:
     SW.hook('pre'|'post', fn(dt,B))   — фазы внутри сабстепа
     SW.setHand(side,{pos,quat,weight,tag}) — внешняя цель кисти (оружие)
     SW.arms() / SW.U                  — доступ к цепям и математике
   Конвейер: обёртка RMIK.apply → pre-хуки → точки → спина → руки → post-хуки.
   Пишем только rotationQuaternion в TN responseMaster.
   ============================================================================ */
(function(){
'use strict';
const V3=BABYLON.Vector3, QT=BABYLON.Quaternion, MX=BABYLON.Matrix;
const D2R=Math.PI/180, R2D=180/Math.PI;
const UP=new V3(0,1,0);
const $=id=>document.getElementById(id);
const clamp=(x,a,b)=>x<a?a:(x>b?b:x);
const damp=(dt,t)=>1-Math.exp(-dt/Math.max(1e-4,t));
const lrp=(a,b,t)=>a+(b-a)*t;
const sm01=t=>{t=clamp(t,0,1);return t*t*(3-2*t);};
const nf=(v,d)=>(typeof v==='number'&&isFinite(v))?v.toFixed(d==null?2:d):'—';
function say(m,err){console.log('%c[sword] '+m,'color:'+(err?'#ff5470':'#2fd3ee'));
const e=$('swLog');if(e){e.textContent=m;e.className=err?'rd':'';}}

/* ───────────── математика ───────────── */
function nrm(v,fb){const l=v.length();return l>1e-8?v.scale(1/l):(fb?fb.clone():new V3(1,0,0));}
function rot(v,q){
const x=q.x,y=q.y,z=q.z,w=q.w;
const ix=w*v.x+y*v.z-z*v.y, iy=w*v.y+z*v.x-x*v.z, iz=w*v.z+x*v.y-y*v.x, iw=-x*v.x-y*v.y-z*v.z;
return new V3(ix*w+iw*-x+iy*-z-iz*-y, iy*w+iw*-y+iz*-x-ix*-z, iz*w+iw*-z+ix*-y-iy*-x);}
function qAxis(axis,a){const n=nrm(axis),h=a*.5,s=Math.sin(h);
const q=new QT(n.x*s,n.y*s,n.z*s,Math.cos(h));q.normalize();return q;}
function qFromTo(f,t){
const a=nrm(f),b=nrm(t),d=clamp(V3.Dot(a,b),-1,1);
if(d>.999999)return QT.Identity();
if(d<-.999999){let ax=V3.Cross(UP,a);if(ax.lengthSquared()<1e-8)ax=V3.Cross(new V3(1,0,0),a);return qAxis(ax,Math.PI);}
return qAxis(V3.Cross(a,b),Math.acos(d));}
function ang(a,b){return Math.acos(clamp(V3.Dot(nrm(a),nrm(b)),-1,1));}
function perpOf(v,ax){return v.subtract(ax.scale(V3.Dot(v,ax)));}
function anyPerp(v){const h=Math.abs(v.y)<.9?UP:new V3(1,0,0);const c=V3.Cross(v,h);
return c.lengthSquared()>1e-8?c.normalize():new V3(1,0,0);}
function wq(n){n.computeWorldMatrix(true);const q=new QT();n.getWorldMatrix().decompose(undefined,q,undefined);return q;}
function wp(n){n.computeWorldMatrix(true);return n.getAbsolutePosition().clone();}
function softLimit(v,lim,soft){
if(soft<=1e-9)return Math.min(v,lim);
const knee=lim-soft;if(v<=knee)return v;
return knee+soft*(1-Math.exp(-(v-knee)/Math.max(1e-3,soft)));}
function alignAxis(q,dir,localAxis,targetLine,maxTwist){
const a=rot(localAxis,q);
let ap=perpOf(a,dir),tp=perpOf(targetLine,dir);
if(ap.lengthSquared()<1e-9||tp.lengthSquared()<1e-9)return{q,clamped:false,dev:0};
ap.normalize();tp.normalize();
if(V3.Dot(ap,tp)<0)tp.scaleInPlace(-1);
let d=Math.atan2(V3.Dot(V3.Cross(ap,tp),dir),clamp(V3.Dot(ap,tp),-1,1));
const dev=d,cl=Math.abs(d)>maxTwist+1e-6;
if(cl)d=(d<0?-1:1)*maxTwist;
return{q:Math.abs(d)<1e-6?q:qAxis(dir,d).multiply(q),clamped:cl,dev};}
function alignVec(q,dir,localVec,targetVec,maxTwist){
const a=rot(localVec,q);
let ap=perpOf(a,dir),tp=perpOf(targetVec,dir);
if(ap.lengthSquared()<1e-9||tp.lengthSquared()<1e-9)return{q,dev:0,clamped:false};
ap.normalize();tp.normalize();
let d=Math.atan2(V3.Dot(V3.Cross(ap,tp),dir),clamp(V3.Dot(ap,tp),-1,1));
const dev=d,cl=Math.abs(d)>maxTwist+1e-6;
if(cl)d=(d<0?-1:1)*maxTwist;
return{q:Math.abs(d)<1e-6?q:qAxis(dir,d).multiply(q),dev,clamped:cl};}
function neutralHinge(hDir,fr){
let n=V3.Cross(hDir,fr.fwd);
if(n.lengthSquared()<1e-6)n=V3.Cross(hDir,fr.up);
if(n.lengthSquared()<1e-9)n=anyPerp(hDir);
return nrm(n);}
function slewQ(prev,next,maxRad){
if(!prev||maxRad<=0)return next;
const d=clamp(Math.abs(prev.x*next.x+prev.y*next.y+prev.z*next.z+prev.w*next.w),0,1);
const a=2*Math.acos(d);
if(a<=maxRad||a<1e-6)return next;
return QT.Slerp(prev,next,maxRad/a);}
function quatFromBasis(X,Y,Z){
const m00=X.x,m01=Y.x,m02=Z.x,m10=X.y,m11=Y.y,m12=Z.y,m20=X.z,m21=Y.z,m22=Z.z;
const tr=m00+m11+m22;let x,y,z,w;
if(tr>0){const s=Math.sqrt(tr+1)*2;w=.25*s;x=(m21-m12)/s;y=(m02-m20)/s;z=(m10-m01)/s;}
else if(m00>m11&&m00>m22){const s=Math.sqrt(1+m00-m11-m22)*2;w=(m21-m12)/s;x=.25*s;y=(m01+m10)/s;z=(m02+m20)/s;}
else if(m11>m22){const s=Math.sqrt(1+m11-m00-m22)*2;w=(m02-m20)/s;x=(m01+m10)/s;y=.25*s;z=(m12+m21)/s;}
else{const s=Math.sqrt(1+m22-m00-m11)*2;w=(m10-m01)/s;x=(m02+m20)/s;y=(m12+m21)/s;z=.25*s;}
return new QT(x,y,z,w).normalize();}

/* ───────────── параметры / состояние ───────────── */
const P={
enable:true, route:'both', placeMode:false,
coneOn:true, coneDeg:110, coneViz:true, links:true,
spineK:1, spYaw:24, spPitchDn:20,
weight:1, tau:.09,
shOut:130, shFwd:145, shBack:30, shIn:22,
elbowMax:130, twistMax:55, wristSwing:40, clavAssist:.25, pronation:0,
maxSpeed:9, tauW:.16, tauPole:.14, pole:.45, spread:.07, slew:420,
shSwing:150, soft:14, elbowMin:7, clavSwing:20, clavStep:6, coneSoft:12, coneY:1.25,
spPitchUp:8, spYawK:.75, spPitchK:.80, spTau:.18, spSlew:90, spPerBone:16, refine:true};
const S={onS:0,built:null,dt:1/60,pts:[],n:0,active:-1,second:null,
raw:{L:null,R:null},sm:{L:null,R:null},
handOverride:{L:null,R:null},hooks:{pre:[],post:[]},
meshQ0:null,meshQ0Sk:null,coneF:null,conePv:null,
spSk:null,spList:null,spYawS:0,spPitS:0,spApplied:[],spHand:-1,
spTel:{yaw:0,pit:0,gate:0,n:0},spLogged:false,
placing:false,gh:null,cv:null,ghFid:-1,ghHit:null};
let MMAP=null,viz=null;

/* ───────────── кости ───────────── */
function normName(s){return String(s||'').toLowerCase().replace(/^mixamorig[:_]?/,'').replace(/[^a-z0-9]/g,'');}
function sideOf(n,s){
if(/left/.test(n))return s==='l';
if(/right/.test(n))return s==='r';
return n.endsWith(s);}
const ROLE_RE={
clavicle:n=>/clavicle|collar|shoulder/.test(n),
upper:n=>/upperarm|uparm/.test(n)||(/arm/.test(n)&&!/fore|lower|low/.test(n)),
lower:n=>/lowerarm|forearm|lowarm|elbow/.test(n),
hand:n=>/hand|wrist/.test(n),
foot:n=>/foot|ankle/.test(n),
ball:n=>/ball|toe/.test(n),
chest:n=>/spine03|spine3|chest|upperback|spine02|spine2|thorax/.test(n),
pelvis:n=>/pelvis|hips/.test(n)};
function pickBone(bones,role,side){
const test=ROLE_RE[role];if(!test)return null;
let best=null,bs=-99;
for(const b of bones){const n=normName(b.name);
if(side&&!sideOf(n,side))continue;
if(!test(n))continue;
let sc=1;
if(role==='upper'&&/upperarm/.test(n))sc=4;
if(role==='lower'&&/lowerarm|forearm/.test(n))sc=4;
if(role==='hand'&&/hand/.test(n))sc=4;
if(role==='clavicle'&&/clavicle/.test(n))sc=4;
if(role==='chest'&&/spine03|chest/.test(n))sc=4;
if(/twist|roll|correct|helper|leaf|ik|pole|thumb|index|middle|ring|pinky/.test(n))sc-=3;
if(sc>bs){bs=sc;best=b;}}
return best;}
function bindWorldMapper(rm){
const cache=new Map();
rm.mesh.computeWorldMatrix(true);
const mw=rm.mesh.getWorldMatrix().clone();
return b=>{
if(cache.has(b))return cache.get(b);
let bl;try{bl=MX.Invert(b.getAbsoluteInverseBindMatrix());}catch(_){bl=null;}
if(!bl)bl=(b.getRestPose?b.getRestPose():b.getLocalMatrix()).clone();
const w=bl.multiply(mw);cache.set(b,w);return w;};}
function masterMapper(){
const cache=new Map();
masterMesh.computeWorldMatrix(true);
const mw=masterMesh.getWorldMatrix().clone();
function rec(b){
if(cache.has(b))return cache.get(b);
const l=b.getLocalMatrix(),p=b.getParent();
const w=p?l.multiply(rec(p)):l.multiply(mw);
cache.set(b,w);return w;}
return rec;}
function mpos(map,b){const t=new V3();map(b).decompose(undefined,undefined,t);return t;}
function tnOf(rm,b){
if(!b)return null;
if(rm.tnMap){const t=rm.tnMap.get(b.name);if(t)return t;}
try{return b.getTransformNode();}catch(_){return null;}}

/* ───────────── сборка рук ───────────── */
function build(){
const rm=(typeof responseMaster!=='undefined')?responseMaster:null;
if(!rm||!rm.skeleton||!rm.mesh)return null;
if(typeof masterMesh==='undefined'||!masterMesh||!masterSkeleton)return null;
const sk=rm.skeleton,bones=sk.bones,scale=Math.abs(rm.mesh.scaling.x||1);
const bw=bindWorldMapper(rm);
const pos=b=>{const t=new V3();bw(b).decompose(undefined,undefined,t);return t;};
const quat=b=>{const q=new QT();bw(b).decompose(undefined,q,undefined);return q.normalize();};
const upL=pickBone(bones,'upper','l'),upR=pickBone(bones,'upper','r');
if(!upL||!upR){say('плечи не найдены — ARM IK выключен',1);return{fail:true,sk,scale};}
let right=pos(upR).subtract(pos(upL));right.y=0;right=nrm(right,new V3(1,0,0));
let fwd=null,fn=0;const acc=new V3(0,0,0);
for(const s of['l','r']){
const f=pickBone(bones,'foot',s),t=pickBone(bones,'ball',s);
if(f&&t){const d=pos(t).subtract(pos(f));d.y=0;
if(d.lengthSquared()>1e-8){acc.addInPlace(d.normalize());fn++;}}}
if(fn)fwd=nrm(acc,null);
if(!fwd){const mz=V3.TransformNormal(new V3(0,0,1),rm.mesh.getWorldMatrix());mz.y=0;
fwd=nrm(mz,V3.Cross(UP,right));}
fwd=nrm(fwd.subtract(right.scale(V3.Dot(fwd,right))),V3.Cross(UP,right));
const frame={up:UP.clone(),right,fwd};
const arms={};
for(const side of['L','R']){
const s=side.toLowerCase();
const b={clav:pickBone(bones,'clavicle',s),up:pickBone(bones,'upper',s),
lo:pickBone(bones,'lower',s),ha:pickBone(bones,'hand',s)};
if(!b.up||!b.lo||!b.ha){say('цепь '+side+' неполная',1);continue;}
const tn={clav:tnOf(rm,b.clav),up:tnOf(rm,b.up),lo:tnOf(rm,b.lo),ha:tnOf(rm,b.ha)};
if(!tn.up||!tn.lo||!tn.ha)continue;
for(const k in tn)if(tn[k]&&!tn[k].rotationQuaternion)tn[k].rotationQuaternion=QT.Identity();
const bp={},bq={};
for(const k in b)if(b[k]){bp[k]=pos(b[k]);bq[k]=quat(b[k]);}
let L0=V3.Distance(bp.up,bp.lo),L1=V3.Distance(bp.lo,bp.ha);
if(!(L0>1e-4)||!(L1>1e-4)){L0=V3.Distance(wp(tn.up),wp(tn.lo));L1=V3.Distance(wp(tn.lo),wp(tn.ha));}
if(!(L0>1e-4)||!(L1>1e-4))continue;
const dir={up:nrm(bp.lo.subtract(bp.up),UP.scale(-1)),
lo:nrm(bp.ha.subtract(bp.lo),UP.scale(-1)),ha:null,
clav:b.clav?nrm(bp.up.subtract(bp.clav),right):null};
let hd=null;const kids=b.ha.getChildren?b.ha.getChildren():[];
if(kids.length){const pk=kids.find(x=>/middle|index|hand/i.test(x.name))||kids[0];
const d=pos(pk).subtract(bp.ha);if(d.lengthSquared()>1e-8)hd=nrm(d);}
dir.ha=hd||dir.lo.clone();
let hingeW=V3.Cross(dir.up,frame.fwd);
if(hingeW.lengthSquared()<1e-8)hingeW=V3.Cross(dir.up,frame.up);
hingeW=nrm(hingeW,frame.right);
let flexW=V3.Cross(hingeW,dir.up);
if(flexW.lengthSquared()<1e-8)flexW=V3.Cross(hingeW,frame.up);
flexW=nrm(flexW,frame.fwd);
const torsoB=b.clav?b.clav.getParent():b.up.getParent();
arms[side]={side,chain:'ARM_'+side,tn,L0,L1,dir,q:bq,
hingeLocal:{up:rot(hingeW,bq.up.conjugate()),lo:rot(hingeW,bq.lo.conjugate()),ha:rot(hingeW,bq.ha.conjugate())},
palmLocal:{lo:rot(flexW,bq.lo.conjugate()),ha:rot(flexW,bq.ha.conjugate())},
torsoTn:tnOf(rm,torsoB)||rm.mesh,torsoQ:torsoB?quat(torsoB):wq(rm.mesh),
frame,sideVec:side==='R'?frame.right.clone():frame.right.scale(-1),
shell:null,perpS:null,off:0,wS:0,prevLocal:{},
tel:{res:0,roll:0,w:0,st:'—',tgt:'—',bend:0}};}
if(!arms.L&&!arms.R)return{fail:true,sk,scale};
const refB=pickBone(bones,'chest',null)||pickBone(bones,'pelvis',null);
const out={sk,scale,arms,frame,rm,meshQ0:wq(rm.mesh),
refTn:tnOf(rm,refB)||rm.mesh,refQ:refB?quat(refB):wq(rm.mesh)};
rebuildShells(out);
const a0=arms.R||arms.L;
say('руки '+Object.keys(arms).join('/')+' L0='+nf(a0.L0,3)+' L1='+nf(a0.L1,3));
return out;}
function rebuildShells(B){
for(const k in B.arms){const A=B.arms[k],L0=A.L0,L1=A.L1;
const bmin=P.elbowMin*D2R,bmax=P.elbowMax*D2R;
const R=L0+L1,r=Math.abs(L0-L1);
const dMax=Math.sqrt(Math.max(0,L0*L0+L1*L1+2*L0*L1*Math.cos(bmin)));
const dMin=Math.sqrt(Math.max(0,L0*L0+L1*L1+2*L0*L1*Math.cos(bmax)));
A.shell={R,r,dMax:Math.min(R*.9995,dMax),dMin:Math.max(r+1e-4,dMin)};}}
function ensure(){
const rm=(typeof responseMaster!=='undefined')?responseMaster:null;
if(!rm||!rm.skeleton||typeof masterMesh==='undefined'||!masterMesh){
if(S.built){disposeViz();S.built=null;renderList();}return null;}
const sc=Math.abs(rm.mesh.scaling.x||1);
if(S.built&&S.built.sk===rm.skeleton&&Math.abs(S.built.scale-sc)<1e-6)return S.built.fail?null:S.built;
disposeViz();
S.built=build();
S.meshQ0=null;S.meshQ0Sk=null;S.spSk=null;S.spList=null;S.spLogged=false;
renderList();
return (S.built&&!S.built.fail)?S.built:null;}

/* ───────────── фреймы ───────────── */
function deltaQ(A){return wq(A.torsoTn).multiply(A.torsoQ.conjugate()).normalize();}
function frameNow(A,qd){const up=rot(A.frame.up,qd);
return{up,down:up.scale(-1),fwd:rot(A.frame.fwd,qd),side:rot(A.sideVec,qd)};}
function restNow(A,qd){const dir={},q={};
for(const k in A.dir)if(A.dir[k])dir[k]=rot(A.dir[k],qd);
for(const k in A.q)q[k]=qd.multiply(A.q[k]).normalize();
return{dir,q};}
function pointFrame(B){
const qd=wq(B.refTn).multiply(B.refQ.conjugate()).normalize();
return{right:rot(B.frame.right,qd),up:rot(B.frame.up,qd),fwd:rot(B.frame.fwd,qd)};}
function rootFrame(){
const B=S.built;
if(!S.meshQ0||S.meshQ0Sk!==B.sk){S.meshQ0=B.meshQ0.clone();S.meshQ0Sk=B.sk;}
const q=wq(B.rm.mesh).multiply(S.meshQ0.conjugate()).normalize();
return{fwd:rot(B.frame.fwd,q),right:rot(B.frame.right,q),up:rot(B.frame.up,q)};}
function conePivot(){const p=S.built.rm.mesh.position.clone();p.y+=P.coneY;return p;}

/* ───────────── лимиты ───────────── */
function shoulderCone(A,dir,fr){
const rest=fr.down,th=ang(rest,dir);
if(th<1e-6)return dir.clone();
let perp=perpOf(dir,rest);
if(perp.lengthSquared()<1e-9)perp=fr.fwd.clone();
perp.normalize();
const phi=Math.atan2(V3.Dot(perp,fr.fwd),V3.Dot(perp,fr.side))*R2D,a=Math.abs(phi);
let lim;
if(phi>=0)lim=a<=90?lrp(P.shOut,P.shFwd,sm01(a/90)):lrp(P.shFwd,P.shIn,sm01((a-90)/90));
else lim=a<=90?lrp(P.shOut,P.shBack,sm01(a/90)):lrp(P.shBack,P.shIn,sm01((a-90)/90));
lim=Math.min(lim,P.shSwing)*D2R;
const thS=softLimit(th,lim,P.soft*D2R);
if(th<=thS)return nrm(dir);
const ax=V3.Cross(rest,dir);
return rot(rest,qAxis(ax.lengthSquared()>1e-10?ax.normalize():anyPerp(rest),thS));}
function coneAround(rest,want,maxRad){
const th=ang(rest,want),thS=softLimit(th,maxRad,Math.min(P.soft*D2R,maxRad*.35));
if(th<=thS||th<1e-6)return nrm(want,rest);
const ax=V3.Cross(rest,want);
return rot(rest,qAxis(ax.lengthSquared()>1e-10?ax.normalize():anyPerp(rest),thS));}
function poleVec(A,fr,axis){
const lat=clamp(V3.Dot(axis,fr.side),0,1),fw=clamp(V3.Dot(axis,fr.fwd),0,1);
let p=new V3(0,-1,0).add(fr.fwd.scale(-(.34+.46*lat))).add(fr.side.scale(.30*fw));
p=perpOf(p,axis);
if(p.lengthSquared()<1e-8)p=perpOf(fr.fwd.scale(-1),axis);
if(p.lengthSquared()<1e-8)p=anyPerp(axis);
return nrm(p);}

/* ───────────── солвер: знаковый β, ладонь без переворотов ───────────── */
function solveAt(A,S0,Tc,perp,fr,rest){
const L0=A.L0,L1=A.L1;
const ax=nrm(Tc.subtract(S0),fr.fwd);
const d=Math.max(1e-5,V3.Distance(S0,Tc));
const a=(L0*L0-L1*L1+d*d)/(2*d),h=Math.sqrt(Math.max(0,L0*L0-a*a));
const C=S0.add(ax.scale(a));
let pp=perpOf(perp,ax);
if(pp.lengthSquared()<1e-10)pp=anyPerp(ax);
pp.normalize();
let E=C.add(pp.scale(h));
let hDir=nrm(E.subtract(S0),rest.dir.up);
hDir=shoulderCone(A,hDir,fr);
E=S0.add(hDir.scale(L0));
const fWant=nrm(Tc.subtract(E),hDir);
let qUp=qFromTo(rest.dir.up,hDir).multiply(rest.q.up);
const nRef=neutralHinge(hDir,fr);
qUp=alignAxis(qUp,hDir,A.hingeLocal.up,nRef,Math.PI).q;
const nWant=V3.Cross(hDir,fWant);
let twRaw=false,roll=0;
if(nWant.lengthSquared()>1e-9){
const auth=clamp(Math.sin(ang(hDir,fWant))/.15,0,1);
const r=alignAxis(qUp,hDir,A.hingeLocal.up,nrm(nWant),P.twistMax*D2R*auth);
qUp=r.q;twRaw=r.clamped;roll=r.dev*R2D;}
let axisH=nrm(rot(A.hingeLocal.up,qUp),nRef);
if(V3.Dot(axisH,nRef)<0)axisH.scaleInPlace(-1);
const flexDir=nrm(V3.Cross(axisH,hDir),fr.fwd);
const fp=perpOf(fWant,axisH);
let fDir;
if(fp.lengthSquared()<1e-10)fDir=hDir.clone();
else{const fn=fp.normalize();
const beta=Math.atan2(V3.Dot(fn,flexDir),V3.Dot(fn,hDir));
const b=clamp(softLimit(beta,P.elbowMax*D2R,8*D2R),P.elbowMin*D2R,P.elbowMax*D2R);
fDir=hDir.scale(Math.cos(b)).add(flexDir.scale(Math.sin(b))).normalize();}
const W=E.add(fDir.scale(L1));
let palmT=nrm(V3.Cross(axisH,fDir),flexDir);
if(P.pronation)palmT=rot(palmT,qAxis(fDir,P.pronation*D2R));
let qLo=qFromTo(rest.dir.lo,fDir).multiply(rest.q.lo);
qLo=alignVec(qLo,fDir,A.palmLocal.lo,palmT,Math.PI).q;
const res=V3.Distance(W,Tc);
return{E,W,fDir,qUp,qLo,axisH,flexDir,palmT,twCl:twRaw&&res>.012,roll,res,
bend:ang(hDir,fDir)*R2D};}
function applyWorld(A,key,tn,qWorld,w,animLocal){
const pq=tn.parent?wq(tn.parent):QT.Identity();
const loc=pq.conjugate().multiply(qWorld).normalize();
let out=QT.Slerp(animLocal||QT.Identity(),loc,clamp(w,0,1));
out=slewQ(A.prevLocal[key],out,P.slew*D2R*S.dt);
out.normalize();
tn.rotationQuaternion=out;tn.computeWorldMatrix(true);
A.prevLocal[key]=out.clone();}
function setHandQuat(A,q){
const tn=A.tn.ha;if(!tn)return;
const pq=tn.parent?wq(tn.parent):QT.Identity();
let out=pq.conjugate().multiply(q).normalize();
out=slewQ(A.prevLocal.ha||null,out,P.slew*D2R*S.dt);
tn.rotationQuaternion=out;tn.computeWorldMatrix(true);
A.prevLocal.ha=out.clone();}
function clavicleAssist(A,T,w,rest,anim,fr){
if(!A.tn.clav||!rest.dir.clav||P.clavAssist<=0)return;
const C=wp(A.tn.clav),S0=wp(A.tn.up);
const cur=nrm(S0.subtract(C),rest.dir.clav);
const d=V3.Distance(T,C);
const needD=clamp((d-A.shell.dMax*.70)/(A.shell.dMax*.55),0,1);
const elev=ang(fr.down,nrm(T.subtract(S0),cur))*R2D;
const assist=P.clavAssist*Math.max(needD,clamp((elev-55)/65,0,1));
if(assist<.002)return;
const full=qFromTo(cur,nrm(T.subtract(C),cur));
let ax=new V3(full.x,full.y,full.z);
if(ax.lengthSquared()<1e-10)return;
ax.normalize();if(full.w<0)ax.scaleInPlace(-1);
const a=2*Math.acos(clamp(Math.abs(full.w),0,1));
let nd=rot(cur,qAxis(ax,Math.min(a*assist,P.clavStep*D2R)));
nd=coneAround(rest.dir.clav,nd,P.clavSwing*D2R);
applyWorld(A,'clav',A.tn.clav,qFromTo(rest.dir.clav,nd).multiply(rest.q.clav),w,anim.clav);}

/* ───────────── гейты ───────────── */
function chainGate(name,now){
if(typeof fsmState==='undefined'||fsmState!==FSM.CONTROL)return 0;
if(typeof controlLevel!=='number')return 0;
const cs=getChain(name);
if(typeof isRelaxed==='function'&&isRelaxed(cs,now))return 0;
const rs=(typeof refsOfChain==='function')?refsOfChain(name):[];
for(const r of rs)if(r._motionType==='DYN'&&typeof isActivated==='function'&&isActivated(r,now))return 0;
let w=clamp(cs.pdWeight,0,1)*clamp(controlLevel,0,1);
if(cs.lastHit&&typeof READBACK_HIT_WINDOW_MS==='number'){
const age=now-cs.lastHit.time;
if(age<READBACK_HIT_WINDOW_MS)w*=clamp(age/READBACK_HIT_WINDOW_MS,0,1);}
return w;}
function torsoGate(now){
let w=chainGate('TORSO',now);
if(typeof RMIK!=='undefined'&&RMIK.state){
const bs=RMIK.state.balanceState;
if(bs==='FALLING')w=0;else if(bs==='RECOVER')w*=.4;}
return w;}

/* ───────────── спина / грудь ───────────── */
function torsoItems(B){
if(S.spSk===B.sk&&S.spList)return S.spList;
const bad=/pelvis|hips|neck|head|clavicle|shoulder|leaf|twist|correct|ik|pole/;
const all=B.rm.skeleton.bones.filter(b=>{const n=normName(b.name);
return /spine|chest|thorax|abdomen|waist|back/.test(n)&&!bad.test(n);})
.sort((a,b)=>boneDepth(a)-boneDepth(b));
const hasRef=b=>(typeof refByMasterBone!=='undefined')&&refByMasterBone.has(b);
const driven=all.filter(hasRef);
const use=driven.length?driven:all;
const n=use.length;let sy=0,sp=0;
for(let i=0;i<n;i++){sy+=i+1;sp+=n-i;}
S.spList=use.map((b,i)=>({name:b.name,tn:tnOf(B.rm,b),phys:hasRef(b),
wy:(i+1)/Math.max(1,sy),wp:(n-i)/Math.max(1,sp)})).filter(x=>x.tn);
S.spSk=B.sk;
say('СПИНА костей '+S.spList.length+': '+S.spList.map(x=>x.name).join(' → '));
return S.spList;}
function torsoAim(){
const oL=S.handOverride.L,oR=S.handOverride.R;
const a=(oL&&oL.pos)?oL.pos:S.sm.L;
const b=(oR&&oR.pos)?oR.pos:S.sm.R;
if(a&&b)return V3.Lerp(a,b,.5);
return a||b||null;}
function applyTorso(dt,T){
const B=S.built;
if(!B||!T||P.spineK<=0){S.spApplied=[];return;}
const items=torsoItems(B);
if(!items.length){S.spApplied=[];return;}
const gate=torsoGate(performance.now())*P.spineK;
const F=rootFrame(),pv=conePivot();
const hs=V3.Dot(V3.Cross(F.right,F.up),F.fwd)>=0?1:-1;
S.spHand=hs;
const d=T.subtract(pv),hl=Math.hypot(d.x,d.z);
const phi=Math.atan2(V3.Dot(d,F.right),V3.Dot(d,F.fwd));
const th=Math.atan2(d.y,Math.max(1e-4,hl));
const yawT=clamp(phi*P.spYawK,-P.spYaw*D2R,P.spYaw*D2R)*gate;
const reach=clamp((hl-.45)/1.2,0,1)*clamp(Math.cos(phi),0,1)*5*D2R;
const pitT=clamp(-th*P.spPitchK+reach,-P.spPitchUp*D2R,P.spPitchDn*D2R)*gate;
const k=damp(dt,P.spTau),mx=P.spSlew*D2R*dt;
S.spYawS+=clamp((yawT-S.spYawS)*k,-mx,mx);
S.spPitS+=clamp((pitT-S.spPitS)*k,-mx,mx);
S.spTel.yaw=S.spYawS*R2D;S.spTel.pit=S.spPitS*R2D;S.spTel.gate=gate;S.spTel.n=items.length;
S.spApplied=[];
if(Math.abs(S.spYawS)<1e-4&&Math.abs(S.spPitS)<1e-4)return;
const lim=P.spPerBone*D2R;
let touched=false;
for(const it of items){
const yi=clamp(S.spYawS*it.wy,-lim,lim),pi=clamp(S.spPitS*it.wp,-lim,lim);
S.spApplied.push({n:it.name,y:yi*R2D,p:pi*R2D,phys:it.phys});
if(Math.abs(yi)<1e-5&&Math.abs(pi)<1e-5)continue;
const tn=it.tn;
if(!tn.rotationQuaternion)tn.rotationQuaternion=QT.Identity();
const dq=qAxis(F.right,hs*pi).multiply(qAxis(F.up,hs*yi));
const want=dq.multiply(wq(tn)).normalize();
const pq=tn.parent?wq(tn.parent):QT.Identity();
tn.rotationQuaternion=pq.conjugate().multiply(want).normalize();
tn.computeWorldMatrix(true);touched=true;}
if(touched)commitRM(B.rm);
if(!S.spLogged&&(Math.abs(S.spTel.yaw)>2||Math.abs(S.spTel.pit)>2)){
S.spLogged=true;say('СПИНА: yaw '+nf(S.spTel.yaw,1)+'° наклон '+nf(S.spTel.pit,1)+'° знак '+hs);}}

/* ───────────── точки ───────────── */
function anchorWorld(pt,F){
if(pt.kind==='world')return pt.spawn.clone();
const b=pt.bone;if(!b)return pt.spawn.clone();
const o=mpos(MMAP||masterMapper(),b);
return o.add(F.right.scale(pt.off.x)).add(F.up.scale(pt.off.y)).add(F.fwd.scale(pt.off.z));}
function coneClamp(T,pv,F){
const d=T.subtract(pv),h=new V3(d.x,0,d.z),hl=h.length();
if(hl<.12)return{p:T.clone(),deg:0,out:0};
const phi=Math.atan2(V3.Dot(h,F.right),V3.Dot(h,F.fwd))*R2D,a=Math.abs(phi);
const half=P.coneDeg*.5,soft=Math.min(P.coneSoft,half*.5);
let lim=a;
if(a>half-soft)lim=(half-soft)+soft*(1-Math.exp(-(a-(half-soft))/Math.max(1e-3,soft)));
lim=Math.min(lim,half);
if(a<=lim+1e-6)return{p:T.clone(),deg:phi,out:Math.max(0,a-half)};
const a2=(phi<0?-1:1)*lim*D2R;
const dir=F.fwd.scale(Math.cos(a2)).add(F.right.scale(Math.sin(a2)));
return{p:pv.add(dir.scale(hl)).add(new V3(0,d.y,0)),deg:phi,out:a-half};}
function updateTargets(dt){
const B=S.built;if(!B)return;
MMAP=masterMapper();
const F=pointFrame(B),RF=rootFrame(),pv=conePivot();
S.coneF=RF;S.conePv=pv;
for(const pt of S.pts){
pt.world=anchorWorld(pt,F);
if(P.coneOn){const c=coneClamp(pt.world,pv,RF);pt.tgt=c.p;pt.phi=c.deg;pt.out=c.out;}
else{pt.tgt=pt.world.clone();pt.out=0;pt.phi=0;}}
resolveRaw();
if(S.onS<.004){const k=Math.exp(-dt/.25);S.spYawS*=k;S.spPitS*=k;}}
function resolveRaw(){
S.raw.L=null;S.raw.R=null;S.second=null;
const pt=S.pts[S.active];if(!pt)return;
const t=pt.tgt;
switch(P.route){
case 'R':S.raw.R=t.clone();break;
case 'L':S.raw.L=t.clone();break;
case 'pair':{const nx=S.pts[(S.active+1)%S.pts.length]||pt;
S.raw.R=t.clone();S.raw.L=nx.tgt.clone();S.second=nx.id;break;}
default:S.raw.R=t.clone();S.raw.L=t.clone();}}
function smoothSide(side,dt){
const raw=S.raw[side];
if(!raw){S.sm[side]=null;return null;}
if(!S.sm[side]){S.sm[side]=raw.clone();return S.sm[side];}
let next=S.sm[side].add(raw.subtract(S.sm[side]).scale(damp(dt,P.tau)));
const dv=next.subtract(S.sm[side]),l=dv.length(),ms=P.maxSpeed*dt;
if(l>ms&&l>1e-9)next=S.sm[side].add(dv.scale(ms/l));
S.sm[side]=next;return next;}
function evaluate(A,T){
const qd=deltaQ(A),fr=frameNow(A,qd),rest=restNow(A,qd);
const S0=wp(A.tn.up),to=T.subtract(S0),dRaw=to.length(),sh=A.shell;
const dc=clamp(softLimit(dRaw,sh.dMax,.06),sh.dMin,sh.dMax);
const ax=nrm(to,rest.dir.up),Tc=S0.add(ax.scale(dc));
const sol=solveAt(A,S0,Tc,poleVec(A,fr,ax),fr,rest);
return{d:dRaw,res:sol.res,st:sol.twCl?'TWIST':sol.res>.05?'LIMIT':(dRaw>sh.dMax?'REACH':'OK')};}
function armFor(T){
const B=S.built;if(!B)return null;
const L=B.arms.L,R=B.arms.R;
if(!L)return R||null;if(!R)return L;
return V3.Distance(wp(L.tn.up),T)<=V3.Distance(wp(R.tn.up),T)?L:R;}
function activeTarget(){const pt=S.pts[S.active];return pt?pt.tgt.clone():null;}

/* ───────────── установка точек мышью ───────────── */
function cvEl(){return (typeof canvas!=='undefined'&&canvas)?canvas:document.getElementById('c');}
function pickPlacement(){
if(typeof scene==='undefined'||!scene||!camera)return null;
const ray=scene.createPickingRay(scene.pointerX,scene.pointerY,MX.Identity(),camera);
const hc=scene.pickWithRay(ray,m=>m.isChar&&/^(col_|hull_)/.test(m.name)&&m.isEnabled());
if(hc&&hc.hit&&hc.pickedPoint){
const ref=(typeof refs!=='undefined')?refs.find(r=>r.mesh===hc.pickedMesh):null;
if(ref&&ref.masterBone)return{p:hc.pickedPoint.clone(),body:ref.masterBone,tag:ref.name};}
const hw=scene.pickWithRay(ray,m=>m.isPickable&&!m.isChar&&m.isEnabled());
if(hw&&hw.hit&&hw.pickedPoint)
return{p:hw.pickedPoint.subtract(ray.direction.scale(.02)),body:null,tag:hw.pickedMesh.name};
const B=S.built,anc=B?B.rm.mesh.position.add(UP.scale(1.2)):new V3(0,1.2,0);
const n=camera.getForwardRay().direction.clone().normalize();
const den=V3.Dot(ray.direction,n);
if(Math.abs(den)>1e-6){const t=V3.Dot(anc.subtract(ray.origin),n)/den;
if(t>.2)return{p:ray.origin.add(ray.direction.scale(t)),body:null,tag:'плоскость'};}
return null;}
function setAnchor(pt,hit,F){
if(hit.body){
const o=mpos(MMAP||masterMapper(),hit.body),d=hit.p.subtract(o);
pt.kind='body';pt.bone=hit.body;
pt.off=new V3(V3.Dot(d,F.right),V3.Dot(d,F.up),V3.Dot(d,F.fwd));pt.tag=hit.tag;
}else{pt.kind='world';pt.bone=null;pt.off=new V3(0,0,0);pt.tag=hit.tag;}
pt.spawn=hit.p.clone();pt.world=hit.p.clone();pt.tgt=hit.p.clone();}
function addPoint(){
const B=S.built;if(!B){say('нет модели',1);return;}
const hit=pickPlacement();if(!hit)return;
const pt={id:'T'+(++S.n),kind:'world',bone:null,off:new V3(),tag:'',
spawn:new V3(),world:new V3(),tgt:new V3(),phi:0,out:0,d:0,res:0,st:'—',
mesh:null,ring:null,halo:null,ghost:null,cut:null,row:null,dot:null,dd:null};
setAnchor(pt,hit,pointFrame(B));
S.pts.push(pt);
if(S.pts.length>12)dropPoint(S.pts[0]);
mkMarker(pt);
S.active=S.pts.length-1;S.sm.L=null;S.sm.R=null;
renderList();
say(pt.id+' ['+pt.kind+'] '+nf(pt.world.x,2)+','+nf(pt.world.y,2)+','+nf(pt.world.z,2));}
function dropPoint(pt){
const i=S.pts.indexOf(pt);if(i<0)return;
for(const k of['mesh','ring','halo','ghost','cut']){try{if(pt[k])pt[k].dispose();}catch(_){}}
S.pts.splice(i,1);
if(S.active>=S.pts.length)S.active=S.pts.length-1;
renderList();}
function clearPoints(){
while(S.pts.length)dropPoint(S.pts[0]);
S.active=-1;S.sm.L=null;S.sm.R=null;renderList();say('точки очищены');}
function setPlaceMode(v){
P.placeMode=!!v;
const c=$('swPlace');if(c)c.checked=P.placeMode;
const bn=$('swBanner');if(bn)bn.style.display=P.placeMode?'block':'none';
const el=cvEl();
try{if(P.placeMode)camera.detachControl();else camera.attachControl(el,true);}catch(_){}
if(el)el.style.cursor=P.placeMode?'crosshair':'';
say('установка '+(P.placeMode?'ВКЛ':'ВЫКЛ'));}
window.addEventListener('pointerdown',e=>{
if(e.target!==cvEl()||e.button!==0)return;
if(!(P.placeMode||e.altKey)||!S.built)return;
e.stopPropagation();e.preventDefault();
S.placing=true;
try{camera.detachControl();}catch(_){}
addPoint();},true);
window.addEventListener('pointermove',e=>{
if(!S.placing||!S.built)return;
e.stopPropagation();
const pt=S.pts[S.active];if(!pt)return;
const hit=pickPlacement();if(!hit)return;
setAnchor(pt,hit,pointFrame(S.built));},true);
window.addEventListener('pointerup',e=>{
if(!S.placing)return;
S.placing=false;e.stopPropagation();
if(!P.placeMode){try{camera.attachControl(cvEl(),true);}catch(_){}}},true);

/* ───────────── визуализация ───────────── */
const COL={world:new BABYLON.Color3(1,.69,.13),body:new BABYLON.Color3(.24,.88,.54),
ok:new BABYLON.Color3(.24,.88,.54),reach:new BABYLON.Color3(1,.69,.13),
limit:new BABYLON.Color3(1,.33,.44),active:new BABYLON.Color3(1,.24,.60)};
function mat(name,col,alpha,wire){
const m=new BABYLON.StandardMaterial(name,scene);
m.diffuseColor=col;m.emissiveColor=col;m.disableLighting=true;
if(alpha!==undefined)m.alpha=alpha;
if(wire)m.wireframe=true;return m;}
function disposeViz(){
for(const p of S.pts)for(const k of['mesh','ring','halo','ghost','cut']){try{if(p[k])p[k].dispose();}catch(_){}}
S.pts=[];S.active=-1;
if(viz){for(const k in viz){try{if(viz[k])viz[k].dispose();}catch(_){}}viz=null;}
for(const k of['gh','cv']){try{if(S[k])S[k].dispose();}catch(_){}S[k]=null;}
S.ghFid=-1;S.ghHit=null;}
function mkMarker(pt){
if(typeof scene==='undefined'||!scene)return;
const base=pt.kind==='world'?COL.world:COL.body;
pt.mesh=BABYLON.MeshBuilder.CreateSphere('swp_'+pt.id,{diameter:.075,segments:12},scene);
pt.mesh.material=mat('swpm_'+pt.id,base.clone());
pt.mesh.isPickable=false;pt.mesh.isChar=true;
pt.ring=BABYLON.MeshBuilder.CreateTorus('swr_'+pt.id,{diameter:.19,thickness:.012,tessellation:24},scene);
pt.ring.material=mat('swrm_'+pt.id,base.clone(),.85);
if(pt.kind==='body')pt.ring.rotation.x=Math.PI/2;
pt.ring.isPickable=false;pt.ring.isChar=true;
pt.halo=BABYLON.MeshBuilder.CreateSphere('swh_'+pt.id,{diameter:.26,segments:10},scene);
pt.halo.material=mat('swhm_'+pt.id,COL.active.clone(),.30,true);
pt.halo.isPickable=false;pt.halo.isChar=true;pt.halo.setEnabled(false);}
function ensureViz(){
if(viz||typeof scene==='undefined'||!scene)return;
viz={};
for(const s of['L','R']){
const ln=BABYLON.MeshBuilder.CreateLines('sw_link'+s,
{points:[V3.Zero(),V3.Zero(),V3.Zero(),V3.Zero()],updatable:true},scene);
ln.color=new BABYLON.Color3(1,.24,.60);ln.isPickable=false;ln.isChar=true;viz['link'+s]=ln;}}
function coneViz(){
if(!P.coneViz||!P.coneOn||!S.coneF){if(S.cv)S.cv.setEnabled(false);return;}
const F=S.coneF,pv=S.conePv,R=2.2,half=P.coneDeg*.5*D2R,y=.02;
const pts=[new V3(pv.x,y,pv.z)];
for(let i=0;i<=24;i++){const a=-half+2*half*i/24;
const d=F.fwd.scale(Math.cos(a)).add(F.right.scale(Math.sin(a)));
pts.push(new V3(pv.x+d.x*R,y,pv.z+d.z*R));}
pts.push(new V3(pv.x,y,pv.z));
if(!S.cv){S.cv=BABYLON.MeshBuilder.CreateLines('sw_cone',{points:pts,updatable:true},scene);
S.cv.isPickable=false;S.cv.isChar=true;S.cv.color=new BABYLON.Color3(.18,.83,.93);S.cv.alpha=.55;}
else BABYLON.MeshBuilder.CreateLines('sw_cone',{points:pts,instance:S.cv});
S.cv.setEnabled(true);}
function placeGhost(){
if(!P.placeMode||!S.built){if(S.gh)S.gh.setEnabled(false);return;}
const fid=(scene.getRenderId?scene.getRenderId():(performance.now()|0));
if(fid!==S.ghFid){S.ghFid=fid;S.ghHit=pickPlacement();}
const hit=S.ghHit;
if(!hit){if(S.gh)S.gh.setEnabled(false);return;}
if(!S.gh){S.gh=BABYLON.MeshBuilder.CreateSphere('sw_ghost',{diameter:.13,segments:10},scene);
S.gh.material=mat('sw_ghostm',COL.active.clone(),.55,true);S.gh.isPickable=false;S.gh.isChar=true;}
S.gh.setEnabled(true);S.gh.position.copyFrom(hit.p);}
function updateMarkers(){
const B=S.built;if(!B)return;
ensureViz();
const act=S.pts[S.active],pulse=.5+.5*Math.sin(performance.now()*.005);
for(const pt of S.pts){
if(!pt.mesh)continue;
const isAct=pt===act,sc=isAct?1.35+.18*pulse:1;
pt.mesh.position.copyFrom(pt.world);pt.mesh.scaling.setAll(sc);
pt.ring.position.copyFrom(pt.world);pt.ring.scaling.setAll(sc*(isAct?1.15:1));
if(pt.kind==='world')pt.ring.rotation.y+=.012;else pt.ring.rotation.z+=.012;
pt.halo.setEnabled(isAct);
pt.halo.position.copyFrom(pt.world);pt.halo.scaling.setAll(sc*(1+.12*pulse));
const st=pt.st;
const c=st==='LIMIT'||st==='TWIST'?COL.limit:st==='REACH'?COL.reach:isAct?COL.active:COL.ok;
pt.mesh.material.emissiveColor.copyFrom(c);pt.mesh.material.diffuseColor.copyFrom(c);
const cut=pt.out>.5;
if(cut&&!pt.ghost){
pt.ghost=BABYLON.MeshBuilder.CreateSphere('swg_'+pt.id,{diameter:.06,segments:8},scene);
pt.ghost.material=mat('swgm_'+pt.id,COL.active.clone(),.8);
pt.ghost.isPickable=false;pt.ghost.isChar=true;
pt.cut=BABYLON.MeshBuilder.CreateLines('swc_'+pt.id,{points:[V3.Zero(),V3.Zero()],updatable:true},scene);
pt.cut.color=new BABYLON.Color3(1,.24,.6);pt.cut.alpha=.6;pt.cut.isPickable=false;pt.cut.isChar=true;}
if(pt.ghost){pt.ghost.setEnabled(cut);pt.cut.setEnabled(cut);
if(cut){pt.ghost.position.copyFrom(pt.tgt);
BABYLON.MeshBuilder.CreateLines('swc_'+pt.id,{points:[pt.world,pt.tgt],instance:pt.cut});
pt.mesh.scaling.scaleInPlace(.72);}}}
for(const s of['L','R']){
const A=B.arms[s],ln=viz['link'+s];if(!A||!ln)continue;
const t=A.tel;
const tgt=S.handOverride[s]?S.handOverride[s].pos:S.sm[s];
const ok=P.links&&!!t.W&&!!tgt&&A.wS>.02;
ln.setEnabled(ok);
if(ok){BABYLON.MeshBuilder.CreateLines('sw_link'+s,{points:[t.S,t.E,t.W,tgt],instance:ln});
ln.color=t.st==='LIMIT'||t.st==='TWIST'?COL.limit:t.st==='REACH'?COL.reach:COL.active;}}
coneViz();placeGhost();}

/* ───────────── рука ───────────── */
function armSolve(A,T,dt,now,w){
if(!T||w<.004){A.perpS=null;A.off=0;A.prevLocal={};A.tel.st='off';return false;}
const qd=deltaQ(A),fr=frameNow(A,qd),rest=restNow(A,qd);
const Ta=P.spread>0?T.add(fr.side.scale(P.spread)):T;
const anim={};
for(const k in A.tn)if(A.tn[k])
anim[k]=A.tn[k].rotationQuaternion?A.tn[k].rotationQuaternion.clone():QT.Identity();
clavicleAssist(A,Ta,w,rest,anim,fr);
const S0=wp(A.tn.up),Ecur=wp(A.tn.lo);
const to=Ta.subtract(S0),dRaw=to.length(),sh=A.shell;
const dc=clamp(softLimit(dRaw,sh.dMax,.06),sh.dMin,sh.dMax);
const ax=nrm(to,rest.dir.up),Tc=S0.add(ax.scale(dc));
const C=S0.add(ax.scale((A.L0*A.L0-A.L1*A.L1+dc*dc)/(2*Math.max(1e-5,dc))));
let ref=perpOf(Ecur.subtract(C),ax);
const pv=poleVec(A,fr,ax);let pp=perpOf(pv,ax);
if(ref.lengthSquared()<1e-10)ref=(pp.lengthSquared()>1e-10?pp:anyPerp(ax));
ref.normalize();
if(pp.lengthSquared()>1e-10){pp.normalize();ref=nrm(ref.scale(1-P.pole).add(pp.scale(P.pole)),ref);}
const kp=damp(dt,P.tauPole);
A.perpS=A.perpS?nrm(A.perpS.scale(1-kp).add(ref.scale(kp)),ref):ref.clone();
let base=perpOf(A.perpS,ax);
if(base.lengthSquared()<1e-10)base=ref.clone();
base.normalize();
let best=solveAt(A,S0,Tc,base,fr,rest);
if(P.refine&&best.twCl){
let bo=0;
for(const o of[-55,-38,-24,-12,12,24,38,55]){
const c=solveAt(A,S0,Tc,rot(base,qAxis(ax,o*D2R)),fr,rest);
if(c.res<best.res-.006){best=c;bo=o;}}
A.off+=(bo-A.off)*damp(dt,.14);
}else A.off+=(0-A.off)*damp(dt,.20);
A.off=clamp(A.off,-55,55);
const sol=Math.abs(A.off)>.25?solveAt(A,S0,Tc,rot(base,qAxis(ax,A.off*D2R)),fr,rest):best;
applyWorld(A,'up',A.tn.up,sol.qUp,w,anim.up);
applyWorld(A,'lo',A.tn.lo,sol.qLo,w,anim.lo);
if(A.tn.ha&&rest.dir.ha){
const far=V3.Distance(Ta,sol.W)>.045;
let aim=far?nrm(Ta.subtract(sol.W),sol.fDir):sol.fDir.clone();
aim=coneAround(sol.fDir,aim,P.wristSwing*D2R);
let palmH=nrm(V3.Cross(sol.axisH,aim),sol.palmT);
if(P.pronation)palmH=rot(palmH,qAxis(aim,P.pronation*D2R));
let qHa=qFromTo(rest.dir.ha,aim).multiply(rest.q.ha);
qHa=alignVec(qHa,aim,A.palmLocal.ha,palmH,Math.PI).q;
applyWorld(A,'ha',A.tn.ha,qHa,w,anim.ha);}
const t=A.tel;
t.res=sol.res;t.roll=sol.roll;t.bend=sol.bend;
t.st=sol.twCl?'TWIST':sol.res>.05?'LIMIT':(dRaw>sh.dMax?'REACH':'OK');
t.S=S0;t.E=sol.E;t.W=sol.W;
return true;}
function updateArm(A,T,dt,now,selMul){
const ov=S.handOverride[A.side];
const gate=chainGate(A.chain,now)*P.weight*S.onS;
const w0=ov?gate*(ov.weight==null?1:ov.weight):gate*selMul;
A.wS+=(w0-A.wS)*damp(dt,P.tauW);A.tel.w=A.wS;
const sp=P.spread;
if(ov)P.spread=0;
const ok=armSolve(A,ov?ov.pos:T,dt,now,A.wS);
P.spread=sp;
if(ov){
if(ok&&ov.quat)setHandQuat(A,ov.quat);
A.tel.tgt=ov.tag||'EXT';}
return ok;}

/* ───────────── проход ───────────── */
function commitRM(rm){
try{rm.skeleton._markAsDirty();}catch(_){}
try{rm.skeleton.prepare(true);}catch(_){}
try{rm.skeleton.computeAbsoluteMatrices(true);}catch(_){}
try{rm.mesh.computeWorldMatrix(true);}catch(_){}}
function update(dt){
S.dt=dt;
const B=ensure();if(!B)return;
for(const fn of S.hooks.pre){try{fn(dt,B);}catch(e){say('pre: '+(e&&e.message),1);}}
const now=performance.now();
updateTargets(dt);
const hasOv=!!(S.handOverride.L||S.handOverride.R);
const want=(P.enable&&(S.pts.length||hasOv))?1:0;
S.onS+=(want-S.onS)*damp(dt,.10);
if(S.onS<.004)S.onS=0;
rebuildShells(B);
const calib=(typeof RMIK!=='undefined'&&RMIK.state&&(RMIK.state.pending||RMIK.state.batch));
if(S.onS>=.004&&!calib){
const TL=smoothSide('L',dt),TR=smoothSide('R',dt);
try{applyTorso(dt,torsoAim());}catch(e){say('torso: '+(e&&e.message),1);}
let sel={L:1,R:1};
if(P.route==='R')sel={L:0,R:1};
else if(P.route==='L')sel={L:1,R:0};
else if(P.route==='near'&&TL&&TR&&B.arms.L&&B.arms.R){
const c=V3.Lerp(TL,TR,.5);
sel=V3.Distance(wp(B.arms.L.tn.up),c)<=V3.Distance(wp(B.arms.R.tn.up),c)?{L:1,R:.15}:{L:.15,R:1};}
let changed=false;
for(const k of['L','R']){
const A=B.arms[k];if(!A)continue;
const T=k==='L'?TL:TR;
if(T&&!S.handOverride[k])A.tel.tgt=(k==='L'&&S.second)?S.second:(S.pts[S.active]||{id:'—'}).id;
try{if(updateArm(A,T,dt,now,sel[k]||0))changed=true;}
catch(e){say('arm'+k+': '+(e&&e.message),1);}}
if(changed)commitRM(B.rm);
}else{
for(const k in B.arms){const A=B.arms[k];A.wS=0;A.prevLocal={};A.tel.st='off';}
S.spApplied=[];
smoothSide('L',dt);smoothSide('R',dt);}
updateMarkers();
for(const fn of S.hooks.post){try{fn(dt,B);}catch(e){say('post: '+(e&&e.message),1);}}}
function hook(){
if(typeof RMIK!=='undefined'&&RMIK.apply&&!RMIK.__swordHooked){
const _f=RMIK.apply;
RMIK.apply=function(dt){_f.call(this,dt);try{update(dt);}catch(e){say('update: '+(e&&e.message),1);}};
RMIK.__swordHooked=true;
say('ARM IK в конвейере · хуки pre/post готовы');
return true;}
return false;}
if(!hook()){const iv=setInterval(()=>{if(hook())clearInterval(iv);},200);
setTimeout(()=>clearInterval(iv),20000);}

/* ───────────── хоткеи ───────────── */
window.addEventListener('keydown',e=>{
if(e.target&&/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;
const k=e.key.toLowerCase();
if(k==='g'){P.enable=!P.enable;const c=$('swOn');if(c)c.checked=P.enable;say('ARM IK '+(P.enable?'ON':'OFF'));}
else if(k==='c'){setPlaceMode(!P.placeMode);e.preventDefault();}
else if(k==='x'){clearPoints();}
else if(e.key==='Escape'){if(P.placeMode)setPlaceMode(false);}
else if(k==='['||k===']'){
if(!S.pts.length)return;
S.active=(S.active+(k===']'?1:-1)+S.pts.length)%S.pts.length;
S.sm.L=null;S.sm.R=null;renderList();say('активна '+S.pts[S.active].id);e.preventDefault();}
else if(e.key==='Delete'||e.key==='Backspace'){
const pt=S.pts[S.active];if(pt){say('удалена '+pt.id);dropPoint(pt);}e.preventDefault();}});
window.addEventListener('blur',()=>{S.placing=false;});

/* ───────────── панель ───────────── */
const st=document.createElement('style');
st.textContent=`
#sw{position:absolute;right:12px;top:12px;z-index:33;width:254px;
background:linear-gradient(168deg,#101725,#080c14 62%,#0b0f18);
border:1px solid #22304a;border-radius:13px;padding:10px 11px;
font:10px/1.5 ui-monospace,Menlo,Consolas,monospace;color:#c9d4e3;
box-shadow:0 18px 46px rgba(0,0,0,.7);max-height:calc(100vh - 84px);display:flex;flex-direction:column}
#sw h4{margin:0 0 8px;font-size:9px;letter-spacing:1.3px;text-transform:uppercase;color:#2fd3ee;display:flex;gap:6px;align-items:center}
#sw h4 .d{width:7px;height:7px;border-radius:50%;background:#5b6b85}
#sw h4 .d.on{background:#3ee08b;box-shadow:0 0 8px #3ee08b}
#swB{overflow-y:auto;padding-right:4px;scrollbar-width:thin;scrollbar-color:#0d7d95 #0a1017}
#swB::-webkit-scrollbar{width:8px}
#swB::-webkit-scrollbar-track{background:#0a1017;border-radius:5px}
#swB::-webkit-scrollbar-thumb{background:linear-gradient(180deg,#2fd3ee,#0d7d95);border-radius:5px;border:1.5px solid #0a1017}
#sw .sep{margin:9px 0 5px;border-top:1px solid #22304a;padding-top:6px;font-size:8.5px;letter-spacing:1.1px;
text-transform:uppercase;color:#76839a;display:flex;justify-content:space-between}
#sw .sep b{color:#ffb020;font-weight:500}
#sw .r{display:flex;justify-content:space-between;gap:8px}
#sw .r span{color:#76839a}
#sw .cy{color:#2fd3ee}#sw .gr{color:#3ee08b}#sw .am{color:#ffb020}#sw .rd{color:#ff5470}
#sw .sl{display:flex;align-items:center;gap:6px;margin-top:5px}
#sw .sl i{font-style:normal;width:68px;color:#76839a;font-size:9.5px}
#sw .sl input[type=range]{flex:1;accent-color:#2fd3ee;height:3px}
#sw .sl b{width:34px;text-align:right;color:#2fd3ee;font-size:9.5px}
#sw label{display:flex;align-items:center;gap:5px;margin-top:5px;cursor:pointer;background:#141d2e;
border:1px solid #22304a;border-radius:6px;padding:3px 7px}
#sw label:hover{border-color:#2fd3ee;color:#2fd3ee}
#sw label input{accent-color:#2fd3ee;width:11px;height:11px;margin:0}
#sw select{width:100%;margin-top:5px;background:#141d2e;color:#c9d4e3;border:1px solid #22304a;
border-radius:6px;padding:4px 6px;font:9.5px ui-monospace}
#sw .btns{display:flex;gap:4px;margin-top:6px}
#sw button{flex:1;background:#141d2e;color:#c9d4e3;border:1px solid #22304a;border-radius:6px;
padding:5px 6px;cursor:pointer;font:9.5px ui-monospace}
#sw button:hover{border-color:#2fd3ee;color:#2fd3ee}
#sw .pts{display:flex;flex-direction:column;gap:3px;margin-top:6px}
#sw .pt{display:flex;align-items:center;gap:6px;background:#111a29;border:1px solid #1e2a40;border-radius:6px;padding:4px 6px;cursor:pointer}
#sw .pt:hover{border-color:#2fd3ee}
#sw .pt.act{border-color:#ff3d9a;background:linear-gradient(90deg,#2a1030,#141d2e)}
#sw .pt i{width:7px;height:7px;border-radius:50%;flex:none;background:#3ee08b}
#sw .pt i.reach{background:#ffb020}#sw .pt i.limit,#sw .pt i.twist{background:#ff5470}
#sw .pt .nm{flex:1;font-size:9.5px;font-weight:500}
#sw .pt .kd{font-size:8px;padding:1px 4px;border-radius:4px}
#sw .pt .kd.world{background:rgba(255,176,32,.16);color:#ffb020}
#sw .pt .kd.body{background:rgba(62,224,139,.16);color:#3ee08b}
#sw .pt .dd{width:44px;text-align:right;font-size:9px;color:#76839a}
#sw .pt .del{flex:none;width:16px;padding:0;border:0;background:none;color:#76839a;font-size:12px}
#sw .pt .del:hover{color:#ff5470}
#sw .empty{color:#76839a;font-size:9px;margin-top:6px;text-align:center;padding:8px;border:1px dashed #22304a;border-radius:6px}
#sw details{margin-top:8px;border-top:1px solid #22304a;padding-top:6px}
#sw summary{cursor:pointer;font-size:8.5px;letter-spacing:1.1px;text-transform:uppercase;color:#76839a;list-style:none}
#sw summary::-webkit-details-marker{display:none}
#sw summary:hover{color:#2fd3ee}
#swLog{margin-top:7px;font-size:8.5px;color:#8b93a7;background:#0a1017;border:1px solid #1e2a40;
border-radius:6px;padding:5px 6px;max-height:42px;overflow:hidden;word-break:break-word}
#sw .hint{color:#76839a;font-size:9px;margin-top:6px;line-height:1.6}
#sw .hint b{color:#2fd3ee}
#swBanner{display:none;position:absolute;left:50%;top:14px;transform:translateX(-50%);z-index:34;
background:rgba(42,16,48,.92);border:1px solid #ff3d9a;border-radius:8px;padding:6px 14px;
font:10px/1.4 ui-monospace,Menlo,Consolas,monospace;color:#ffb3d9;letter-spacing:1px;pointer-events:none}
body.swmin #swB{display:none}`;
document.head.appendChild(st);
const box=document.createElement('div');
box.id='sw';
box.innerHTML=`<h4><span class="d" id="swLed"></span>ARM IK · точки
<span style="flex:1"></span><span id="swMin" style="cursor:pointer;color:#76839a">▾</span></h4>
<div id="swB">
<label><input type="checkbox" id="swOn" checked/>Руки тянутся <span style="color:#76839a">(G)</span></label>
<label><input type="checkbox" id="swPlace"/>Режим установки <span style="color:#76839a">(C)</span></label>
<div class="btns"><button id="swClr">очистить (X)</button><button id="swDel">удалить (Del)</button></div>
<div class="pts" id="swPts"></div>
<select id="swRoute">
<option value="both">обе руки → активная точка</option>
<option value="near">ближняя рука (вторая 15%)</option>
<option value="pair">R → активная · L → следующая</option>
<option value="R">только правая</option>
<option value="L">только левая</option></select>
<div class="sep">Конус <b id="swConeN">—</b></div>
<label><input type="checkbox" id="swConeOn" checked/>цели только спереди</label>
<div class="sl"><i>конус °</i><input type="range" id="swConeD" min="30" max="180" step="5" value="110"/><b id="swConeDv">110</b></div>
<label><input type="checkbox" id="swConeV" checked/>сектор на полу</label>
<label><input type="checkbox" id="swLk" checked/>линия рука → цель</label>
<div class="sep">Спина / грудь <b id="swSpN">—</b></div>
<div class="sl"><i>сила</i><input type="range" id="swSpK" min="0" max="1" step="0.05" value="1"/><b id="swSpKv">1.00</b></div>
<div class="sl"><i>поворот °</i><input type="range" id="swSpY" min="0" max="40" step="1" value="24"/><b id="swSpYv">24</b></div>
<div class="sl"><i>наклон °</i><input type="range" id="swSpD" min="0" max="30" step="1" value="20"/><b id="swSpDv">20</b></div>
<div class="r"><span>факт</span><b id="swSpTel" class="cy">—</b></div>
<details><summary>Лимиты рук</summary>
<div class="sl"><i>weight</i><input type="range" id="swW" min="0" max="1" step="0.02" value="1"/><b id="swWv">1.00</b></div>
<div class="sl"><i>smooth τ</i><input type="range" id="swT" min="0.02" max="0.3" step="0.01" value="0.09"/><b id="swTv">0.09</b></div>
<div class="sl"><i>вбок</i><input type="range" id="swAb" min="60" max="175" step="5" value="130"/><b id="swAbv">130</b></div>
<div class="sl"><i>вперёд</i><input type="range" id="swFw" min="60" max="175" step="5" value="145"/><b id="swFwv">145</b></div>
<div class="sl"><i>назад</i><input type="range" id="swBk" min="5" max="90" step="5" value="30"/><b id="swBkv">30</b></div>
<div class="sl"><i>через грудь</i><input type="range" id="swIn" min="5" max="90" step="5" value="22"/><b id="swInv">22</b></div>
<div class="sl"><i>локоть max</i><input type="range" id="swE1" min="60" max="150" step="2" value="130"/><b id="swE1v">130</b></div>
<div class="sl"><i>twist</i><input type="range" id="swTw" min="15" max="90" step="5" value="55"/><b id="swTwv">55</b></div>
<div class="sl"><i>кисть</i><input type="range" id="swWr" min="0" max="90" step="5" value="40"/><b id="swWrv">40</b></div>
<div class="sl"><i>ключица</i><input type="range" id="swCl" min="0" max="0.6" step="0.02" value="0.25"/><b id="swClv">0.25</b></div>
<div class="sl"><i>пронация</i><input type="range" id="swPr" min="-90" max="90" step="5" value="0"/><b id="swPrv">0</b></div>
</details>
<div class="sep">Телеметрия</div>
<div class="r"><span>L</span><b id="swTL">—</b></div>
<div class="r"><span>R</span><b id="swTR">—</b></div>
<div id="swLog">C → ЛКМ ставит точку · оружие в блоке ниже</div>
<div class="hint"><b>C</b> установка · <b>Alt+ЛКМ</b> без режима · <b>[ ]</b> точки · <b>X</b> очистить</div>
</div>`;
document.body.appendChild(box);
const banner=document.createElement('div');
banner.id='swBanner';
banner.textContent='РЕЖИМ УСТАНОВКИ · ЛКМ ставит точку · Esc / C — выход';
document.body.appendChild(banner);

function bind(id,ev,fn){const e=$(id);if(e)e.addEventListener(ev,fn);}
function chk(id,key){const e=$(id);if(!e)return;e.checked=!!P[key];
e.addEventListener('change',()=>{P[key]=e.checked;});}
function sld(id,key,fmt){const e=$(id),v=$(id+'v');if(!e)return;
const ap=()=>{P[key]=parseFloat(e.value);if(v)v.textContent=fmt(P[key]);};
e.value=P[key];e.addEventListener('input',ap);ap();}
chk('swOn','enable');chk('swConeOn','coneOn');chk('swConeV','coneViz');chk('swLk','links');
sld('swConeD','coneDeg',v=>v.toFixed(0));
sld('swSpK','spineK',v=>v.toFixed(2));
sld('swSpY','spYaw',v=>v.toFixed(0));
sld('swSpD','spPitchDn',v=>v.toFixed(0));
sld('swW','weight',v=>v.toFixed(2));
sld('swT','tau',v=>v.toFixed(2));
sld('swAb','shOut',v=>v.toFixed(0));
sld('swFw','shFwd',v=>v.toFixed(0));
sld('swBk','shBack',v=>v.toFixed(0));
sld('swIn','shIn',v=>v.toFixed(0));
sld('swE1','elbowMax',v=>v.toFixed(0));
sld('swTw','twistMax',v=>v.toFixed(0));
sld('swWr','wristSwing',v=>v.toFixed(0));
sld('swCl','clavAssist',v=>v.toFixed(2));
sld('swPr','pronation',v=>v.toFixed(0));
bind('swRoute','change',e=>{P.route=e.target.value;S.sm.L=null;S.sm.R=null;});
const pl=$('swPlace');
if(pl){pl.checked=P.placeMode;pl.addEventListener('change',()=>setPlaceMode(pl.checked));}
bind('swClr','click',clearPoints);
bind('swDel','click',()=>{const pt=S.pts[S.active];if(pt)dropPoint(pt);});
bind('swMin','click',()=>{document.body.classList.toggle('swmin');
$('swMin').textContent=document.body.classList.contains('swmin')?'▸':'▾';});

const MOVE_KEYS=/^(KeyW|KeyA|KeyS|KeyD|ArrowUp|ArrowDown|ArrowLeft|ArrowRight|ShiftLeft|ShiftRight)$/;
const inPanel=n=>!!(n&&box.contains(n));
box.addEventListener('pointerup',()=>{setTimeout(()=>{
const a=document.activeElement;if(inPanel(a)&&a.blur)a.blur();},0);});
box.addEventListener('change',e=>{const t=e.target;if(t&&t.blur)setTimeout(()=>t.blur(),0);});
window.addEventListener('keydown',e=>{
if(!inPanel(e.target)||!MOVE_KEYS.test(e.code))return;
const a=document.activeElement;if(a&&a.blur)a.blur();
if(typeof keys!=='undefined')keys.add(e.code);
e.preventDefault();},true);

function renderList(){
const host=$('swPts');if(!host)return;
host.innerHTML='';
if(!S.pts.length){
const d=document.createElement('div');d.className='empty';
d.textContent='точек нет · C → ЛКМ по сцене';host.appendChild(d);return;}
S.pts.forEach((pt,i)=>{
const row=document.createElement('div');
row.className='pt'+(i===S.active?' act':'');
row.innerHTML='<i></i><span class="nm">'+pt.id+'</span><span class="kd '+pt.kind+'">'+
(pt.kind==='world'?'WORLD':'BODY')+'</span><span class="dd">—</span><button class="del">×</button>';
row.title=pt.tag;
row.addEventListener('click',ev=>{
if(ev.target.classList.contains('del')){dropPoint(pt);return;}
S.active=i;S.sm.L=null;S.sm.R=null;renderList();say('активна '+pt.id);});
host.appendChild(row);
pt.row=row;pt.dot=row.querySelector('i');pt.dd=row.querySelector('.dd');});}
renderList();

setInterval(()=>{
const B=S.built;
const led=$('swLed');if(led)led.className='d'+(S.onS>.05?' on':'');
if(B)for(const pt of S.pts){
const A=armFor(pt.tgt);if(!A)continue;
const e=evaluate(A,pt.tgt);pt.d=e.d;pt.res=e.res;pt.st=e.st;}
let out=0;
for(const pt of S.pts){
if(pt.out>.5)out++;
if(!pt.row)continue;
pt.row.className='pt'+(S.pts[S.active]===pt?' act':'');
if(pt.dot)pt.dot.className=String(pt.st).toLowerCase();
if(pt.dd)pt.dd.textContent=nf(pt.d,2)+'м'+(pt.out>.5?'✂':'');}
const cn=$('swConeN');if(cn)cn.textContent=S.pts.length?(out?'вне '+out:'все в секторе'):'—';
for(const s of['L','R']){
const e=$('swT'+s),A=B&&B.arms?B.arms[s]:null;
if(!e)continue;
if(!A){e.textContent='нет цепи';e.className='';continue;}
const t=A.tel;
e.textContent=t.tgt+' '+t.st+' w'+nf(t.w,2)+' β'+nf(t.bend,0);
e.className=t.st==='LIMIT'?'rd':t.st==='TWIST'||t.st==='REACH'?'am':t.st==='off'?'':'gr';}
const sn=$('swSpN');if(sn)sn.textContent=S.spTel.n?S.spTel.n+' кост':'—';
const stEl=$('swSpTel');
if(stEl){stEl.textContent='yaw'+nf(S.spTel.yaw,1)+'° nak'+nf(S.spTel.pit,1)+'° g'+nf(S.spTel.gate,2);
stEl.className=(Math.abs(S.spTel.yaw)>P.spYaw*.95||Math.abs(S.spTel.pit)>P.spPitchDn*.95)?'am':'cy';}
const pc=$('swPlace');if(pc&&pc.checked!==P.placeMode)pc.checked=P.placeMode;
const bn=$('swBanner');if(bn)bn.style.display=P.placeMode?'block':'none';
},120);

/* ───────────── публичный API для 22-weapon.js ───────────── */
window.__sword={
P,S,
U:{V3,QT,MX,UP,D2R,R2D,clamp,damp,nf,say,nrm,rot,qAxis,qFromTo,ang,perpOf,anyPerp,
wq,wp,quatFromBasis,slewQ,rootFrame,conePivot,commitRM,chainGate,coneAround},
arms(){return S.built?S.built.arms:null;},
built(){return S.built;},
activeTarget,
setHand(side,ov){S.handOverride[side]=ov;},
clearHand(side){S.handOverride[side]=null;},
clearHands(){S.handOverride.L=null;S.handOverride.R=null;},
hook(phase,fn){if(S.hooks[phase])S.hooks[phase].push(fn);},
uiHost(){return $('swB');}
};

say('ARM IK готов · C → точка · оружие подключается из 22-weapon.js');
})();