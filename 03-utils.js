function $(id){return document.getElementById(id);}
const NL=String.fromCharCode(10);
let __logRing=[],__logN=0;
function log(m,c){
const s=(typeof m==='string')?m.replace(/<[^>]*>/g,''):String(m);
__logRing.push(s);if(__logRing.length>600)__logRing.shift();__logN++;
console.log('%c[ragdoll] '+s,'color:#22d3ee');
const el=$('lastlog');if(el)el.textContent=s;}
function diagLog(tag,msg,lvl){
lvl=lvl||2;const cur=($('logLvl')?+$('logLvl').value:2);if(lvl>cur)return;
__logRing.push('['+tag+'] '+msg);if(__logRing.length>600)__logRing.shift();__logN++;
console.log('%c['+tag+'] '+msg,'color:'+(lvl===1?'#ff4d4d':lvl===3?'#a78bfa':'#f5a524'));
const el=$('lastlog');if(el)el.textContent='['+tag+'] '+msg;}
function exportLog(){
const u=URL.createObjectURL(new Blob([__logRing.join(NL)],{type:'text/plain'}));
const a=document.createElement('a');a.href=u;a.download='ragdoll_log.txt';a.click();
setTimeout(()=>URL.revokeObjectURL(u),100);}
function on(id,ev,fn){const el=$(id);if(el&&typeof fn==='function')el.addEventListener(ev,fn);}
const IDENTQ=()=>BABYLON.Quaternion.Identity();
const clampF=(v,a,b)=>v<a?a:(v>b?b:v);
function clampLength(v,max){const l=v.length();if(l>max&&l>1e-9)v.scaleInPlace(max/l);return v;}
function lerp(a,b,t){return a+(b-a)*t;}
function smoothstep01(t){t=clampF(t,0,1);return t*t*(3-2*t);}
function rotateVecByQuat(v,q){const qv=new BABYLON.Quaternion(v.x,v.y,v.z,0);const r=q.multiply(qv).multiply(q.conjugate());return new BABYLON.Vector3(r.x,r.y,r.z);}
function quatToRotVec(q){let w=q.w,x=q.x,y=q.y,z=q.z;if(w<0){w=-w;x=-x;y=-y;z=-z;}
const s=Math.sqrt(x*x+y*y+z*z);if(s<1e-6)return new BABYLON.Vector3(2*x,2*y,2*z);
const a=2*Math.atan2(s,w);return new BABYLON.Vector3(x/s*a,y/s*a,z/s*a);}
function quatAngle(q){let w=q.w;if(w<0)w=-w;return 2*Math.acos(Math.min(1,w));}
function boneDepth(b){let d=0,p=b.getParent();while(p){d++;p=p.getParent();}return d;}
function findChildBone(b){const k=b.getChildren?b.getChildren():[];return k.find(x=>!/leaf|thumb|index|middle|ring|pinky|toe/i.test(x.name))||null;}
function safeCross(a,b){const c=BABYLON.Vector3.Cross(a,b);if(c.lengthSquared()<1e-6){const n=new BABYLON.Vector3();a.getNormalToRef(n);return n.normalize();}return c.normalize();}
function smoothDampAngle(cur,tgt,dt,st){let d=tgt-cur;while(d>Math.PI)d-=2*Math.PI;while(d<-Math.PI)d+=2*Math.PI;return cur+d*(1-Math.exp(-dt/Math.max(.01,st)));}
function isDownState(){return fsmState===FSM.FALLING||fsmState===FSM.GROUNDED;}
function landmarks(bp){const f=re=>{for(const b of bp.keys()){if(re.test(b.name))return b;}return null;};
const l=f(/upperarm_l|leftupperarm|leftarm/i),r=f(/upperarm_r|rightupperarm|rightarm/i);let right;
if(l&&r)right=bp.get(r).subtract(bp.get(l));
else{const ll=f(/thigh_l|leftupleg/i),rr=f(/thigh_r|rightupleg/i);right=(ll&&rr)?bp.get(rr).subtract(bp.get(ll)):new BABYLON.Vector3(1,0,0);}
right=right.subtract(UP.scale(BABYLON.Vector3.Dot(right,UP)));
if(right.lengthSquared()<1e-6)right=new BABYLON.Vector3(1,0,0);right.normalize();
return {up:UP.clone(),right,forward:BABYLON.Vector3.Cross(UP,right).normalize()};}
function distalDir(b,bp){const p=bp.get(b);const c=findChildBone(b);
if(c&&bp.has(c)){const d=bp.get(c).subtract(p);if(d.lengthSquared()>1e-8)return d.normalize();}
const par=b.getParent();if(par&&bp.has(par)){const d=p.subtract(bp.get(par));if(d.lengthSquared()>1e-8)return d.normalize();}
return new BABYLON.Vector3(0,-1,0);}
function jointAxes(ref,L,bp){const n=ref.name.toLowerCase(),k=ref.kind,sR=/_r|right|\.r/.test(n);
const lat=sR?L.right:L.right.scale(-1);let X,Y;
if(k==='spine'||k==='neck'||k==='head'||k==='pelvis'){X=safeCross(L.up,L.forward);Y=safeCross(L.up,L.right);}
else{const r=distalDir(ref.bone,bp);
if(k==='arm'){if(/upperarm/.test(n)){X=safeCross(r,L.forward);Y=safeCross(r,lat);}else{X=safeCross(r,L.forward);Y=r.clone();}}
else if(k==='leg'){if(/thigh/.test(n)){X=safeCross(r,L.forward);Y=safeCross(r,lat);}else{X=safeCross(r,L.forward.scale(-1));Y=r.clone();}}
else if(k==='foot'){X=L.right.clone();Y=L.up.clone();}
else{X=safeCross(L.up,L.forward);Y=safeCross(L.up,L.right);}}
X=X.clone().normalize();Y=Y.subtract(X.scale(BABYLON.Vector3.Dot(X,Y))).normalize();return {X,Y};}
function limitsFor(kind,name){const d=a=>a*D2R;let L;
if(kind==='pelvis')L=[-8,8,-8,8,-8,8];
else if(kind==='spine')L=/lower|spine_01/.test(name)?[-20,35,-18,18,-15,15]:[-18,28,-20,20,-18,18];
else if(kind==='neck')L=[-35,45,-45,45,-35,35];
else if(kind==='head')L=[-25,25,-35,35,-30,30];
else if(kind==='arm')L=/upperarm/.test(name)?[-80,120,-90,90,-70,90]:[-5,145,-85,85,-5,5];
else if(kind==='hand')L=[-10,10,-10,10,-10,10];
else if(kind==='leg')L=/thigh/.test(name)?[-40,120,-45,45,-45,60]:[-5,140,-10,10,-5,5];
else if(kind==='foot')L=[-35,45,-15,15,-25,25];
else L=[-25,25,-25,25,-20,20];
return [{axis:BABYLON.PhysicsConstraintAxis.LINEAR_X,minLimit:0,maxLimit:0},
{axis:BABYLON.PhysicsConstraintAxis.LINEAR_Y,minLimit:0,maxLimit:0},
{axis:BABYLON.PhysicsConstraintAxis.LINEAR_Z,minLimit:0,maxLimit:0},
{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_X,minLimit:d(L[0]),maxLimit:d(L[1])},
{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_Y,minLimit:d(L[2]),maxLimit:d(L[3])},
{axis:BABYLON.PhysicsConstraintAxis.ANGULAR_Z,minLimit:d(L[4]),maxLimit:d(L[5])}];}
function getAxisWorld(hitDir,ax){
if(ax==='hitDir')return hitDir.clone().normalize();
if(ax==='hitPerp'){const c=BABYLON.Vector3.Cross(hitDir,UP);return c.lengthSquared()<1e-6?new BABYLON.Vector3(1,0,0):c.normalize();}
if(ax==='negHitPerp'){const c=BABYLON.Vector3.Cross(hitDir,UP);return (c.lengthSquared()<1e-6?new BABYLON.Vector3(1,0,0):c.normalize()).scale(-1);}
if(ax==='awayFromHit')return hitDir.clone().normalize().scale(-1);
if(ax==='towardHit')return hitDir.clone().normalize();
if(ax==='localX')return new BABYLON.Vector3(1,0,0);
if(ax==='localY')return new BABYLON.Vector3(0,1,0);
if(ax==='localZ')return new BABYLON.Vector3(0,0,1);
return new BABYLON.Vector3(1,0,0);}
function getCompAngle(name,mag){const n=name.toLowerCase();
if(/head|neck/.test(n))return mag*0.7;if(/pelvis|spine_01/.test(n))return mag*0.3;
if(/spine_02|spine_03|chest/.test(n))return mag*0.5;if(/upperarm|clavicle/.test(n))return mag*0.8;
if(/lowerarm/.test(n))return mag*0.4;if(/hand/.test(n))return mag*0.25;
if(/thigh/.test(n))return mag*0.4;if(/calf/.test(n))return mag*0.55;
if(/foot/.test(n))return mag*0.35;return mag*0.5;}
function getHitTier(J){
if(J<40)return{key:'LIGHT',label:'LIGHT',color:'#8f8',reaction:0.45,flash:0.30,impulse:0.45};
if(J<100)return{key:'MEDIUM',label:'MEDIUM',color:'#ff3',reaction:0.70,flash:0.60,impulse:0.80};
if(J<200)return{key:'HEAVY',label:'HEAVY',color:'#f80',reaction:0.95,flash:0.90,impulse:1.15};
return{key:'CRITICAL',label:'CRIT',color:'#f44',reaction:1.20,flash:1.20,impulse:1.45};}
function wallNormalOut(wallMesh,point,bodyPos){
const wp=wallMesh?wallMesh.getAbsolutePosition():null,p=point||bodyPos;
if(!wp||!p)return null;const n=p.subtract(wp);n.y=0;
if(n.lengthSquared()<1e-6)return null;return n.normalize();}
function distToWallBox(g,px,pz){
const dx=Math.max(0,Math.abs(px-g.cx)-g.hw),dz=Math.max(0,Math.abs(pz-g.cz)-g.hd);
return Math.hypot(dx,dz);}
function resolveRef(n){if(!n)return null;const s=String(n).toLowerCase();
for(const r of refs)if(r.name.toLowerCase()===s)return r;
for(const r of refs)if(r.bone&&r.bone.name.toLowerCase()===s)return r;
for(const r of refs)if(r.masterBone&&r.masterBone.name.toLowerCase()===s)return r;
for(const r of refs)if(r.rmBone&&r.rmBone.name.toLowerCase()===s)return r;return null;}
function bodyRadius(r){const s=r&&r.boxSize;if(!s)return .15;return Math.max(s.x,s.y,s.z)*0.5;}
/* getMass() не существует (стенд). Масса из getMassProperties, кэш на тело. */
const _massCache=new WeakMap();
function safeMass(b){
if(!b)return 1;
const c=_massCache.get(b);if(c>0)return c;
let m=0;
try{const p=b.getMassProperties();if(p&&p.mass>0)m=p.mass;}catch(_){}
if(!(m>0))m=1;
_massCache.set(b,m);return m;}
function getBodyVelCached(body){if(!body)return BABYLON.Vector3.Zero();
const r=slaveBodyMap.get(body);if(r&&r._motionType==='KIN'&&r._kinVel)return r._kinVel;
const v=preStepVelocities.get(body);if(v)return v;
try{const vv=body.getLinearVelocity();if(vv)return vv;}catch(_){}return BABYLON.Vector3.Zero();}
function isLimb(r){return r&&(r.kind==='arm'||r.kind==='hand'||r.kind==='leg'||r.kind==='foot');}
/* Только начало контакта: CONTINUED даёт сотни ложных ударов (стенд). */
function isCollisionStart(ev){
const T=BABYLON.PhysicsEventType;
if(!T||ev.type===undefined)return true;
return ev.type===T.COLLISION_STARTED;}