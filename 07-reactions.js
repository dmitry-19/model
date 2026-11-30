/* ЕДИНЫЙ конвейер удара.
   Один замах = ОДНА реакция: контакты одного атакующего в окне SWING_WINDOW
   агрегируются, severity берётся по пику, stability дренируется один раз.
   Каскад arm→pelvis→chest больше не валит с одного движения.
   Роль контакта: primary / upgrade / secondary. Физика идёт всем, реакция — пиковому. */
const RAGDOLL_FALL_J=260,STAB_DRAIN_K=0.95,WALL_STAB_SCALE=0.35;
const RELAX_BASE_MS=170,RELAX_PER_J=1.1,RELAX_MAX_MS=560,RELAX_NEIGHBOR_K=0.40;
const SWING_WINDOW_MS=420,SWING_UPGRADE_K=1.30,SECONDARY_IMPULSE_K=0.35,SOLVER_IMPULSE_K=0.45;
const swings=new Map();
function getSwings(){return swings;}
const chainState=new Map();
function getChain(name){
if(!chainState.has(name))chainState.set(name,{
pdWeight:1,pdTarget:1,primaryOffset:0,holdTimer:0,relaxUntil:0,
hitDir:new BABYLON.Vector3(0,0,1),compMag:0,compAxis:new BABYLON.Vector3(1,0,0),lastHit:null});
return chainState.get(name);}
function resetChains(){
for(const cs of chainState.values()){
cs.pdWeight=1;cs.pdTarget=1;cs.primaryOffset=0;cs.holdTimer=0;cs.relaxUntil=0;cs.compMag=0;cs.lastHit=null;}
swings.clear();}
const _chainNameCache=new Map();
function boneChainName(b){
const c=_chainNameCache.get(b);if(c)return c;
let out='TORSO';
for(const [n,cfg] of Object.entries(CHAINS)){
let hit=false;for(const re of cfg.bones){if(re.test(b)){out=n;hit=true;break;}}
if(hit)break;}
_chainNameCache.set(b,out);return out;}
function impulseToStrength(J){return 1-Math.exp(-J/J_SCALE);}
function chainOfRef(r){return boneChainName(r&&r.rmBone?r.rmBone.name:(r?r.name:''));}
function refsOfChain(c){return refs.filter(r=>r.rmBone&&boneChainName(r.rmBone.name)===c);}
function isLegChain(c){return /^(THIGH|CALF|FOOT)_[LR]$/i.test(c||'');}
function isRelaxed(cs,now){return (cs.relaxUntil||0)>now;}
function getCOMass(){let t=0;for(const r of refs)t+=safeMass(r.agg.body);return Math.max(t,60);}
function getBodyCenterOfMass(){
const c=new BABYLON.Vector3();let t=0;
for(const r of refs){const m=safeMass(r.agg.body);c.addInPlace(r.mesh.getAbsolutePosition().scale(m));t+=m;}
if(t>0)c.scaleInPlace(1/t);return c;}
function legHealthMin(side){
const re=new RegExp('^(thigh|calf|foot|ball)_'+side+'$','i');
const parts=refs.filter(r=>re.test(r.name));
if(!parts.length)return 1;
return Math.min(...parts.map(r=>r.limbHealth??1));}
function isFootOnGround(side){
const f=refs.find(r=>new RegExp('^foot_'+side,'i').test(r.name));
if(!f)return true;
const now=performance.now();
if(f._lastGroundMs&&(now-f._lastGroundMs)<GROUND_CONTACT_MS)return true;
return f.mesh.getAbsolutePosition().y<FOOT_GROUND_THRESHOLD;}
function updateLegInjury(){
legInjury.L=legHealthMin('L')>0.4?'OK':'HURT';
legInjury.R=legHealthMin('R')>0.4?'OK':'HURT';}
function applyGroundImpact(){
let maxVy=0;
for(const r of refs){let v=BABYLON.Vector3.Zero();try{v=r.agg.body.getLinearVelocity()||v;}catch(_){}
const vy=Math.abs(v.y);if(vy>maxVy)maxVy=vy;}
if(maxVy<GROUND_IMPACT_MIN_VY)return;
const J=getCOMass()*maxVy*GROUND_IMPACT_J_K,tier=getHitTier(J),now=performance.now();
log('⬇️ приземление J='+J.toFixed(0)+' v='+maxVy.toFixed(1)+' ['+tier.label+']','#fa0');
requestActivation(refs.slice(),REACTIVE_HOLD_MS,'imp:ground');
for(const name of CHAIN_NAMES){const cs=getChain(name);
cs.lastHit={J,source:'ground',time:now,tier,role:'primary'};
cs.pdTarget=Math.max(0.3,cs.pdTarget-0.2);
cs.pdWeight=Math.min(cs.pdWeight,cs.pdTarget);
cs.holdTimer=Math.max(cs.holdTimer,0.3);
cs.relaxUntil=Math.max(cs.relaxUntil,now+120);}}
function applyScaledImpulse(ref,imp,tier,role){
const ti=tier||getHitTier(imp.J);
const pt=imp.point||ref.mesh.getAbsolutePosition();
const m=safeMass(ref.agg.body);
if(imp.source==='wall'){
const dir=imp.bounceNormal?imp.bounceNormal.clone():imp.hitDir.clone().scale(-1);
const dv=Math.min((imp.vn||0)*WALL_RESTITUTION,WALL_MAX_DV);
if(dv<=0.02)return;
try{ref.agg.body.applyImpulse(dir.scale(m*dv),pt);ref.agg.body.wakeUp();}catch(_){}
return;}
const dir=imp.hitDir.clone();
let k=(imp.virtual||imp.wasKin)?ti.impulse:P.extraImpulse*ti.impulse;
if(imp.solver)k*=SOLVER_IMPULSE_K;
if(role==='secondary')k*=SECONDARY_IMPULSE_K;
if(k<=0.001)return;
const JJ=Math.min(imp.J*k,MAX_IMPULSE_DV*m);
try{ref.agg.body.applyImpulse(dir.scale(JJ),pt);ref.agg.body.wakeUp();}catch(_){}}
function getCompensationKey(boneName,chainName){
const n=(boneName||'').toLowerCase();
if(/^thigh_l/.test(n)||chainName==='THIGH_L')return 'LEG_L';
if(/^thigh_r/.test(n)||chainName==='THIGH_R')return 'LEG_R';
return chainName;}
function onImpactChain(imp){
if(fsmState===FSM.SETTLE)return;
const now=performance.now();
if(now<impactIgnoreUntil)return;
const J=imp.J;if(!(J>0))return;
const source=imp.source||'direct';
let boneName=imp.boneName||'';
if(HAND_ROUTE_TO_LOWERARM&&/^hand_[lr]$/i.test(boneName)){
boneName='lowerarm_'+(/_r$/i.test(boneName)?'r':'l');imp.refName=boneName;}
const ref=resolveRef(imp.refName||boneName)||refs.find(r=>r.bone&&r.bone.name.toLowerCase()===(boneName||'').toLowerCase());
const chainName=ref?chainOfRef(ref):boneChainName(boneName);
const cfg=CHAINS[chainName];if(!cfg)return;
const hitDir=imp.hitDir,tier=getHitTier(J);
const inControl=(fsmState===FSM.CONTROL);
/* --- группировка замаха --- */
let role='primary',sw=swings.get(source);
if(!inControl)role='secondary';
else if(sw&&now<sw.until)role=(J>sw.peakJ*SWING_UPGRADE_K)?'upgrade':'secondary';
if(role==='primary'){sw={until:now+SWING_WINDOW_MS,peakJ:J,drained:0};swings.set(source,sw);}
else if(role==='upgrade'&&sw){sw.peakJ=J;sw.until=Math.max(sw.until,now+SWING_WINDOW_MS*0.5);}
/* --- физика идёт всем контактам --- */
const scope=ref?scopeRefsForJ(ref,J):refsOfChain(chainName);
requestActivation(scope,REACTIVE_HOLD_MS,'imp:'+source);
if(ref){toDynamicSmooth(ref,'impact');applyScaledImpulse(ref,imp,tier,role);}
const cs=getChain(chainName);
cs.lastHit={J,source,time:now,tier,role};
if(!inControl){
diagLog('hit',chainName+' J='+J.toFixed(0)+' ['+source+'] вне CONTROL — только физика',3);
return;}
/* --- мышцы --- */
const strength=impulseToStrength(J);
cs.pdTarget=Math.max(cfg.pdMin,1-strength*(1-cfg.pdMin)*tier.reaction);
cs.pdWeight=Math.min(cs.pdWeight,cs.pdTarget);
cs.holdTimer=Math.max(cs.holdTimer,cfg.holdTime);
cs.hitDir.copyFrom(hitDir);
let relaxMs=clampF(RELAX_BASE_MS+J*RELAX_PER_J,RELAX_BASE_MS,RELAX_MAX_MS);
if(role==='secondary')relaxMs*=0.45;
const relaxCap=(sw?sw.until:now+relaxMs)+140;
cs.relaxUntil=Math.min(Math.max(cs.relaxUntil,now+relaxMs),relaxCap);
if(role!=='secondary'){
const comp=COMPENSATION[getCompensationKey(boneName,chainName)];
if(comp)for(const tn of Object.keys(comp)){
if(!CHAINS[tn])continue;
const ncs=getChain(tn);
ncs.relaxUntil=Math.min(Math.max(ncs.relaxUntil,now+relaxMs*RELAX_NEIGHBOR_K),relaxCap);
ncs.pdWeight=Math.min(ncs.pdWeight,lerp(1,cfg.pdMin,strength*0.35));}
if(typeof RMIK!=='undefined'&&RMIK.hit)RMIK.hit(ref?(ref.rmBone?ref.rmBone.name:ref.bone.name):boneName,J,hitDir);}
/* --- stability: один дрен на замах, по пиковому J --- */
let peak=J;
if(sw){
peak=sw.peakJ;
const pt=getHitTier(peak);
const total=impulseToStrength(peak)*pt.reaction*STAB_DRAIN_K*(source==='wall'?WALL_STAB_SCALE:1);
const add=total-sw.drained;
if(add>0.001){stability=Math.max(0,stability-add);sw.drained=total;}}
const tag=role==='primary'?'':role==='upgrade'?' ↑peak':' ·cont';
log('🎯 '+chainName+' '+tier.label+' J='+J.toFixed(0)+' ['+source+(imp.solver?'/solver':'')+']'+
tag+' relax='+relaxMs.toFixed(0)+'мс stab='+(stability*100).toFixed(0)+'%','#8cf');
if(stability<=0||peak>=RAGDOLL_FALL_J){
log('💀 RAGDOLL: '+(stability<=0?'stability=0':'peak J='+peak.toFixed(0)),'#f44');
enterFalling(KNOCKDOWN_PRELIM);}}
function triggerCompensation(){}
function updateChains(dt){
const now=performance.now(),act=activatedChains(now);
for(const [k,sw] of swings)if(now>sw.until+800)swings.delete(k);
for(const [name,cs] of chainState){
const cfg=CHAINS[name];if(!cfg)continue;
if(cs.holdTimer>0)cs.holdTimer-=dt;
else{
const base=act.has(name)?Math.min(1,cfg.pdMin*0.85+0.35):1;
cs.pdTarget=lerp(cs.pdTarget,base,1-Math.exp(-dt/cfg.recTau));
cs.primaryOffset*=Math.exp(-dt/cfg.postTau);if(cs.primaryOffset<0.01)cs.primaryOffset=0;
cs.compMag*=Math.exp(-dt/(cfg.postTau*0.6));if(cs.compMag<0.005)cs.compMag=0;}
const diff=cs.pdTarget-cs.pdWeight;
if(Math.abs(diff)>1e-3){
if(diff<0)cs.pdWeight=Math.max(cs.pdTarget,cs.pdWeight-PD_RAMP_DOWN_RATE*dt);
else cs.pdWeight=Math.min(cs.pdTarget,cs.pdWeight+diff*(1-Math.exp(-dt/Math.max(cfg.recTau,PD_RAMP_UP_MIN_TAU))));}}
updateLegInjury();}