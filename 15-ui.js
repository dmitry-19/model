function applyColliderVisibility(){const v=$('showBoxes')?.checked?0.35:0;for(const r of refs)r.mesh.visibility=v;}
function wakeAll(){for(const r of refs){try{r.agg.body.wakeUp();}catch(_){}}}
function applyLimbTint(r){try{if(r.mesh.material&&r.mesh.material.emissiveColor){const t=1-(r.limbHealth??1);r.mesh.material.emissiveColor.set(.35*t,.05*t,.05*t);}}catch(_){}}
function updateChainStatusPanel(){const el=$('chainStatus');if(!el)return;
const now=performance.now(),act=activatedChains(now);
let html='';
for(const name of CHAIN_NAMES){
const cs=getChain(name),cr=refsOfChain(name);
const dyn=cr.filter(r=>r._motionType==='DYN').length;
const relaxed=(cs.relaxUntil||0)>now;
const state=relaxed?'RELAX':(cs.holdTimer>0?'REACT':((cs.pdWeight<0.97)?'RESTORE':'IDLE'));
const color=state==='RELAX'?'#ff5f56':state==='REACT'?(cs.lastHit?.tier.color||'#f66'):state==='RESTORE'?'#fa0':'#8f8';
const pd=Math.round(cs.pdWeight*100);
const rl=relaxed?((cs.relaxUntil-now)/1000).toFixed(2)+'s':'—';
const a=act.has(name)?' ⚡':'';
const hit=cs.lastHit?`<div class="cmhit">${cs.lastHit.tier.label} J=${cs.lastHit.J.toFixed(0)} ${cs.lastHit.source}${cs.lastHit.role&&cs.lastHit.role!=='primary'?' ('+cs.lastHit.role+')':''}${a} · ${((now-cs.lastHit.time)/1000).toFixed(1)}s</div>`:(a?`<div class="cmhit">active${a}</div>`:'');
html+=`<div class="cmrow"><span class="cmnm" style="color:${color}">${name}</span><span class="cmbars"><span class="cmfill" style="width:${pd}%;background:${color}"></span></span><span class="cmvals">pd${pd} rx${rl} ${dyn?'D'+dyn:'KIN'}</span></div>${hit}`;}
el.innerHTML=html;}
function updateLegStatusPanel(){const el=$('legStatus');if(!el)return;
const lH=legHealthMin('L'),rH=legHealthMin('R'),lOn=isFootOnGround('L'),rOn=isFootOnGround('R');
const inj=i=>i==='OK'?'🟢':'🟡',sup=o=>o?'⬇️ОПОРА':'⬆️своб';
el.innerHTML=`<div>L ${inj(legInjury.L)} ${legInjury.L} (${lH.toFixed(2)}) ${sup(lOn)}</div>
<div>R ${inj(legInjury.R)} ${legInjury.R} (${rH.toFixed(2)}) ${sup(rOn)}</div>
<div>KIN ${debugKinCount} | DYN ${debugDynCount} | 🧱 ${debugStuckCount} | rb ${debugReadbackCount}</div>`;}
function updateModeInfoPanel(){const el=$('modeInfo');if(!el)return;
const now=performance.now(),nAct=activations.filter(a=>a.until>now).length;
let label,color;
if(isDownState()){label='RAGDOLL(down)';color='#f88';}
else if(fsmState===FSM.GETUP){label='GETUP';color='#8cf';}
else if(nAct>0){label='DYN('+nAct+' act)';color='#fa0';}
else{label='KIN';color='#9f9';}
el.innerHTML=`mode: <span style="color:${color}"><b>${label}</b></span> · v=${controllerSpeedCur.toFixed(1)}м/с`;}
function updatePerfInfo(){const el=$('perf');if(!el)return;const fps=Math.round(engine.getFps());
const c=fps>50?'#4f4':fps>30?'#fa0':'#f44';
el.innerHTML=`<span style="color:${c}"><b>FPS:${fps}</b></span> | phys ${perf.physMs.toFixed(1)}ms | sync ${perf.syncMs.toFixed(1)}ms | q ${impactQueue.length}`;}
function updateMSInfo(){const el=$('msInfo');if(!el)return;
const stC=fsmState===FSM.CONTROL?'#9f9':fsmState===FSM.FALLING?'#f88':fsmState===FSM.GROUNDED?'#fc8':fsmState===FSM.GETUP?'#8cf':'#888';
const stabC=stability>0.7?'#9f9':stability>0.3?'#fa0':'#f44';
el.innerHTML=`<span style="color:${stC}"><b>${fsmState}</b></span> | ctl ${(controlLevel*100).toFixed(0)}%`+
` | fall ${(fallBlend*100).toFixed(0)}%`+
` | <span style="color:${stabC}">stab ${(stability*100).toFixed(0)}%</span> | headΔ=${debugHeadDelta.toFixed(1)}°`;}
const $bind=(id,vid,key,fmt,onChange)=>{const el=$(id),v=$(vid);if(!el||!v)return;
const ap=()=>{P[key]=parseFloat(el.value);v.textContent=fmt(P[key]);
if(key==='gravity'){try{scene.getPhysicsEngine().setGravity(new BABYLON.Vector3(0,-P.gravity,0));}catch(_){}}
if(onChange)onChange(P[key]);};
el.addEventListener('input',ap);v.textContent=fmt(parseFloat(el.value));P[key]=parseFloat(el.value);};
/* const/let верхнего уровня — лексические глобалы, НЕ свойства window.
   Проверяем через Function-пробу, иначе clampF/IDENTQ дают ложную тревогу. */
function checkLoadedModules(){
const need={
'03-utils':['clampF','lerp','safeMass','resolveRef','IDENTQ'],
'04-world':['initWorld'],
'06-threats':['ensureBat','launchBall','detectImpacts','checkAnticipation'],
'07-reactions':['getChain','onImpactChain','updateChains','isRelaxed'],
'08-master':['createMaster','updateMasterController'],
'09-rm':['createResponseMaster','updateResponseMaster'],
'10-ragdoll':['createRagdoll','onFileSelected','disposeRagdoll'],
'11-kinematics':['updateKinematicAll','applyPDToTargets','getRMTarget'],
'12-walls':['pushOutOfWalls','resolveMasterWallMove'],
'13-fsm':['startSettle','stepFSM','enterFalling'],
'14-sync':['startSync','cacheVelocitiesBeforeStep'],
'17-tools':['spawnStick','updateToolDrag']};
let probe;
try{probe=n=>(new Function('try{return typeof '+n+';}catch(e){return "undefined";}'))();}
catch(e){console.warn('[load-check] CSP блокирует Function-пробу — проверка пропущена');return true;}
const bad=[];
for(const f in need){const miss=need[f].filter(n=>probe(n)!=='function');
if(miss.length)bad.push(f+'.js → нет: '+miss.join(', '));}
if(bad.length){
console.error('[load-check] ФАЙЛ НЕ РАСПАРСИЛСЯ:'+String.fromCharCode(10)+bad.join(String.fromCharCode(10)));
const el=$('status');if(el)el.textContent='Не загружен: '+bad[0];}
else console.log('[load-check] все модули на месте');
return bad.length===0;}
function bindUI(){
checkLoadedModules();
$bind('walkSpeed','walkSpeedV','walkSpeed',v=>v.toFixed(1));
$bind('posForce','posForceV','posForce',v=>v.toFixed(2));
$bind('rotForce','rotForceV','rotForce',v=>v.toFixed(2));
$bind('damp','dampV','damp',v=>v.toFixed(2));
$bind('extraImpulse','extraImpulseV','extraImpulse',v=>v.toFixed(2));
$bind('gravity','gravityV','gravity',v=>v.toFixed(2));
on('showBoxes','change',applyColliderVisibility);
on('masterVis','change',applyMasterVisibility);
on('batResetBtn','click',teleportBatToCamera);
on('snapBtn','click',()=>snapSlaveToMaster(0));
on('resetStatesBtn','click',resetStates);
on('dieBtn','click',die);
on('ballBtn','click',launchBall);
document.querySelectorAll('[data-chain]').forEach(btn=>{
btn.addEventListener('click',()=>{const chain=btn.dataset.chain,J=parseFloat(btn.dataset.j)||50;
const hitDir=camera.getForwardRay().direction.clone();hitDir.y=0;hitDir.normalize();
const ref=resolveRef(chain);
const point=ref?ref.mesh.getAbsolutePosition().subtract(hitDir.scale(bodyRadius(ref)*.8)):null;
impactQueue.push({boneName:chain,refName:chain,J,hitDir,source:'button',virtual:true,wasKin:false,solver:false,point});
log('📥 '+chain+' '+getHitTier(J).label+' J='+J,'#8cf');});});
on('dumpBtn','click',()=>{log('══ DUMP ══','#fc8');
const now=performance.now();
let mn=Infinity,mx=-Infinity;
for(const r of refs){const p=r.bindBodyPos;if(!p)continue;if(p.y<mn)mn=p.y;if(p.y>mx)mx=p.y;}
log('boneH='+(isFinite(mx-mn)?(mx-mn).toFixed(3):'?')+' meshScale='+(skinnedMesh?Math.abs(skinnedMesh.scaling.x).toFixed(4):'?'),'#8cf');
log(`state=${fsmState} ctl=${controlLevel.toFixed(2)} fall=${fallBlend.toFixed(2)} stab=${stability.toFixed(2)} v=${controllerSpeedCur.toFixed(2)}`,'#8cf');
log(`KIN=${debugKinCount} DYN=${debugDynCount} stuck=${debugStuckCount} act=${activations.filter(a=>a.until>now).length}`,'#8cf');
if(typeof getSwings==='function')for(const [k,sw] of getSwings())
log(`  swing[${k}] peakJ=${sw.peakJ.toFixed(0)} drained=${sw.drained.toFixed(2)} left=${Math.max(0,(sw.until-now)/1000).toFixed(2)}s`,'#fa0');
for(const r of refs)if(r._motionType==='DYN'){
const cs=getChain(chainOfRef(r));
log(`  DYN ${r.name} m=${safeMass(r.agg.body).toFixed(1)} age=${((now-(r._dynSince||0))/1000).toFixed(2)}s relax=${Math.max(0,(cs.relaxUntil-now)/1000).toFixed(2)}s`,'#fa0');}
for(const name of CHAIN_NAMES){const cs=getChain(name);if(cs.lastHit)
log(`  ${name}: ${cs.lastHit.tier.label} J=${cs.lastHit.J.toFixed(0)} ${cs.lastHit.source}/${cs.lastHit.role||'primary'} pd=${cs.pdWeight.toFixed(2)}`,'#8df');}
log(`col: ev=${collisionStats.events} imp=${collisionStats.impacts} gnd=${collisionStats.ground}`,'#8cf');});
if(typeof onFileSelected==='function')on('file','change',onFileSelected);
else console.error('[ui] onFileSelected отсутствует — js/10-ragdoll.js не загрузился');}