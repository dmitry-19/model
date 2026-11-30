/* ═══════════════════════════════════════════════════════════════════════════
   DIAGNOSTICS + RAYCAST PERF
   Логику симуляции не меняет.
   ВАЖНО: getAbsolutePosition() возвращает ссылку на внутренний кэш вектора —
   снимки ОБЯЗАНЫ быть .clone(), иначе «до» и «после» это один объект и Δ=0.
   ВАЖНО: console.warn в rAF-цикле печатает async-stack на весь кадр-чейн.
   Используем только console.log с тегом.
   ═══════════════════════════════════════════════════════════════════════════ */
(function(){
'use strict';
const $=id=>document.getElementById(id);
const NL=String.fromCharCode(10);
const nf=(v,d)=>(typeof v==='number'&&isFinite(v))?v.toFixed(d==null?2:d):'—';
const clamp=(v,a,b)=>v<a?a:(v>b?b:v);

const D={md:0,rd:0,ikd:0,tgt:0,rayHit:null,
  vInt:0,vAct:0,vActS:0,prevPos:null,prevMaster:null,
  mismatchMs:0,lastTrace:0,frames:0};
window.__DIAG=D;

const CFG={winOn:true,winR:2.8,freeze:true,skipPointer:true,trace:true,traceHz:2,level:2};

/* ── лог ─────────────────────────────────────────────────────────────── */
const ring=[];let nLog=0;
function push(msg){
  ring.push(msg);if(ring.length>800)ring.shift();nLog++;
  const m=$('tickMsg');if(m)m.textContent=msg;
  const n=$('tickN');if(n)n.textContent=nLog;
}
if(typeof log==='function'){
  const _log=log;
  log=function(m,c){_log(m,c);push(typeof m==='string'?m.replace(/<[^>]*>/g,''):String(m));};
}
function say(tag,msg,lvl){
  lvl=lvl||2;if(lvl>CFG.level)return;
  const line='['+tag+'] '+msg;push(line);
  const col=lvl===1?'#ff5f56':lvl===3?'#a78bfa':'#f5a524';
  console.log('%c'+line,'color:'+col);
}

/* ── снимки поз (с клонами!) ─────────────────────────────────────────── */
let _mSk=null,_mL=null,_mR=null,_rSk=null,_rL=null,_rR=null,_pSk=null,_pTn=null;
function masterFeet(){
  if(typeof masterSkeleton==='undefined'||!masterSkeleton)return null;
  if(typeof masterMesh==='undefined'||!masterMesh)return null;
  if(_mSk!==masterSkeleton){
    _mSk=masterSkeleton;
    _mL=_mSk.bones.find(b=>b.name.toLowerCase()==='foot_l')||null;
    _mR=_mSk.bones.find(b=>b.name.toLowerCase()==='foot_r')||null;
  }
  if(!_mL||!_mR)return null;
  try{return{
    L:_mL.getAbsolutePosition(masterMesh).clone(),
    R:_mR.getAbsolutePosition(masterMesh).clone()};}catch(_){return null;}
}
function rmFeet(){
  if(typeof responseMaster==='undefined'||!responseMaster||!responseMaster.skeleton)return null;
  if(_rSk!==responseMaster.skeleton){
    _rSk=responseMaster.skeleton;
    const f=n=>{const b=_rSk.bones.find(x=>x.name.toLowerCase()===n);return b?b.getTransformNode():null;};
    _rL=f('foot_l');_rR=f('foot_r');
  }
  if(!_rL||!_rR)return null;
  _rL.computeWorldMatrix(true);_rR.computeWorldMatrix(true);
  return{L:_rL.getAbsolutePosition().clone(),R:_rR.getAbsolutePosition().clone()};
}
function pelvisTn(){
  if(typeof responseMaster==='undefined'||!responseMaster||!responseMaster.skeleton)return null;
  if(_pSk!==responseMaster.skeleton){
    _pSk=responseMaster.skeleton;
    const b=_pSk.bones.find(x=>/pelvis|hips/i.test(x.name));
    _pTn=b?b.getTransformNode():null;
  }
  return _pTn;
}
const distMM=(a,b)=>Math.max(BABYLON.Vector3.Distance(a.L,b.L),BABYLON.Vector3.Distance(a.R,b.R))*1000;

/* ── обёртки этапов ──────────────────────────────────────────────────── */
if(typeof updateResponseMaster==='function'){
  const _f=updateResponseMaster;
  updateResponseMaster=function(dt){
    const b=rmFeet();_f(dt);const a=rmFeet();
    D.rd=(b&&a)?distMM(b,a):0;
  };
}
if(typeof RMIK!=='undefined'&&RMIK.apply){
  const _f=RMIK.apply;
  RMIK.apply=function(dt){
    const b=rmFeet();
    try{_f.call(this,dt);}catch(e){console.log('%c[RMIK apply] '+(e&&e.message),'color:#ff5f56');}
    const a=rmFeet();
    D.ikd=(b&&a)?distMM(b,a):0;
  };
}

/* ── PERF: статика + окно pickable ───────────────────────────────────── */
let entries=[],sig=0,haveSig=false;
let sc=null,rawPick=null,wrapped=false;
let rayN=0,rayMs=0,lastRayN=0,lastRayMs=0,peakRayMs=0;
let activeN=0,totalN=0,frozenN=0;

function hashStatics(){
  let h=2166136261>>>0;
  const mix=v=>{h^=v;h=Math.imul(h,16777619)>>>0;};
  if(typeof ground!=='undefined'&&ground&&!ground.isDisposed())mix(ground.uniqueId);
  if(typeof walls!=='undefined')for(const m of walls)if(m&&!m.isDisposed())mix(m.uniqueId);
  if(typeof terrainMeshes!=='undefined')for(const m of terrainMeshes)if(m&&!m.isDisposed())mix(m.uniqueId);
  return h>>>0;
}
function collectStatics(){
  entries.length=0;frozenN=0;
  const add=(m,terr)=>{
    if(!m||m.isDisposed()||!m.getBoundingInfo)return;
    if(m.getTotalVertices&&m.getTotalVertices()===0)return;
    m.computeWorldMatrix(true);
    const bb=m.getBoundingInfo().boundingBox;
    entries.push({m,terr,
      minX:bb.minimumWorld.x,maxX:bb.maximumWorld.x,
      minZ:bb.minimumWorld.z,maxZ:bb.maximumWorld.z});
    if(CFG.freeze){try{m.freezeWorldMatrix();frozenN++;}catch(_){}}
    else{try{m.unfreezeWorldMatrix();}catch(_){}}
  };
  if(typeof ground!=='undefined')add(ground,false);
  if(typeof walls!=='undefined')for(const m of walls)add(m,false);
  if(typeof terrainMeshes!=='undefined')for(const m of terrainMeshes)add(m,true);
  totalN=entries.length;
}
function anchor(){
  const t=pelvisTn();
  if(t){t.computeWorldMatrix(true);return t.getAbsolutePosition();}
  if(typeof rootRef!=='undefined'&&rootRef&&rootRef.mesh)return rootRef.mesh.getAbsolutePosition();
  if(typeof masterMesh!=='undefined'&&masterMesh)return masterMesh.position;
  return null;
}
function applyWindow(){
  const a=anchor();let n=0;
  if(!CFG.winOn||!a){
    for(const e of entries){if(!e.m.isDisposed()){e.m.isPickable=true;n++;}}
    activeN=n;return;
  }
  const r=CFG.winR,x0=a.x-r,x1=a.x+r,z0=a.z-r,z1=a.z+r;
  for(const e of entries){
    if(e.m.isDisposed())continue;
    let p=true;
    if(e.terr)p=!(e.maxX<x0||e.minX>x1||e.maxZ<z0||e.minZ>z1);
    e.m.isPickable=p;if(p)n++;
  }
  activeN=n;
}
function applyPointerSkip(){
  if(!sc)return;
  try{
    sc.skipPointerMovePicking=CFG.skipPointer;
    sc.skipPointerDownPicking=CFG.skipPointer;
    sc.skipPointerUpPicking=CFG.skipPointer;
  }catch(_){}
}

/* ── панель ──────────────────────────────────────────────────────────── */
const style=document.createElement('style');
style.textContent=`
#pf{position:absolute;right:12px;top:12px;z-index:32;width:238px;
 background:linear-gradient(172deg,#0d131d 0%,#070c13 100%);
 border:1px solid #1d2939;border-radius:11px;padding:9px 11px 10px;
 font:10px/1.5 ui-monospace,"SF Mono",Menlo,Consolas,monospace;color:#c8d6e8;
 box-shadow:0 12px 38px rgba(0,0,0,.66),0 0 0 1px rgba(34,211,238,.05) inset;
 max-height:calc(100vh - 60px);display:flex;flex-direction:column}
#pf h4{margin:0 0 7px;font-size:9px;letter-spacing:1.2px;text-transform:uppercase;
 color:#22d3ee;display:flex;align-items:center;gap:6px}
#pf h4 .d{width:6px;height:6px;border-radius:50%;background:#3ddc84;box-shadow:0 0 7px #3ddc84}
#pf h4 .d.w{background:#f5a524;box-shadow:0 0 7px #f5a524}
#pf h4 .d.b{background:#ff5f56;box-shadow:0 0 7px #ff5f56}
#pfB{overflow-y:auto;padding-right:3px}
#pfB::-webkit-scrollbar{width:7px}
#pfB::-webkit-scrollbar-track{background:#0a1017;border-radius:4px}
#pfB::-webkit-scrollbar-thumb{background:linear-gradient(180deg,#22d3ee,#0e7490);border-radius:4px;border:1.5px solid #0a1017}
#pfB::-webkit-scrollbar-thumb:hover{background:#22d3ee}
#pfB{scrollbar-width:thin;scrollbar-color:#0e7490 #0a1017}
#pf .r{display:flex;justify-content:space-between;gap:8px}
#pf .r span{color:#65788f}
#pf .r b{font-weight:500}
#pf .r b.cy{color:#22d3ee}#pf .r b.gr{color:#3ddc84}#pf .r b.am{color:#f5a524}#pf .r b.rd{color:#ff5f56}
#pf .sep{margin:8px 0 5px;border-top:1px solid #1d2939;padding-top:6px;
 font-size:8.5px;letter-spacing:1px;text-transform:uppercase;color:#65788f}
#pf .sl{display:flex;align-items:center;gap:6px;margin-top:5px}
#pf .sl i{font-style:normal;width:62px;color:#65788f;font-size:9.5px}
#pf .sl input[type=range]{flex:1;accent-color:#22d3ee;height:3px}
#pf .sl b{width:32px;text-align:right;color:#22d3ee;font-size:9.5px}
#pf label{display:flex;align-items:center;gap:5px;margin-top:5px;cursor:pointer;
 background:#121a27;border:1px solid #1d2939;border-radius:5px;padding:3px 6px}
#pf label:hover{border-color:#22d3ee;color:#22d3ee}
#pf label input{accent-color:#22d3ee;width:11px;height:11px;margin:0}
#pf .btns{display:flex;gap:4px;margin-top:7px;flex-wrap:wrap}
#pf button{flex:1;min-width:60px;background:#121a27;color:#c8d6e8;border:1px solid #1d2939;
 border-radius:5px;padding:4px 6px;cursor:pointer;font:9.5px ui-monospace}
#pf button:hover{border-color:#22d3ee;color:#22d3ee}
#pf button.p{background:linear-gradient(180deg,#0e7490,#0b4f61);border-color:#0e7490;color:#e8feff}
#pf select{width:100%;margin-top:5px;background:#121a27;color:#c8d6e8;
 border:1px solid #1d2939;border-radius:5px;padding:3px 5px;font:9.5px ui-monospace}
body.dgmin #pf{display:none}`;
document.head.appendChild(style);

const box=document.createElement('div');
box.id='pf';
box.innerHTML=`<h4><span class="d" id="pfLed"></span>Raycast · Perf</h4>
<div id="pfB">
 <div class="r"><span>frame</span><b id="pfFrame" class="cy">—</b></div>
 <div class="r"><span>ray calls/f</span><b id="pfN">—</b></div>
 <div class="r"><span>ray ms/f</span><b id="pfMs" class="gr">—</b></div>
 <div class="r"><span>ray ms peak</span><b id="pfPeak">—</b></div>
 <div class="r"><span>pickable</span><b id="pfPick" class="gr">—</b></div>
 <div class="r"><span>frozen</span><b id="pfFroz">—</b></div>
 <div class="sep">Конвейер Δ мм</div>
 <div class="r"><span>master</span><b id="pfMd" class="cy">—</b></div>
 <div class="r"><span>rm follow</span><b id="pfRd" class="cy">—</b></div>
 <div class="r"><span>ik modify</span><b id="pfId" class="cy">—</b></div>
 <div class="sep">Окно террейна</div>
 <label><input type="checkbox" id="pfWin" checked/>сужать кандидаты</label>
 <div class="sl"><i>радиус</i><input type="range" id="pfR" min="1.2" max="6" step="0.2" value="2.8"/><b id="pfRv">2.8</b></div>
 <div class="sep">Сцена</div>
 <label><input type="checkbox" id="pfFrz" checked/>freeze world matrices</label>
 <label><input type="checkbox" id="pfPtr" checked/>skip pointer picking</label>
 <div class="sep">Телеметрия</div>
 <label><input type="checkbox" id="pfTr" checked/>трейс в консоль</label>
 <div class="sl"><i>период</i><input type="range" id="pfHz" min="1" max="6" step="1" value="2"/><b id="pfHzv">2s</b></div>
 <select id="pfLvl">
  <option value="1">уровень: ERROR</option>
  <option value="2" selected>уровень: INFO</option>
  <option value="3">уровень: TRACE</option>
 </select>
 <div class="btns">
  <button id="pfReset">сброс пик</button>
  <button id="pfAB">A/B тест</button>
  <button class="p" id="pfExp">отчёт</button>
 </div>
</div>`;
document.body.appendChild(box);

function bind(id,ev,fn){const e=$(id);if(e)e.addEventListener(ev,fn);}
bind('pfWin','change',e=>{CFG.winOn=e.target.checked;applyWindow();
  say('perf','окно террейна '+(CFG.winOn?'ВКЛ':'ВЫКЛ')+' · pickable '+activeN+'/'+totalN);});
bind('pfR','input',e=>{CFG.winR=parseFloat(e.target.value);
  const v=$('pfRv');if(v)v.textContent=CFG.winR.toFixed(1);applyWindow();});
bind('pfFrz','change',e=>{CFG.freeze=e.target.checked;haveSig=false;
  say('perf','freezeWorldMatrix '+(CFG.freeze?'ВКЛ':'ВЫКЛ'));});
bind('pfPtr','change',e=>{CFG.skipPointer=e.target.checked;applyPointerSkip();
  say('perf','служебные пики мыши '+(CFG.skipPointer?'ВЫКЛ':'ВКЛ'));});
bind('pfTr','change',e=>{CFG.trace=e.target.checked;});
bind('pfHz','input',e=>{CFG.traceHz=parseInt(e.target.value,10);
  const v=$('pfHzv');if(v)v.textContent=CFG.traceHz+'s';});
bind('pfLvl','change',e=>{CFG.level=parseInt(e.target.value,10);
  const l=$('logLvl');if(l)l.value=String(CFG.level);
  say('perf','уровень лога = '+['','ERROR','INFO','TRACE'][CFG.level]);});
bind('pfReset','click',()=>{peakRayMs=0;say('perf','пик сброшен');});
bind('pfExp','click',exportReport);

let abRunning=false;
bind('pfAB','click',async()=>{
  if(abRunning||!sc)return;abRunning=true;
  const btn=$('pfAB');if(btn)btn.disabled=true;
  const wasOn=CFG.winOn,samples=[];
  for(const on of [false,true,false,true]){
    CFG.winOn=on;const c=$('pfWin');if(c)c.checked=on;applyWindow();
    await new Promise(r=>setTimeout(r,900));
    let acc=0,n=0;const t0=performance.now();
    while(performance.now()-t0<1100){acc+=lastRayMs;n++;await new Promise(r=>setTimeout(r,60));}
    samples.push({on,ms:n?acc/n:0,pick:activeN});
  }
  CFG.winOn=wasOn;const c=$('pfWin');if(c)c.checked=wasOn;applyWindow();
  const avg=a=>a.length?a.reduce((x,y)=>x+y.ms,0)/a.length:0;
  const off=samples.filter(s=>!s.on),onn=samples.filter(s=>s.on);
  const a=avg(off),b=avg(onn);
  say('perf','A/B: ВЫКЛ '+nf(a,2)+'мс ('+(off[0]?off[0].pick:'?')+' меш) → ВКЛ '+nf(b,2)+'мс ('+(onn[0]?onn[0].pick:'?')+' меш)'+
    (a>0.01?' · выигрыш '+nf((1-b/a)*100,0)+'%':''),1);
  if(btn)btn.disabled=false;abRunning=false;
});

function exportReport(){
  const L=[];
  L.push('=== RAGDOLL DIAG REPORT ===');
  L.push('babylon '+BABYLON.Engine.Version);
  L.push('');
  L.push('--- perf ---');
  L.push('window='+CFG.winOn+' radius='+CFG.winR+' freeze='+CFG.freeze+' skipPointer='+CFG.skipPointer);
  L.push('pickable='+activeN+'/'+totalN+' frozen='+frozenN);
  L.push('ray calls/frame='+lastRayN+' ms/frame='+nf(lastRayMs,3)+' peak='+nf(peakRayMs,3));
  L.push('');
  L.push('--- pipeline ---');
  L.push('masterΔ='+nf(D.md,2)+'mm  rmΔ='+nf(D.rd,2)+'mm  ikΔ='+nf(D.ikd,2)+'mm');
  L.push('target→body='+nf(D.tgt,1)+'cm  ground='+(D.rayHit?D.rayHit.n+'@'+nf(D.rayHit.y,3):'NONE'));
  L.push('vInt='+nf(D.vInt)+' vActSmooth='+nf(D.vActS));
  try{
    L.push('fsm='+fsmState+' char='+charState+' mode='+masterMode);
    L.push('KIN='+debugKinCount+' DYN='+debugDynCount);
    let m=0;for(const r of refs)m+=(typeof safeMass==='function'?safeMass(r.agg.body):1);
    L.push('mass='+m.toFixed(1)+'kg');
  }catch(_){}
  try{
    if(typeof RMIK!=='undefined'&&RMIK.state){
      const S=RMIK.state;
      L.push('');
      L.push('--- RMIK ---');
      L.push('anim='+S.currentAnim+' profiles='+S.profiles.size+' balance='+S.balanceState);
      L.push('standing='+nf(S.standingS,2)+' ikAuth='+nf(S.ikAuth,2)+' gaitCycle='+nf(S.gaitCycle,2));
      for(const [k,p] of S.profiles)
        L.push('  '+k+': ampL='+nf(p.swingAmpL,3)+' ampR='+nf(p.swingAmpR,3)+
          ' offL='+nf(p.restAnkleOffsetL,3)+' gnd='+nf(p.restGroundY,3));
    }
  }catch(_){}
  L.push('');
  L.push('--- log tail ---');
  for(const l of ring.slice(-180))L.push(l);
  const u=URL.createObjectURL(new Blob([L.join(NL)],{type:'text/plain'}));
  const a=document.createElement('a');a.href=u;a.download='ragdoll_diag.txt';a.click();
  setTimeout(()=>URL.revokeObjectURL(u),150);
  say('perf','отчёт сохранён ('+L.length+' строк)');
}

/* ── стадии ──────────────────────────────────────────────────────────── */
function stage(id,state,txt){
  const e=$(id);if(!e)return;
  e.className='st '+state;
  const i=e.querySelector('i'),s=e.querySelector('s');
  if(i)i.textContent=state==='ok'?'✔':state==='bad'?'✖':state==='warn'?'▲':'●';
  if(s)s.textContent=txt;
}

/* ── замер раз в кадр ────────────────────────────────────────────────── */
let uiTick=0;
function measure(){
  lastRayN=rayN;lastRayMs=rayMs;
  if(rayMs>peakRayMs)peakRayMs=rayMs;
  rayN=0;rayMs=0;D.frames++;

  const h=hashStatics();
  if(!haveSig||h!==sig){sig=h;haveSig=true;collectStatics();applyPointerSkip();}
  applyWindow();

  if(typeof engine==='undefined'||!engine)return;
  const dt=Math.min(.05,engine.getDeltaTime()/1000);

  const mf=masterFeet();
  if(mf&&D.prevMaster)D.md=distMM(D.prevMaster,mf);
  D.prevMaster=mf;

  if(typeof masterMesh!=='undefined'&&masterMesh){
    const p=masterMesh.position;
    if(D.prevPos)D.vAct=Math.hypot(p.x-D.prevPos.x,p.z-D.prevPos.z)/Math.max(dt,1e-4);
    D.prevPos=p.clone();
    D.vActS+=(D.vAct-D.vActS)*(1-Math.exp(-dt/0.28));
  }
  D.vInt=(typeof controllerSpeedCur!=='undefined')?controllerSpeedCur:0;

  const down=(typeof isDownState==='function')&&isDownState();
  const getup=(typeof fsmState!=='undefined'&&fsmState===FSM.GETUP);
  const calib=(typeof RMIK!=='undefined'&&RMIK.state&&RMIK.state.pending);
  if(D.vInt>.5&&D.vActS<.2&&!down&&!getup&&!calib)D.mismatchMs+=dt*1000;else D.mismatchMs=0;

  let err=0,cnt=0;
  if(typeof refs!=='undefined'&&typeof getRMTarget==='function'){
    for(const r of refs){
      if(r.kind!=='foot')continue;
      const t=getRMTarget(r);if(!t)continue;
      err+=BABYLON.Vector3.Distance(t.pos,r.mesh.getAbsolutePosition());cnt++;
    }
  }
  D.tgt=cnt?err/cnt*100:0;

  const f=rmFeet();
  if(f&&rawPick){
    const ray=new BABYLON.Ray(new BABYLON.Vector3(f.L.x,f.L.y+1.2,f.L.z),new BABYLON.Vector3(0,-1,0),5);
    const hit=rawPick.call(sc,ray,m=>m.isPickable&&!m.isChar);
    D.rayHit=(hit&&hit.hit)?{n:hit.pickedMesh.name,y:hit.pickedPoint.y}:null;
  }

  if(++uiTick%5===0)render();
  const now=performance.now();
  if(CFG.trace&&now-D.lastTrace>CFG.traceHz*1000){D.lastTrace=now;trace();}
}

function trace(){
  const S=(typeof RMIK!=='undefined')?RMIK.state:null;
  say('diag','masterΔ='+nf(D.md,2)+'mm rmΔ='+nf(D.rd,2)+'mm ikΔ='+nf(D.ikd,2)+
    'mm tgt='+nf(D.tgt,1)+'cm ray='+(D.rayHit?D.rayHit.n:'—')+
    ' | v int='+nf(D.vInt)+' act='+nf(D.vActS)+
    ' | '+((typeof charState!=='undefined')?charState:'—'),3);
  say('perf','ray '+lastRayN+' вызовов / '+nf(lastRayMs,2)+'мс · pickable '+activeN+'/'+totalN+
    ' · окно '+(CFG.winOn?'вкл':'выкл'),3);
  if(D.mismatchMs>800){
    say('diag','СКОРОСТЬ: intended '+nf(D.vInt)+' но факт '+nf(D.vActS)+
      ' держится '+(D.mismatchMs/1000).toFixed(1)+'с — мастер не двигается',1);
    D.mismatchMs=0;
  }
  if(S&&S.pending)say('cal',S.pending.key+' '+S.pending.frames+'/'+S.pending.max,3);
}

function render(){
  if(typeof engine==='undefined'||!engine)return;
  const S=(typeof RMIK!=='undefined')?RMIK.state:null;
  const loaded=(typeof refs!=='undefined')&&refs.length>0;
  const cs=(typeof charState!=='undefined')?charState:'—';
  const down=(typeof isDownState==='function')&&isDownState();
  const getup=(typeof fsmState!=='undefined'&&fsmState===FSM.GETUP);
  const fps=Math.round(engine.getFps());
  const set=(id,v,cls)=>{const e=$(id);if(e){e.textContent=v;if(cls!==undefined)e.className=cls;}};

  set('pfFrame',nf(engine.getDeltaTime(),1)+'ms · '+fps+'fps','cy');
  set('pfN',String(lastRayN));
  set('pfMs',nf(lastRayMs,2),lastRayMs>4?'am':'gr');
  set('pfPeak',nf(peakRayMs,2),peakRayMs>6?'am':'');
  set('pfPick',activeN+' / '+totalN,activeN<20?'gr':'am');
  set('pfFroz',String(frozenN));
  set('pfMd',nf(D.md,2),'cy');
  set('pfRd',nf(D.rd,2),'cy');
  set('pfId',nf(D.ikd,2),'cy');
  set('perf',fps+' fps');

  const led=$('pfLed');
  if(led)led.className='d'+(lastRayMs>6?' b':lastRayMs>3?' w':'');

  if(!loaded){for(let i=0;i<6;i++)stage('p'+i,'idle','нет модели');return;}

  const moving=(cs==='WALKING'||cs==='RUNNING');
  if(moving&&D.md<.05)stage('p0','warn','Δ'+nf(D.md,2)+'мм — нет шага');
  else stage('p0','ok','Δ'+nf(D.md,2)+'мм');

  stage('p1',(typeof responseMaster!=='undefined'&&responseMaster)?'ok':'bad','Δ'+nf(D.rd,2)+'мм');

  if(!S)stage('p2','bad','RMIK нет');
  else if($('ikOn')&&!$('ikOn').checked)stage('p2','idle','выключен');
  else if(down)stage('p2','idle','рагдолл');
  else if(getup)stage('p2','warn','вставание');
  else if(S.pending)stage('p2','warn','калибровка');
  else if(!S.profiles.size)stage('p2','warn','нет профиля');
  else stage('p2',D.ikd>.02?'ok':'idle','Δ'+nf(D.ikd,2)+'мм');

  if(down||getup)stage('p3','idle',nf(D.tgt,1)+'см (физика)');
  else stage('p3',D.tgt<6?'ok':D.tgt<20?'warn':'bad',nf(D.tgt,1)+'см');

  if(!D.rayHit)stage('p4','bad','нет пола');
  else if(/col_|hull_|master|response|rmik/i.test(D.rayHit.n))stage('p4','bad','свой меш');
  else stage('p4','ok',D.rayHit.n+' y'+nf(D.rayHit.y,2));

  if(!S)stage('p5','bad','—');
  else if(S.pending)stage('p5','warn',S.pending.key+' '+S.pending.frames+'/'+S.pending.max);
  else if(S.profiles.size)stage('p5','ok',S.profiles.size+' проф');
  else stage('p5','warn','0 профилей');

  const ids=['p0','p1','p2','p3','p4','p5'];
  const bad=ids.filter(i=>$(i)&&$(i).className.indexOf('bad')>=0).length;
  const wrn=ids.filter(i=>$(i)&&$(i).className.indexOf('warn')>=0).length;
  const dl=$('dgLed');if(dl)dl.className='led'+(bad?' bad':wrn?' warn':'');

  set('vInt',nf(D.vInt));
  set('vAct',nf(D.vActS),(D.mismatchMs>800)?'bad':'hi');
  set('vFed',S?nf(Math.hypot(S.rootVelS.x,S.rootVelS.z)):'—');
  set('vIk',S?nf(Math.hypot(S.rootVel.x,S.rootVel.z)):'—');
  set('vCS',cs+'/'+((typeof masterMode!=='undefined')?masterMode:'—'));
  if(S&&S.pending){
    const c=S.pending;
    set('vSwing',nf(c.L.maxA-c.L.minA,4),(c.L.maxA-c.L.minA)<.005?'bad':'ok');
    set('vGnd',nf(c.L.minG,3));
    const bar=$('calBar');if(bar)bar.style.width=(c.frames/c.max*100).toFixed(0)+'%';
  }
  const tg=$('tg');
  if(tg&&!tg.onclick)tg.onclick=()=>{
    document.body.classList.toggle('dgmin');
    tg.textContent=document.body.classList.contains('dgmin')?'▸':'▾';
  };
  const ex=$('dgExport');if(ex&&!ex.onclick)ex.onclick=exportReport;
  const ll=$('logLvl');
  if(ll&&!ll.onchange)ll.onchange=()=>{
    CFG.level=parseInt(ll.value,10);
    const p=$('pfLvl');if(p)p.value=String(CFG.level);
  };
}

/* ── установка ───────────────────────────────────────────────────────── */
function install(){
  if(typeof scene==='undefined'||!scene||!scene.onBeforeRenderObservable)return false;
  sc=scene;
  applyPointerSkip();
  if(!wrapped){
    rawPick=sc.pickWithRay;
    sc.pickWithRay=function(ray,pred,fast){
      const t0=performance.now();
      const r=rawPick.call(this,ray,pred,fast);
      rayMs+=performance.now()-t0;rayN++;
      return r;
    };
    wrapped=true;
  }
  sc.onBeforeRenderObservable.add(measure);
  say('perf','активно · окно '+CFG.winR.toFixed(1)+'м · freeze · skipPointer · снимки поз клонируются',2);
  return true;
}
if(!install()){
  const iv=setInterval(()=>{if(install())clearInterval(iv);},200);
  setTimeout(()=>clearInterval(iv),20000);
}
})();