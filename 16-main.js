function setupInputHandlers(canvasEl){
window.addEventListener('keydown',e=>{if(e.target&&/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;keys.add(e.code);});
window.addEventListener('keyup',e=>keys.delete(e.code));
canvasEl.addEventListener('pointerdown',e=>{
if(e.button!==0)return;
if(batMesh&&batMesh.isPickable){
const pb=scene.pick(scene.pointerX,scene.pointerY,m=>m===batMesh);
if(pb&&pb.hit){
camera.detachControl();batStateDrag=true;
batPlaneNormal=camera.getForwardRay().direction.clone().normalize();
batPlanePoint=batMesh.getAbsolutePosition().clone();
e.preventDefault();return;
}
}
if(typeof stickMesh!=='undefined'&&stickMesh&&stickMesh.isPickable&&!stickDrag){
const ps=scene.pick(scene.pointerX,scene.pointerY,m=>m===stickMesh);
if(ps&&ps.hit&&ps.pickedPoint){
startStickDrag(ps.pickedPoint);
e.preventDefault();return;
}
}
if(typeof stickDrag!=='undefined'&&stickDrag)return;
if(dragState)return;
const pick=scene.pick(scene.pointerX,scene.pointerY,m=>(m.name.startsWith('col_')||m.name.startsWith('hull_'))&&m.isEnabled());
if(!pick||!pick.hit||!pick.pickedPoint)return;
const ref=refs.find(r=>r.mesh===pick.pickedMesh);if(!ref)return;
e.preventDefault();camera.detachControl();
const invW=BABYLON.Matrix.Invert(ref.mesh.getWorldMatrix());
dragState={ref,planeNormal:camera.getForwardRay().direction.clone().normalize(),planePoint:pick.pickedPoint.clone(),
targetPoint:pick.pickedPoint.clone(),grabLocal:BABYLON.Vector3.TransformCoordinates(pick.pickedPoint,invW),
baseEmissive:(ref.mesh.material&&ref.mesh.material.emissiveColor)?ref.mesh.material.emissiveColor.clone():new BABYLON.Color3(0,0,0)};
try{ref.mesh.material.emissiveColor=new BABYLON.Color3(.9,.45,.1);}catch(_){}
requestActivation(scopeRefsForJ(ref,THREAT_J_GLOBAL),1500,'drag');wakeAll();
});
window.addEventListener('pointerup',()=>{
const wb=batStateDrag;batStateDrag=false;
const ws=(typeof stickDrag!=='undefined')&&stickDrag;if(ws)endStickDrag();
if(dragState)endDrag();
if((wb||ws)&&!dragState)camera.attachControl(canvas,true);
});
}
async function boot(){
canvas=document.getElementById('c');
engine=new BABYLON.Engine(canvas,true,{stencil:true,preserveDrawingBuffer:true});
scene=new BABYLON.Scene(engine);
scene.useRightHandedSystem=true;
scene.clearColor=new BABYLON.Color4(.05,.06,.10,1);
camera=new BABYLON.ArcRotateCamera('camera',-Math.PI/2,Math.PI/2.7,6,new BABYLON.Vector3(0,1,0),scene);
camera.attachControl(canvas,true);camera.lowerRadiusLimit=2;camera.upperRadiusLimit=25;
new BABYLON.HemisphericLight('h',new BABYLON.Vector3(0,1,0),scene).intensity=.65;
const sun=new BABYLON.DirectionalLight('sun',new BABYLON.Vector3(-1,-1.4,-1),scene);sun.intensity=.8;
havokInstance=await HavokPhysics();
scene.enablePhysics(new BABYLON.Vector3(0,-P.gravity,0),new BABYLON.HavokPlugin(true,havokInstance));
try{scene.getPhysicsEngine().setTimeStep(1/60);}catch(_){}
initWorld();
setupInputHandlers(canvas);
bindUI();
if(typeof RMIK!=='undefined'&&RMIK.bindUI)RMIK.bindUI();
engine.runRenderLoop(()=>{
const dt=clampF(engine.getDeltaTime()/1000,1/240,1/15);
updateDragSpring(dt);
updateBatDrag(dt);
updateBallHoming();
if(typeof updateToolDrag==='function')updateToolDrag(dt);
cacheVelocitiesBeforeStep();
/* Упреждение: тела переходят в DYN ДО контакта, чтобы солвер обменял импульс. */
if(typeof checkAnticipation==='function')checkAnticipation();
scene.render();
detectImpacts();
});
window.addEventListener('resize',()=>engine.resize());
}
boot().catch(err=>{console.error('[boot]',err);});