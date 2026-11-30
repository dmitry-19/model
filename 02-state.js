let engine=null, scene=null, camera=null, havokInstance=null;
let canvas=null;

const staticBodyMap=new Map();
let groundBody=null, ground=null;
const walls=[], wallGeo=[], wallConstraints=[];

let skinnedMesh=null, skeletonRef=null;
let refs=[], constraints=[];
const boneToRef=new Map(), boneToMasterBone=new Map(), restLocalMatrix=new Map(), linkedNodeMap=new Map();
let rootRef=null, syncBoneOrder=[], syncObserver=null, meshBindWorldMatrix=null;

let masterMesh=null, masterSkeleton=null, LM=null;
let masterRestQuat=new Map(), masterBoneOrder=[], masterAnimBones=[];
let curGroup=null, animWorldQ=new Map(), walkPhase=0, masterBobY=0;
let charState='IDLE', groundedMaster=true, masterFallVel=0, masterYaw=0;
let prevMasterPos=null;
const controllerVel=new BABYLON.Vector3(0,0,0);
let ampCur=0, masterWallLastHit=0, controllerSpeedCur=0;
let masterGroups={idle:null,walk:null,run:null,fall:null}, masterMode='procedural';

let responseMaster=null;
const refByMasterBone=new Map();
let rmBoneOrder=[];

const slaveBodyMap=new Map();
let dragState=null, controlAccum=0, simTime=0, impactQueue=[];
const recentImpactTimes=[], preStepVelocities=new Map(), proximityCooldown=new Map();
const _stiffState=new Map();
const _sc=new BABYLON.Vector3(), _ro=new BABYLON.Quaternion(), _po=new BABYLON.Vector3();
let fallBlend=0;
let lastGlobalWallImpactAt=0, lastGlobalWallImpactJ=0;
const UP=new BABYLON.Vector3(0,1,0);

let fsmState=FSM.SETTLE, fsmTimer=SETTLE_TIME, controlLevel=0, getupBlend=0, getupCanStand=true, _bothLegsWarned=false;
let stability=1.0;
let impactIgnoreUntil=0;

const keys=new Set();
const perf={physMs:0,syncMs:0};
const legInjury={L:'OK',R:'OK'};
let debugHeadDelta=0, debugKinCount=0, debugDynCount=0, debugReadbackCount=0, debugStuckCount=0;
const collisionStats={events:0,impacts:0,self:0,ground:0};

let batMesh=null,batAgg=null,batStateDrag=false,batPlaneNormal=null,batPlanePoint=null;
let ballMesh=null,ballAgg=null,ballHomingActive=false;
const ballHoming={speed:16,startedAt:0,durationMs:3500};

let logEl=null;