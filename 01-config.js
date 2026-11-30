const GROUND_Y=0;
const D2R=Math.PI/180;
const FIXED_STEP=1/60, MAX_SUBSTEPS=2, MAX_LIN_VEL=30;
const ANG_DRAG=0.25, LIN_DRAG=0.12;
const PD_POS_GAIN=30, PD_POS_DAMP=2.0, PD_POS_MAXV=12, PD_POS_BLEND=15;
const PD_ROT_GAIN=25, PD_ROT_DAMP=2.0, PD_ROT_MAXW=8,  PD_ROT_BLEND=15;
const SETTLE_TIME=1.5, GROUNDED_HOLD=1.2, GETUP_TIMEOUT=1.5, GETUP_BLEND_TIME=1.0;
const KNOCKDOWN_PRELIM=0.3, LEG_BROKEN_HEALTH=0.5;
const GRACE_TIME_MS=2000;
const MIN_IMPACT_J_BAT=20, MIN_IMPACT_J_BALL=25, MAX_IMPACTS_PER_SEC=12;
const J_SCALE=55;
const THREAT_J_CHAIN=100;
const THREAT_J_GLOBAL=400;
const MAX_IMPULSE_DV=9.0;
const STABILITY_FALL_THRESHOLD=0.12;
const STABILITY_RECOVER=1.2;
const STABILITY_GETUP_RECOVER=0.6;
const FOOT_GROUND_THRESHOLD=0.25;
const GROUND_CONTACT_MS=400;
const MIN_J_FOR_FALL_CHECK=25;
const STIFF_PD_THRESH=0.3;
const STIFF_LIMIT_SCALE=0.4;
const STIFF_ANG_DAMP_SCALE=1.6;
const STIFF_LIN_DAMP_SCALE=1.2;
const LIMIT_HYST_ENTER=0.1;
const LIMIT_HYST_EXIT=0.15;
const READBACK_PD_THRESH=0.35;
const HAND_ROUTE_TO_LOWERARM=true;
const PD_RAMP_DOWN_RATE=3.5;
const PD_RAMP_UP_MIN_TAU=0.55;
const REACTIVE_HOLD_MS=600;
const RM_SMOOTH_TAU=0.08;
const READBACK_IMPULSE_BASE=0.28;
const READBACK_IMPULSE_MAX=0.62;
const READBACK_HIT_WINDOW_MS=450;
const FALL_UP_CLAMP=0.12;
const FALL_H_SCALE=0.8;
const FALL_TRANSITION_TIME=0.35;
const FALL_MIN_GRAVITY=0.15;
const COM_LEASH_RATE=4.0;
const GETUP_COM_RATE=4.0;
const STUCK_TIME_DETECT=0.4;
const STUCK_TIME_FORCE=2.0;
const STUCK_FACTOR_MIN=0.2;
const WALL_CONTACT_MS=200;
const STUCK_DYN_TIME_MS=1500;
const STUCK_DYN_NEAR_M=0.5;
const STUCK_PD_BOOST=1.8;
const FORCE_KIN_DIST=3.0;
const MAX_KIN_VEL=15.0;
const RETURN_DIST=0.45;
const RETURN_SPEED=1.8;
const RETURN_CTRL_MIN=0.4;
const RETURN_SETTLED_DIST_MULT=1.75;
const RETURN_SETTLED_SPEED=1.25;
const RETURN_SETTLED_MIN_AGE_MS=850;
const AUTO_RETURN_MS=4500;
const KIN_COOLDOWN_MS=450;
const KIN_EASE_DEFAULT=0.10;
const KIN_EASE_FOOT=0.08;
const KIN_EASE_GETUP=1.2;
const KIN_EASE_RETURN=0.45;
const KIN_EASE_RETURN_MIN=0.30;
const KIN_EASE_RETURN_DIST_GAIN=0.35;
const KIN_EASE_STUCK_RETURN=0.85;
const LONG_DYNAMIC_PD_BOOST=1.45;
const LONG_DYNAMIC_DIST_MULT=1.8;
const GROUND_IMPACT_MIN_VY=2.0;
const GROUND_IMPACT_J_K=0.3;
const MOVE_ACCEL_RATE=6.0;
/* ===== WALL: статические коллайдеры + реальные контакты ===== */
const WALL_MIN_SPEED=1.2;
const WALL_HIT_COOLDOWN_MS=350;
const WALL_RESTITUTION=0.22;
const WALL_MAX_DV=2.5;
const WALL_RADIUS_K=0.5;
const WALL_PRESS_SPEED_MULT=3;
const MASTER_BODY_RADIUS=0.22;
const MASTER_BLOCK_SPEED_K=0.35;
const CHAIN_NAMES=['HEAD','ARM_L','ARM_R','TORSO','THIGH_L','CALF_L','FOOT_L','THIGH_R','CALF_R','FOOT_R'];
const P={
walkSpeed:3,
posForce:1,
rotForce:1,
damp:0.7,
gravity:9.81,
limbK:0.9,
healRate:0.08,
extraImpulse:0.45
};
const CHAINS={
HEAD:{bones:[/^head$/i,/^head_leaf$/i,/^neck_01$/i],pdMin:.35,holdTime:.25,recTau:.5,postTau:2,primaryOffsetK:.55,primaryAxis:'hitPerp'},
ARM_L:{bones:[/^clavicle_l$/i,/^upperarm_l$/i,/^lowerarm_l$/i,/^hand_l$/i],pdMin:.18,holdTime:.5,recTau:.6,postTau:2.5,primaryOffsetK:.9,primaryAxis:'hitPerp'},
ARM_R:{bones:[/^clavicle_r$/i,/^upperarm_r$/i,/^lowerarm_r$/i,/^hand_r$/i],pdMin:.18,holdTime:.5,recTau:.6,postTau:2.5,primaryOffsetK:.9,primaryAxis:'hitPerp'},
THIGH_L:{bones:[/^thigh_l$/i],pdMin:.25,holdTime:.4,recTau:.6,postTau:2,primaryOffsetK:.7,primaryAxis:'hitPerp'},
CALF_L:{bones:[/^calf_l$/i],pdMin:.28,holdTime:.35,recTau:.7,postTau:2.5,primaryOffsetK:.9,primaryAxis:'localX'},
FOOT_L:{bones:[/^foot_l$/i,/^ball_l$/i],pdMin:.22,holdTime:.3,recTau:.5,postTau:1.5,primaryOffsetK:1,primaryAxis:'hitDir'},
THIGH_R:{bones:[/^thigh_r$/i],pdMin:.25,holdTime:.4,recTau:.6,postTau:2,primaryOffsetK:.7,primaryAxis:'hitPerp'},
CALF_R:{bones:[/^calf_r$/i],pdMin:.28,holdTime:.35,recTau:.7,postTau:2.5,primaryOffsetK:.9,primaryAxis:'localX'},
FOOT_R:{bones:[/^foot_r$/i,/^ball_r$/i],pdMin:.22,holdTime:.3,recTau:.5,postTau:1.5,primaryOffsetK:1,primaryAxis:'hitDir'},
TORSO:{bones:[/^pelvis$/i,/^spine_01$/i,/^spine_02$/i,/^spine_03$/i],pdMin:.2,holdTime:.5,recTau:.6,postTau:3,primaryOffsetK:.5,primaryAxis:'hitDir'},
};
const COMPENSATION={
LEG_L:{TORSO:{a:.55,ax:'towardHit'},HEAD:{a:.45,ax:'hitPerp'},ARM_L:{a:.55,ax:'hitPerp'},ARM_R:{a:.55,ax:'negHitPerp'},THIGH_R:{a:.35,ax:'hitPerp'}},
LEG_R:{TORSO:{a:.55,ax:'towardHit'},HEAD:{a:.45,ax:'negHitPerp'},ARM_L:{a:.55,ax:'negHitPerp'},ARM_R:{a:.55,ax:'hitPerp'},THIGH_L:{a:.35,ax:'negHitPerp'}},
CALF_L:{TORSO:{a:.40,ax:'towardHit'},HEAD:{a:.35,ax:'hitPerp'},ARM_L:{a:.45,ax:'hitPerp'},ARM_R:{a:.45,ax:'negHitPerp'},THIGH_L:{a:.40,ax:'localX'}},
CALF_R:{TORSO:{a:.40,ax:'towardHit'},HEAD:{a:.35,ax:'negHitPerp'},ARM_L:{a:.45,ax:'negHitPerp'},ARM_R:{a:.45,ax:'hitPerp'},THIGH_R:{a:.40,ax:'localX'}},
FOOT_L:{TORSO:{a:.45,ax:'towardHit'},HEAD:{a:.35,ax:'hitPerp'},ARM_L:{a:.50,ax:'hitPerp'},ARM_R:{a:.50,ax:'negHitPerp'}},
FOOT_R:{TORSO:{a:.45,ax:'towardHit'},HEAD:{a:.35,ax:'negHitPerp'},ARM_L:{a:.50,ax:'negHitPerp'},ARM_R:{a:.50,ax:'hitPerp'}},
ARM_L:{TORSO:{a:.40,ax:'awayFromHit'},HEAD:{a:.35,ax:'towardHit'},ARM_R:{a:.45,ax:'localY'}},
ARM_R:{TORSO:{a:.40,ax:'awayFromHit'},HEAD:{a:.35,ax:'towardHit'},ARM_L:{a:.45,ax:'localY'}},
HEAD:{TORSO:{a:.35,ax:'awayFromHit'},ARM_L:{a:.30,ax:'hitPerp'},ARM_R:{a:.30,ax:'negHitPerp'},THIGH_L:{a:.20,ax:'localX'},THIGH_R:{a:.20,ax:'localX'}},
TORSO:{HEAD:{a:.55,ax:'towardHit'},ARM_L:{a:.60,ax:'localZ'},ARM_R:{a:.60,ax:'localZ'},THIGH_L:{a:.35,ax:'localX'},THIGH_R:{a:.35,ax:'localX'}},
};
const GROUPS=[
{name:'pelvis',bones:['pelvis'],kind:'pelvis',mass:14},
{name:'lower_back',bones:['spine_01'],kind:'spine',mass:8},
{name:'chest',bones:['spine_02','spine_03'],kind:'spine',mass:10},
{name:'clavicle_l',bones:['clavicle_l'],kind:'clavicle',mass:2},
{name:'clavicle_r',bones:['clavicle_r'],kind:'clavicle',mass:2},
{name:'neck',bones:['neck_01'],kind:'neck',mass:2},
{name:'head',bones:['head','head_leaf'],kind:'head',mass:5},
{name:'upperarm_l',bones:['upperarm_l'],kind:'arm',mass:4},
{name:'lowerarm_l',bones:['lowerarm_l'],kind:'arm',mass:3},
{name:'hand_l',bones:['hand_l'],kind:'hand',mass:1.5},
{name:'upperarm_r',bones:['upperarm_r'],kind:'arm',mass:4},
{name:'lowerarm_r',bones:['lowerarm_r'],kind:'arm',mass:3},
{name:'hand_r',bones:['hand_r'],kind:'hand',mass:1.5},
{name:'thigh_l',bones:['thigh_l'],kind:'leg',mass:8},
{name:'calf_l',bones:['calf_l'],kind:'leg',mass:4},
{name:'foot_l',bones:['foot_l','ball_l'],kind:'foot',mass:2},
{name:'thigh_r',bones:['thigh_r'],kind:'leg',mass:8},
{name:'calf_r',bones:['calf_r'],kind:'leg',mass:4},
{name:'foot_r',bones:['foot_r','ball_r'],kind:'foot',mass:2}
];
const CG={HEAD:1,TORSO:2,LARM:4,RARM:8,LLEG:16,RLEG:32,GROUND:64};
const CM={HEAD:CG.GROUND,TORSO:CG.GROUND,LARM:CG.GROUND,RARM:CG.GROUND,LLEG:CG.GROUND,RLEG:CG.GROUND,GROUND:~0};
const FSM={SETTLE:'SETTLE',CONTROL:'CONTROL',FALLING:'FALLING',GROUNDED:'GROUNDED',GETUP:'GETUP'};