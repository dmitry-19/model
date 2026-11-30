/* 20-fall.js — COM-баланс как ШТРАФ к стабильности, а не её владелец.
   Единственный владелец переменной stability — 07-reactions (физические удары).
   Здесь мы только ДОБАВЛЯЕМ дрен, когда COM выходит за полигон опоры,
   и валим персонажа при полном дренаже. Никакого присваивания — только вычитание.
   Это убирает конфликт двух хозяев одной переменной (баг из теста M13). */
(function(){
'use strict';
var DRAIN_FALL=2.5;   // стабильности/сек при FALLING — COM далеко за опорой
var DRAIN_REC =0.3;   // стабильности/сек при RECOVER  — COM у самой границы
if(typeof RMIK==='undefined'){console.warn('[fall] RMIK не найден');return;}
var _apply=RMIK.apply;
RMIK.apply=function(dt){
_apply.call(this,dt);
var S=RMIK.state;
if(!S||!S.loaded)return;
if(typeof fsmState==='undefined'||fsmState!==FSM.CONTROL)return;
if(S.pending||S.batch)return;
if(typeof stability==='undefined')return;
if(typeof enterFalling!=='function')return;
/* Только штраф. НЕ перезаписываем, чтобы не стирать дрен от ударов. */
if(S.balanceState==='FALLING'){
stability=Math.max(0,stability-DRAIN_FALL*dt);
}else if(S.balanceState==='RECOVER'){
stability=Math.max(0,stability-DRAIN_REC*dt);
}
/* Единая точка падения по стабильности. */
if(stability<=0){
console.log('[fall] COM вне опоры, стабильность исчерпана → рагдолл');
enterFalling(typeof KNOCKDOWN_PRELIM!=='undefined'?KNOCKDOWN_PRELIM:0.3);
}
};
console.log('[fall] COM-баланс → штраф стабильности (владелец 07)');
})();