const activations=[];

function _pruneActivations(now){for(let i=activations.length-1;i>=0;i--)if(activations[i].until<=now)activations.splice(i,1);}

function requestActivation(list,ms,reason){
  if(!list||!list.length)return;const now=performance.now();
  for(const a of activations){if(a.reason===reason){for(const r of list)a.refs.add(r);a.until=Math.max(a.until,now+ms);return;}}
  activations.push({refs:new Set(list),until:now+ms,reason});
  if(activations.length>96)activations.shift();
}

function isActivated(ref,now){for(const a of activations)if(a.until>now&&a.refs.has(ref))return true;return false;}
function activationReason(ref,now){for(const a of activations)if(a.until>now&&a.refs.has(ref))return a.reason;return null;}
function clearActivations(){activations.length=0;}

function activatedChains(now){const s=new Set();for(const a of activations){if(a.until<=now)continue;for(const r of a.refs)if(r.rmBone)s.add(boneChainName(r.rmBone.name));}return s;}

function scopeRefsForJ(ref,J){
  if(!ref)return[];
  if(J>=THREAT_J_GLOBAL)return refs.slice();
  if(J>=THREAT_J_CHAIN)return refsOfChain(chainOfRef(ref));
  return [ref];
}