// Same-origin parent can request only stop/estop, never move or reset.
window.addEventListener('message',event=>{
 if(event.origin!==location.origin||event.source!==window.parent)return;
 if(event.data?.type==='center-estop')stop(true,true);
 if(event.data?.type==='center-stop')stop(false);
});
// Mirror state to the parent without sending the SSH session token.
const centerOriginalRender=render;
render=function(s){centerOriginalRender(s);window.parent.postMessage({type:'car-state',moving:Boolean(s.moving),estop:Boolean(localEmergency||s.estop_latched),phase:s.phase,feedback_ok:!needsReset&&!localEmergency&&!s.estop_latched&&s.phase!=='FAULT'&&s.guard_fresh&&s.odom_fresh,needs_reset:needsReset,recovering:needsReset&&!localEmergency&&!s.estop_latched&&s.phase!=='FAULT',message:needsReset?'正在自动复核通信与停稳状态；手动紧停需手动解除。':(s.health||s.reason||'车辆反馈正常')},location.origin)};
const centerOriginalOffline=offline;
offline=function(message){centerOriginalOffline(message);window.parent.postMessage({type:'car-state',feedback_ok:false,needs_reset:true,message},location.origin)};
