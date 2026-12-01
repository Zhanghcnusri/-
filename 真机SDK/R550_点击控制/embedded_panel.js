// Direct embedded view: driving requests stay on the original 18876 origin.
const centerOrigin='http://127.0.0.1:18879';
const allowedCenterOrigins=new Set([centerOrigin,'http://localhost:18879']);
let parentActive=false,parentActiveAt=-Infinity,focusGraceUntil=0,focusGraceTimer=null;
let activeCenterOrigin=centerOrigin;

pageActive=function(){return !document.hidden&&(document.hasFocus()||(parentActive&&performance.now()-parentActiveAt<2500)||performance.now()<focusGraceUntil)};
window.addEventListener('message',event=>{
 if(!allowedCenterOrigins.has(event.origin)||event.source!==window.parent)return;
 activeCenterOrigin=event.origin;
 if(event.data?.type==='center-focus'){
  const wasActive=parentActive;
  parentActive=Boolean(event.data.active);parentActiveAt=performance.now();
  if(parentActive){
   focusGraceUntil=0;
   if(focusGraceTimer!==null){clearTimeout(focusGraceTimer);focusGraceTimer=null;}
   gate();
  }else{
   if(wasActive&&focusGraceTimer===null){
    focusGraceUntil=performance.now()+400;
    focusGraceTimer=setTimeout(()=>{
     focusGraceTimer=null;
     if(!pageActive())leave();
    },400);
   }
   gate();
  }
 }
 if(event.data?.type==='center-estop')stop(true,true);
 if(event.data?.type==='center-stop')stop(false);
});
function notifyCenter(data){window.parent.postMessage(data,activeCenterOrigin)}
const standaloneRender=render;
render=function(s){standaloneRender(s);notifyCenter({type:'car-state',moving:Boolean(s.moving),estop:Boolean(localEmergency||s.estop_latched),phase:s.phase,navigation:s.navigation||null,
  navigation_ready:Boolean(s.navigation_available&&s.ready&&pageActive()&&!needsReset&&!localEmergency&&!submitting),
  navigation_in_place:s.navigation_in_place===true,navigation_peer_clearance_m:s.navigation_peer_clearance_m,
  feedback_ok:!needsReset&&!localEmergency&&!s.estop_latched&&!s.health&&s.phase!=='FAULT'&&s.guard_fresh&&s.odom_fresh,needs_reset:needsReset,recovering:needsReset&&!localEmergency&&!s.estop_latched&&s.phase!=='FAULT',message:s.health||s.reason})};
const standaloneOffline=offline;
offline=function(message){standaloneOffline(message);notifyCenter({type:'car-state',feedback_ok:false,needs_reset:true,message})};
const standaloneRememberEmergency=rememberEmergency;
rememberEmergency=function(value){standaloneRememberEmergency(value);notifyCenter({type:'car-emergency-state',latched:Boolean(value)})};
