// Fleet bindings are separate from mocap descriptions; IDs never route a
// command by index. The current verified control transport owns one vehicle.
let centerSession=null, centerSessionStamp=0, sessionBusy=false;
let connectNoticePending=false,connectNoticeAt=0;
let frameSessionKey='', rosterSignature='', changingSelection=false;
let carFeedback=null,carFeedbackAt=0;
let reconnectAttempts=0,nextReconnectAt=0,reconnectRequestBusy=false;
const centerModes=['fleet','single','1v1','3v3','5v5'];
let centerMode=null;
try{centerMode=localStorage.getItem('mocap-workspace-mode');}catch(e){}
if(!centerModes.includes(centerMode))centerMode=null;
$('mode').value=centerMode||'fleet';
function centerMessage(text){$('centerMessage').textContent=text;}
function liveSession(){return centerSession?.connected&&performance.now()-centerSessionStamp<2000;}
const directCarOrigin='http://127.0.0.1:18876';
function carMessage(data){$('carFrame').contentWindow?.postMessage(data,directCarOrigin)}
function storedEmergency(){try{return sessionStorage.getItem('r550-manual-estop')==='1'}catch(e){return false}}
async function centerCommand(command){
 if(!centerSession?.token)throw Error('车辆连接尚未就绪，请检查连接窗口。');
 const r=await fetch('/car/api/'+command,{method:'POST',headers:{'Content-Type':'application/json','Authorization':'Bearer '+centerSession.token},body:'{}',signal:AbortSignal.timeout(4000),keepalive:true});
 const result=await r.json();if(!r.ok)throw Error(result.error||'车辆请求未确认');return result;
}
async function centerStop(emergency=false){
 if(emergency){try{sessionStorage.setItem('r550-manual-estop','1')}catch(e){}}
 const frame=$('carFrame');
 carMessage({type:emergency?'center-estop':'center-stop'});
 try{await centerCommand(emergency?'estop':'stop');centerMessage(emergency?'已请求紧急停止并锁定当前已连接车辆。请观察小车确认停稳。':'已请求停车。切换目标不会自动继续动作。');}
 catch(e){centerMessage('停车请求未确认：'+e.message+' 请现场确认小车状态。');}
}
async function selectCenterBody(id){
 if(changingSelection||id===selected)return;
 changingSelection=true;
 // Invalidate old motion tickets before removing the old control view.
 if(liveSession())await centerStop(false);
 selected=id;$('bodySelect').value=String(id);
 if(latest)render(latest);else renderControl();
 changingSelection=false;
}
function renderRoster(){
 const registry=centerSession?.registry?.vehicles||[];
 const mode=centerMode||'fleet';
 const signature=JSON.stringify([mode,selected,liveSession(),registry,latest?.fresh,latest?.rigid_bodies.map(b=>[b.id,b.name,b.pose_valid])]);
 if(signature===rosterSignature)return;rosterSignature=signature;
 const n=mode==='single'?1:Number(mode[0]);
 const teams=mode==='single'?['A']:['A','B'];
 const slots=mode==='fleet'?registry.map(({team,slot})=>({team,slot})):teams.flatMap(team=>Array.from({length:n},(_,i)=>({team,slot:i+1})));
 const nodes=[];
 for(const {team,slot} of slots){
  const vehicle=registry.find(v=>v.team===team&&v.slot===slot);
  const bound=Boolean(vehicle&&Number.isInteger(vehicle.rigid_body_id));
  const button=document.createElement('button');button.type='button';button.className='fleet-slot'+(bound&&vehicle.rigid_body_id===selected?' selected':'')+(!vehicle?' empty':'');
  const title=document.createElement('strong');title.className=team==='A'?'team-a':'team-b';title.textContent=`${team}${slot} · ${vehicle?vehicle.name:'待配置'}`;
  const status=document.createElement('small');
  if(bound){const b=latest?.rigid_bodies.find(b=>b.id===vehicle.rigid_body_id&&b.name===vehicle.rigid_body_name);const tracked=latest?.fresh&&b?.pose_valid;
   const controlled=liveSession()&&vehicle.id===centerSession.vehicle_id;
   const control=controlled?'控制已连接':vehicle.control_enabled?'控制未连接':'仅动捕';
   status.textContent=`动捕 ${tracked?'有效':'未就绪'} · ${control}`;
   button.addEventListener('click',()=>selectCenterBody(vehicle.rigid_body_id));
  }else{status.textContent=vehicle?'待绑定刚体 · 待连接':'尚未绑定刚体与控制连接';button.disabled=true;}
  button.appendChild(title);button.appendChild(status);nodes.push(button);
 }
 $('fleetRoster').replaceChildren(...nodes);
}
function renderControl(){
 const vehicle=centerSession?.registry?.vehicles?.find(v=>Number.isInteger(v.rigid_body_id)&&v.rigid_body_id===selected);
 const bound=Boolean(vehicle&&vehicle.id===centerSession?.vehicle_id&&selected===centerSession?.rigid_body_id);
 const permitted=Boolean(bound&&(liveSession()||frameSessionKey));
 const frame=$('carFrame');
 const online=Boolean(bound&&liveSession()), connecting=Boolean(bound&&centerSession?.connecting);
 const feedbackFresh=carFeedback&&performance.now()-carFeedbackAt<4500;
 const feedbackOkay=Boolean(online&&feedbackFresh&&carFeedback.feedback_ok);
 $('controlLinkStatus').textContent=vehicle&&!bound?'仅动捕':online?(feedbackOkay?'车辆反馈正常':feedbackFresh?(carFeedback.recovering?'通信已恢复 · 自动复核中':'车辆反馈需复核'):'SSH 已连接 · 等待车辆反馈'):connecting?'正在连接小车…':'小车未连接';
 $('controlLinkStatus').className='car-link-status '+(feedbackOkay?'car-online':'car-offline');
 $('connectCar').hidden=!bound;
 $('connectCar').disabled=!bound||online||connecting;
 $('connectCar').textContent=online?'SSH 已登录 · 下方查看车辆反馈':connecting?'正在连接，请稍候…':'连接 / 重试连接小车';
 if(connectNoticePending){
  if(online){centerMessage('小车已连接，驾驶台正在复核车辆反馈。恢复后请重新点击方向，上次动作不会继续。');connectNoticePending=false;}
  else if(connecting){centerMessage(centerSession.connection_message||'正在使用本机加密账号连接小车…');}
  else if(performance.now()-connectNoticeAt>1500&&centerSession?.connection_message&&centerSession.connection_message!=='等待连接'){
   centerMessage('车辆暂未连接：'+centerSession.connection_message+'。可点击“连接 / 重试连接小车”。');connectNoticePending=false;
  }
 }
 if(permitted){
  $('controlTarget').textContent=`${vehicle.name} · ID ${selected} · ${vehicle.robot_ip}`;
  $('controlEmpty').hidden=true;frame.hidden=false;frame.style.display='block';
  const key=centerSession.token?vehicle.id+':'+centerSession.token:frameSessionKey;
  if(frameSessionKey!==key){frameSessionKey=key;carFeedback=null;frame.src=directCarOrigin+'/embedded#token='+encodeURIComponent(centerSession.token)+(storedEmergency()?'&estop=1':'');}
 }else{
  frame.hidden=true;frame.style.display='none';$('controlEmpty').hidden=false;
  $('controlTarget').textContent=vehicle?`${vehicle.name} · ID ${selected} · ${vehicle.robot_ip}`:`刚体 ID ${selected} · 仅动捕查看`;
  $('controlEmpty').textContent=bound?('车辆连接：'+(centerSession?.connection_message||'等待连接')+'。可在连接窗口输入密码，或用已保存账号重试。'):'此目标尚未绑定可用控制连接。可以查看动捕位置，不能向当前小车发送此目标的运动指令。';
  if(frameSessionKey){frame.src='about:blank';frameSessionKey='';carFeedback=null;}
 }
}
$('connectCar').addEventListener('click',async()=>{
 try{if(liveSession()){centerMessage('小车已连接，无需重复连接。');return;}
  if(selected!==centerSession?.rigid_body_id)return;
  if(!centerSession?.connect_key)throw Error('本机连接服务未就绪');
  if(centerSession.connecting)return;
  const r=await fetch('/api/connect',{method:'POST',headers:{'Authorization':'Bearer '+centerSession.connect_key},signal:AbortSignal.timeout(2000)});
  if(!r.ok)throw Error('连接请求未通过');connectNoticePending=true;connectNoticeAt=performance.now();centerMessage('已提交连接请求，正在读取本机加密账号…');
 }catch(e){centerMessage(e.message);}
});
const centerMocapRender=render;
window.addEventListener('message',event=>{
 if(event.origin!==directCarOrigin||event.source!==$('carFrame').contentWindow)return;
 if(event.data?.type==='car-emergency-state'){try{if(event.data.latched)sessionStorage.setItem('r550-manual-estop','1');else sessionStorage.removeItem('r550-manual-estop')}catch(e){};return;}
 if(event.data?.type!=='car-state')return;
 carFeedback=event.data;carFeedbackAt=performance.now();renderControl();
});
render=function(s){centerMocapRender(s);renderRoster();renderControl();};
// Replace the original selector with a guarded selection transition.
const bodySelector=$('bodySelect'),bodySelectorClone=bodySelector.cloneNode(true);
bodySelector.replaceWith(bodySelectorClone);
$('bodySelect').addEventListener('change',event=>{const next=Number(event.target.value);event.target.value=String(selected);selectCenterBody(next);});
$('mode').addEventListener('change',async()=>{
 if(liveSession())await centerStop(false);
 centerMode=$('mode').value;try{localStorage.setItem('mocap-workspace-mode',centerMode);}catch(e){}
 renderRoster();
});
$('centerEstop').addEventListener('click',()=>centerStop(true));
document.addEventListener('keydown',event=>{if(event.code==='Space'||event.code==='Escape'){event.preventDefault();if(!event.repeat)centerStop(true);}});
window.addEventListener('pagehide',()=>{if(centerSession?.token)fetch('/car/api/stop',{method:'POST',headers:{'Content-Type':'application/json','Authorization':'Bearer '+centerSession.token},body:'{}',keepalive:true}).catch(()=>{});});
async function pollSession(){
 if(sessionBusy)return;sessionBusy=true;
 try{const r=await fetch('/api/session',{cache:'no-store',signal:AbortSignal.timeout(1500)});if(!r.ok)throw Error(r.status);centerSession=await r.json();if(!centerMode){const mode=centerSession.registry?.default_mode;centerMode=centerModes.includes(mode)?mode:'fleet';$('mode').value=centerMode;}centerSessionStamp=performance.now();renderRoster();renderControl();await retrySavedConnection();}
 catch(e){if(performance.now()-centerSessionStamp>2000){renderControl();renderRoster();}}
 finally{sessionBusy=false;}
}
async function retrySavedConnection(){
 if(centerSession?.connected){reconnectAttempts=0;nextReconnectAt=0;return;}
 if(document.hidden||selected!==centerSession?.rigid_body_id||!centerSession?.connect_key||centerSession.connecting||reconnectRequestBusy)return;
 // Authentication/identity errors need correction; network failures can retry.
 if(/密码认证失败|解密|主机指纹|未确认小车身份|请输入.*密码/.test(centerSession.connection_message||''))return;
 const now=performance.now();
 if(!nextReconnectAt){nextReconnectAt=now+3000;return;}
 if(now<nextReconnectAt)return;
 reconnectRequestBusy=true;reconnectAttempts++;
 nextReconnectAt=now+Math.min(30000,3000*2**Math.min(reconnectAttempts,4));
 try{
  const r=await fetch('/api/connect',{method:'POST',headers:{'Authorization':'Bearer '+centerSession.connect_key},signal:AbortSignal.timeout(2000)});
  if(!r.ok)throw Error('连接请求未通过');
  connectNoticePending=true;connectNoticeAt=performance.now();centerMessage('正在自动重连小车（第 '+reconnectAttempts+' 次）…恢复后需重新点击方向。');
 }catch(e){centerMessage('自动重连尚未成功，将继续重试：'+e.message);}
 finally{reconnectRequestBusy=false;}
}
setInterval(pollSession,500);setInterval(()=>{if(performance.now()-centerSessionStamp>2000)renderControl();},250);pollSession();
setInterval(()=>carMessage({type:'center-focus',active:!document.hidden&&document.hasFocus()}),500);
