// Resizing affects only the layout; it cannot submit movement or reset.
let controlWidthPercent=48, layoutDrag=false;
try{const saved=Number(localStorage.getItem('mocap-control-width-percent'));if(Number.isFinite(saved)&&saved>=28&&saved<=70)controlWidthPercent=saved;}catch(e){}
function layoutBounds(width){
 const usable=Math.max(1,width-34);
 const min=Math.max(28,380/usable*100),max=Math.min(70,(usable-360)/usable*100);
 return min<=max?{min,max,usable}:{min:48,max:48,usable};
}
function applyControlWidth(percent,save=true){
 const workspace=$('workspace'),width=workspace.getBoundingClientRect().width;
 const bounds=layoutBounds(width);
 controlWidthPercent=Math.max(bounds.min,Math.min(bounds.max,percent));
 workspace.style.setProperty('--control-width',Math.round(bounds.usable*controlWidthPercent/100)+'px');
 const divider=$('workspaceDivider');
 divider.setAttribute('aria-valuemin',String(Math.round(bounds.min)));
 divider.setAttribute('aria-valuemax',String(Math.round(bounds.max)));
 divider.setAttribute('aria-valuenow',String(Math.round(controlWidthPercent)));
 divider.setAttribute('aria-valuetext',`驾驶台约占 ${Math.round(controlWidthPercent)}%`);
 $('layoutRatio').textContent=`动捕 ${Math.round(100-controlWidthPercent)}% / 驾驶台 ${Math.round(controlWidthPercent)}%`;
 if(save){try{localStorage.setItem('mocap-control-width-percent',String(controlWidthPercent));}catch(e){}}
 if(latest)draw(latest);
}
function stopForLayout(){if(liveSession())centerStop(false);}
function beginLayoutDrag(event){
 if(event.button!==0)return;
 event.preventDefault();layoutDrag=true;
 $('workspaceDivider').setPointerCapture(event.pointerId);
 document.body.classList.add('resizing-workspace');
 stopForLayout();
}
function moveLayoutDrag(event){
 if(!layoutDrag)return;
 const rect=$('workspace').getBoundingClientRect(),bounds=layoutBounds(rect.width);
 applyControlWidth((rect.right-event.clientX)/bounds.usable*100);
}
function endLayoutDrag(event){
 if(!layoutDrag)return;layoutDrag=false;
 document.body.classList.remove('resizing-workspace');
 const divider=$('workspaceDivider');
 if(divider.hasPointerCapture(event.pointerId))divider.releasePointerCapture(event.pointerId);
}
const workspaceDivider=$('workspaceDivider');
workspaceDivider.addEventListener('pointerdown',beginLayoutDrag);
workspaceDivider.addEventListener('pointermove',moveLayoutDrag);
workspaceDivider.addEventListener('pointerup',endLayoutDrag);
workspaceDivider.addEventListener('pointercancel',endLayoutDrag);
workspaceDivider.addEventListener('lostpointercapture',()=>{layoutDrag=false;document.body.classList.remove('resizing-workspace');});
workspaceDivider.addEventListener('dblclick',()=>{stopForLayout();applyControlWidth(48);});
workspaceDivider.addEventListener('keydown',event=>{
 const bounds=layoutBounds($('workspace').getBoundingClientRect().width);
 const next={ArrowLeft:controlWidthPercent+3,ArrowRight:controlWidthPercent-3,Home:bounds.min,End:bounds.max,Enter:48}[event.key];
 if(next===undefined)return;event.preventDefault();stopForLayout();applyControlWidth(next);
});
for(const [id,width] of [['layoutMocap',32],['layoutBalanced',48],['layoutDriving',64]]){
 $(id).addEventListener('click',()=>{stopForLayout();applyControlWidth(width);});
}
window.addEventListener('resize',()=>applyControlWidth(controlWidthPercent,false));
applyControlWidth(controlWidthPercent,false);
