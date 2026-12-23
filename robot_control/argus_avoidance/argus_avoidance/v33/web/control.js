"use strict";
const $ = id => document.getElementById(id);
const file = location.protocol === "file:";
const direct = !file && document.documentElement.dataset.direct==="1";
let token = "", statusData = null, active = null, connected = false;
let frameUrl, capture, lastTime = 0, scanTime = 0, frames = 0, fps = 0, period = 0;
let slow = false, fastFrames = 0;
let simulated = file, pendingStop = false, polling = false;
const demo = {mode:"stopped",reason:"Simulation",simulation:true,epoch:1,
              navigation:{state:"SIMULATION"},available:["manual","assist"]};

async function api(path, data, timeout=600) {
  const abort = new AbortController(), timer = setTimeout(()=>abort.abort(), timeout);
  try {
    const response = await fetch(path,{method:data?"POST":"GET",cache:"no-store",
      headers:direct?{"X-Argus-Direct":"1","Content-Type":"application/json"}:{Authorization:"Bearer "+token,"Content-Type":"application/json"},
      body:data?JSON.stringify(data):undefined,signal:abort.signal});
    if (!response.ok) throw Error("Request failed "+response.status);
    return path.startsWith("/camera/")?{headers:response.headers,body:await response.blob()}:await response.json();
  } finally {clearTimeout(timer);}
}
function surface(canvas) {
  const box=canvas.getBoundingClientRect(), ratio=Math.min(devicePixelRatio||1,2);
  canvas.width=box.width*ratio;canvas.height=box.height*ratio;
  const ctx=canvas.getContext("2d");ctx.scale(ratio,ratio);
  return [ctx,box.width,box.height];
}
function scan(data) {
  const [ctx,w,h]=surface($("points")), radius=parseInt($("range").value);
  const r=Math.min(w,h)*.455, scale=r/radius;
  ctx.translate(w/2,h/2);
  ctx.strokeStyle="#414141";ctx.fillStyle="#999";ctx.font="10px monospace";
  for(let i=1;i<=3;i++){
    ctx.beginPath();ctx.arc(0,0,r*i/3,0,Math.PI*2);ctx.stroke();
    ctx.fillText(+(radius*i/3).toFixed(1)+" m",5,-r*i/3+11);
  }
  ctx.beginPath();ctx.moveTo(-r,0);ctx.lineTo(r,0);ctx.moveTo(0,-r);ctx.lineTo(0,r);ctx.stroke();
  ctx.fillStyle="#ff3535";
  for(const [angle,distance,quality] of data.points){
    if((!quality && data.source!=="sectors") || distance>radius || distance<.05) continue;
    const t=(angle-data.front)*Math.PI/180;
    ctx.fillRect(Math.sin(t)*distance*scale-1.3,-Math.cos(t)*distance*scale-1.3,2.6,2.6);
  }
  ctx.strokeStyle="#fff";ctx.lineWidth=1.5;
  ctx.beginPath();ctx.arc(0,0,Math.max(6,.18*scale),0,Math.PI*2);ctx.stroke();
  ctx.fillStyle="#fff";ctx.beginPath();ctx.moveTo(0,-6);ctx.lineTo(-4,4);ctx.lineTo(4,4);ctx.fill();
  $("lidarNote").hidden=true;scanTime=performance.now();
  $("scanInfo").textContent=data.points.length+(data.source==="sectors"?" sectors":" returns");
}
function demoScan(){
  const points=[];
  for(let i=0;i<480;i++){
    const t=i*Math.PI/240,x=Math.sin(t),y=Math.cos(t);
    if(i>=425 && i<=440) continue;
    const wall=Math.min(Math.abs((x<0?1.85:2.25)/x),Math.abs((y<0?1.28:2.05)/y));
    const d=(i>48&&i<85?1.12/x:wall)+.009*Math.sin(i*17);
    points.push([i*.75,d,1]);
  }
  scan({front:0,points});
}
function demoCamera(){
  const [g,w,h]=surface($("scene"));
  g.fillStyle="#212121";g.fillRect(0,0,w,h);
  g.strokeStyle="#555";g.lineWidth=1;
  const x=w*.5,y=h*.42;
  for(let i=-9;i<=9;i++){
    g.beginPath();g.moveTo(x+i*w/18,y);g.lineTo(x+i*w/4,h);g.stroke();
  }
  for(const f of [0,.04,.10,.19,.32,.5,.74]){
    g.beginPath();g.moveTo(0,y+f*(h-y));g.lineTo(w,y+f*(h-y));g.stroke();
  }
  g.strokeStyle="#aaa";g.strokeRect(w*.36,h*.19,w*.28,h*.6);
  g.fillStyle="#eee";g.textAlign="center";g.font="12px monospace";
  g.fillText("CAMERA TEST PATTERN",x,h*.5);
  $("cameraNote").hidden=true;$("videoInfo").textContent="Simulated";
}
let switching=false, stopUnknown=false, revision=0;
function update(s){
  connected=true;statusData=s;simulated=s.simulation;
  const preview=s.navigation.state==="PREVIEW", live=!!s.drive_enabled&&!simulated;
  $("stick").hidden=$("stop").hidden=$("mode").hidden=$("speedBox").hidden=preview;
  if(preview)$("points").setAttribute("aria-label","Nearest measured range per sector, forward up");
  $("link").textContent=simulated?"Simulation":preview?"Motor-off preview":live?"Manual · USB":"Drive locked";
  $("message").textContent=pendingStop?"Stopping…":stopUnknown?"Stop unconfirmed":
    switching?"Switching Wi-Fi…":preview?"Read-only · No motor controls":
    simulated?(active?"Simulated drive":"Drive simulated"):
    live?(s.stop_confirmed?"Stopped · Unassisted":s.reason):s.reason||"Drive locked";
  $("diag").textContent=["Mode   "+s.mode,"LiDAR  "+s.navigation.state,
    s.navigation.reason||s.reason,live?"Manual · No obstacle guard":"Output disabled"].join("\n");
  $("development").hidden=!s.development_enabled;
  $("development").disabled=!!active||pendingStop||stopUnknown||!s.stop_confirmed||switching;
  for(const opt of $("mode").options) opt.disabled=!s.available.includes(opt.value);
  $("stick").setAttribute("aria-disabled",switching||pendingStop||stopUnknown||!s.available.includes($("mode").value));
  if(simulated){demoCamera();demoScan();}
}
$("development").onclick=async()=>{
  if(active||switching||pendingStop||stopUnknown||!connected||!statusData?.stop_confirmed)return;
  if(!window.confirm("Disconnect Argus-Direct and join the saved Wi-Fi? Confirm via SSH within 120 seconds."))return;
  switching=true;revision++;update(statusData);
  $("networkNote").textContent="Switch requested. Confirm from your PC over SSH.";
  try{update(await api("/network/development",{},3000));}
  catch{$("networkNote").textContent="Switch unconfirmed. Check Wi-Fi and reconnect after rollback.";}
  finally{switching=false;poll();}
};
$("speed").oninput=()=>{
  if(active)stop();
  $("percent").textContent=$("speed").value+"%";
};
function offline(){
  connected=false;$("link").textContent="Disconnected";
  $("message").textContent="Drive locked";
  $("stick").setAttribute("aria-disabled","true");
  if(active) stop();
}
async function poll(){
  if(file) return;
  if((!direct&&!token)||polling||switching||pendingStop) return;
  const version=revision;
  polling=true;
  try{const state=await api("/state");if((direct||token)&&version===revision)update(state);}catch{if(version===revision)offline();}
  finally{polling=false;}
}
async function lidar(){
  if(connected && !simulated && !document.hidden){
    try{const data=await api("/points",null,250);if(connected)scan(data);}catch{}
  }
  setTimeout(lidar,80);
}
async function video(){
  const now=performance.now(), target=Number($("profile").value);
  if(connected&&!simulated&&!document.hidden){
    try{
      const limit=[1080,720,720,480][$("profile").selectedIndex];
      const res=await api("/camera/"+(slow?480:limit),null,450), grab=res.headers.get("X-Grab");
      const blob=res.body;
      const elapsed=performance.now()-now;
      if(elapsed>120){slow=true;fastFrames=0;}
      else if(slow && elapsed<45 && ++fastFrames>=60){slow=false;fastFrames=0;}
      if(connected && grab && grab!==capture && performance.now()-now<400){
        const url=URL.createObjectURL(blob),img=$("frame");
        img.src=url;
        try{await img.decode();}catch{URL.revokeObjectURL(url);throw Error("Frame decode failed");}
        if(performance.now()-now>=400){URL.revokeObjectURL(url);img.hidden=true;throw Error("Late frame");}
        if(frameUrl)URL.revokeObjectURL(frameUrl);
        frameUrl=url;capture=grab;lastTime=performance.now();
        img.hidden=false;$("cameraNote").hidden=true;
        frames++;
        if(lastTime-period>=1000){
          fps=Math.round(frames*1000/(lastTime-period));frames=0;period=lastTime;
        }
        $("videoInfo").textContent=img.naturalHeight+"p · "+fps+" fps";
      }
    }catch{}
  }
  setTimeout(video,Math.max(5,1000/target-(performance.now()-now)));
}
setInterval(()=>{
  const now=performance.now();
  if(!simulated && (!connected||now-lastTime>500)){
    $("frame").hidden=true;$("cameraNote").hidden=false;$("videoInfo").textContent="Unavailable";
  }
  if(!simulated && (!connected||now-scanTime>400)){
    $("points").width=$("points").width;$("lidarNote").hidden=false;$("scanInfo").textContent="Unavailable";
  }
},100);

function wheelMix(x,y,assisted){
  const left=y+x,right=y-x, limit=assisted?35:Math.min(statusData?.max_manual_percent??(file?100:35),Math.max(0,Number($("speed").value)||0)), k=limit/Math.max(1,Math.abs(left),Math.abs(right));
  return [left,right].map(v=>Math.round(Math.max(assisted?0:-limit,v*k)));
}
function move(e){
  if(!active||active.id!==e.pointerId)return;
  const box=$("stick").getBoundingClientRect(),r=box.width/2;
  let x=(e.clientX-box.left-r)/r,y=(box.top+r-e.clientY)/r;
  const len=Math.max(1,Math.hypot(x,y));x/=len;y/=len;
  $("knob").style.transform="translate("+x*r*.55+"px,"+(-y*r*.55)+"px)";
  active.wheels=wheelMix(x,y,active.mode==="assist");
}
async function drive(a){
  if(a!==active)return;
  try{
    const [l,r]=a.wheels;
    if(!simulated&&(!lastTime||performance.now()-lastTime>500))return stop();
    if(!file)await api("/drive",{session:a.session,seq:++a.seq,l,r},180);
    if(a===active)a.timer=setTimeout(()=>drive(a),80);
  }catch{if(a===active)stop();}
}
async function stop(){
  if(statusData?.navigation.state==="PREVIEW")return;
  if(active){clearTimeout(active.timer);const id=active.id;active=null;
    if($("stick").hasPointerCapture?.(id))$("stick").releasePointerCapture(id);
  }
  active=null;$("knob").style.transform="";
  if(file){$("message").textContent="Stopped";return;}
  if((!direct&&!token)||pendingStop)return;
  pendingStop=true;revision++;
  $("message").textContent="Stopping…";
  try{
    const reply=await api("/stop",{},800);
    if(!simulated && reply.stop_confirmed!==true)throw Error("Unconfirmed");
    stopUnknown=false;
    $("message").textContent="Stopped";
  }catch{stopUnknown=true;offline();$("message").textContent="Stop unconfirmed";}
  finally{pendingStop=false;poll();}
}
$("stick").onpointerdown=async e=>{
  const mode=$("mode").value;
  if(!connected||switching||stopUnknown||pendingStop||active||!e.isPrimary||!statusData.available.includes(mode))return;
  if(e.button>0||document.hidden)return;
  if(!simulated&&(!lastTime||performance.now()-lastTime>500)){ $("message").textContent="Waiting for video";return; }
  if(e.cancelable)e.preventDefault();
  try{$("stick").setPointerCapture(e.pointerId);}catch{return;}
  const a=active={id:e.pointerId,mode,seq:0};move(e);
  try{
    const reply=file?{}:await api("/"+mode+"/arm",{epoch:statusData.epoch},250);
    if(active!==a)return;
    a.session=reply.session;drive(a);
  }catch{if(active===a)stop();}
};
const stickTouch=$("stick");
function interruptTouch(){if(active)stop();}
stickTouch.onpointermove=e=>{
  if(active?.id!==e.pointerId)return;
  if(e.buttons===0)return interruptTouch();
  if(e.cancelable)e.preventDefault();
  move(e);
};
for(const name of ["contextmenu","selectstart","dragstart"]){
  stickTouch.addEventListener(name,e=>{e.preventDefault();interruptTouch();});
}
stickTouch.addEventListener("touchmove",e=>{if(e.cancelable)e.preventDefault();},{passive:false});
for(const name of ["pointerup","pointercancel"]){
  window.addEventListener(name,e=>{if(active?.id===e.pointerId)interruptTouch();},true);
}
window.addEventListener("touchend",e=>{if(!e.touches.length)interruptTouch();},true);
for(const name of ["touchcancel","pagehide","orientationchange","resize"])
  window.addEventListener(name,interruptTouch,true);
window.addEventListener("pointerdown",e=>{if(active&&active.id!==e.pointerId)interruptTouch();},true);
for(const event of ["pointerup","pointercancel","lostpointercapture"])
  $("stick").addEventListener(event,e=>{if(active?.id===e.pointerId)stop();});
$("stop").onpointerdown=stop;$("stop").onclick=e=>{if(!e.detail)stop();};
window.addEventListener("blur",()=>{if(active)stop();});
document.addEventListener("visibilitychange",()=>{if(document.hidden&&active)stop();});
$("mode").onchange=stop;
$("settings").onclick=()=>{if(active)stop();$("panel").showModal();};
$("unpair").onclick=async()=>{await stop();token="";$("panel").close();offline();if(!file)$("pair").showModal();};
$("login").onsubmit=async e=>{
  e.preventDefault();token=$("key").value.trim();$("key").value="";
  try{update(await api("/state"));$("pair").close();}
  catch{token="";$("error").textContent="Could not pair. Check the key and connection.";}
};
$("pair").oncancel=e=>e.preventDefault();
for(const button of document.querySelectorAll(".expand"))button.onclick=()=>{
  const large=button.closest("section").classList.toggle("large");
  document.querySelector("main").classList.toggle("focus",large);
  if(simulated){demoScan();demoCamera();}
};
$("range").onchange=()=>{if(simulated)demoScan();};
window.addEventListener("resize",()=>{if(simulated){demoCamera();demoScan();}});
if(file) update(demo);
else if(direct){
  $("unpair").hidden=true;
  $("pair").remove();
  poll();
}else $("pair").showModal();
setInterval(poll,450);lidar();video();
