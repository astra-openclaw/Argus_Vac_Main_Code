// Pure browser logic smoke checks. No serial or network access.
"use strict";
const assert=require("assert").strict;
const fs=require("fs"),path=require("path"),vm=require("vm");
const root=path.join(__dirname,"../argus_avoidance/v33/web");
const html=fs.readFileSync(path.join(root,"index.html"),"utf8");
const code=fs.readFileSync(path.join(root,"control.js"),"utf8");
const elements={};
const noop=()=>{};
const context=new Proxy({}, {get:()=>noop});
for(const match of html.matchAll(/ id="([^"]+)"/g)){
  elements[match[1]]={style:{},value:"3 m",options:[],events:{},setAttribute:noop,
    getBoundingClientRect:()=>({left:0,top:0,width:100,height:100}),
    setPointerCapture:noop,getContext:()=>context,
    addEventListener(event,fn){this.events[event]=fn;}};
}
elements.mode.value="manual";
elements.speed.value="35";
const sandbox={location:{protocol:"file:"},window:{events:{},addEventListener(name,fn){this.events[name]=fn;}},
  document:{getElementById:id=>elements[id],querySelectorAll:()=>[],addEventListener:noop},
  performance:{now:()=>100},setInterval:noop,setTimeout:noop,clearTimeout:noop,devicePixelRatio:1};
vm.createContext(sandbox);
vm.runInContext(code,sandbox);
assert.equal(elements.link.textContent,"Simulation");
assert.equal(elements.scanInfo.textContent,"464 returns");
assert.equal(String(sandbox.wheelMix(0,1,false)),"35,35");
assert.equal(String(sandbox.wheelMix(0,-1,true)),"0,0");
assert.equal(String(sandbox.wheelMix(1,0,false)),"35,-35");
const stick=elements.stick;
for(const event of ["pointerup","pointercancel","lostpointercapture"]){
  stick.onpointerdown({isPrimary:true,pointerId:1,clientX:50,clientY:0});
  assert.equal(vm.runInContext("active.wheels.join()",sandbox),"35,35");
  stick.events[event]({pointerId:1});
  assert.equal(vm.runInContext("active",sandbox),null);
}
for(const event of ["pagehide","orientationchange","touchcancel","pointerup","touchend"]){
  stick.onpointerdown({isPrimary:true,pointerId:1,clientX:50,clientY:0});
  sandbox.window.events[event]({pointerId:1,touches:[]});
  assert.equal(vm.runInContext("active",sandbox),null);
}
stick.onpointerdown({isPrimary:true,pointerId:1,clientX:50,clientY:0});
stick.events.contextmenu({preventDefault:noop});
assert.equal(vm.runInContext("active",sandbox),null);
elements.stop.onpointerdown();
assert.equal(elements.message.textContent,"Stopped");
console.log("PASS V3.3 raw scan display, input mixing, pointer release, capture loss and Stop");

vm.runInContext('update({simulation:false,mode:"stopped",available:[],navigation:{state:"PREVIEW"}})',sandbox);
for(const id of ["stop","mode","stick"]) assert.equal(elements[id].hidden,true);
sandbox.scan({source:"sectors",front:7.5,points:[[2.5,1.5,null],[7.5,1.4,null]]});
assert.equal(elements.scanInfo.textContent,"2 sectors");
console.log("PASS read-only preview hides motor controls and labels sector data");

vm.runInContext('update({simulation:false,drive_enabled:true,max_manual_percent:100,mode:"stopped",available:["manual"],navigation:{state:"READY"},stop_confirmed:true,development_enabled:true})',sandbox);
assert.equal(elements.development.disabled,false);
elements.speed.value="100";
elements.speed.oninput();
assert.equal(String(sandbox.wheelMix(0,1,false)),"100,100");
assert.equal(String(sandbox.wheelMix(1,0,false)),"100,-100");
assert.equal(String(sandbox.wheelMix(0,1,true)),"35,35");
elements.speed.value="0";
assert.equal(String(sandbox.wheelMix(0,1,false)),"0,0");
console.log("PASS manual speed, assisted limit and development availability");

assert.equal(/class\s*=\s*["'][^"']*\bmark\b[^"']*["']/.test(html),false);
for(const [angle,expectedX,expectedY] of [[0,0,-6],[90,6,0]]){
  const [x,y]=sandbox.polarPoint(angle,2,3);
  assert.ok(Math.abs(x-expectedX)<1e-9,`unexpected x at ${angle} degrees: ${x}`);
  assert.ok(Math.abs(y-expectedY)<1e-9,`unexpected y at ${angle} degrees: ${y}`);
}
console.log("PASS logo removed and scan coordinates clockwise from sensor zero");

assert(!html.includes("<h1>ARGUS"));
assert(html.includes('value="60">Native'));
let draws=0, clears=0, sizes=0, width=0, height=0;
Object.defineProperties(elements.scene,{
  width:{get:()=>width,set:v=>{width=v;sizes++;}},
  height:{get:()=>height,set:v=>{height=v;sizes++;}}
});
elements.scene.getContext=()=>({drawImage(){draws++;},clearRect(){clears++;}});
for(let i=0;i<5;i++)sandbox.presentFrame({naturalWidth:640,naturalHeight:480});
assert.equal(draws,5);
assert.equal(sizes,2);
assert.equal(clears,0);
sandbox.invalidateVideo();sandbox.invalidateVideo();
assert.equal(clears,1);
assert.equal(elements.cameraNote.hidden,false);
console.log("PASS persistent video surface, no per-frame resize and stale frame cleared");
