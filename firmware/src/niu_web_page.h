// The phone remote: one self-contained page (inline CSS and JS, no external file, font or library), served by the
// control server at GET / (niu_net.cpp). README "手机网页遥控".
//
// It drives the robot through the existing endpoints only: GET /status (1 Hz), POST /off, POST /cmd. No pairing and
// no token (2026-12-19): the driving commands it sends are open on the LAN (niu_cmd_access.h); each /cmd carries the
// marker header X-NiuNiu, which a foreign web page cannot add cross-origin. A token an older page left in localStorage
// is deleted on load, and a #k=... fragment from an old pairing link is dropped from the address.
//
// Safety: the stick sends `cmd` every 150 ms while touched, `cmd 0 0` for 0.6 s after release and every 0.5 s while
// running; the run is started as `run lease`, which the board ends (stop, back to the stand) 3 s after the last `cmd`.
// Hidden page / pagehide sends `stop`. The board's own 1 s command timeout zeroes the speed first.
// 踢球 sends `kick` (enabled in STAND only); while it plays the stick sends nothing and 卸力 stays live.
//
// tools/niuniu_web_mock.py serves this same text (between the NIUWEB markers) against a simulated board.

#pragma once

namespace niu {

constexpr char kWebPage[] = R"NIUWEB(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes"><meta name="theme-color" content="#1d2430">
<link rel="icon" href="data:,"><title>NiuNiu 遥控</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;overflow:hidden;overscroll-behavior:none;background:#1d2430;color:#eef1f5;
font:15px/1.3 -apple-system,"PingFang SC","Noto Sans CJK SC","Microsoft YaHei",sans-serif;
-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;touch-action:manipulation}
#app{display:flex;flex-direction:column;height:100%;padding:8px 10px calc(84px + env(safe-area-inset-bottom)) 10px;gap:8px}
#strip{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}
.chip{background:#2a3342;border-radius:8px;padding:4px 6px;min-height:40px}
.chip b{display:block;font-size:11px;font-weight:400;color:#9aa6b8}
.chip span{font-size:16px;font-weight:600;white-space:nowrap}
.bad{color:#ff6b6b}.ok{color:#6be38b}.warn{color:#ffd166}
#conn{display:none;background:#b3261e;color:#fff;border-radius:8px;padding:6px 8px;font-size:14px}
#msg{min-height:38px;max-height:58px;overflow:hidden;background:#11161e;border-radius:8px;padding:5px 8px;font-size:14px}
#msg small{color:#9aa6b8}
#btns{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
button{font:inherit;border:0;border-radius:12px;color:#fff;touch-action:manipulation}
#btns button{height:58px;font-size:20px;font-weight:700;background:#3b4a63}
#btns button:active,#lim button:active{filter:brightness(1.3)}
#bStand{background:#2f6fb1!important}#bRun{background:#2f8f4e!important}#bStop{background:#9a6a12!important}
#lim{display:grid;grid-template-columns:auto repeat(4,1fr);gap:6px;align-items:center}
#lim i{font-style:normal;color:#9aa6b8;font-size:13px}
#lim button{height:42px;background:#2a3342;font-size:16px}
#lim button.on{background:#e8eef7;color:#1d2430;font-weight:700}
#kickrow{display:flex;gap:8px;align-items:center}
#bKick{height:46px;min-width:96px;background:#7a4bb0;font-size:18px;font-weight:700}
#bKick:disabled{opacity:.35}
#kickrow span{font-size:12px;color:#9aa6b8;line-height:1.25}
#padbox{flex:1;min-height:150px;display:flex;align-items:center;justify-content:center;position:relative}
#pad{position:relative;border-radius:50%;background:radial-gradient(circle,#2f3a4d 0,#253042 70%);border:2px solid #3e4b61;
touch-action:none}
#pad:before{content:"";position:absolute;left:50%;top:6%;bottom:6%;border-left:1px dashed #4b5a73}
#pad:after{content:"";position:absolute;top:50%;left:6%;right:6%;border-top:1px dashed #4b5a73}
#knob{position:absolute;width:30%;height:30%;left:35%;top:35%;border-radius:50%;background:#e8eef7;opacity:.9;
pointer-events:none;box-shadow:0 2px 10px #0008}
#pad.live{border-color:#6be38b}
.lab{position:absolute;font-size:12px;color:#9aa6b8;pointer-events:none}
#cmdline{text-align:center;font-size:14px;color:#c9d2df;min-height:18px}
#bOff{position:fixed;left:10px;right:10px;bottom:calc(8px + env(safe-area-inset-bottom));height:68px;background:#d0342c;
font-size:26px;font-weight:800;letter-spacing:4px;box-shadow:0 -2px 12px #0006;z-index:5}
#bOff:active{background:#ff4a3d}
</style></head><body>
<div id="app">
<div id="strip">
<div class="chip"><b>模式</b><span id="sMode">…</span></div>
<div class="chip"><b>故障</b><span id="sFault">…</span></div>
<div class="chip"><b>电池（舵机）</b><span id="sVolt">…</span></div>
<div class="chip"><b>倾斜 十字/整体</b><span id="sTilt">…</span></div>
<div class="chip"><b>WiFi</b><span id="sWifi">…</span></div>
<div class="chip"><b>记录</b><span id="sRec">…</span></div>
</div>
<div id="conn">连接断开：机器人 1 s 内速度归零，3 s 内自动停下回到站立（用本页开始的行走）。</div>
<div id="msg">正在连接…</div>
<div id="btns"><button id="bStand">站立</button><button id="bRun">行走</button><button id="bStop">停止</button></div>
<div id="lim"><i>限速</i><button data-v="0.06">0.06</button><button data-v="0.12">0.12</button><button data-v="0.18">0.18</button><button data-v="0.22">0.22</button></div>
<div id="kickrow"><button id="bKick" disabled>踢球</button><span>只在站立时可用：球的边缘放在左前脚正前方 1–5 cm，左右偏差 ±1.5 cm 以内</span></div>
<div id="padbox"><div id="pad"><div id="knob"></div>
<span class="lab" style="top:8%;left:50%;transform:translateX(-50%)">前进</span>
<span class="lab" style="bottom:8%;left:50%;transform:translateX(-50%)">后退</span>
<span class="lab" style="left:7%;top:50%;transform:translateY(-50%)">左转</span>
<span class="lab" style="right:7%;top:50%;transform:translateY(-50%)">右转</span></div></div>
<div id="cmdline">摇杆：按住发送，松手归零</div>
</div>
<button id="bOff">卸 力</button>
<script>
"use strict";
const $=id=>document.getElementById(id);
const VX_MIN=-0.06,WZ_MAX=0.40;
// ---- no pairing: forget what an older page stored ----
try{localStorage.removeItem("niuniu_token");}catch(e){}
const dropHash=()=>{if(location.hash)history.replaceState(null,"",location.pathname);};
dropHash();window.addEventListener("hashchange",dropHash);
// ---- requests ----
function timed(url,opt,ms){
  const ac=new AbortController();const t=setTimeout(()=>ac.abort(),ms);
  return fetch(url,Object.assign({signal:ac.signal,cache:"no-store"},opt)).finally(()=>clearTimeout(t));
}
async function post(line,o){
  o=o||{};
  let r,d;
  try{r=await timed("/cmd",{method:"POST",body:line,headers:{"X-NiuNiu":"page"},keepalive:!!o.keepalive},o.ms||1500);
    d=await r.json();}catch(e){return{ok:false,code:0,text:"no connection"};}
  return{ok:!!d.ok,code:r.status,text:d.text||d.error||String(r.status)};
}
const ZH=[["no connection","连不上机器人（WiFi？）"],
["calibration incomplete","标定没做完"],["joint range too small","关节行程不够（calib show）"],
["not all six servos answer","不是六个舵机都在回答：检查线和电池"],["no IMU","IMU 没有数据"],
["battery low","电池电压低（< 6.8 V）：先充电"],
["not upright","机身没摆正（侧躺、翻倒或倾斜太大）：行走要先 站立 站稳；倒了就扶正再试"],
["not at the stand pose","还没站好：有关节不在行走范围内，等站立完成，或 卸力 后重新 站立"],
["gyro bias","陀螺零偏还没测到：让机器人静止 1 秒"],["policy was not trained","固件里的策略不对（IMU 位置）"],
["torque on: send off first","舵机正上力：先 卸力"],["fault latched","有保护触发过：先按 卸力 清除，再 站立"],
["stand first","先按 站立"],["wait for the stand","等起立/停下过渡结束"],["running: use stop","正在行走：先按 停止"],
["beyond its limit","有条腿转得太远：用手把它拨回接近竖直再试"],["waist beyond its travel","腰部超出舵机行程"],
["joint not read","有关节没读到"],["OTA in progress","正在无线升级"],["sweep","正在台架扫描（已停止）"],
["control loop did not answer","主循环没有回应"],["needs niuniu.py","这个命令只能用电脑上的 niuniu.py"],
["kick already playing","正在踢球"],["kicking: wait or stop","正在踢球：等它做完，或按 停止"],
["wind-up is beyond","后摆角度超出左前腿限位：kick set windup 调小"],["kick angle is beyond","踢出角度超出左前腿限位：kick set kick 调小"],
["weight-shift pose is beyond","重心转移姿态超出关节限位：调小 yaw/pitch/FR/RL/RR"],
["kick parameter out of bounds","踢球参数超出允许范围（kick show / kick bounds）"],
["X-NiuNiu","请求少了 X-NiuNiu 头（只有本页能遥控）"],["no token provisioned","这个命令只能用电脑上的 niuniu.py"]];
function zh(t){for(const[k,v]of ZH)if(t.indexOf(k)>=0)return v;return"";}
function show(r,what){
  const z=r.ok?"":zh(r.text);
  const norec=r.ok&&/NOT recorded/.test(r.text)?'<span class="warn">（这次没有记录：先 卸力 再 站立）</span>':"";
  $("msg").innerHTML=(r.ok?'<span class="ok">✓ '+what+'</span>'+norec:'<span class="bad">✗ '+what+"被拒绝："+(z||"")+"</span>")+
    "<br><small>"+esc(r.text)+"</small>";
}
const esc=s=>String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
// ---- status ----
const MODE={off:"卸力",jog:"点动",stand_ramp:"起立中",stand:"站立",run:"行走",stop_ramp:"停下中",fault:"故障",sweep:"台架扫描",kick:"踢球"};
const KPH={shift:"·移重心",wind:"·后摆",strike:"·踢出",return:"·收腿",unshift:"·回正",stop_leg:"·停止收腿",stop_shift:"·停止回正"};
const FAULT={none:"无",tilt:"倾斜过大",servo_lost:"舵机丢失",low_volt:"电压低",overrun:"周期超时",imu_stale:"IMU 停更",
bad_value:"数值异常",torque_write:"上力失败",remote_off:"远程卸力"};
let st={},lastOk=0;
async function poll(){
  try{const r=await timed("/status",{},1500);const d=await r.json();st=d;lastOk=Date.now();
    if($("msg").textContent==="正在连接…")$("msg").textContent="已连接：先按 站立";render();}catch(e){}
}
function set(id,text,cls){const e=$(id);e.textContent=text;e.className=cls||"";}
function render(){
  const m=st.mode||"?";set("sMode",(MODE[m]||m)+(st.lease?" ·手机":"")+(m==="kick"&&st.kick?(KPH[st.kick.phase]||""):""),
    m==="fault"?"bad":m==="run"||m==="kick"?"ok":m==="off"?"warn":"");
  $("bKick").disabled=m!=="stand";
  const f=st.fault||"none";set("sFault",(FAULT[f]||f)+(st.fault_joint>=0&&f!=="none"?" "+["腰yaw","腰pitch","FL","FR","RL","RR"][st.fault_joint]:""),f==="none"?"ok":"bad");
  const v=st.servos?st.servos.volt_min:0;set("sVolt",v>0?v.toFixed(1)+" V":"—",v>0&&v<6.8?"bad":v>0&&v<7.2?"warn":"ok");
  const im=st.imu||{};set("sTilt",im.ok?Math.round(im.tilt_deg)+"° / "+Math.round(im.mid_tilt_deg!=null?im.mid_tilt_deg:im.tilt_deg)+"°":"—",
    im.tilt_deg>45?"bad":im.tilt_deg>20?"warn":"");
  const db=/(-\d+)dBm/.exec(st.net||"");set("sWifi",db?db[1]+" dBm":(st.net||"—").split(" ")[0],db&&+db[1]<-75?"warn":"");
  const lg=st.log||{};set("sRec",lg.recording?"记录中":lg.saving?"保存中":lg.full?"已满":"未记录",lg.recording?"ok":lg.full?"bad":"");
}
setInterval(()=>{if(!document.hidden)poll();},1000);
setInterval(()=>{const lost=Date.now()-lastOk>2500;$("conn").style.display=lost&&lastOk?"block":"none";},300);
// ---- buttons ----
async function act(line,what){
  $("msg").textContent=what+"…";const r=await post(line);show(r,what);poll();
}
$("bStand").onclick=()=>act("stand","站立");
$("bRun").onclick=()=>act("run lease","行走");
$("bStop").onclick=()=>{stickUp();act("stop","停止");};
$("bKick").onclick=()=>{stickUp();act("kick","踢球");};
$("bOff").addEventListener("pointerdown",async e=>{
  e.preventDefault();stickUp();$("msg").textContent="卸力…";
  try{const r=await timed("/off",{method:"POST"},1500);const d=await r.json();show({ok:!!d.ok,text:d.text||""},"卸力");}
  catch(err){show({ok:false,text:"no connection"},"卸力");}
  poll();
});
let limit=0.06;
document.querySelectorAll("#lim button").forEach(b=>b.onclick=()=>{limit=+b.dataset.v;
  document.querySelectorAll("#lim button").forEach(x=>x.classList.toggle("on",x===b));});
document.querySelector('#lim button[data-v="0.06"]').classList.add("on");
// ---- stick ----
const pad=$("pad"),knob=$("knob");
let sx=0,sy=0,active=false,pid=null,zeroUntil=0,lastSent=0,busy=false,pending=null;
function sizePad(){const b=$("padbox");const s=Math.max(120,Math.min(b.clientWidth,b.clientHeight)-8);
  pad.style.width=pad.style.height=s+"px";}
window.addEventListener("resize",sizePad);sizePad();
function stickAt(e){
  const r=pad.getBoundingClientRect(),R=r.width/2;
  let x=(e.clientX-r.left-R)/R,y=-(e.clientY-r.top-R)/R;const d=Math.hypot(x,y);if(d>1){x/=d;y/=d;}
  knob.style.left=(35+x*35)+"%";knob.style.top=(35-y*35)+"%";
  const dz=0.15,dd=Math.min(1,Math.hypot(x,y));const g=dd<dz?0:(dd-dz)/(1-dz)/(dd||1);
  sx=Math.abs(x*g)<0.08?0:x*g;sy=Math.abs(y*g)<0.08?0:y*g;
}
function want(){
  const vx=sy>=0?sy*limit:Math.max(VX_MIN,sy*Math.min(limit,-VX_MIN));const wz=-sx*WZ_MAX;
  return[Math.round(vx*1000)/1000,Math.round(wz*1000)/1000];
}
pad.addEventListener("pointerdown",e=>{e.preventDefault();try{pad.setPointerCapture(e.pointerId);}catch(err){}pid=e.pointerId;active=true;
  pad.classList.add("live");stickAt(e);tick(true);});
pad.addEventListener("pointermove",e=>{if(active&&e.pointerId===pid)stickAt(e);});
function stickUp(){if(!active)return;active=false;pid=null;sx=sy=0;pad.classList.remove("live");
  knob.style.left=knob.style.top="35%";zeroUntil=Date.now()+600;lastSent=0;tick(true);}
for(const ev of["pointerup","pointercancel","lostpointercapture"])pad.addEventListener(ev,e=>{if(e.pointerId===pid)stickUp();});
for(const ev of["contextmenu","gesturestart","touchmove"])document.addEventListener(ev,e=>e.preventDefault(),{passive:false});
function send(line){
  if(busy){pending=line;return;}
  busy=true;lastSent=Date.now();
  post(line,{ms:1000}).then(r=>{if(!r.ok)show(r,"速度指令");})
    .finally(()=>{busy=false;if(pending){const l=pending;pending=null;send(l);}});
}
function tick(now){
  const t=Date.now(),running=st.mode==="run";let line=null,per=0;
  if(active&&running){const[vx,wz]=want();line="cmd "+vx+" "+wz;per=150;
    $("cmdline").textContent="发送 vx "+vx.toFixed(2)+" m/s · 转向 "+wz.toFixed(2)+" rad/s";}
  else if(active){$("cmdline").textContent=st.mode==="kick"?"踢球中：摇杆不起作用":"先按 行走，摇杆才起作用";}
  else if(t<zeroUntil){line="cmd 0 0";per=150;$("cmdline").textContent="松手：速度归零";}
  else if(running&&!document.hidden){line="cmd 0 0";per=500;$("cmdline").textContent="原地踏步（速度 0）";}
  else $("cmdline").textContent="摇杆：按住发送，松手归零";
  if(line&&(now===true||t-lastSent>=per))send(line);
}
setInterval(tick,50);
// ---- leaving the page: stop (the board also stops a `run lease` 3 s after the last cmd) ----
function leave(){
  stickUp();
  if(lastOk&&(st.mode==="run"||st.mode==="stop_ramp"||st.mode==="kick"||Date.now()-lastOk>2500))post("stop",{keepalive:true,ms:1000});
}
document.addEventListener("visibilitychange",()=>{if(document.hidden)leave();else poll();});
window.addEventListener("pagehide",leave);
poll();
</script></body></html>
)NIUWEB";

}  // namespace niu
