"use strict";
const $=id=>document.getElementById(id), all=x=>[...document.querySelectorAll(x)];
const raw=(x,n=2)=>Math.abs(x)<.5*10**(-n)?(0).toFixed(n):Number(x).toFixed(n);
const deg=x=>x*180/Math.PI, txt=(id,v)=>{if($(id).textContent!==String(v))$(id).textContent=v;};
const client=globalThis.crypto?.randomUUID?.() || "app-"+Date.now();
let state=null,seq=0,received=0,generation=0,historyRows=[],lastFrame=-1,fetching=false,lastTime=0;
let down=new Set(),rotation=null,viewTimer=null,heightTimer=0,noticeTime=0,nextHeight=0,mode="balance";
let fetchingCamera=false, pendingCamera=null, camera=null,localHeightUntil=0;
const ranges=[$("velocity"),$("turn"),$("height")];
const axes=["左 217","左 117","左轮","右 217","右 117","右轮"];
$("motors").innerHTML=axes.map(name=>'<div><div><span>'+name+'</span><b>—</b></div><div class="rail"><i></i></div></div>').join("");
const motorBars=all("#motors>div");
function sliders(){
  for(const x of ranges)x.style.setProperty("--pct",100*(+x.value-x.min)/(x.max-x.min)+"%");
  txt("vout",raw($("velocity").value)+" m/s");txt("wout",$("turn").value+" °/s");txt("hout",$("height").value+" mm");
}
function notice(msg,error=false,duration=1700){
  noticeTime=performance.now()+duration;txt("notice",msg);
  $("notice").hidden=!msg;$("notice").classList.toggle("error",error);
}
async function send(path,body,keepalive=false){
  const result=await fetch(path,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body),keepalive,signal:AbortSignal.timeout(1600)});
  if(!result.ok)throw new Error("HTTP "+result.status);
  return result.json();
}
function clearKeys(){down.clear();all("[data-key]").forEach(b=>b.classList.remove("active"))}
function offline(){
  clearKeys();$("online").className="online err";txt("net","连接中断");
  notice("本地仿真连接中断，运动键已清空",true,1500);
}
function cmd(action,data={},keep=false){
  return send("/command",{action,client,seq:++seq,run:generation,...data},keep).catch(offline);
}
function trigger(action,program="none"){
  if(!state)return;
  if(action!=="push"){clearKeys();clearTimeout(heightTimer)}
  if(action==="reset"){
    notice("正在重建模型…",false,1200);
    $("height").value=200;sliders();
    return cmd(action,{profile:$("mass").value,gas:+$("gas").value,mode,program,scenario:$("env").value,
                       vmc:$("control").value!=="lqr",transfer:$("control").value==="transfer",
                       compliant:$("tire").value==="soft",native:$("tire").value==="native"});
  }
  if(action==="stop")notice("已撤去电机力矩，按 T 复位",true);
  if(action==="brake"&&!state.stopped)notice("运动指令归零，继续保持姿态");
  if(action==="push")notice("沿机身前向施加 8 N，持续 0.1 s");
  return cmd(action);
}
function blocked(){return !state||state.stopped||state.paused||state.busy||state.trial_phase==="running"||state.error||performance.now()-received>800;}
function drive(){
  if(blocked())return;
  const v=(+down.has("w")-down.has("s"))*(+$("velocity").value);
  const w=(+down.has("a")-down.has("d"))*(+$("turn").value)*Math.PI/180;
  cmd("drive",{v,w});
}
function setHeight(h){
  if(blocked())return;
  $("height").value=Math.min(260,Math.max(170,h));
  sliders();localHeightUntil=performance.now()+550;
  cmd("height",{height:+$("height").value});
}
function key(k,on){
  const el=document.querySelector('[data-key="'+k+'"]');
  if(!el||down.has(k)===on)return;
  if(on&&(el.disabled||blocked()))return;
  el.classList.toggle("active",on);
  on?down.add(k):down.delete(k);
  if("qe".includes(k)){
    if(on){setHeight(+$("height").value+(k==="e"?1:-1));nextHeight=performance.now()+210}
  }else drive();
}
function release(){
  const moving=down.size>0||state?.requested_mps||state?.requested_rps||state?.trial_phase==="running";
  clearKeys();rotation=null;
  if(moving)cmd("brake",{},true);
}
setInterval(()=>{
  if(!down.size)return;
  if(blocked()){release();return;}
  if([...down].some(k=>"wasd".includes(k)))drive();
  const h=+down.has("e")-down.has("q");
  if(h&&performance.now()>=nextHeight)setHeight(+$("height").value+2*h);
},75);
document.addEventListener("keydown",e=>{
  if(e.metaKey||e.altKey||e.ctrlKey||e.isComposing)return;
  const k=e.key.toLowerCase();
  if(e.target.tagName==="SELECT"&&k!=="x"&&k!==" ")return;
  if(!["w","s","a","d","q","e","t","x"," "].includes(k))return;
  e.preventDefault();
  if(e.repeat)return;
  if(k===" ")trigger("brake");else if(k==="x")trigger("stop");
  else if(k==="t")trigger("reset");else key(k,true);
});
document.addEventListener("keyup",e=>{
  const k=e.key.toLowerCase();if(down.has(k)){e.preventDefault();key(k,false)}
});
for(const b of all("[data-key]")){
  b.addEventListener("pointerdown",e=>{
    if(e.button!==0)return;
    e.preventDefault();b.setPointerCapture(e.pointerId);key(b.dataset.key,true);
  });
  for(const n of ["pointerup","pointercancel","lostpointercapture"])b.addEventListener(n,()=>key(b.dataset.key,false));
  b.addEventListener("contextmenu",e=>e.preventDefault());
}
window.addEventListener("blur",release);window.addEventListener("pagehide",release);
document.addEventListener("visibilitychange",()=>{if(document.hidden)release()});
for(const action of ["stop","reset","push","brake"])$(action).onclick=()=>trigger(action);
$("pause").onclick=()=>trigger(state?.paused?"play":"pause");
$("trialGo").onclick=()=>{
  if(state?.trial_phase==="running")return trigger("brake");
  $("trialGo").blur();
  if(!state?.sim2real)$("plotType").value="diff";
  trigger("reset",$("trial").value);
};
$("trial").onchange=()=>$("trial").blur();
for(const m of all("[data-mode]"))m.onclick=()=>{if(m.dataset.mode!==mode){mode=m.dataset.mode;trigger("reset")}};
for(const param of ["mass","gas","env","control","tire"])$(param).onchange=()=>{$(param).blur();trigger("reset")};
$("plotType").onchange=()=>{$("plotType").blur();draw()};
for(const el of ranges)el.oninput=()=>{
  sliders();
  if(el.id==="height"){
    localHeightUntil=performance.now()+600;
    clearTimeout(heightTimer);
    heightTimer=setTimeout(()=>setHeight(+el.value),25);
  }
};
$("full").onclick=async()=>{
  try{
    if(document.fullscreenElement)await document.exitFullscreen();
    else await $("viewport").requestFullscreen();
  }catch{notice("当前窗口不支持全屏",true)}
};
async function cameraUpdate(item){
  pendingCamera=item;
  if(fetchingCamera)return;
  fetchingCamera=true;
  try{
    while(pendingCamera){
      const data=pendingCamera;pendingCamera=null;
      camera=await send("/camera",data);
    }
  }catch{notice("视角更新失败",true)}
  finally{fetchingCamera=false}
}
for(const v of all("[data-view]"))v.onclick=()=>cameraUpdate({view:v.dataset.view});
$("compareMounts").onclick=()=>cameraUpdate({mounts:!camera.mounts});
const scene=$("scene");
scene.addEventListener("pointerdown",e=>{
  if(!camera||e.button!==0)return;
  scene.setPointerCapture(e.pointerId);
  rotation={x:e.clientX,y:e.clientY,a:camera.azimuth,e:camera.elevation};
});
scene.addEventListener("pointermove",e=>{
  if(!rotation)return;
  const a=(rotation.a-(e.clientX-rotation.x)*.38)%360, el=Math.max(-89,Math.min(-1,rotation.e-(e.clientY-rotation.y)*.26));
  cameraUpdate({azimuth:a,elevation:el});
});
for(const type of ["lostpointercapture","pointerup","pointercancel"])scene.addEventListener(type,()=>rotation=null);
scene.addEventListener("wheel",e=>{
  if(!camera)return;
  e.preventDefault();
  cameraUpdate({distance:Math.max(.65,Math.min(3.5,camera.distance*Math.exp(.001*e.deltaY)))});
},{passive:false});
scene.addEventListener("dblclick",()=>cameraUpdate({view:camera?.view||"follow"}));
function frame(n){
  if(fetching||n<1||n===lastFrame)return;
  fetching=true;
  const img=new Image();
  img.onload=()=>{scene.src=img.src;lastFrame=n;fetching=false;$("loading").hidden=true};
  img.onerror=()=>{fetching=false};
  img.src="/frame.jpg?f="+n;
}
const shortController={lqr:"LQR",vmc:"VMC",transfer:"转弯"};
function trialSummary(id,r){
  const el=$(id);
  el.hidden=!r;
  if(!r)return;
  if(!el.childElementCount)for(let i=0;i<4;i++)el.appendChild(document.createElement("span"));
  const data=[shortController[r.trial_controller]+" #"+r.trial_run,raw(r.trial_tracking_mm,2),
              raw(r.trial_delta_mm,2),raw(r.trial_hip_nm,2)];
  [...el.children].forEach((cell,k)=>{if(cell.textContent!==data[k])cell.textContent=data[k]});
}
function setTransferView(s){
  document.title="北极星 · Sim2Real 对照";
  document.querySelector(".brand b").textContent="Sim2Real 仿真台";
  const link=document.querySelector('a[href="/results"]');
  if(link){link.href="/sim2real";link.textContent="迁移试验 ↗"}
  $("env").replaceChildren(...Object.entries(s.cases).map(([id,name])=>new Option(name,id)));
  $("gas").replaceChildren(new Option("300 N · 标称","300"));
  $("mass").replaceChildren(new Option("3.1405 kg · 单侧实测","single"));
  $("plotType").querySelector('[value="current"]').textContent="电机轴转速";
  if(!$("plotType").querySelector('[value="applied"]')){
    $("plotType").add(new Option("实际轮端力矩","applied"));
    $("plotType").add(new Option("气弹簧推力","gasforce"));
  }
  charts.current=["rpm",300,["左电机","右电机"],r=>r.rotor_rpm];
  charts.applied=["N·m",.4,["左轮","右轮"],r=>[r.motor_force_nm[2],r.motor_force_nm[5]]];
  charts.gasforce=["N",5,["左侧","右侧"],r=>r.gas_actual_n];
  charts.rpm=["rpm",20,["左轮","右轮"],r=>r.wheel_output_rpm];
  const note=document.querySelector(".caution");
  note.textContent="暂按 "+raw(s.plant_mass_kg,1)+" kg · 推定比 "+raw(s.ratio,3)+" · 反馈比 "+raw(s.read_ratio,3);
}
function render(s){
  const fresh=s.run!==generation;
  if(fresh){
    clearKeys();historyRows=[];generation=s.run;mode=s.mode;
    if(s.sim2real)setTransferView(s);
    $("mass").value=s.profile;$("gas").value=s.gas_n;$("env").value=s.scenario;
    $("control").value=s.transfer_selected?"transfer":s.vmc_selected?"vmc":"lqr";
    $("tire").value=s.tire;
    $("height").value=s.set_height_mm;sliders();
    if(noticeTime>0&&!s.error)notice("",false,0);
  }
  if(blocked()&&down.size)clearKeys();
  if(!rotation&&!fetchingCamera)camera=s.camera;
  if(!historyRows.length||s.seq!==historyRows.at(-1).seq)historyRows.push(s);
  while(historyRows.length&&historyRows[0].time_s<s.time_s-10.2)historyRows.shift();
  $("online").className="online ok";txt("net","仿真在线");
  const bench=s.mode==="bench",err=s.stopped||s.error||s.fault;
  const testing=s.trial_phase==="running",hasTrial=s.program!=="none";
  $("trial").disabled=!!(s.busy||bench||testing);
  $("trialGo").disabled=!!(s.busy||bench||s.error);
  $("trialGo").classList.toggle("running",testing);
  txt("trialGo",testing?"结束试验":"运行对照");
  if(fresh&&hasTrial)$("trial").value=s.program;
  $("trialData").hidden=$("progress").hidden=!hasTrial;
  $("progress").max=s.trial_seconds||1;$("progress").value=s.trial_elapsed||0;
  const summary=({running:(s.paused?"暂停中 ":"运行中 ")+raw(s.trial_elapsed,1)+" / "+s.trial_seconds+" s",
                 done:"已完成 · mm / mm / N·m",cancelled:"已中止",fault:"遇到故障"})[s.trial_phase];
  txt("trialState",bench?"接地模式可用":summary||"按当前配置复位后运行");
  if(hasTrial){trialSummary("trialCurrent",s);trialSummary("trialCompare",s.comparison)}
  const phase=s.error?"仿真异常":s.busy?"切换中":s.paused?"已暂停":s.stopped?"已撤力":bench?"架空抱姿":s.vmc?"平衡 · VMC":"接地平衡";
  for(const id of ["mass","gas","env","control","tire"])$(id).disabled=s.busy||["control","tire"].includes(id)&&bench||s.sim2real&&["mass","gas"].includes(id);
  txt("phase",phase);$("phase").parentElement.classList.toggle("err",!!err);
  txt("speedLabel",bench?"轮轴前向速度 · 机身固定":"前进速度");
  if(s.error)notice(s.error,true);
  else if(s.first_stop)notice((s.first_stop.reason||"电机撤力")+" · 按 T 复位",true);
  else if(s.expired)notice("运动指令已超时，已停车",true);
  else if(performance.now()>noticeTime)$("notice").hidden=true;
  txt("run","RUN "+String(s.run).padStart(2,"0"));txt("version",s.model_mj);
  for(const el of all("[data-mode]")){el.classList.toggle("chosen",s.mode===el.dataset.mode);el.disabled=s.busy}
  for(const el of all("[data-view]"))el.classList.toggle("chosen",el.dataset.view===s.camera.view);
  $("guideView").hidden=typeof s.camera.mounts!=="boolean";
  $("compareMounts").hidden=s.camera.view!=="guides";
  txt("compareMounts",s.camera.mounts?"查看原始外观":"显示补全支架");
  for(const el of all("[data-key]"))el.disabled=!!blocked()||bench&&!"qe".includes(el.dataset.key);
  $("velocity").disabled=$("turn").disabled=$("push").disabled=!!blocked()||bench;
  $("height").disabled=!!blocked();$("reset").disabled=s.busy;
  $("brake").disabled=!!blocked()&&!testing;$("stop").disabled=s.stopped&&!s.busy;
  $("pauseIcon").setAttribute("href",s.paused?"#i-play":"#i-pause");$("pause").setAttribute("aria-label",s.paused?"继续仿真":"暂停仿真");
  if(s.set_height_mm!==+$("height").value&&performance.now()>localHeightUntil){$("height").value=s.set_height_mm;sliders()}
  txt("hint",testing?"自动轨迹中，Space 结束试验，X 撤力。":bench?"架空时机身固定，双轮力矩保持为零。":"按住 WASD 行驶，松开停车，Q 收腿，E 伸腿。");
  txt("speed",raw(s.velocity));txt("clock",String(Math.floor(s.time_s/60)).padStart(2,"0")+":"+String(Math.floor(s.time_s%60)).padStart(2,"0")+"."+String(Math.round(s.time_s*100)%100).padStart(2,"0"));
  txt("fps",s.paused?"— FPS":Math.round(s.fps)+" FPS");txt("rtf",raw(s.realtime,2)+" ×");
  txt("pitch",raw(s.pitch_deg));txt("roll",raw(s.roll_deg));txt("yaw",raw(deg(s.yaw_rate),1));
  txt("left",raw(s.length_mm[0],1));txt("right",raw(s.length_mm[1],1));txt("href",raw(s.target_mm,1));
  $("vref").firstChild.nodeValue=raw(s.v_target)+" ";$("wref").firstChild.nodeValue=raw(deg(s.w_target),1)+" ";
  txt("priorText","本轮已记录 "+s.rows+" 条");$("prior").hidden=!s.prior;
  txt("saturation",err?"输出已停止":s.sat||s.rpm_clip?"正在限幅":"未触发限幅");
  txt("contacts",bench?"机身固定 · 轮端撤力":"轮地接触　"+["无","左轮","右轮","双轮"][s.contact]);
  txt("gap",bench?"":"双轮接触缺失　"+s.missing_contact_ticks+" 拍 · 最长 "+s.max_contact_gap_ms+" ms");
  $("gap").style.color=s.missing_contact_ticks?"#ffbd6a":"";
  txt("closure","最大闭环偏差　"+raw(s.pin_error_mm,3)+" mm");
  txt("slide","气弹簧中心距　"+s.spring_mm.map(x=>raw(x,1)).join(" / ")+" mm");
  const pair=(x,d)=>x.map(v=>v==null?"—":raw(v,d)).join(" / ");
  txt("motorRPM",s.sim2real?"轮端　"+pair(s.wheel_output_rpm,1)+" rpm":"P19 输出　"+pair(s.rpm_p19,1)+" rpm");
  txt("motorA",s.sim2real?"电机轴　"+pair(s.rotor_rpm,0)+" rpm":"单轮电流估计　"+pair(s.current_est_a,2)+" A");
  txt("wheelX","轮轴 X　"+raw(s.x_m*1000,1)+" mm");
  txt("wheelY","轮轴 Y　"+raw(s.y_m*1000,1)+" mm");
  txt("vforce","虚拟伸腿力　"+pair(s.virtual_n,1)+" N");
  txt("swing","虚拟摆腿力矩　"+pair(s.swing_nm,2)+" N·m");
  txt("transfer",s.transfer?"右侧支撑修正　"+raw(s.turn_transfer_n,1)+" N":"");
  motorBars.forEach((div,i)=>{
    const x=s.torque_nm[i], span=Math.min(50,Math.abs(x)/(i%3===2?3:20)*50),bar=div.querySelector("i");
    div.querySelector("b").textContent=raw(x);
    bar.style.width=span+"%";bar.style.left=(x<0?50-span:50)+"%";
    bar.style.backgroundColor=(s.sat|s.rpm_clip)&(1<<i)?"#ff897d":"";
  });
  frame(s.frame);
  if(performance.now()-lastTime>88||fresh){draw();lastTime=performance.now()}
}
const charts={
 v:["m/s",.35,["实际","平滑目标","估计"],r=>[r.velocity,r.v_target,r.velocity_est]],
 w:["°/s",50,["实际","平滑目标"],r=>[deg(r.yaw_rate),deg(r.w_target)]],
 pos:["°",1.5,["俯仰真值","横滚","俯仰读数"],r=>[r.pitch_deg,r.roll_deg,r.pitch_sensed_deg]],
 len:["mm",0,["左腿","右腿","平滑目标"],r=>[...r.length_mm,r.target_mm]],
 wheel:["N·m",.4,["左轮","右轮"],r=>[r.torque_nm[2],r.torque_nm[5]]],
 rpm:["rpm",20,["左 P19","右 P19"],r=>r.rpm_p19],
 current:["A",.5,["左估计","右估计"],r=>r.current_est_a],
 xy:["m",.05,["全局 X","全局 Y"],r=>[r.x_m,r.y_m]],
 hip:["N·m",16,["左 217","右 217"],r=>[r.torque_nm[0],r.torque_nm[3]]],
 hip2:["N·m",16,["左 117","右 117"],r=>[r.torque_nm[1],r.torque_nm[4]]],
 diff:["mm",1,["左偏差","右偏差","左减右"],r=>[...r.length_mm.map(x=>x-r.target_mm),r.length_mm[0]-r.length_mm[1]]],
 axial:["N",30,["左指令","右指令"],r=>r.virtual_n],
 swing:["N·m",1,["左指令","右指令"],r=>r.swing_nm]
};
function draw(){
  if(!historyRows.length)return;
  const can=$("plot"),w=can.clientWidth,h=can.clientHeight,dpr=Math.min(devicePixelRatio||1,2);
  if(w<20||h<20)return;
  const [unit,extent,names,read]=charts[$("plotType").value];
  can.setAttribute("aria-label","最近十秒仿真响应 "+unit);
  for(let i=0;i<3;i++)txt("legend"+(i+1),names[i]||"");
  const ctx=can.getContext("2d");
  if(can.width!==Math.round(w*dpr)||can.height!==Math.round(h*dpr)){can.width=Math.round(w*dpr);can.height=Math.round(h*dpr)}
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  const rows=historyRows.map(read),values=rows.flat(),lim=Math.max(extent,Math.ceil(Math.max(...values.map(Math.abs))*10)/10);
  const ymax=extent?lim:Math.max(265,Math.max(...values)+2),ymin=extent?-lim:Math.min(165,Math.min(...values)-2);
  const l=44,r=w-12,top=12,bot=h-23,now=historyRows.at(-1).time_s;
  const px=t=>r-(now-t)*(r-l)/10,py=y=>bot-(bot-top)*(y-ymin)/(ymax-ymin);
  ctx.font='11px Consolas,monospace';ctx.lineWidth=1;ctx.fillStyle="#93a9bb";ctx.textAlign="right";ctx.textBaseline="middle";
  for(let i=0;i<=4;i++){
    const y=ymin+(ymax-ymin)*i/4;
    ctx.beginPath();ctx.strokeStyle=i===2?"#3c5264":"#243441";ctx.moveTo(l,py(y));ctx.lineTo(r,py(y));ctx.stroke();
    ctx.fillText(raw(y,(ymax-ymin)<4?2:(ymax-ymin)<20?1:0),l-8,py(y));
  }
  ctx.textAlign="center";
  for(let i=0;i<=5;i++){
    const x=px(now-i*2);
    ctx.beginPath();ctx.strokeStyle="#243441";ctx.moveTo(x,top);ctx.lineTo(x,bot);ctx.stroke();
    ctx.fillText(i?"−"+i*2+"s":"0s",x,bot+15);
  }
  ctx.textAlign="left";ctx.fillText(unit,0,bot+15);
  ctx.save();ctx.beginPath();ctx.rect(l,0,r-l,h-17);ctx.clip();
  for(let i=names.length-1;i>=0;i--){
    ctx.beginPath();ctx.strokeStyle=["#5ce0c6","#ffbd6a","#82aefa"][i];ctx.lineWidth=i===0?1.8:1.5;
    ctx.setLineDash(i===1?[5,4]:i===2?[3,3]:[]);
    let pen=false;
    rows.forEach((row,j)=>{
      if(!Number.isFinite(row[i])){pen=false;return}
      ctx[pen?"lineTo":"moveTo"](px(historyRows[j].time_s),py(row[i]));pen=true;
    });
    ctx.stroke();
  }
  ctx.restore();
}
async function poll(){
  if(!document.hidden){
    try{
      const r=await fetch("/state",{cache:"no-store",signal:AbortSignal.timeout(1500)});
      if(!r.ok)throw new Error();
      state=await r.json();if(state.app!=="Northstar")throw new Error();
      received=performance.now();render(state);
    }catch{offline()}
  }
  setTimeout(poll,document.hidden?350:48);
}
sliders();new ResizeObserver(draw).observe($("plot"));poll();
