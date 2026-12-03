"use strict";
const singleRun=window.MYGO_TRIAL;
const el=id=>document.getElementById(id), db=singleRun?{calibration:singleRun.calibration,runs:[singleRun],pairs:[]}:window.BENCH;
el("scale").textContent="赛道设计图 · 米制坐标 · 拖动旋转";
let cfg=db.calibration;
db.runs.push(...(window.MYGO_RUNS || []));
const phase=["待命","直行","入弯","左转","末段","已停车","已中止"];
const reason=["","按键","欠压 / 电压越限","相机","失线","无进展","里程保护","超时","反向","引脚","时钟","驱动过期","IMU 超时","转角","风扇"];
const fmt=(v,n=2)=>Number.isFinite(v)?v.toFixed(n):"—";
let run, t=0,playing=false,previous=0,angle=-.20,topView=false,follow=false,drag=null;
const cache=new Map();
let simulatedView=null;
function asset(url){
  if(!cache.has(url)){const im=new Image();cache.set(url,im);im.onload=draw;im.src=url;}
  return cache.get(url);
}
function canvas(id){
  const c=el(id),w=c.clientWidth,h=c.clientHeight,d=devicePixelRatio||1;
  if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){c.width=Math.round(w*d);c.height=Math.round(h*d);}
  const ctx=c.getContext("2d");ctx.setTransform(d,0,0,d,0,0);ctx.clearRect(0,0,w,h);return {ctx,w,h};
}
function lookup(time){
  const a=run.frames;let lo=0,hi=a.length-1;
  while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(a[mid].t<=time)lo=mid;else hi=mid-1;}
  return lo;
}
function videoPosition(f){
  if(!run.observations||f.x===null)return f;
  const time=f.t+(+el("sync").value),obs=run.observations;
  if(time<obs[0].videoTime||time>obs.at(-1).videoTime)return f;
  const i=obs.findIndex(o=>o.videoTime>=time),b=obs[i],a=obs[Math.max(0,i-1)];
  const correction=o=>{
    const z=run.frames[lookup(o.videoTime-(+el("sync").value))];
    return [o.x-z.x,o.y-z.y];
  };
  const u=(time-a.videoTime)/(b.videoTime-a.videoTime||1),l=correction(a),r=correction(b);
  return {...f,x:f.x+(1-u)*l[0]+u*r[0],y:f.y+(1-u)*l[1]+u*r[1],fused:true};
}
function track(frame,index){
  const {ctx:c,w,h}=canvas("map"),W=cfg.span_x_m,H=cfg.span_y_m;
  const th=topView?0:angle,tilt=topView?1:.74,co=Math.cos(th),si=Math.sin(th);
  const zScale=topView?0:.68;
  const focus=follow && frame?.x!=null ? videoPosition(frame):null;
  const k=focus?Math.min(w/1.15,h/.76):Math.min(w/(Math.abs(co)*W+Math.abs(si)*H+.65),(h-44)/((Math.abs(si)*W+Math.abs(co)*H)*tilt+.38));
  function p(x,y,z=0){x-=focus?.x??W/2;y-=focus?.y??H/2;return [w/2+(co*x-si*y)*k,h/2+(si*x+co*y)*k*tilt-z*k*zScale];}
  function line(a,b,color,width=1){c.beginPath();c.moveTo(...a);c.lineTo(...b);c.strokeStyle=color;c.lineWidth=width;c.stroke();}
  for(let x=-3;x<W+3;x+=.25)line(p(x,-3),p(x,H+3),"#222a2c");
  for(let y=-3;y<H+3;y+=.25)line(p(-3,y),p(W+3,y),"#222a2c");
  const [ox,oy]=cfg.origin_px||[32,32],[sx,sy]=cfg.span_px||[1300,470];
  const o=p(-ox*W/sx,-oy*H/sy);
  c.save();c.transform(k*co*W/sx,k*tilt*si*W/sx,-k*si*H/sy,k*tilt*co*H/sy,...o);
  const im=asset(cfg.track_texture||"track.jpg");if(im.naturalWidth)c.drawImage(im,0,0);c.restore();
  if(run.numbered_course){
    const vertices=run.numbered_course.vertices;
    c.setLineDash([5,4]);
    vertices.slice(1).forEach((b,i)=>line(p(...vertices[i]),p(...b),"#ff6377",1.5));
    c.setLineDash([]);
    for(const g of run.numbered_course.markers){
      const q=p(g.x,g.y),passed=g.t!=null && g.t<=t;
      c.beginPath();c.arc(...q,3,0,2*Math.PI);c.fillStyle=passed?"#d4fa8f":"#ff8291";c.fill();
    }
  }
  let last=null,fused=null;
  for(let i=0;i<=index;i++){const f=run.frames[i];if(f.x!==null && last && last.x!==null && f.seg===last.seg)line(p(last.x,last.y,.006),p(f.x,f.y,.006),"#cefa83",2.3);last=f;
    const g=videoPosition(f);if(fused && g.fused)line(p(fused.x,fused.y,.008),p(g.x,g.y,.008),"#ffaf71",2);fused=g.fused?g:null;}
  if(run.prediction && Math.abs(+el("sync").value-run.offset)<.006){
    const points=run.prediction.filter(o=>o.t<=t);
    c.setLineDash([3,3]);points.slice(1).forEach((b,i)=>line(p(points[i].x,points[i].y,.013),p(b.x,b.y,.013),"#74daea",2));c.setLineDash([]);
  }
  for(const obs of run.observations||[]){const q=p(obs.x,obs.y,.008);c.fillStyle="#ffab67";c.beginPath();c.arc(...q,3,0,7);c.fill();}
  if(!frame||frame.x===null)return;
  const f=videoPosition(frame),ct=Math.cos(f.h),st=Math.sin(f.h);
  function car(x,y,z){return p(f.x+x*ct-y*st,f.y+x*st+y*ct,z);}
  const faces=[];
  function box(x,y,z,l,b,height,colors){
    const corners=[[x-l/2,y-b/2],[x+l/2,y-b/2],[x+l/2,y+b/2],[x-l/2,y+b/2]];
    const base=corners.map(([a,b])=>car(a,b,z)),upper=corners.map(([a,b])=>car(a,b,z+height));
    for(let i=0;i<4;i++){const j=(i+1)%4;faces.push({poly:[base[i],base[j],upper[j],upper[i]],depth:(base[i][1]+base[j][1])/2,fill:colors[1]});}
    faces.push({poly:upper,depth:Math.max(...base.map(a=>a[1]))+.05,fill:colors[0]});
  }
  box(0,0,.012,.14,.095,.026,["#c6d2bc","#6d7d75"]);
  for(const x of [-.042,.042])for(const y of [-.057,.057])box(x,y,.002,.046,.023,.037,["#536366","#232b2d"]);
  box(.017,0,.039,.075,.065,.022,["#9bad74","#435439"]);
  box(.055,0,.06,.02,.036,.042,["#f2f9d8","#98a19c"]);
  faces.sort((a,b)=>a.depth-b.depth);
  for(const v of faces){c.fillStyle=v.fill;c.beginPath();v.poly.forEach(([x,y],i)=>i?c.lineTo(x,y):c.moveTo(x,y));c.closePath();c.fill();}
  const mark=car(0,0,.112);c.beginPath();c.arc(...mark,13,0,2*Math.PI);c.strokeStyle="#dfefa5";c.lineWidth=1;c.stroke();
}
function facts(id,rows){el(id).innerHTML=rows.map(([k,v])=>"<div><span>"+k+"</span><strong>"+v+"</strong></div>").join("");}
// Shared by legacy standalone pages and new archives. Raw values are x+1
// (zero is a genuine miss); the two final targets include any second-field recovery.
const bands=[
  {name:"远",color:"#35e4ed"},{name:"中",color:"#ffb545"},{name:"近",color:"#ff66b6"}
];
const bandPanel=document.createElement("div");
bandPanel.id="bandPanel"; bandPanel.hidden=true;
bandPanel.innerHTML='<div class="bandOptions"><label><input id="rowLayer" type="checkbox" checked>逐行取点</label><label><input id="guideLayer" type="checkbox" checked>最终导向</label><button id="beforeLoss" type="button">看失线前</button></div><div id="bandReadings"></div><p id="bandNote"></p>';
el("vision").after(bandPanel);
el("bandReadings").innerHTML=bands.map(({name,color},i)=>
  '<div style="--band:'+color+'"><label><input type="checkbox" checked id="band'+i+'"><b>'+name+'段</b></label><span>'+i*40+'–'+(i*40+39)+' 行</span><span id="hits'+i+'"></span><span id="cut'+i+'"></span></div>'
).join("");
for(let i=0;i<bands.length;i++)el("band"+i).onchange=draw;
el("rowLayer").onchange=el("guideLayer").onchange=draw;
el("beforeLoss").onclick=()=>{
 const first=run.frames.findLastIndex(f=>f.valid);
 if(first>=0){playing=false;t=run.frames[Math.max(0,first-3)].t;draw();}
};
function drawBands(c,detail,f){
 const showRows=el("rowLayer").checked,raw=atob(detail.rows);
 const fit=detail.fit?atob(detail.fit):null;
 c.save();
 for(let i=0;i<3;i++){
   const {color}=bands[i],start=i*40;
   const visible=showRows && el("band"+i).checked;
   let hits=0;
   if(showRows && i){
     c.setLineDash([3,4]);c.strokeStyle="#a3b0bb";c.lineWidth=1;
     c.beginPath();c.moveTo(0,start*2);c.lineTo(192,start*2);c.stroke();c.setLineDash([]);
   }
   for(let y=start;y<start+40;y++){
     const x=raw.charCodeAt(y)-1;
     if(x>=0){
       hits++;
       if(visible){c.fillStyle=color;c.fillRect(x*2,y*2,3,2);}
     }
     if(visible && fit && fit.charCodeAt(y)>0){
       const px=(fit.charCodeAt(y)-1)*2;
       c.strokeStyle=color;c.lineWidth=1;c.beginPath();c.arc(px+1,y*2+1,2.7,0,Math.PI*2);c.stroke();
     }
   }
   el("hits"+i).textContent="命中 "+hits+"/40";
   el("cut"+i).textContent="阈值 "+(detail.cuts[i]>=256?"无效":detail.cuts[i]);
 }
 if(el("guideLayer").checked && f.valid){
   c.setLineDash([5,4]);c.lineWidth=4;c.strokeStyle="#101217";c.beginPath();
   c.moveTo(f.near*2+1,197);c.lineTo(f.far*2+1,117);c.stroke();
   c.strokeStyle="#fff";c.lineWidth=2;c.stroke();c.setLineDash([]);
   for(const [x,y] of [[f.near,98],[f.far,58]]){
     c.fillStyle="#111";c.fillRect(x*2-3,y*2-3,8,8);c.fillStyle="#fff";c.fillRect(x*2-1,y*2-1,4,4);
   }
 }
 c.restore();
 el("bandNote").textContent="彩点为主场命中行，空白为未命中。"+(fit?"空心圈为主场采用的拟合内点。":"")+(f.valid?"白虚线连接控制器最终采用的近、远目标。":"本次决策没有可用导向。");
}
function camera(f){
  const comparison=f?.photo?run.compare:null,which=el("compare").value;
  el("comparePane").hidden=!comparison;
  const newer=comparison && which!=="archive";
  if(newer){const second=which==="field3";f={...f,photo:f.photo.replace("analysis-frame.png",second?"field-3.png":"field-2.png"),near:second?comparison.nextNear:comparison.near,far:second?comparison.nextFar:comparison.far,valid:1};}
  const c=el("camera").getContext("2d");c.fillStyle="#101719";c.fillRect(0,0,192,240);
  let image=null;
  if(f?.photo)image=asset(f.photo);
  if(f?.tile!==undefined){
    const sheet=run.atlas+"-"+Math.floor(f.tile/128)+".jpg";
    image=asset(singleRun?new URL(sheet,location.href).href:"output/"+sheet);
  }
  const reconstructed=run.kind==="record"&&f&&!f.photo?simulatedView(videoPosition(f)):null;
  const ok=image?.naturalWidth;
  c.imageSmoothingEnabled=false;
  if(ok){if(f.photo)c.drawImage(image,0,0,192,240);else c.drawImage(image,f.tile%16*96,Math.floor(f.tile%128/16)*120,96,120,0,0,192,240);}
  else if(reconstructed)c.drawImage(reconstructed,0,0,192,240);
  else{c.strokeStyle="#253033";for(let x=0;x<192;x+=24){c.beginPath();c.moveTo(x,0);c.lineTo(x,240);c.stroke();}}
  const detail=!f?.coasting && run.vision?.[f?.frame];
  bandPanel.hidden=!run.vision;
  el("bandReadings").hidden=!detail;
  el("beforeLoss").hidden=run.summary?.fault!==4 || document.documentElement.classList.contains("paired");
  if(run.vision && !detail){el("bandNote").textContent=f?.coasting?"控制器已撤驱。":"等待相机首帧。";}
  if(detail){
    drawBands(c,detail,f);
  }
  else if(!reconstructed && f && (f.valid||f.support>0)){const accepted=Boolean(f.valid);c.fillStyle=c.strokeStyle=accepted?"#d1f98a":"#dab27d";c.setLineDash(accepted?[]:[4,4]);c.lineWidth=2;c.beginPath();c.moveTo(f.near*2,196);c.lineTo(f.far*2,118);c.stroke();c.setLineDash([]);for(const [x,y] of [[f.near,196],[f.far,118]])c.fillRect(x*2-2,y-2,4,4);}
  el("cameraNote").textContent=!f?"采样空档":f.coasting?"撤驱滑行 · 无新相机帧":newer?"当前 C 回放 · 双场接回直行":f.photo?"停车原始灰度帧":f.tile!==undefined?"模拟相机 · 当趟留存帧":reconstructed?"模拟视野 · 赛道设计图投影":"仅保留特征 · 无原图";
  return f;
}
function plot(index){const {ctx:c,w,h}=canvas("chart"),a=run.frames,end=a.at(-1).t;const peak=Math.max(10,...a.map(f=>Math.max(Math.abs(f.l),Math.abs(f.r))));
 const xx=t=>10+(w-20)*t/end,yy=v=>h-13-(h-23)*v/peak;
 for(const [s,e] of run.gaps){c.fillStyle="#343437";c.fillRect(xx(s),0,xx(e)-xx(s),h);}
 for(const [key,col] of [["l","#ceed87"],["r","#7bcace"]]){c.beginPath();a.forEach((f,i)=>{if(!i||f.seg!==a[i-1].seg)c.moveTo(xx(f.t),yy(f[key]));else c.lineTo(xx(f.t),yy(f[key]));});c.lineWidth=1.3;c.strokeStyle=col;c.stroke();}
 c.fillStyle="#fff";c.fillRect(xx(t),4,1,h-7);
}
function draw(){
 if(!run)return;
 const index=lookup(t),inGap=run.gaps.some(([a,b])=>t>a&&t<b),f=inGap?null:run.frames[index];
 track(f,index);plot(index);const vis=camera(f);
 el("time").value=t;el("clock").textContent=fmt(t)+" / "+fmt(run.frames.at(-1).t)+" s";
 el("play").textContent=playing?"暂停":t>=run.frames.at(-1).t?"重播":"播放";
 const faultText=run.case==="mygo-default" && f?.fault===10 && !run.summary.drive_enabled?"默认禁驱":reason[f?.fault];
 const planned=run.numbered_course;
 const stateName=f?.phase===3 && planned ? (planned.turns[f.corners]==="R"?"右转":"左转") : phase[f?.phase];
 const reached=planned?.gates.filter(g=>g.t<=t).length;
 el("state").textContent=f?stateName+(planned?" · 路标 "+reached+"/24":"")+(f.fault?" · "+faultText:""):"记录缺失";
 const pf=f?videoPosition(f):null;
 el("pos").textContent=pf?.x!=null?"X "+fmt(pf.x)+" / Y "+fmt(pf.y)+" m":"位置不可得";
 el("pathlabel").textContent=planned?"绿线为模型轨迹，红虚线为指定路线":run.kind==="model"?"模型轨迹":"分段推算轨迹";
 const cmp=f?.photo && run.compare && el("compare").value!=="archive";
 const lineColumns=run.firmware==="MyGo" && !vis?.valid?"— / —":(vis?.near??"—")+" / "+(vis?.far??"—");
 const timing=run.vision?.[f?.frame]?.us;
 facts("visionStats",[[cmp?"当前 C 双场复算":"帧 / 支持行",cmp?"出弯确认":String(f?.frame??"—")+" / "+(f?.support??"—")],["近线 / 远线（列）",lineColumns],["视觉有效标志",vis?.valid??"—"],[planned?"已完成转弯":"已确认外角",cmp?run.compare.corners:(f?.corners??"—")],...(Number.isFinite(timing)?[["PC 视觉决策"+(run.visionRetimed?" · 复测":""),fmt(timing/1000,3)+" ms"]]:[])]);
 el("metrics").innerHTML=[["左轮 · 圈/s",fmt(f?.l)],["右轮 · 圈/s",fmt(f?.r)],["PWM 左 / 右",fmt(f?.pl,1)+" / "+fmt(f?.pr,1)+" %"],["电池",fmt(f?.volts)+" V"]].map(([a,b])=>"<div><small>"+a+"</small><b>"+b+"</b></div>").join("");
 facts("odom",[["里程来源",f?.total!=null?"锁存累计计数":run.kind==="record"?"本段轮速积分":"模拟编码器"],["里程",fmt(f?.total??f?.dist,3)+" m"],["左右累计计数",f?.counts?.join(" / ")??"—"],["左 / 右目标（圈/s）",f?.target?.map(s=>fmt(s)).join(" / ")??"—"],["偏航率",fmt(f?.yaw,1)+" °/s"],["负压输出",fmt(f?.fan,1)+" %"],["位置来源",inGap?"无记录":pf?.fused?"视频锚点 + 里程推算":pf?.x==null?"未配准":run.kind==="model"?"动力学模型":"IMU + 轮速推算"]]);
 if(run.video){const v=el("phone"),target=Math.max(0,t+Number(el("sync").value));
   if(Number.isFinite(v.duration)){
     if(!v.seeking&&Math.abs(v.currentTime-Math.min(v.duration,target))>(playing?.30:.025))v.currentTime=Math.min(v.duration,target);
     v.playbackRate=parseFloat(el("speed").value);
     if(playing && target<v.duration && v.paused)v.play().catch(()=>{});
     if(!playing && !v.paused)v.pause();
   }}
}
function select(i){
 playing=false;run=db.runs[i];t=run.kind==="record"?run.frames.at(-1).t:0;
 cfg=run.calibration || db.calibration;
 const floors={"dimensions-v1":window.DIMENSIONED_FLOOR_LUMA,"dimensions-v2":window.DIMENSIONS_V2_FLOOR_LUMA};
 simulatedView=run.kind==="record"?replayCamera(cfg,floors[cfg.map_id]||window.TRACK_LUMA,draw):null;
 el("scale").textContent=(cfg.map_id?"尺寸图 "+cfg.map_id:"历史底图")+" · 米制坐标 · 拖动旋转";
 el("checks").textContent=run.firmware==="MyGo"?
   "MyGo "+run.version.slice(0,7)+" · PC 冷启动闭环，虚拟驱动"+(run.summary.drive_enabled?"已启用":"已禁用")+
   "。"+run.outcome+"，控制器确认 "+run.summary.corners+(run.numbered_course?" 个转弯。":" 个外角。")+"板级外设由模型提供，尚未验证 MyGo 的 TC264 镜像。":legacyChecks;
 el("compare").value="archive";
 el("time").max=run.frames.at(-1).t;el("moviePanel").hidden=!run.video;
 const v=el("phone");v.pause();v.removeAttribute("src");
 if(run.video){v.src=run.observations?"output/corner.webm":"output/short-route.webm";el("filmLink").href=run.video;el("sync").value=run.offset.toFixed(2);el("movieNote").textContent=run.observations?"同趟录像按首弯动作近似对时。橙点是视频取点，橙线用取点校正里程，绿线是独立轮速与 IMU 推算，青色虚线连接模型预测位置。":"历史二极管路线。起步按视频约第 10 秒对时，手机视角未配准到全景。";el("picks").hidden=!run.observations;
   const end=run.prediction?.at(-1);
   el("filmError").textContent=end?"原始对时下，从首点预测 2 秒后的末点与视频相差 "+fmt(end.modelError*100,1)+" cm；用实测轮速与陀螺仪积分相差 "+fmt(end.odomError*100,1)+" cm。":"";}
 draw();
}
for(const p of db.pairs){const r=db.runs.find(r=>r.name==="outer-lap-cruise-8-1-run"+p.run);if(r)r.compare=p;}
el("compare").onchange=draw;
el("source").innerHTML=db.runs.map((r,i)=>'<option value="'+i+'">'+(r.kind==="record"?"实跑 · ":"闭环 · ")+r.name+'</option>').join("");
el("source").onchange=e=>select(+e.target.value);
el("sync").oninput=draw;el("phone").onloadedmetadata=el("phone").onseeked=draw;
el("follow").onclick=()=>{follow=!follow;el("follow").setAttribute("aria-pressed",follow);draw();};
function tick(now){if(!playing)return;t=Math.min(run.frames.at(-1).t,t+(now-previous)/1000*parseFloat(el("speed").value));previous=now;if(t>=run.frames.at(-1).t)playing=false;draw();if(playing)requestAnimationFrame(tick);}
el("play").onclick=()=>{if(playing){playing=false;draw();return;}if(t>=run.frames.at(-1).t)t=0;playing=true;previous=performance.now();draw();requestAnimationFrame(tick);};
el("time").oninput=e=>{playing=false;t=+e.target.value;draw();};
for(const [id,n] of [["prev",-1],["next",1]])el(id).onclick=()=>{playing=false;t=run.frames[Math.max(0,Math.min(run.frames.length-1,lookup(t)+n))].t;draw();};
for(const [id,v] of [["top",true],["iso",false]])el(id).onclick=()=>{topView=v;el("top").setAttribute("aria-pressed",v);el("iso").setAttribute("aria-pressed",!v);draw();};
el("map").onpointerdown=e=>{drag=e.clientX;el("map").setPointerCapture(e.pointerId);};el("map").onpointermove=e=>{if(drag!=null&&!topView){angle+=(e.clientX-drag)*.006;drag=e.clientX;draw();}};el("map").onpointerup=el("map").onpointercancel=()=>drag=null;
const legacyChecks=singleRun?"":(db.flash.rebuilt?"TriCore 已重新编译":"使用现有 HEX")+" · 两区虚拟写入读回一致 · "+(db.flash.sectors.every(s=>s.boardMatch)?"与历史板上读回一致":"与历史板上版本不同")+"。两趟第三弯真实停车场回放通过。标称模型结果："+db.runs.find(r=>r.name==="标称工况").outcome+"。";
const mygoIndex=db.runs.findIndex(r=>r.case==="mygo-enabled");
const initialIndex=singleRun?0:location.hash==="#mygo" && mygoIndex>=0?mygoIndex:3;
if(singleRun){
  document.title=singleRun.name;
  document.querySelector("h1").textContent=singleRun.name;
  el("sourceLabel").style.display="none";
  el("archiveLink").href=new URL("../index.html",location.href).href;
  const dataLink=document.createElement("a");
  dataLink.href=new URL("telemetry.json",location.href).href;
  dataLink.textContent="逐帧数据";
  el("archiveLink").after(dataLink);
  if(window.parent!==window && location.hash==="#paired"){
    document.documentElement.classList.add("paired");
    window.addEventListener("message",e=>{
      if(e.source!==window.parent || e.data?.type!=="mygo-seek" || !Number.isFinite(e.data.time))return;
      playing=false;t=Math.max(0,Math.min(e.data.time,run.frames.at(-1).t));draw();
    });
    window.parent.postMessage({type:"mygo-ready"},"*");
  }
}
window.onresize=draw;el("source").value=String(initialIndex);select(initialIndex);
if(run.observations)t=run.observations.at(-1).videoTime-run.offset;
const at=new URLSearchParams(location.search).get("t");
if(at!==null && Number.isFinite(+at))t=Math.min(run.frames.at(-1).t,Math.max(0,+at));
draw();

// Archived run pages share this viewer. Load just the small catalog, then navigate
// to the selected run's own HTML so file:// playback never needs a JSON fetch.
if (!(singleRun && window.parent!==window && location.hash==="#paired")) {
  const catalog=document.createElement("script");
  catalog.src=singleRun?new URL("../../catalog.js",location.href).href:"output/mygo-runs/catalog.js";
  catalog.onload=()=>installReplayMenu(window.MYGO_CATALOG || [],catalog.src);
  document.head.append(catalog);
}

function installReplayMenu(records,catalogURL){
  if(!records.length)return;
  const groups=new Map();
  for(const record of records){
    const version=record.revision || record.batch.split("-")[2];
    if(!groups.has(version))groups.set(version,[]);
    groups.get(version).push(record);
  }
  const source=el("source"),label=el("sourceLabel");
  const versionLabel=document.createElement("label"),versions=document.createElement("select");
  versions.id="revision";
  versionLabel.append("仓库版本",versions);
  label.before(versionLabel);
  for(const version of groups.keys())versions.add(new Option("MyGo · "+version.slice(0,7),version));
  versions.add(new Option("实车与原试车记录","records"));
  const replayURL=r=>new URL(r.id+"/index.html",catalogURL).href;
  const mainURL=new URL("index.html#records",document.baseURI).href;
  function standard(version){
    const list=groups.get(version);
    return list.find(r=>r.series==="repeat" && r.ordinal===1)
        ||list.find(r=>r.scenario==="mygo-enabled")||list[0];
  }
  versions.onchange=()=>{
    if(versions.value==="records")location.assign(mainURL);
    else location.assign(replayURL(standard(versions.value)));
  };
  if(!singleRun){
    if(!location.hash || location.hash==="#mygo"){
      location.replace(replayURL(standard(groups.keys().next().value))+location.search);
      return;
    }
    versions.value="records";
    return;
  }
  const current=records.find(r=>new URL(replayURL(r)).pathname===location.pathname);
  if(!current){versionLabel.remove();return;}
  const version=current.revision || current.batch.split("-")[2];
  versions.value=version;
  label.style.display="";
  source.replaceChildren();
  const batches=new Map();
  for(const record of groups.get(version)){
    let group=batches.get(record.batch);
    if(!group){
      group=document.createElement("optgroup");
      const type={repeat:"同一固件复跑",cases:"工况对照",single:"单项试验"};
      group.label=record.label.split(" · ")[0]+" · "+(type[record.series] || "试验");
      batches.set(record.batch,group);
      source.append(group);
    }
    const parts=record.label.split(" · ");
    const title=record.scenario==="mygo-numbered-40"?parts.slice(2):parts[1]?.startsWith("MyGo ")?parts.slice(3):parts.slice(1);
    group.append(new Option(version.slice(0,7)+" · "+(record.series==="repeat"?
      "第 "+String(record.ordinal).padStart(2,"0")+" 轮 · ":"")+title.join(" · "),record.id));
  }
  source.value=current.id;
  source.onchange=()=>{
    const selected=records.find(r=>r.id===source.value);
    if(selected)location.assign(replayURL(selected));
  };
  el("archiveLink").href=new URL("mygo-compare.html",document.baseURI).href;
}

