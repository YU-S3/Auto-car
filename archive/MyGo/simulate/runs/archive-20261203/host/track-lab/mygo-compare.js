"use strict";
(() => {
  const byId=id=>document.getElementById(id);
  const records=window.MYGO_CATALOG || [];
  if(!records.length){byId("comparisonStatus").textContent="暂无分轮记录。";return;}
  const panels=[], slider=byId("time"), button=byId("play");
  const catalogURL=byId("catalog").src;
  const batch=window.MYGO_BATCH || records[0].batch;
  const batchRuns=records.filter(r=>r.batch===batch);
  const versions=new Map();
  for(const record of records){
    const version=record.revision || record.batch.split("-")[2];
    if(!versions.has(version))versions.set(version,[]);
    versions.get(version).push(record);
  }
  const preferred=[...versions.values()].map(list=>list.find(r=>r.series==="repeat" && r.ordinal===1)
    ||list.find(r=>r.scenario==="mygo-enabled")||list[0]);
  let time=0, playing=false, previous=0, animation=0;
  function seek(){
    slider.value=time;
    byId("clock").textContent=time.toFixed(3)+" / "+Number(slider.max).toFixed(3)+" s";
    for(const p of panels)if(p.ready)p.frame.contentWindow.postMessage({type:"mygo-seek",time},"*");
  }
  function pause(){playing=false;cancelAnimationFrame(animation);button.textContent="同步播放";}
  function advance(now){
    if(!playing)return;
    time=Math.min(+slider.max,time+(now-previous)/1000*Number(byId("speed").value));
    previous=now;seek();
    if(time>=+slider.max)pause();else animation=requestAnimationFrame(advance);
  }
  function update(){
    slider.max=Math.max(...panels.map(p=>p.record.time_s));
    time=Math.min(time,+slider.max);seek();
    button.disabled=panels.some(p=>!p.ready);
    if(panels.length===2){
      const [a,b]=panels.map(p=>p.record);
      byId("comparisonStatus").textContent=a.id===b.id?"两侧选中了同一次运行。":
        a.frames_sha256===b.frames_sha256?"两次独立运行的逐帧数据完全一致。":"两次运行的逐帧数据有差异。";
    }
  }
  window.addEventListener("message",e=>{
    if(e.data?.type!=="mygo-ready")return;
    const panel=panels.find(p=>p.frame.contentWindow===e.source);
    if(panel){panel.ready=true;update();}
  });
  ["左侧","右侧"].forEach((side,i)=>{
    const node=byId("roundPanel").content.firstElementChild.cloneNode(true);
    node.querySelector("span").textContent=side;
    const select=node.querySelector("select"),frame=node.querySelector("iframe"),link=node.querySelector("a");
    const selected=records.find(r=>r.id===window.MYGO_PAIR?.[i]);
    const panel={frame,ready:false,record:selected || (!window.MYGO_BATCH && preferred[i]) || batchRuns[i] || records.find(r=>r.batch!==batch) || batchRuns[0] || records[0]};
    for(const [version,list] of versions){
      const group=document.createElement("optgroup");
      group.label="MyGo · "+version.slice(0,7);
      for(const r of list)group.append(new Option(r.label,r.id));
      select.append(group);
    }
    select.value=panel.record.id;
    select.onchange=()=>{
      pause();panel.record=records.find(r=>r.id===select.value);panel.ready=false;
      link.href=new URL(panel.record.id+"/index.html",catalogURL).href;
      frame.title=side+" · "+panel.record.label;frame.src=link.href+"#paired";update();
    };
    panels.push(panel);byId("panels").append(node);select.onchange();
  });
  button.onclick=()=>{
    if(playing){pause();return;}
    if(time>=+slider.max)time=0;
    playing=true;previous=performance.now();button.textContent="暂停";animation=requestAnimationFrame(advance);
  };
  slider.oninput=()=>{pause();time=Number(slider.value);seek();};
})();
