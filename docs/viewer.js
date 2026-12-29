"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const D = window.LAB;
  if (!D) {
    $("meta").textContent = "未读取到点云。请检查 scene.js 是否与页面放在同一目录。";
    return;
  }
  const mint = "#60e4bc", orange = "#ffb468", blue = "#79adff", gray = "#889db5";
  const palette = [mint, orange, blue, "#eb90c2", "#ccadff", "#c8e76c", "#62def4", "#ff8c83"];
  const num = x => x.toLocaleString("en-US");
  const clamp = (x, lo, hi) => Math.max(lo, Math.min(x, hi));
  const val = x => x !== 0 && (Math.abs(x) < .0001 || Math.abs(x) >= 10000)
    ? x.toExponential(2) : x.toFixed(4);
  const icon = name => `<svg><use href="#i-${name}"/></svg>`;
  const dot = color => `<i class="dot" style="--dot:${color}"></i>`;
  const bytes = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));
  function words(s) {
    const raw = new DataView(bytes(s).buffer);
    return Uint16Array.from({length:raw.byteLength / 2}, (_, i) => raw.getUint16(i * 2, true));
  }
  function decode(blob) {
    return Float64Array.from(words(blob.data), (v,i) => blob.origin[i%3] + blob.scale*v);
  }

  // Each point set is decoded once. Rotating the camera never changes algorithm outputs.
  const source = decode(D.source), target = decode(D.target);
  const paired = D.synthetic, score = paired ? "paired" : "nn";
  const runNames = ["标准 ICP", "截尾 ICP"];
  const options = {icp:runNames, filter:["体素采样", "采样 + 去噪"], groups:["彩色点簇", "显示包围框"]};
  const modes = {icp:["点云配准","ICP"], filter:["体素滤波","Voxel Grid"], groups:["障碍物聚类","Euclidean"]};
  const state = {mode:"icp", icp:1, filter:1, groups:1, fIndex:1, gIndex:1, step:0, speed:1, focus:0};
  const hidden = new Set();
  const current = () => D.runs[state.icp].steps;
  const end = () => current().length - 1;
  const activeFilter = () => D.filters[state.fIndex];
  const activeClusters = () => D.clusters[state.gIndex];
  const layer = (name, color, data, alpha=.8) => ({name, color, data, alpha});
  const cloud = $("cloud"), ctx = cloud.getContext("2d");
  let layers = [], boxes = [], h = 0, w = 0, pixelRatio = 1, zoom = 1, yaw, pitch, timer, pending;
  let center = [0,0,3.3], span = 22;

  if (paired) {
    D.raw = decode(D.raw);
    D.ground = decode(D.ground);
    D.objects = decode(D.objects);
    for (const f of D.filters) {
      const data = decode(f.cloud), flags = bytes(f.kept);
      f.sample = data;
      f.clean = data.filter((v,i) => flags[Math.floor(i/3)]);
      f.out = data.filter((v,i) => !flags[Math.floor(i/3)]);
    }
    for (const g of D.clusters) {
      g.labels = words(g.labels);
      const sets = Array.from({length:g.boxes.length + 1}, () => []);
      g.labels.forEach((n,i) => sets[n].push(...D.objects.subarray(3*i,3*i+3)));
      g.sets = sets;
    }
  } else {
    document.querySelector("nav").hidden = true;
    $("title").textContent = "本地配准";
    $("dataset").textContent = "PCD 文件";
    // Fit the original pair. Local coordinates need not be near the origin.
    const lo = [Infinity,Infinity,Infinity], hi = lo.map(x => -x);
    for (const pts of [source,target]) pts.forEach((x,i) => {
      lo[i%3] = Math.min(lo[i%3],x);
      hi[i%3] = Math.max(hi[i%3],x);
    });
    center = lo.map((x,i) => (x+hi[i])/2);
    span = Math.max(1e-9, ...lo.map((x,i) => hi[i]-x)) * 1.22;
  }
  for (let i=0; i<5; i++) for (let j=0; j<5; j++) {
    const x = 20 + 3.9*(i-j), y = 3 + 2.1*(i+j);
    $("logo").innerHTML += `<circle cx="${x}" cy="${y}" r="1.6"/>`;
    if (i === 4 || j === 4) for (let k=1;k<5;k++) {
      $("logo").innerHTML += `<circle cx="${x}" cy="${y+4.6*k}" r="1.55" opacity="${i === 4 ? .6 : .96}"/>`;
    }
  }

  function resetView() {
    yaw = -.45; pitch = .43; zoom = 1;
    repaint();
  }
  function repaint() {
    if (!pending) pending = requestAnimationFrame(draw);
  }
  function draw() {
    pending = 0;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    w = cloud.clientWidth; h = cloud.clientHeight;
    if (!w || !h) return;
    if (cloud.width !== Math.round(w*ratio) || cloud.height !== Math.round(h*ratio)) {
      cloud.width = Math.round(w*ratio); cloud.height = Math.round(h*ratio);
    }
    pixelRatio = ratio;
    ctx.setTransform(ratio,0,0,ratio,0,0);
    ctx.clearRect(0,0,w,h);
    const top = pitch > 1.55;
    $("top").setAttribute("aria-pressed",String(top));
    const density = Math.min(w*(w < 520 ? .79 : .87), h*(paired ? 1.17 : .85)) / span * zoom;
    const cs = Math.cos(yaw), sn = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const X = [cs,sn,0], Y = [sn*sp,-cs*sp,-cp];
    const midX = w*.49, midY = h*.51;
    const project = (x,y,z) => {
      x -= center[0]; y -= center[1]; z -= center[2];
      return [midX+density*(cs*x+sn*y), midY+density*(Y[0]*x+Y[1]*y+Y[2]*z)];
    };
    const grid = Math.pow(10, Math.floor(Math.log10(span / 10)));
    const floor = paired ? 0 : center[2] - span*.39;
    const spacing = span/grid > 28 ? 5*grid : grid;
    const depth = Math.min(80, Math.ceil(1.45*Math.max(w,h)/density/spacing));
    ctx.lineWidth = .8;
    for (let heavy=0; heavy<2; heavy++) {
      ctx.beginPath();
      const gridPoint = (i,j) => project(center[0]+i*spacing, center[1]+j*spacing, floor);
      for (let i=-depth;i<=depth;i++) {
        if (Number(i%5===0) !== heavy) continue;
        ctx.moveTo(...gridPoint(i,-depth)); ctx.lineTo(...gridPoint(i,depth));
        ctx.moveTo(...gridPoint(-depth,i)); ctx.lineTo(...gridPoint(depth,i));
      }
      ctx.strokeStyle = heavy ? "#80b5d326" : "#80b5d313";
      ctx.stroke();
    }
    for (const l of layers) {
      if (hidden.has(l.name) || !l.data.length) continue;
      const p = l.data, moving = l.data === source;
      const {R,t} = current()[state.step];
      const size = Math.max(1.15, Math.min(2.65, Math.sqrt(w/315)*Math.sqrt(zoom)));
      ctx.fillStyle = l.color;
      ctx.globalAlpha = l.alpha;
      for (let i=0; i<p.length; i+=3) {
        let x=p[i], y=p[i+1], z=p[i+2];
        if (moving) {
          const tx=R[0]*x+R[1]*y+R[2]*z+t[0], ty=R[3]*x+R[4]*y+R[5]*z+t[1];
          z=R[6]*x+R[7]*y+R[8]*z+t[2]; x=tx; y=ty;
        }
        x-=center[0]; y-=center[1]; z-=center[2];
        const u=midX+density*(cs*x+sn*y), v=midY+density*(Y[0]*x+Y[1]*y+Y[2]*z);
        if (u>=0 && v>=0 && u<w && v<h) ctx.fillRect(u-size/2,v-size/2,size,size);
      }
    }
    ctx.globalAlpha = 1;
    if (state.mode === "groups" && state.groups && !hidden.has("点簇")) {
      boxes.forEach(({lo,hi},i) => {
        if (state.focus && state.focus !== i+1) return;
        ctx.strokeStyle = ctx.fillStyle = palette[i%palette.length];
        ctx.beginPath();
        const corner = k => project(...lo.map((x,j) => k & (1<<j) ? hi[j] : x));
        for (let k=0;k<8;k++) for (const bit of [1,2,4]) if (!(k&bit)) {
          ctx.moveTo(...corner(k)); ctx.lineTo(...corner(k|bit));
        }
        ctx.stroke();
        const [x,y] = corner(6);
        ctx.fillRect(x-9,y-17,19,16);
        ctx.font = "bold 11px monospace"; ctx.fillStyle="#081620"; ctx.fillText(String(i+1),x-3,y-5);
      });
    }
    const ox = w>500?53:35, oy = h-(w>500?45:33);
    ctx.lineWidth = 1.6; ctx.font = "11px monospace";
    ["X","Y","Z"].forEach((axis,j) => {
      const length = w>500?25:17;
      ctx.strokeStyle = ctx.fillStyle = ["#ff9186",mint,blue][j];
      ctx.beginPath(); ctx.moveTo(ox,oy); ctx.lineTo(ox+X[j]*length,oy+Y[j]*length); ctx.stroke();
      ctx.fillText(axis,ox+X[j]*(length+9)-3,oy+Y[j]*(length+9)+4);
    });
    const unit = 10**Math.floor(Math.log10(65/density));
    const length = [5,2,1].map(k=>unit*k).find(v=>v*density<=65);
    $("scale").style.width = `${length*density}px`;
    $("scale").textContent = `${Number(length.toPrecision(2))} m`;
  }

  const touches = new Map();
  const pinch = () => {
    const [a,b]=touches.values();
    return Math.max(1,Math.hypot(a.x-b.x,a.y-b.y));
  };
  function magnify(factor) { zoom=clamp(zoom*factor,.45,6); repaint(); }
  function rotate(dx,dy) {
    yaw += dx*.008; pitch=clamp(pitch+dy*.007,.06,Math.PI/2); repaint();
  }
  cloud.onpointerdown = e => {
    cloud.setPointerCapture(e.pointerId);
    touches.set(e.pointerId,e);
  };
  cloud.onpointermove = e => {
    const previous=touches.get(e.pointerId);
    if (!previous) return;
    const before=touches.size===2 && pinch();
    touches.set(e.pointerId,e);
    if (before) magnify(pinch()/before);
    else rotate(e.x-previous.x,e.y-previous.y);
  };
  cloud.onlostpointercapture = cloud.onpointerup = cloud.onpointercancel = e => touches.delete(e.pointerId);
  cloud.addEventListener("wheel",e=>{e.preventDefault(); magnify(Math.exp(-e.deltaY*.0015));},{passive:false});
  cloud.onkeydown = e => {
    const dir = {ArrowLeft:[-10,0],ArrowRight:[10,0],ArrowUp:[0,10],ArrowDown:[0,-10]}[e.key];
    if (dir) { e.preventDefault(); rotate(...dir); }
  };
  $("zoomIn").onclick = () => magnify(1.22);
  $("zoomOut").onclick = () => magnify(1/1.22);
  $("reset").onclick = resetView;
  $("top").onclick = () => {
    if (pitch>1.55) return resetView();
    pitch=Math.PI/2; yaw=0; repaint();
  };
  const visual = document.querySelector(".visual");
  $("expand").onclick = () => {
    const expanded = visual.classList.toggle("expanded");
    $("expand").innerHTML=icon(expanded?"close":"expand");
    $("expand").setAttribute("aria-pressed",String(expanded));
  };
  document.addEventListener("keydown",e=>{
    if(e.key==="Escape" && !$("guide").open && visual.classList.contains("expanded")) $("expand").click();
  });
  new ResizeObserver(repaint).observe(cloud);

  function row(label, value) {
    return `<div class="row"><span>${label}</span><span class="number">${value}</span></div>`;
  }
  function metric(label, value, unit) {
    return `<div class="metric">${label}<div class="big number"><strong>${value}</strong><small>${unit}</small></div></div>`;
  }
  function plot() {
    const el=$("curve"), context=el.getContext("2d");
    const width=el.clientWidth, height=el.clientHeight;
    if (!width || !height) return;
    el.width=Math.round(width*pixelRatio); el.height=Math.round(height*pixelRatio);
    context.scale(pixelRatio,pixelRatio);
    const maximum=D.runs.reduce((max,r) => r.steps.reduce((m,s) => Math.max(m,s[score]),max),1e-15);
    const last=Math.max(...D.runs.map(r=>r.steps.length-1));
    const left = maximum<.01 || maximum>=100 ? 52 : 35;
    const x=i=>left+i/last*(width-left-11), y=v=>height-22-(height-32)*v/maximum;
    context.font="11px Consolas,monospace";context.fillStyle="#90a4b7";
    for (const fraction of [0,.5,1]) {
      const v=maximum*fraction;
      context.fillText(v===0?"0":left===52?v.toExponential(1):v.toFixed(2),0,y(v)+4);
      context.strokeStyle="#2a3742";context.beginPath();context.moveTo(left,y(v));context.lineTo(x(last),y(v));context.stroke();
      const idx=Math.floor(fraction*last);
      context.fillText(String(idx),x(idx)-4,height-4);
    }
    for (const k of [1-state.icp,state.icp]) {
      const color=k===1?mint:blue;
      const steps=D.runs[k].steps;
      context.strokeStyle=color;
      context.lineWidth=k===state.icp?2.3:1.6;
      context.beginPath();
      steps.forEach((s,i)=>context.lineTo(x(i),y(s[score])));
      context.stroke();
      if (k===state.icp) {
        const pos=x(state.step), v=y(steps[state.step][score]);
        context.beginPath();context.strokeStyle="#b3d5d488";context.lineWidth=1;
        context.moveTo(pos,5);context.lineTo(pos,height-21);context.stroke();
        context.beginPath();context.fillStyle=color;context.arc(pos,v,4.2,0,2*Math.PI);context.fill();
      }
    }
    el.onclick=e=>{pause(); seek(Math.round((e.offsetX-left)*last/(width-left-11)));};
  }
  const plotResize = new ResizeObserver(()=>{if ($("curve")) plot();});
  function seek(i) {
    state.step=clamp(i,0,end());
    const frame=current()[state.step];
    $("timeline").max=end();
    $("timeline").value=state.step;
    $("timeline").style.setProperty("--pos",`${100*state.step/end()}%`);
    $("step").innerHTML=`<strong>${state.step}</strong> / ${end()} 步`;
    $("prev").disabled=state.step===0;
    $("next").disabled=state.step===end();
    $("score").textContent=val(frame[score]);
    $("fitted").textContent=val(frame.fit)+" m";
    $("meta").textContent=`源点云 ${num(D.counts[0])} 点　·　目标点云 ${num(D.counts[1])} 点　·　拟合保留 ${+(D.runs[state.icp].keep*100).toFixed(2)}%`;
    if (!paired && Math.max(...D.counts) > 40000) $("meta").textContent += "　·　视图已抽样";
    if (state.step===end()) {
      pause();
      $("meta").textContent += D.runs[state.icp].stop==="limit"?"　·　达到步数上限":"　·　达到停止阈值";
    }
    if (!timer && state.step!==end()) $("play").setAttribute("aria-label","播放");
    plot(); repaint();
  }
  function pause() {
    clearInterval(timer);timer=null;
    $("play").innerHTML=icon("play");
    $("play").setAttribute("aria-label",state.step===end()?"重播":"播放");
  }
  function play() {
    if (state.step===end()) seek(0);
    $("play").innerHTML=icon("pause");
    $("play").setAttribute("aria-label","暂停");
    timer=setInterval(()=>seek(state.step+1),240/state.speed);
  }
  $("play").onclick=()=>timer?pause():play();
  $("prev").onclick=()=>{pause();seek(state.step-1);};
  $("next").onclick=()=>{pause();seek(state.step+1);};
  $("timeline").oninput=e=>{pause();seek(+e.target.value);};
  $("speed").onclick=()=>{
    state.speed=state.speed === 2 ? .5 : state.speed*2;
    $("speed").textContent=state.speed+"×";
    if (timer) {pause();play();}
  };
  function registration() {
    layers=[layer("目标点云",orange,target,.63),layer("源点云",mint,source,.78)];
    const result = D.runs.map((r,i)=>row(dot(i?mint:blue)+runNames[i]+" · 最终", val(r.steps.at(-1)[score])+" m")).join("");
    $("readout").innerHTML=metric(paired?"已知对应点 RMSE":"全量最近邻 RMSE",'<span id="score"></span>',"m")+
      '<canvas id="curve" class="plot" aria-label="每次迭代的均方根误差，横轴为步数，纵轴为米"></canvas>'+
      '<div>'+result+'</div><div class="stats">'+row("当前拟合 RMSE",'<span id="fitted"></span>')+'</div>';
    $("tip").textContent=paired ?
      "右侧的墙只出现在源点云中。切换算法并拖到最后一步，观察这面墙如何影响货车和吊架的对齐。" :
      "这里没有已知对应关系。曲线按全部源点的最近邻距离计算，拟合误差只使用入选点。请同时检查几何重叠。";
    plotResize.observe($("curve"));
    seek(state.step);
  }
  function meter(label,count,total,extra="") {
    return row(label,num(count)) + `<div class="meter ${extra}"><i style="width:${100*count/total}%"></i></div>`;
  }
  function parameters(key,items,format,label) {
    $("discrete").innerHTML=`<b>${label} (m)</b>`+items.map((item,i)=>
      `<button aria-pressed="${state[key]===i}">${format(item).toFixed(2)}</button>`).join("");
    $("discrete").querySelectorAll("button").forEach((btn,i)=>btn.onclick=()=>{
      state[key]=i;state.focus=0;render();
      $("discrete").querySelectorAll("button")[i].focus({preventScroll:true});
    });
  }
  function filterView() {
    const f=activeFilter(), clean=state.filter;
    const total=D.raw.length/3, sampled=f.sample.length/3, final=(clean?f.clean:f.sample).length/3;
    layers=[layer("保留点",mint,clean?f.clean:f.sample),layer("剔除点",orange,f.out,.96)];
    if (!clean) layers.pop();
    parameters("fIndex",D.filters,f=>f.size,"体素边长");
    $("readout").innerHTML=metric("保留比例",(final/total*100).toFixed(1),"%")+
      '<div>'+meter("原始点数",total,total,"orange")+meter("体素采样",sampled,total)+
      (clean?meter("去噪后",final,total):"")+'</div><div class="stats">'+
      row("体素合并减少",num(total-sampled))+
      row("统计去噪剔除",num(sampled-final))+'</div>';
    $("tip").textContent=clean?"橙色点的邻域距离偏大。试着增大体素，观察钢索、栏杆等细节是否也被当作噪声。":
      "每个非空体素只留下一个质心。增大边长可以减少计算量，也会让相邻结构合并。";
    $("meta").textContent=`输入 ${num(total)} 点　·　输出 ${num(final)} 点　·　边长 ${f.size.toFixed(2)} m`;
  }
  function groupsView() {
    const g=activeClusters();
    boxes=g.boxes;
    layers=[layer("地面",gray,D.ground,.36),layer("未分组",gray,g.sets[0],.52)];
    g.sets.slice(1).forEach((p,i)=>layers.push(layer("点簇",palette[i%palette.length],p,
      (!state.focus || state.focus===i+1) ? .92 : .12)));
    parameters("gIndex",D.clusters,c=>c.eps,"连接半径");
    const list=boxes.map((box,i)=>
      `<button aria-pressed="${state.focus===i+1}"><span>${dot(palette[i%palette.length])}点簇 ${i+1}</span><span class="number">${num(box.count)} 点</span></button>`).join("");
    const box=boxes[state.focus-1];
    $("readout").innerHTML=metric("有效点簇",boxes.length,"组")+
      '<div class="objects">'+list+'</div><div class="stats">'+
      (box?row("选中点簇","#"+state.focus)+row("XYZ 尺寸 (m)",box.hi.map((x,j)=>(x-box.lo[j]).toFixed(2)).join(" × ")):
        row("地面点",num(D.ground.length/3))+row("非地面点",num(D.objects.length/3)))+'</div>';
    document.querySelectorAll(".objects button").forEach((btn,i)=>btn.onclick=()=>{
      const scroll=btn.parentElement.scrollTop;
      state.focus=state.focus===i+1?0:i+1;
      hidden.delete("点簇");render(false);
      const next=document.querySelectorAll(".objects button")[i];
      next.parentElement.scrollTop=scroll;next.focus({preventScroll:true});
    });
    $("tip").textContent="点击列表突出显示点簇，再次点击取消。增大连接半径时，彼此靠近的货箱可能被合为一组。";
    $("meta").textContent=`RANSAC 地面分割　·　每组至少 40 点　·　未分组 ${num(g.sets[0].length/3)} 点`;
  }
  function legend() {
    const names=[...new Set(layers.map(l=>l.name))];
    $("legend").innerHTML=names.map(name=>{
      const color=layers.find(l=>l.name===name).color;
      const disabled=names.length-hidden.size===1 && !hidden.has(name);
      return `<button aria-pressed="${!hidden.has(name)}" ${disabled?"disabled":""}>${dot(color)}${name}</button>`;
    }).join("");
    $("legend").querySelectorAll("button").forEach((button,i)=>button.onclick=()=>{
      const name=names[i];
      if(hidden.has(name)) hidden.delete(name); else hidden.add(name);
      legend();repaint();
    });
  }

  function render(clear=true) {
    pause(); plotResize.disconnect();
    if (clear) hidden.clear();
    const mode=state.mode;
    $("method").innerHTML=modes[mode][0]+`<span>${modes[mode][1]}</span>`;
    $("playback").hidden=mode!=="icp";
    $("discrete").hidden=mode==="icp";
    document.querySelectorAll("nav button").forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.mode===mode)));
    $("options").innerHTML=options[mode].map((text,i)=>
      `<button aria-pressed="${i===state[mode]}">${text}</button>`).join("");
    $("options").querySelectorAll("button").forEach((button,i)=>button.onclick=()=>{
      if (mode==="icp" && state.step===end()) state.step=D.runs[i].steps.length-1;
      state[mode]=i;render();
      $("options").querySelectorAll("button")[i].focus({preventScroll:true});
    });
    ({icp:registration,filter:filterView,groups:groupsView})[mode]();
    legend();repaint();
  }
  document.querySelectorAll("nav button").forEach(b=>b.onclick=()=>{
    state.mode=b.dataset.mode;render();
  });

  $("download").onclick=()=>{
    let rows;
    if (state.mode==="icp") {
      rows=[["keep","iteration","all_nn_rmse_m","fit_rmse_m",...(paired?["paired_rmse_m"]:[]),
        "r00","r01","r02","r10","r11","r12","r20","r21","r22","tx","ty","tz"]];
      for (const run of D.runs) run.steps.forEach((s,i)=>
        rows.push([run.keep,i,s.nn,s.fit,...(paired?[s.paired]:[]),...s.R,...s.t]));
    } else if (state.mode==="filter") {
      rows=[["voxel_m","raw","sampled","kept","removed_by_sor"]];
      for (const f of D.filters) rows.push([f.size,D.raw.length/3,f.sample.length/3,f.clean.length/3,f.out.length/3]);
    } else {
      rows=[["radius_m","id","points","cx","cy","cz","min_x","min_y","min_z","max_x","max_y","max_z"]];
      for (const g of D.clusters) g.boxes.forEach((b,i)=>rows.push([g.eps,i+1,b.count,...b.center,...b.lo,...b.hi]));
    }
    const url=URL.createObjectURL(new Blob([rows.map(r=>r.join(",")).join("\n")],{type:"text/csv"}));
    const a=document.createElement("a");
    a.href=url;a.download="point-cloud-"+state.mode+".csv";a.click();
    setTimeout(()=>URL.revokeObjectURL(url),30000);
  };
  $("help").onclick=()=>{
    pause();
    $("instructions").innerHTML=
      "<p><b>查看点云</b>　拖动或用方向键转动视角，滚轮或双指缩放。点击图例可隐藏图层。右侧工具可切换俯视、复位和全屏。</p>"+
      "<p><b>配准回放</b>　点击播放或拖动进度条。每一步都来自 Python 实际计算。标准 ICP 使用全部匹配，截尾 ICP 仅使用距离最小的 "+ +(D.runs[1].keep*100).toFixed(2)+"%。</p>"+
      (paired?"<p><b>看懂误差</b>　两条曲线比较相同的已知对应点，纵轴为均方根误差（米），横轴为迭代步。额外的墙不参与评分。当前拟合 RMSE 则按算法实际选择的最近邻计算，两者可能反向变化。</p><p><b>滤波和聚类</b>　切换底部参数查看不同计算结果。滤波用 20 个邻点的平均距离，超过全局均值加一个标准差就剔除。聚类先移除地面，再连接半径内的点。点簇不代表识别出的物体类别。</p>":
      "<p><b>本地数据</b>　误差按完整点云计算，视图每帧最多展示 40,000 个点。两条曲线均为全部源点到目标最近邻的 RMSE，不等同于真实位姿误差。</p>")+
      "<p><b>导出数据</b>　下载当前实验全部参数的 CSV。点云渲染使用量化坐标，统计和导出使用原始计算结果。</p>";
    $("guide").showModal();
  };
  resetView();render();
})();
