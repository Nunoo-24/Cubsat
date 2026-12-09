"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const radiansToDegrees = 180 / Math.PI;
  let state = null, lastGood = 0, polling = false, lastYaw = 0, lastQuaternion = null, havePose = false;
  let lastRun = null;
  let history = [], frozenHistory = null, chartKind = "yaw", lastSampleTime = -1;
  const canvas = $("cube-view"), context = canvas.getContext("2d");
  const view = { azimuth: -1.02, elevation: .55, distance: 6.4 };
  const referenceView = { ...view };
  const setText = (id, value) => { $(id).textContent = value; };
  const signed = (value, digits = 1) => {
    const rounded = value.toFixed(digits);
    return Number(rounded) === 0 ? (0).toFixed(digits) : rounded;
  };
  const timeLabel = (seconds) => {
    const minutes = Math.floor(seconds / 60);
    return String(minutes).padStart(2, "0") + ":" + (seconds % 60).toFixed(2).padStart(5, "0");
  };

  function showState(next) {
    state = next;
    lastGood = performance.now();
    const physical = state.dynamics, threeAxis = physical?.dimensions === 3, tracking = state.tracking;
    document.body.classList.toggle("has-tracking", Boolean(tracking));
    const attitude = state.attitude, usable = attitude.usable || threeAxis;
    const yaw = threeAxis ? physical.yaw_rad*radiansToDegrees : usable ? attitude.yaw_rad*radiansToDegrees : null;
    const rateRad = threeAxis ? Math.hypot(...physical.body_rate_rad_s) : attitude.body_yaw_rate_rad_s;
    const rate = usable ? rateRad*radiansToDegrees : null;
    lastQuaternion = threeAxis ? physical.quaternion_wxyz : null;
    if (threeAxis) { lastYaw = physical.yaw_rad; havePose = true; }
    if (attitude.usable && !threeAxis) { lastYaw = attitude.yaw_rad; havePose = true; }
    $("yaw-value").replaceChildren(document.createTextNode(usable ? signed(yaw) : "—"), unit("°"));
    $("rate-value").replaceChildren(document.createTextNode(usable ? signed(rate) : "—"), unit("°/s"));
    setText("yaw-radians", usable ? signed(threeAxis ? physical.yaw_rad : attitude.yaw_rad, 3) + " rad" : "No usable sample");
    setText("rate-radians", usable ? signed(rateRad, 3) + " rad/s" : "No usable sample");
    setText("rate-title", threeAxis ? "Body angular speed · |ω|" : "Body yaw rate");
    setText("rate-symbol", threeAxis ? "|ω|" : "dψ/dt");
    setText("yaw-title", threeAxis ? "Euler yaw · display" : "Yaw angle");
    canvas.setAttribute("aria-label", threeAxis ? "Cube rotated by the full physical body-to-world quaternion. Drag to change viewing angle only." : "Illustrative cube showing physical or fixture Yaw. Drag to change viewing angle only.");
    setText("scene-caption", threeAxis ? "Full physical quaternion · 3 wheels" : "Illustrative body · yaw only");
    setText("sim-time", timeLabel(state.simulation_s));
    setText("uptime", timeLabel(state.uptime_s));
    const descriptions = {
      Usable: "Current sample is usable · age " + (attitude.sample_age_ms ?? 0).toFixed(0) + " ms",
      Unavailable: "No attitude is being published. Status remains available.",
      Stale: "Sample is too old. Attitude publication is suppressed.",
      InvalidData: "Sample failed validation. Attitude publication is suppressed.",
      ClockMismatch: "Sample belongs to a different clock or run.",
      FutureTimestamp: "Sample timestamp is ahead of simulation time."
    };
    setText("sample-status", usable ? "Usable" : attitude.check.replace(/([a-z])([A-Z])/g, "$1 $2"));
    setText("sample-description", threeAxis && !attitude.usable ? "Full 3D truth usable · singular legacy yaw projection suppressed" : descriptions[attitude.check] || "No usable attitude sample.");
    $("sample-dot").className = "availability-dot" + (usable ? "" : " waiting");
    setText("gs-status", state.link.connected ? "Connected" : "Waiting for connection");
    $("gs-status").className = "pill" + (state.link.connected ? "" : " muted");
    setText("tcp-address", "TCP · " + state.link.host + ":" + state.link.port);
    setText("next-seq", state.link.next_seq.toLocaleString("en-US"));
    window.WebcamView?.update(state);
    for (const quantity of ["target", "error", "torque"])
      document.querySelector(`[data-chart="${quantity}"]`).hidden = !tracking;
    for (const quantity of ["roll", "pitch"])
      document.querySelector(`[data-chart="${quantity}"]`).hidden = !threeAxis;
    setText("source-tag", physical ? "PHYSICAL GROUND TRUTH" : "FIXTURE DATA");
    setText("model-description", tracking ? "Simulator demo control · ideal state feedback · no S1/Cube_Firmware/SIL" : physical ? "Ideal plant · hypothetical parameters · no estimator or control" :
      "Fictitious signal · no physical model or active control");
    $("dynamics-panel").hidden = !physical;
    if (physical) {
      const format = (value,digits) => Array.isArray(value) ? "["+value.map(v=>signed(v,digits)).join(", ")+"]" : signed(value,digits);
      setText("wheel-relative", format(physical.wheel_speed_relative_rad_s, 3) + " rad/s");
      setText("wheel-absolute", format(physical.wheel_speed_absolute_rad_s, 3) + " rad/s");
      setText("motor-torque", format(threeAxis ? physical.motor_torque_nm : physical.applied_motor_torque_nm, 4) + " N m");
      setText("external-torque", format(physical.external_body_torque_nm, 4) + " N m");
      setText("angular-momentum", (threeAxis ? physical.angular_momentum_world_kg_m2_rad_s.map(v=>v.toExponential(2)).join(", ") :
        physical.total_angular_momentum_kg_m2_rad_s.toExponential(4)) + " kg m² rad/s"+(threeAxis ? " · world XYZ" : ""));
      setText("simulation-lag", ((state.simulation_lag_s ?? 0)*1000).toFixed(1) + " ms");
      setText("dynamics-provenance", (threeAxis ? "Jlocked = "+JSON.stringify(physical.locked_inertia_kg_m2)+" kg m² · Jw = "+
        JSON.stringify(physical.wheel_inertias_kg_m2)+" kg m² · axes = "+JSON.stringify(physical.wheel_axes_body) :
        "Jb = " + physical.body_inertia_kg_m2 + " kg m² · Jw = " + physical.wheel_inertia_kg_m2 + " kg m²") + " · " + physical.run_id + " · epoch " + physical.epoch +
        " · " + physical.parameter_provenance);
    }
    $("pose3d-values").hidden = !threeAxis;
    if (threeAxis) {
      setText("euler3d", [physical.roll_rad,physical.pitch_rad,physical.yaw_rad].map(v=>signed(v*radiansToDegrees,2)+"°").join(" / "));
      setText("rates3d", physical.body_rate_rad_s.map(v=>signed(v,3)).join(" / ")+" rad/s");
      setText("quaternion3d", physical.quaternion_wxyz.map(v=>signed(v,5)).join(" / "));
    }
    const names = { webcam3d: "Three-wheel webcam / replay → full physical plant", webcam: "Yaw-only webcam regression", dynamics: "Ideal Yaw + reaction wheel", sine: "Sine attitude", static: "Constant attitude", unavailable: "No attitude data" };
    setText("scenario-name", names[state.scenario.profile] || state.scenario.profile);
    let details = physical ? (physical.motor_torque_duration_s === null ? "Constant applied torque" :
      physical.motor_torque_duration_s + " s motor pulse; then free wheel") : "";
    if (tracking) details = (tracking.config?.source ?? "Input off") + " · " + (tracking.config?.feedback ?? "reference") + " feedback";
    if (state.scenario.profile === "sine") {
      details = "±" + (state.scenario.amplitude_rad * radiansToDegrees).toFixed(0) +
        "° · " + state.scenario.period_s.toFixed(1) + " s cycle";
    }
    if (state.scenario.dropout_duration_s > 0) details += " · " + state.scenario.dropout_duration_s.toFixed(1) + " s dropout configured";
    setText("scenario-details", details);
    const runKey = (physical?.run_id ?? state.source) + ":" + state.scenario.epoch;
    if (runKey !== lastRun) {
      history = []; frozenHistory = null; lastSampleTime = -1; lastRun = runKey;
      $("pause-chart").textContent = "Pause chart";
      $("pause-chart").setAttribute("aria-pressed", "false");
    }
    if (state.simulation_s !== lastSampleTime) {
      if (state.simulation_s < lastSampleTime) history = [];
      history.push({ t: state.simulation_s, yaw, rate,
        roll: threeAxis ? physical.roll_rad*radiansToDegrees : null,
        pitch: threeAxis ? physical.pitch_rad*radiansToDegrees : null,
        target: tracking?.target_world_rad == null ? null : tracking.target_world_rad*radiansToDegrees,
        error: tracking?.target_error_rad == null ? null : tracking.target_error_rad*radiansToDegrees,
        torque: tracking ? (threeAxis ? Math.hypot(...physical.motor_torque_nm) : physical.applied_motor_torque_nm) : null,
        requested: tracking ? (threeAxis ? Math.hypot(...tracking.requested_motor_torque_nm) : tracking.requested_motor_torque_nm) : null });
      history = history.filter((sample) => sample.t >= state.simulation_s - 20).slice(-220);
      lastSampleTime = state.simulation_s;
      if (!frozenHistory) drawChart();
    }
    showConnection(true);
  }

  function unit(text) {
    const span = document.createElement("span");
    span.textContent = text;
    return span;
  }

  function showConnection(live) {
    $("view-status").className = "view-status " + (live ? "live" : "offline");
    $("view-status").replaceChildren(document.createElement("i"),
      document.createTextNode(live ? "Local view live" : "View disconnected"));
    const usable = live && state && (state.attitude.usable || state.dynamics?.dimensions === 3);
    $("pose-label").textContent = usable ? "Current simulated pose" :
      (havePose ? "Last usable pose · held for reference" : "No usable attitude");
    $("pose-label").parentElement.className = "scene-corner " +
      (usable ? "usable" : "historical");
  }

  async function refresh() {
    if (polling) return;
    polling = true;
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 1000);
    try {
      const response = await fetch("/api/state", { cache: "no-store", signal: controller.signal });
      if (!response.ok) throw new Error("Simulator view is unavailable");
      const data = await response.json();
      if (data.schema !== 1) throw new Error("Unsupported diagnostic snapshot");
      if (data.running) showState(data);
    } catch (_) {
      showConnection(false);
      setText("sample-status", "View disconnected");
      setText("sample-description", "Showing history. Waiting for the local simulator.");
      $("sample-dot").className = "availability-dot waiting";
    } finally {
      clearTimeout(timeout);
      polling = false;
    }
  }

  // A small perspective renderer: world +Z is up and the body rotates about +Z.
  const add = (a,b) => a.map((v,i) => v+b[i]);
  const sub = (a,b) => a.map((v,i) => v-b[i]);
  const dot = (a,b) => a.reduce((sum,v,i) => sum+v*b[i],0);
  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const normalize = (a) => { const d = Math.hypot(...a); return a.map(v => v/d); };
  const rotate = (p,a) => {
    if (lastQuaternion) {
      const [w,x,y,z] = lastQuaternion, v = [x,y,z];
      const t = cross(v,p).map(value=>2*value), second = cross(v,t);
      return p.map((value,i)=>value+w*t[i]+second[i]);
    }
    return [Math.cos(a)*p[0]-Math.sin(a)*p[1], Math.sin(a)*p[0]+Math.cos(a)*p[1],p[2]];
  };

  function drawCube() {
    const box = canvas.getBoundingClientRect();
    const width = box.width, height = box.height;
    if (!width || !height) return;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(width*ratio) || canvas.height !== Math.round(height*ratio)) {
      canvas.width = Math.round(width*ratio); canvas.height = Math.round(height*ratio);
    }
    context.setTransform(ratio,0,0,ratio,0,0);
    context.clearRect(0,0,width,height);
    const eye = [view.distance*Math.cos(view.elevation)*Math.cos(view.azimuth),
      view.distance*Math.cos(view.elevation)*Math.sin(view.azimuth),
      view.distance*Math.sin(view.elevation)];
    const forward = normalize(eye.map(v => -v));
    const right = normalize(cross(forward,[0,0,1]));
    const up = cross(right,forward);
    const focal = Math.min(width*.9,height)*2.55;
    const project = (point) => {
      const relative = sub(point,eye), depth = dot(relative,forward);
      return [width*.5 + focal*dot(relative,right)/depth,
        height*.48 - focal*dot(relative,up)/depth,depth];
    };
    const line = (points, color, size=1) => {
      context.beginPath();
      points.map(project).forEach((p,i) => i ? context.lineTo(p[0],p[1]) : context.moveTo(p[0],p[1]));
      context.strokeStyle=color;context.lineWidth=size;context.stroke();
    };
    const label = (point, text, color, size=10) => {
      const p=project(point);
      context.font=size+"px Segoe UI, sans-serif";context.fillStyle=color;
      context.textAlign="center";context.fillText(text,p[0],p[1]);
    };

    for(let i=-4;i<=4;i++) {
      const value=i*.45;
      line([[-1.8,value,-.7],[1.8,value,-.7]],"#25375060",.7);
      line([[value,-1.8,-.7],[value,1.8,-.7]],"#25375060",.7);
    }
    const ring=[];
    for(let i=0;i<=100;i++) {
      const angle=i/100*Math.PI*2;ring.push([1.12*Math.cos(angle),1.12*Math.sin(angle),-.69]);
    }
    line(ring,"#334860",.8);
    if (state?.tracking?.target_direction_world) {
      const target = state.tracking.target_direction_world;
      line([[0,0,0],target.map(v=>v*1.6)],"#b9a3ff",2);
      label(target.map(v=>v*1.85),"TARGET","#b9a3ff",9);
    } else if (state?.tracking?.target_world_rad != null) {
      const target = state.tracking.target_world_rad;
      line([[0,0,-.68],[1.6*Math.cos(target),1.6*Math.sin(target),-.68]],"#b9a3ff",2);
      label([1.8*Math.cos(target),1.8*Math.sin(target),-.65],"TARGET","#b9a3ff",9);
    }
    const usable = state && (state.attitude.usable || state.dynamics?.dimensions === 3) && performance.now()-lastGood < 1100;
    const yaw = havePose ? lastYaw : 0;
    const arc=[];
    for(let i=0;i<=32;i++) {
      const angle=yaw*i/32;arc.push([1.12*Math.cos(angle),1.12*Math.sin(angle),-.68]);
    }
    if(havePose)line(arc,usable?"#60ded2":"#807257",2.5);
    const axisOrigin=[-1.2,-1.15,-.68];
    line([axisOrigin,add(axisOrigin,[.65,0,0])],"#60ded2aa",1.4);
    line([axisOrigin,add(axisOrigin,[0,.65,0])],"#b9a3ffaa",1.4);
    line([axisOrigin,add(axisOrigin,[0,0,.65])],"#e8bc7baa",1.4);
    label(add(axisOrigin,[.77,0,0]),"X","#60ded2");
    label(add(axisOrigin,[0,.77,0]),"Y","#b9a3ff");
    label(add(axisOrigin,[0,0,.75]),"Z","#e8bc7b");

    const d=.55;
    const faces=[
      {n:[1,0,0],v:[[d,-d,-d],[d,d,-d],[d,d,d],[d,-d,d]],fill:"#1c6c76",camera:true},
      {n:[-1,0,0],v:[[-d,d,-d],[-d,-d,-d],[-d,-d,d],[-d,d,d]],fill:"#243649"},
      {n:[0,1,0],v:[[d,d,-d],[-d,d,-d],[-d,d,d],[d,d,d]],fill:"#35466d"},
      {n:[0,-1,0],v:[[-d,-d,-d],[d,-d,-d],[d,-d,d],[-d,-d,d]],fill:"#243951"},
      {n:[0,0,1],v:[[-d,-d,d],[d,-d,d],[d,d,d],[-d,d,d]],fill:"#4c5e82"},
      {n:[0,0,-1],v:[[-d,d,-d],[d,d,-d],[d,-d,-d],[-d,-d,-d]],fill:"#192737"}
    ].map(face => {
      const normal=rotate(face.n,yaw),center=normal.map(v=>v*d);
      return {...face,normal,center,vertices:face.v.map(p=>rotate(p,yaw)),depth:project(center)[2]};
    }).filter(face=>dot(face.normal,sub(eye,face.center))>0).sort((a,b)=>b.depth-a.depth);
    context.globalAlpha=usable?1:.35;
    for(const face of faces) {
      const points=face.vertices.map(project);
      context.beginPath();
      points.forEach((p,i)=>i?context.lineTo(p[0],p[1]):context.moveTo(p[0],p[1]));
      context.closePath();context.fillStyle=face.fill;context.fill();
      context.strokeStyle="#95b6d077";context.lineWidth=1.2;context.stroke();
      // Panel seams give the illustrative cube a readable sense of orientation.
      const center=face.center;
      for(const vertex of face.vertices) {
        const inset=vertex.map((v,i)=>center[i]+(v-center[i])*.80);
        line([inset,center],"#9ab3d019",.8);
      }
      if(face.camera) {
        label(rotate([.558,0,.13],yaw),"CAMERA","#b7f5ed",9);
        const p=project(rotate([.568,0,-.06],yaw));
        context.beginPath();context.arc(p[0],p[1],Math.max(5,focal/eye.length/80),0,Math.PI*2);
        context.fillStyle="#102d3a";context.fill();context.strokeStyle="#68d8d7";context.stroke();
      }
      if(face.n[2]===1)label(rotate([0,0,.57],yaw),"CUBE ADCS","#b8c9e0",10);
    }
    line([rotate([.60,0,0],yaw),rotate([1.52,0,0],yaw)],"#60ded2",1.7);
    line([rotate([1.38,-.08,0],yaw),rotate([1.52,0,0],yaw),rotate([1.38,.08,0],yaw)],"#60ded2",1.5);
    label(rotate([1.65,0,.05],yaw),"+X BODY","#82dcd6",9);
    context.globalAlpha=1;
    context.font="9px Segoe UI,sans-serif";context.fillStyle="#536b88";
    context.textAlign="left";context.fillText("Drag to orbit · scroll to zoom",24,height-16);
  }

  function drawChart() {
    const svg=$("history-chart"), bounds=svg.getBoundingClientRect();
    const width=Math.max(bounds.width,300),height=Math.max(bounds.height,140);
    svg.setAttribute("viewBox","0 0 "+width+" "+height);
    const data=frozenHistory || history;
    const usable=data.filter(p=>Number.isFinite(p[chartKind]));
    $("chart-empty").textContent=data.length?"No usable data in this window":"Waiting for samples";
    $("chart-empty").hidden=usable.length>0;
    // hidden must override the presentation style used for centering.
    $("chart-empty").style.display=usable.length?"none":"flex";
    const left=42,right=12,top=17,bottom=27;
    const end=data.length?data[data.length-1].t:20,start=end-20;
    const isTorque=chartKind==="torque";
    const max=Math.max(isTorque ? .001 : chartKind==="yaw" ? 25 : 5,...usable.map(p=>Math.abs(p[chartKind])),
      ...(isTorque?data.map(p=>Math.abs(p.requested ?? 0)):[]));
    const limit=isTorque?max*1.15:Math.ceil(max/5)*5;
    const units=isTorque?" N m":chartKind==="rate"?"°/s":"°";
    const X=t=>left+(t-start)/20*(width-left-right);
    const Y=v=>top+(limit-v)/(2*limit)*(height-top-bottom);
    const color=chartKind==="yaw"?"#60ded2":"#b9a3ff";
    let markup='<defs><linearGradient id="chart-shade" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="'+color+'" stop-opacity=".15"/><stop offset="1" stop-color="'+color+'" stop-opacity=".01"/></linearGradient></defs>';
    for(let i=0;i<=4;i++) {
      const v=limit-i*limit/2,y=Y(v);
      markup+='<line x1="'+left+'" y1="'+y+'" x2="'+(width-right)+'" y2="'+y+'" stroke="'+(v===0?"#33455e":"#213047")+'" stroke-width="'+(v===0?1:.65)+'"/>';
      markup+='<text x="'+(left-10)+'" y="'+(y+3)+'" fill="#637b99" text-anchor="end" font-family="Segoe UI,sans-serif" font-size="9">'+(isTorque?v.toFixed(3):v)+units+'</text>';
    }
    for(let i=0;i<=4;i++) {
      const x=left+i/4*(width-left-right);
      markup+='<text x="'+x+'" y="'+(height-6)+'" fill="#59718e" text-anchor="'+(i===0?"start":i===4?"end":"middle")+'" font-family="Segoe UI,sans-serif" font-size="9">'+(i===4?"now":(-20+i*5)+" s")+'</text>';
    }
    let segment=[];
    const flush=()=>{
      if(!segment.length)return;
      const path=segment.map((p,i)=>(i?"L":"M")+X(p.t).toFixed(2)+","+Y(p[chartKind]).toFixed(2)).join(" ");
      markup+='<path d="'+path+' L'+X(segment[segment.length-1].t).toFixed(2)+','+Y(0).toFixed(2)+' L'+X(segment[0].t).toFixed(2)+','+Y(0).toFixed(2)+' Z" fill="url(#chart-shade)"/>';
      markup+='<path d="'+path+'" fill="none" stroke="'+color+'" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round"/>';
      segment=[];
    };
    for(const point of data) {
      if(!Number.isFinite(point[chartKind]))flush();
      else {
        if(segment.length&&point.t-segment[segment.length-1].t>.5)flush();
        segment.push(point);
      }
    }
    flush();
    if(isTorque) {
      const requested=data.filter(p=>Number.isFinite(p.requested));
      const path=requested.map((p,i)=>(i?"L":"M")+X(p.t).toFixed(2)+","+Y(p.requested).toFixed(2)).join(" ");
      markup+='<path d="'+path+'" fill="none" stroke="#efc379" stroke-width="1.4" stroke-dasharray="4 3"/>';
    }
    svg.innerHTML=markup;
    const threeAxis=state?.dynamics?.dimensions===3;
    const legends={yaw:"Body Euler yaw · degrees",roll:"Body Euler roll · degrees",pitch:"Body Euler pitch · degrees",rate:threeAxis?"Body angular speed |ω| · degrees / second":"Body yaw rate · degrees / second",target:"Target world yaw · degrees",
      error:threeAxis?"Pointing error · degrees":"Wrapped target − body error · degrees",
      torque:threeAxis?"Applied / requested motor torque vector norms · N m":"Applied torque (solid) / requested (dashed) · N m"};
    setText("chart-legend",legends[chartKind]);
    document.querySelector(".legend-dot").style.background=color;
  }

  let dragging=null;
  canvas.addEventListener("pointerdown",event=>{
    dragging={x:event.clientX,y:event.clientY};
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove",event=>{
    if(!dragging)return;
    view.azimuth-=(event.clientX-dragging.x)*.008;
    view.elevation=Math.max(.15,Math.min(1.3,view.elevation+(event.clientY-dragging.y)*.006));
    dragging={x:event.clientX,y:event.clientY};
  });
  canvas.addEventListener("pointerup",()=>dragging=null);
  canvas.addEventListener("pointercancel",()=>dragging=null);
  canvas.addEventListener("wheel",event=>{
    event.preventDefault();
    view.distance=Math.max(4.5,Math.min(10,view.distance+event.deltaY*.004));
  },{passive:false});
  $("reset-view").addEventListener("click",()=>Object.assign(view,referenceView));
  $("pause-chart").addEventListener("click",()=>{
    frozenHistory=frozenHistory?null:history.map(point=>({...point}));
    $("pause-chart").setAttribute("aria-pressed",String(Boolean(frozenHistory)));
    setText("pause-chart",frozenHistory?"Resume chart":"Pause chart");
    setText("chart-note",frozenHistory?"Chart paused · simulator continues":"Last 20 seconds · gaps mean no usable data");
    drawChart();
  });
  document.querySelectorAll("[data-chart]").forEach(button=>button.addEventListener("click",()=>{
    chartKind=button.dataset.chart;
    document.querySelectorAll("[data-chart]").forEach(item=>item.setAttribute("aria-pressed",String(item===button)));
    drawChart();
  }));
  new ResizeObserver(()=>{drawCube();drawChart();}).observe($("cube-view"));
  let lastFrame=0;
  function animate(now) {
    if(now-lastFrame>33) {
      drawCube();lastFrame=now;
      if(lastGood&&now-lastGood>1100)showConnection(false);
    }
    requestAnimationFrame(animate);
  }
  drawChart();refresh();setInterval(refresh,100);requestAnimationFrame(animate);
})();
