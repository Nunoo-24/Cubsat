"use strict";
(() => {
  const $ = id => document.getElementById(id), preview = $("camera-preview");
  const ctx = preview.getContext("2d", {willReadFrequently:true}), video = $("camera-video");
  let stream = null, session = null, source = null, seq = 0, busy = false, starting = false;
  let generation = 0, lastFrame = -Infinity, replayStart = 0, unavailable = false;
  const degrees = value => value === null || value === undefined ? "—" : (value*180/Math.PI).toFixed(2)+"°";
  const message = text => { $("camera-status").textContent = text; };
  function controls(active) {
    for (const id of ["start-camera", "start-replay", "camera-fov", "camera-center", "camera-sign", "tracking-feedback"])
      $(id).disabled = active || starting;
    $("stop-camera").disabled = !active && !starting;
  }
  async function post(action, data) {
    const abort = new AbortController(), timeout = setTimeout(() => abort.abort(), 1000);
    try {
      const response = await fetch("/api/scenario/"+action, {method:"POST", headers:{"Content-Type":"application/json"},
        body:JSON.stringify(data), signal:abort.signal, cache:"no-store"});
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || "Scenario input rejected");
      return result;
    } finally { clearTimeout(timeout); }
  }
  function releaseCamera() {
    if (stream) for (const track of stream.getTracks()) track.stop();
    stream = null; video.srcObject = null;
  }
  async function stop() {
    generation++; starting = false;
    const oldSession = session;
    session = null; source = null; releaseCamera(); controls(false);
    message("Stopped · last direction held by the simulator");
    if (oldSession !== null) {
      try { await post("stop", {session:oldSession}); }
      catch (_) { message("Camera stopped · stop message failed; stale-input hold will apply"); }
    }
  }
  async function start(kind) {
    if (starting || session !== null) return;
    starting = true; controls(false);
    const mine = ++generation;
    try {
      if (kind === "webcam") {
        if (!navigator.mediaDevices?.getUserMedia) throw new Error("Camera unavailable: use localhost in a browser with camera support");
        message("Waiting for camera permission…");
        const acquired = await navigator.mediaDevices.getUserMedia({audio:false,
          video:{width:{ideal:640},height:{ideal:480},frameRate:{ideal:15,max:30}}});
        if (mine !== generation) { acquired.getTracks().forEach(track => track.stop()); return; }
        stream = acquired; video.srcObject = stream; await video.play();
        const scale = Math.min(320/video.videoWidth, 240/video.videoHeight);
        preview.width = Math.max(2,Math.round(video.videoWidth*scale));
        preview.height = Math.max(2,Math.round(video.videoHeight*scale));
        stream.getVideoTracks()[0].addEventListener("ended", () => {
          if (session !== null) { stop(); message("Camera disconnected · holding last direction"); }
        });
      } else { preview.width = 320; preview.height = 240; }
      if (mine !== generation) return;
      const result = await post("session", {source:kind, hfov_deg:Number($("camera-fov").value),
        center_fraction:Number($("camera-center").value), sign:Number($("camera-sign").value),
        feedback:$("tracking-feedback").value});
      if (mine !== generation) { await post("stop", {session:result.session}); return; }
      session = result.session; source = kind; seq = 0; lastFrame = -Infinity;
      replayStart = performance.now(); unavailable = false;
      message(kind === "webcam" ? "Webcam active · keep one black point on a light background" :
        "SYNTHETIC REPLAY · moving point, with a 2 s loss every 12 s");
    } catch (error) {
      releaseCamera();
      message(error.name === "NotAllowedError" ? "Camera permission denied · allow access and try again, or use replay" :
        error.name === "NotFoundError" ? "No webcam found · connect a camera or use replay" : error.message);
    } finally { starting = false; controls(session !== null); }
  }
  function acquire(now) {
    if (session === null || busy || unavailable || now-lastFrame < 80) return;
    const captured = performance.now(), mine = generation, activeSession = session;
    if (source === "webcam" && video.readyState < 2) return;
    if (source === "webcam") ctx.drawImage(video,0,0,preview.width,preview.height);
    else {
      const t = (now-replayStart)/1000;
      ctx.fillStyle = "#f6f5ef"; ctx.fillRect(0,0,preview.width,preview.height);
      if (!(t%12 >= 7 && t%12 < 9)) {
        ctx.fillStyle = "#080808"; ctx.beginPath();
        ctx.arc(preview.width*(.5+.28*Math.sin(t*Math.PI/8)),preview.height*(.5+.22*Math.sin(t*Math.PI/6)),8,0,Math.PI*2); ctx.fill();
      }
    }
    lastFrame = now;
    const image = ctx.getImageData(0,0,preview.width,preview.height);
    const point = BlackPoint.detect(image.data,preview.width,preview.height,Number($("camera-threshold").value));
    $("detection-status").textContent = point ? `Point detected · score ${point.confidence.toFixed(2)} · (${point.x_px.toFixed(1)}, ${point.y_px.toFixed(1)}) px` : "No unambiguous point · last direction held";
    if (point) {
      ctx.strokeStyle = "#00a48d"; ctx.lineWidth = 2; ctx.beginPath();
      ctx.arc(point.x_px,point.y_px,13,0,Math.PI*2);ctx.stroke();
      ctx.beginPath();ctx.moveTo(point.x_px-18,point.y_px);ctx.lineTo(point.x_px+18,point.y_px);
      ctx.moveTo(point.x_px,point.y_px-18);ctx.lineTo(point.x_px,point.y_px+18);ctx.stroke();
    }
    ctx.strokeStyle = "#7d79bd88";ctx.beginPath();
    const center = Number($("camera-center").value)*(preview.width-1);
    ctx.moveTo(center,0);ctx.lineTo(center,preview.height);ctx.stroke();
    busy = true;
    post("frame", {session:activeSession, seq:seq++, capture_ms:captured, age_ms:performance.now()-captured,
      width:preview.width, height:preview.height,
      point:point ? {x_px:point.x_px,y_px:point.y_px,confidence:point.confidence} : null})
      .catch(error => { if (mine === generation) message("Input interrupted · "+error.message+"; last direction held"); })
      .finally(() => { busy = false; });
  }
  function animate(now) { acquire(now); requestAnimationFrame(animate); }
  // A new decoded frame triggers webcam capture. RAF only drives replay/fallback.
  if ("requestVideoFrameCallback" in video) {
    const frame = now => { if (source === "webcam") acquire(now); video.requestVideoFrameCallback(frame); };
    video.requestVideoFrameCallback(frame);
    const replay = now => { if (source !== "webcam") acquire(now); requestAnimationFrame(replay); };
    requestAnimationFrame(replay);
  } else requestAnimationFrame(animate);
  $("start-camera").addEventListener("click", () => start("webcam"));
  $("start-replay").addEventListener("click", () => start("replay"));
  $("stop-camera").addEventListener("click", stop);
  $("camera-mirror").addEventListener("change", () => preview.classList.toggle("mirrored", $("camera-mirror").checked));
  window.addEventListener("pagehide", () => { generation++; releaseCamera(); });
  // Values are plant/scenario diagnostics, never assignments to the rendered body pose.
  window.WebcamView = {update(state) {
    const t = state.tracking;
    $("tracking-panel").hidden = !t;
    if (!t) return;
    $("tracking-state").textContent = t.state;
    const threeAxis = t.dimensions === 3;
    $("tracking-scope").textContent = threeAxis ? "LOCAL SCENARIO INPUT / THREE-WHEEL DEMO" : "LOCAL SCENARIO INPUT / YAW-ONLY REGRESSION";
    $("tracking-disclaimer").textContent = threeAxis ?
      "THREE-WHEEL DEMO · Coupled quaternion plant with hypothetical mounting, inertias, gains and limits. A point gives 2 angular DOF; world-up defines roll with ideal feedback. No S1, native bridge, delivered firmware, SIL or hardware calibration. Last direction is held on loss/stop. Center anchors to current full pose. Image down → body −Z; mirror affects preview only." :
      "YAW-ONLY REGRESSION · DYN1 models one axis, not the full three-wheel kit. Python demo PD with ideal plant state; hypothetical limits. Last direction is held on loss/stop. No S1/native/Cube_Firmware/SIL claim.";
    $("target-angle").textContent = degrees(t.target_world_rad)+(threeAxis ? " / "+degrees(t.target_elevation_rad) : "");
    $("limited-reference").textContent = threeAxis && t.reference_quaternion_wxyz ?
      "q ["+t.reference_quaternion_wxyz.map(v=>v.toFixed(3)).join(", ")+"]" : degrees(t.reference_rad);
    $("tracking-error").textContent = degrees(t.target_error_rad);
    $("requested-torque").textContent = (Array.isArray(t.requested_motor_torque_nm) ?
      t.requested_motor_torque_nm.map(v=>v.toFixed(4)).join(" / ") : t.requested_motor_torque_nm.toFixed(4))+" N m";
    $("tracking-limits").textContent = `Demo: ±${t.controller.max_torque_nm} N m per motor · reference ${(t.controller.max_reference_rate_rad_s*180/Math.PI).toFixed(0)}°/s · wheel guard ${t.controller.max_wheel_relative_rad_s} rad/s${t.wheel_limited ? " · WHEEL GUARD ACTIVE" : ""}${t.wheel_limit_exceeded ? " · RATE ABOVE GUARD (no state clipping or unloading)" : ""}`;
    $("feedback-state").textContent = t.config?.feedback === "virtual" ?
      "Synthetic virtual camera → detector → ideal capture-pose compensation → demo control" :
      "Angular reference → demo control with ideal plant-state feedback";
    $("capture-info").textContent = t.last_frame ?
      `Frame ${t.last_frame.seq} · browser ${t.last_frame.capture_browser_ms.toFixed(1)} ms · ingest ${(t.last_frame.ingest_simulation_us/1e6).toFixed(3)} s simulation · queue drops ${t.input_queue_dropped}` :
      "No frame ingested. Browser capture and simulation clocks are distinct.";
    const v = t.virtual_camera, virtual = $("virtual-preview"), vc = virtual.getContext("2d");
    if (v && virtual.height !== v.height) virtual.height = v.height;
    vc.fillStyle = "#f6f5ef"; vc.fillRect(0,0,virtual.width,virtual.height);
    if (v?.usable) { vc.fillStyle = "#080808"; vc.beginPath();vc.arc(v.x_px,v.y_px,3.5,0,Math.PI*2);vc.fill(); }
    $("virtual-status").textContent = v?.usable ? (threeAxis ? "Body direction ["+v.direction_body.map(x=>x.toFixed(3)).join(", ")+"]" : "Detected bearing "+degrees(v.bearing_rad)) :
      "No virtual detection · hold if visual feedback is selected";
  }};
  controls(false); requestAnimationFrame(() => {
    ctx.fillStyle = "#eaece8";ctx.fillRect(0,0,preview.width,preview.height);
    ctx.fillStyle = "#576875";ctx.font = "13px Segoe UI";ctx.textAlign = "center";
    ctx.fillText("Start webcam or synthetic replay",preview.width/2,preview.height/2);
  });
})();
