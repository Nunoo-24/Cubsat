"use strict";
// DOM/media mocks only; these tests never request a real camera.
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict");
const script=fs.readFileSync(require("node:path").join(__dirname,"../Simulator/web/webcam.js"),"utf8");
function harness(acquire) {
  const elements=new Map(),frames=[],requests=[];let cameraCalls=0;
  const context={fillRect(){},fillText(){},drawImage(){},beginPath(){},arc(){},stroke(){},fill(){},
    moveTo(){},lineTo(){},getImageData(){return {data:new Uint8ClampedArray(320*240*4).fill(255)};}};
  const get=id=>{
    if(!elements.has(id))elements.set(id,{value:"",textContent:"",width:320,height:240,videoWidth:640,videoHeight:360,
      handlers:{},classList:{toggle(){}},getContext:()=>context,addEventListener(name,handler){this.handlers[name]=handler;},
      play:async()=>{},readyState:3});
    return elements.get(id);
  };
  for(const [id,value] of Object.entries({"camera-fov":"60","camera-center":"0.5","camera-sign":"-1",
    "tracking-feedback":"reference","camera-threshold":"70"}))get(id).value=value;
  const c={document:{getElementById:get},window:{addEventListener(){}},
    navigator:{mediaDevices:{getUserMedia:async args=>{cameraCalls++;assert.equal(args.audio,false);return acquire(args);}}},
    performance:{now:()=>1000},requestAnimationFrame:fn=>frames.push(fn),setTimeout,clearTimeout,AbortController,
    BlackPoint:{detect:()=>null},fetch:async(url,options)=>{
      requests.push({url,data:JSON.parse(options.body)});
      return {ok:true,json:async()=>({accepted:true,session:1})};
    }};
  vm.createContext(c);vm.runInContext(script,c);
  return {get,frames,requests,cameraCalls:()=>cameraCalls};
}
function camera() {
  let stops=0;const track={stop(){stops++;},addEventListener(){}};
  return {stream:{getTracks:()=>[track],getVideoTracks:()=>[track]},stops:()=>stops};
}
async function main() {
  let count=0;
  async function test(name,fn){await fn();count++;console.log("ok - "+name);}
  await test("load never requests camera; replay sends metadata, not images",async()=>{
    const h=harness(()=>{throw new Error("must not request camera");});
    assert.equal(h.cameraCalls(),0);await h.get("start-replay").handlers.click();
    assert.equal(h.cameraCalls(),0);assert.equal(h.requests[0].data.source,"replay");
    for(const callback of h.frames.splice(0))callback(1000);
    await new Promise(resolve=>setTimeout(resolve,0));
    const frame=h.requests.find(r=>r.url.endsWith("/frame"));
    assert.ok(frame);assert.equal(frame.data.point,null);
    assert.ok(!("image" in frame.data));assert.ok(!("pixels" in frame.data));
    await h.get("stop-camera").handlers.click();assert.ok(h.requests.some(r=>r.url.endsWith("/stop")));
  });
  await test("permission denied and missing camera are visible and retryable",async()=>{
    for(const name of ["NotAllowedError","NotFoundError"]){
      const h=harness(()=>{const error=new Error("unavailable");error.name=name;throw error;});
      await h.get("start-camera").handlers.click();
      assert.equal(h.cameraCalls(),1);assert.equal(h.requests.length,0);
      assert.match(h.get("camera-status").textContent,name==="NotAllowedError"?/permission denied/:/No webcam/);
      assert.equal(h.get("start-camera").disabled,false);
    }
  });
  await test("camera start preserves aspect and stop releases tracks",async()=>{
    const cam=camera(),h=harness(()=>cam.stream);
    await h.get("start-camera").handlers.click();assert.equal(h.cameraCalls(),1);
    assert.equal(h.get("camera-preview").width,320);assert.equal(h.get("camera-preview").height,180);
    assert.equal(h.requests[0].data.source,"webcam");
    await h.get("stop-camera").handlers.click();assert.equal(cam.stops(),1);
    assert.equal(h.get("camera-video").srcObject,null);assert.equal(h.get("start-camera").disabled,false);
  });
  await test("stop during permission releases late stream without a session",async()=>{
    let resolve;const pending=new Promise(r=>resolve=r),cam=camera(),h=harness(()=>pending);
    const starting=h.get("start-camera").handlers.click();
    await h.get("stop-camera").handlers.click();resolve(cam.stream);await starting;
    assert.equal(cam.stops(),1);assert.equal(h.requests.length,0);
    assert.equal(h.get("start-camera").disabled,false);
  });
  console.log(`${count} lifecycle checks passed (mock media; no real webcam)`);
}
main().catch(error=>{console.error(error);process.exitCode=1;});
