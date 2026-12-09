"use strict";
// Browser detector exercised with actual RGBA frames, no camera/DOM dependency.
const assert = require("node:assert/strict");
const {detect} = require("../Simulator/web/point-detector.js");
const width = 320, height = 240;
function blank(value=255) { return new Uint8ClampedArray(width*height*4).fill(value); }
function dot(frame,x,y,r=8) {
  for(let row=0;row<height;row++) for(let col=0;col<width;col++)
    if((col-x)**2+(row-y)**2<=r*r) { const i=(row*width+col)*4; frame[i]=frame[i+1]=frame[i+2]=0; frame[i+3]=255; }
}
let count = 0;
function test(name,check) { check(); count++; console.log("ok - "+name); }
test("blank and all-dark frames are unavailable",()=>{
  assert.equal(detect(blank(),width,height),null);assert.equal(detect(blank(0),width,height),null);
});
test("centroid and area follow a point across the image",()=>{
  for(const x of [40,160,280]) { const frame=blank();dot(frame,x,100);const p=detect(frame,width,height);
    assert.ok(p);assert.equal(p.x_px,x);assert.equal(p.y_px,100);assert.ok(p.area>150);assert.ok(p.confidence>.35); }
});
test("similarly sized competing dots are rejected",()=>{
  const frame=blank();dot(frame,80,100);dot(frame,220,100);assert.equal(detect(frame,width,height),null);
});
test("border and wide dark strips are rejected",()=>{
  const frame=blank();dot(frame,0,100);assert.equal(detect(frame,width,height),null);
  for(let x=30;x<290;x++) for(let y=40;y<45;y++) {const i=(y*width+x)*4;frame[i]=frame[i+1]=frame[i+2]=0;}
  assert.equal(detect(frame,width,height),null);
});
test("threshold and isolated noise are handled deterministically",()=>{
  const frame=blank();dot(frame,170,100);
  for(let i=0;i<20;i++) {const p=((i*37)%height*width+(i*19)%width)*4;frame[p]=frame[p+1]=frame[p+2]=0;}
  assert.ok(Math.abs(detect(frame,width,height).x_px-170)<1);
  assert.throws(()=>detect(new Uint8Array(10),width,height));
});
console.log(`${count} detector checks passed (synthetic frames; no webcam)`);
