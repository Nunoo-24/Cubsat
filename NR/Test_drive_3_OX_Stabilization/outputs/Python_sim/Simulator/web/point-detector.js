"use strict";
// Pure RGBA detector. Also exported to Node for synthetic-frame regression tests.
((root) => {
  function detect(rgba, width, height, threshold = 70) {
    if (rgba.length !== width * height * 4 || width < 2 || width > 640 || height < 2 || height > 480)
      throw new Error("Invalid RGBA frame");
    const dark = new Uint8Array(width * height), candidates = [];
    for (let i = 0; i < dark.length; i++)
      dark[i] = (.2126 * rgba[i*4] + .7152 * rgba[i*4+1] + .0722 * rgba[i*4+2]) < threshold ? 1 : 0;
    for (let start = 0; start < dark.length; start++) {
      if (!dark[start]) continue;
      const stack = [start]; dark[start] = 0;
      let area = 0, sx = 0, sy = 0, left = width, right = 0, top = height, bottom = 0;
      while (stack.length) {
        const i = stack.pop(), x = i % width, y = Math.floor(i / width);
        area++; sx += x; sy += y;
        left = Math.min(left,x); right = Math.max(right,x); top = Math.min(top,y); bottom = Math.max(bottom,y);
        const neighbors = [];
        if (x) neighbors.push(i-1); if (x+1 < width) neighbors.push(i+1);
        if (y) neighbors.push(i-width); if (y+1 < height) neighbors.push(i+width);
        for (const n of neighbors) if (dark[n]) { dark[n] = 0; stack.push(n); }
      }
      const bw = right-left+1, bh = bottom-top+1, fill = area/(bw*bh);
      if (area >= 5 && area <= width*height*.04 && left > 0 && top > 0 && right < width-1 &&
          bottom < height-1 && bw/bh >= .4 && bw/bh <= 2.5 && fill >= .35)
        candidates.push({x_px:sx/area, y_px:sy/area, area, confidence:Math.min(1,fill)});
    }
    candidates.sort((a,b) => b.area-a.area);
    if (!candidates.length || (candidates.length > 1 && candidates[1].area >= .7*candidates[0].area)) return null;
    return candidates[0];
  }
  root.BlackPoint = {detect};
  if (typeof module !== "undefined") module.exports = {detect};
})(typeof window !== "undefined" ? window : globalThis);
