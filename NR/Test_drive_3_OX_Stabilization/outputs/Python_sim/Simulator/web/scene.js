"use strict";
// Simulator-only scene control: posts to the local page's own API, never to the TMTC link.
(() => {
  const box = document.getElementById("scene-control");
  if (!box) return;
  const status = document.getElementById("scene-status");
  const num = id => Number(document.getElementById(id).value);

  async function post(route, body) {
    try {
      const response = await fetch("/api/scene/" + route, {
        method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
      status.textContent = response.ok ? "Sent: " + route : "Rejected (" + response.status + "): " + (await response.text());
    } catch (error) {
      status.textContent = "Not sent: " + error.message;
    }
  }

  document.getElementById("scene-place").addEventListener("click",
    () => post("point", {azimuth_deg: num("scene-azimuth"), elevation_deg: num("scene-elevation")}));
  document.getElementById("scene-clear").addEventListener("click", () => post("clear", {}));
  document.getElementById("scene-reset").addEventListener("click", () => post("reset", {}));

  // Show the block only for the three-wheel (webcam3d) profile.
  fetch("/api/state", {cache: "no-store"}).then(r => r.json()).then(state => {
    if (state?.dynamics?.dimensions === 3) box.hidden = false;
  }).catch(() => {});
})();
