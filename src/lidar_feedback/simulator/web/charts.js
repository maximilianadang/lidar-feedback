import { ink, slabColor } from "./plot-style.js";

function plot(canvas, bounds, xLabel, yLabel, dark = false) {
  const w = canvas.clientWidth,
    h = canvas.clientHeight,
    dpr = Math.min(devicePixelRatio || 1, 2);
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  const ctx = canvas.getContext("2d");
  ctx.scale(dpr, dpr);
  const left = 49,
    right = w - 14,
    top = 8,
    bottom = h - 37;
  const [x0, x1, y0, y1] = bounds;
  const px = (x) => left + ((x - x0) / (x1 - x0)) * (right - left);
  const py = (y) => bottom - ((y - y0) / (y1 - y0)) * (bottom - top);
  ctx.fillStyle = dark ? "#142e38" : "#f3f7f5";
  ctx.fillRect(left, top, right - left, bottom - top);
  ctx.font = "12px system-ui";
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const x = x0 + ((x1 - x0) * i) / 4,
      y = y0 + ((y1 - y0) * i) / 4;
    ctx.fillStyle = "#526968";
    ctx.textAlign = "center";
    ctx.fillText(format(x), px(x), bottom + 14);
    ctx.textAlign = "right";
    ctx.fillText(format(y), left - 5, py(y) + 4);
    ctx.strokeStyle = dark ? "#34505a" : "#d9e3df";
    ctx.beginPath();
    ctx.moveTo(px(x), top);
    ctx.lineTo(px(x), bottom);
    ctx.moveTo(left, py(y));
    ctx.lineTo(right, py(y));
    ctx.stroke();
  }
  ctx.fillStyle = "#3f5c59";
  ctx.textAlign = "center";
  ctx.fillText(xLabel, (left + right) / 2, h - 5);
  ctx.save();
  ctx.translate(13, (top + bottom) / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText(yLabel, 0, 0);
  ctx.restore();
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, right - left, bottom - top);
  ctx.clip();
  return { ctx, px, py, close: () => ctx.restore() };
}

function format(x) {
  if (Math.abs(x) < 0.001 && x !== 0) return x.toExponential(0);
  return Number(x.toPrecision(2)).toString();
}

export function drawCharts(meta, frame, trail) {
  if (!meta || !frame) return;
  const fixedPlane = meta.config.field_preview?.fixed_plane;
  const field = plot(
    document.querySelector("#section-chart"),
    meta.extent,
    meta.config.mode === "bowtie" || fixedPlane ? "Across scan plane (m)" : "Crosswind (m)",
    "Height offset (m)",
    true
  );
  const { ctx, px, py } = field;
  const [x0, x1, y0, y1] = meta.extent;
  const slab = frame.slab;
  const peak = slab.reduce((v, row) => Math.max(v, ...row), 0);
  const dx = (x1 - x0) / slab[0].length,
    dy = (y1 - y0) / slab.length;
  slab.forEach((row, z) =>
    row.forEach((value, x) => {
      if (value <= 0) return;
      ctx.fillStyle = "rgb(" + slabColor(value / peak).join(",") + ")";
      ctx.fillRect(px(x0 + x * dx), py(y0 + (z + 1) * dy), px(x0 + dx) - px(x0) + 0.3, py(y0) - py(y0 + dy) + 0.3);
    })
  );
  if (meta.config.mode === "bowtie" || meta.config.mode === "raster" || fixedPlane) {
    ctx.beginPath();
    ctx.strokeStyle = ink.raster;
    ctx.setLineDash([3, 4]);
    for (const [i, p] of meta.path.entries()) {
      const x = (p[0] - meta.center[0]) * meta.cross[0] + (p[1] - meta.center[1]) * meta.cross[1];
      const y = p[2] - meta.center[2];
      if (i) ctx.lineTo(px(x), py(y));
      else ctx.moveTo(px(x), py(y));
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }
  if (frame.sampled_transect) {
    const y = py(0);
    const halfSpan = meta.config.flank_span_m / 2;
    ctx.strokeStyle = ink.sweep;
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.moveTo(px(-halfSpan), y);
    ctx.lineTo(px(halfSpan), y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = ink.sampled;
    frame.sampled_transect.forEach((sampled, i) => {
      if (sampled) ctx.fillRect(px(x0 + i * dx), y - 2, px(x0 + dx) - px(x0), 4);
    });
  }
  ctx.beginPath();
  ctx.strokeStyle = ink.trail;
  ctx.lineWidth = 1.4;
  let connected = false;
  for (const p of trail) {
    if (p) {
      if (connected) ctx.lineTo(px(p[1]), py(p[2]));
      else ctx.moveTo(px(p[1]), py(p[2]));
    }
    connected = Boolean(p);
  }
  ctx.stroke();
  if (frame.goal_hit) {
    const x = px(frame.goal_hit[1]),
      y = py(frame.goal_hit[2]);
    ctx.strokeStyle = ink.commandedHit;
    ctx.lineWidth = 1.6;
    ctx.strokeRect(x - 3.5, y - 3.5, 7, 7);
  }
  if (frame.hit) {
    ctx.beginPath();
    ctx.arc(px(frame.hit[1]), py(frame.hit[2]), 4, 0, 2 * Math.PI);
    ctx.fillStyle = ink.hit;
    ctx.fill();
    ctx.strokeStyle = "#143b38";
    ctx.stroke();
  }
  if (meta.config.mode === "follow") {
    const x = px(0),
      y = py(0);
    ctx.beginPath();
    ctx.strokeStyle = ink.center;
    ctx.lineWidth = 1.5;
    ctx.moveTo(x - 5.5, y);
    ctx.lineTo(x + 5.5, y);
    ctx.moveTo(x, y - 5.5);
    ctx.lineTo(x, y + 5.5);
    ctx.stroke();
  }
  field.close();
  document.querySelector("#density-max").textContent = "0–" + format(peak) + " mg/m³";

  const profilePeak = Math.max(...frame.profile);
  const lastSignal = frame.profile.findLastIndex((v) => v > profilePeak * 1e-4);
  const n = Math.min(
    frame.profile.length,
    Math.max(lastSignal + 1, Math.ceil(meta.display_range_m / meta.gate_m))
  );
  const profile = frame.profile.slice(0, n);
  const max = Math.max(0.1, ...profile) * 1.04;
  const range = plot(
    document.querySelector("#range-chart"),
    [0, n * meta.gate_m, 0, max],
    "Apparent one-way range (m)",
    meta.profile_axis_label
  );
  const g = range.ctx;
  g.beginPath();
  g.strokeStyle = ink.profile;
  g.lineWidth = 1.8;
  profile.forEach((y, i) => {
    const x = range.px((i + 0.5) * meta.gate_m);
    if (i) g.lineTo(x, range.py(y));
    else g.moveTo(x, range.py(y));
  });
  g.stroke();
  g.lineTo(range.px((n - 0.5) * meta.gate_m), range.py(0));
  g.lineTo(range.px(meta.gate_m / 2), range.py(0));
  g.fillStyle = "#45a99433";
  g.fill();
  const apparent = frame.sample.section_apparent_range_m;
  if (apparent !== null && apparent < meta.recorded_range_m) {
    const x = range.px(apparent);
    g.strokeStyle = ink.sectionRange;
    g.setLineDash([4, 3]);
    g.beginPath();
    g.moveTo(x, range.py(0));
    g.lineTo(x, range.py(max));
    g.stroke();
  }
  const accepted = frame.sample.return_range_m;
  if (accepted !== null) {
    const gate = Math.max(0, Math.min(n - 1, Math.round(accepted / meta.gate_m - 0.5)));
    g.fillStyle = ink.accepted;
    g.beginPath();
    g.arc(range.px(accepted), range.py(profile[gate]), 3.5, 0, 2 * Math.PI);
    g.fill();
  }
  range.close();
  const sample = frame.sample.section_mg_m3;
  let reading = frame.hit ? "Outside acquisition" : "No intersection";
  if (sample !== null) {
    reading = format(sample) + " mg/m³ at " + apparent.toFixed(2) + " m";
    if (frame.hit[0] >= meta.unambiguous_range_m) reading += " (" + frame.hit[0].toFixed(2) + " m geometric)";
  }
  document.querySelector("#slice-return").textContent = reading;
}
