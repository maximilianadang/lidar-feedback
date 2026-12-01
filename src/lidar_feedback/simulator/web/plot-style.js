// Colors used by the field renderer, charts, and their legend swatches.
export const ink = {
  dust: "#ffba72", wind: "#e6b471", plane: "#81bccb", path: "#a1b2d1",
  achievedBeam: "#78ffc7", commandedBeam: "#b0bafa", center: "#ffffff",
  hit: "#9affc6", commandedHit: "#c4cbff", trail: "#6ceab6",
  raster: "#b5c1ed88", sweep: "#c6cbd1", sampled: "#f5d362",
  profile: "#167f70", sectionRange: "#6973a2", accepted: "#b46129"
};

const slabStops = [[20, 46, 56], [64, 143, 138], [255, 193, 115]];

export function slabColor(f) {
  const a = f < 0.5 ? 0 : 1;
  const t = Math.min(1, Math.max(0, f * 2 - a));
  return slabStops[a].map((v, i) => Math.round(v * (1 - t) + slabStops[a + 1][i] * t));
}

export function colorLegends(container) {
  for (const swatch of container.querySelectorAll("[data-ink]"))
    swatch.style.color = ink[swatch.dataset.ink];
  const stops = slabStops.map(rgb => "rgb(" + rgb.join(",") + ")");
  container.querySelector("#scale-key").style.background = "linear-gradient(90deg," + stops.join(",") + ")";
}
