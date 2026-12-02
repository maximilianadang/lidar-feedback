import { Field } from "./scene.js";
import { drawCharts } from "./charts.js";
import { colorLegends } from "./plot-style.js";
import { configureSettings, followControls } from "./settings.js";

const $ = (s) => document.querySelector(s);
const form = $("#settings");
const field = new Field($("#stage"));
colorLegends($("#live"));
let readSettings,
  meta,
  frame,
  runId,
  trail = [],
  playing = false;
let baseTick = 0,
  baseWall = 0,
  pending = null,
  switching = false,
  creating = false,
  finishing = false;

// The responsive pickers select from the same panels that are shown side by side on desktop.
function connectPicker(picker) {
  const container = document.getElementById(picker.getAttribute("aria-controls"));
  const panels = [...container.querySelectorAll(":scope > [aria-labelledby]")];
  for (const panel of panels) {
    const title = document.getElementById(panel.getAttribute("aria-labelledby"));
    picker.add(new Option(title.textContent, panel.id));
  }
  function select(id) {
    picker.value = id;
    for (const panel of panels) panel.toggleAttribute("data-selected", panel.id === id);
    container.scrollTop = 0;
  }
  picker.addEventListener("change", () => select(picker.value));
  select(picker.value);
  return select;
}
connectPicker($("#live-picker"));
const selectSettingsGroup = connectPicker($("#settings-picker"));
form.addEventListener("invalid", event => {
  const first = form.querySelector("input:invalid, select:invalid, textarea:invalid");
  if (event.target === first) selectSettingsGroup(first.closest(".settings-group").id);
}, true);

async function request(url, data) {
  const options =
    data === undefined
      ? {}
      : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data) };
  const response = await fetch(url, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || response.statusText);
  return result;
}

function rebaseClock() {
  baseTick = frame?.tick || 0;
  baseWall = performance.now();
}
function showError(message) {
  $("#error").textContent = message;
  $("#error").hidden = !message;
}
function updateTransport() {
  const state = frame?.sample.mount_state;
  let phase =
    {
      tracking: "Scanning",
      settling: "Settling",
      settled: "Release tail",
      "duration elapsed": "Sweep time elapsed",
      "timed out": "Mount timeout",
      "at outlet": "At outlet",
      following: "Following plume",
      predicting: "Wind prediction",
      "outside workspace": "Outside mount reach"
    }[state] || "Ready";
  if (creating) phase = "Preparing";
  else if (finishing) phase = "Saving figures";
  else if (frame?.done)
    phase =
      { "timed out": "Complete · mount timeout", "outside workspace": "Complete · outside mount reach" }[state] ||
      "Complete";
  else if (!playing) phase = "Paused";
  $("#phase").textContent = phase;
  $("#play").textContent = frame?.done ? "Run again" : playing ? "Pause" : "Resume";
  const busy = creating || finishing || switching;
  $("#play").disabled = busy || !frame;
  $("#finish").disabled = busy || !frame || frame.done;
  $("#restart").disabled = busy || !readSettings;
  $("#finish").hidden = Boolean(frame?.done);
  $("#view-figures").hidden = !frame?.done;
  for (const key of followControls) form.elements[key].disabled = Boolean(busy);
}

function results() {
  const base = "/runs/" + runId + "/";
  $("#archive").href = base + "results.zip";
  const gallery = $("#gallery");
  gallery.replaceChildren();
  for (const [file, title] of [
    ...(meta.config.mode === "follow" ? [["tracking", "Plume following"]] : []),
    ["section", "Plume cross-section"],
    ["waterfall", "Range–time return"],
    ["motion", "Mount tracking"]
  ]) {
    const a = document.createElement("a");
    a.href = base + file + ".png";
    a.target = "_blank";
    a.rel = "noopener";
    const img = document.createElement("img");
    img.src = a.href;
    img.alt = title;
    a.append(img, document.createTextNode(title));
    gallery.append(a);
  }
  $("#results").hidden = false;
}

function display(next) {
  if (frame && next.tick < frame.tick) return;
  if (!frame || next.tick > frame.tick) trail.push(next.hit);
  for (const key of followControls) {
    const active = "active_" + key;
    if (switching !== key && next[active] && next[active] !== frame?.[active])
      form.elements[key].value = next[active];
  }
  frame = next;
  const s = frame.sample;
  field.update(frame);
  drawCharts(meta, frame, trail);
  $("#clock").textContent = s.time_s.toFixed(1) + " s";
  $("#az").textContent = s.actual_az_deg.toFixed(2) + "°";
  $("#el").textContent = s.actual_el_deg.toFixed(2) + "°";
  const follow = meta.config.mode === "follow";
  $("#beam-error").textContent = follow
    ? s.centroid_miss_m === null
      ? "—"
      : s.centroid_miss_m.toFixed(2) + " m"
    : s.angular_error_deg.toFixed(2) + "°";
  $("#slice-distance").textContent = frame.downwind_m.toFixed(1) + " m downwind";
  $("#track-return").textContent = s.return_range_m === null ? "—" : s.return_range_m.toFixed(2) + " m";
  $("#uncertainty").hidden = !frame.centroid_sigma_enu_m;
  if (frame.centroid_sigma_enu_m)
    $("#centroid-sigma").textContent = frame.centroid_sigma_enu_m.map(v => v.toFixed(2)).join(" / ") + " m";
  const sampled = frame.sampled_transect;
  $("#section-view").toggleAttribute("data-transect", Boolean(sampled));
  const width = sampled?.some(Boolean) && s.scan_policy === frame.active_scan_policy ? s.crosswind_fwhm_m : null;
  const coverage = sampled ? sampled.filter(Boolean).length / sampled.length : null;
  $("#breadth-value").textContent = (width == null ? "Unresolved" : width.toFixed(2) + " m") +
    (coverage == null ? "" : " · " + Math.round(coverage * 100) + "% sampled");
  $("#airborne").textContent = s.airborne_mg >= 1000
    ? (s.airborne_mg / 1000).toFixed(2) + " g"
    : s.airborne_mg.toFixed(1) + " mg";
  if (frame.done) {
    playing = false;
    if ($("#results").hidden) results();
  }
  updateTransport();
}

async function restart() {
  if (creating || finishing || switching || !form.reportValidity()) return;
  const wasPlaying = playing;
  playing = false;
  creating = true;
  updateTransport();
  showError("");
  try {
    const run = await request("/api/runs", readSettings());
    runId = run.id;
    meta = run.meta;
    $("#range-mode").textContent = meta.config.pulse_rate_hz / 1e6 + " MHz · " +
      meta.unambiguous_range_m.toFixed(2) + " m unambiguous";
    $("#range-mode").title = meta.config.pulse_width_ns + " ns pulse FWHM · " +
      meta.recorded_range_m.toFixed(2) + " m recorded";
    const photons = meta.config.measurement_source === "photons";
    $("#profile-key-label").textContent = photons ? "Photon counts" : "Dust concentration";
    $("#section-reading-label").textContent = photons ? "Modeled section concentration" : "Section gate";
    frame = null;
    trail = [];
    $("#results").hidden = true;
    const follow = meta.config.mode === "follow";
    $("#live").dataset.mode = meta.config.mode;
    $("#live").toggleAttribute("data-fixed-path", ["bowtie", "raster"].includes(meta.config.mode) ||
      Boolean(meta.config.field_preview?.fixed_plane));
    $("#error-label").textContent = follow ? "Beam to centroid" : "Pointing error";
    $("#error-label").title = follow
      ? "Distance from the achieved ray to the simulated airborne mass centroid"
      : "Angle between the achieved and commanded ray";
    field.setup(meta);
    display(run.frame);
    playing = !frame.done;
    rebaseClock();
  } catch (error) {
    showError(error.message);
    playing = wasPlaying;
    rebaseClock();
  } finally {
    creating = false;
    updateTransport();
  }
}

async function poll() {
  if (!playing || pending || creating || finishing || switching || !frame) return;
  const tick = Math.min(
    frame.tick + 16,
    baseTick + Math.floor(((performance.now() - baseWall) * Number($("#speed").value)) / (1000 * meta.period))
  );
  if (tick <= frame.tick) return;
  const id = runId;
  pending = request("/api/runs/" + id, { tick });
  try {
    const next = await pending;
    if (id === runId) display(next);
  } catch (error) {
    if (id === runId) {
      playing = false;
      showError(error.message);
      updateTransport();
    }
  } finally {
    pending = null;
  }
}

async function switchFollowControl(event) {
  const {name: key, value} = event.target;
  if (!frame || frame.done || meta.config.mode !== "follow") return;
  switching = key;
  updateTransport();
  showError("");
  try {
    if (pending) await pending;
    if (!frame.done) display(await request("/api/runs/" + runId, { [key]: value }));
  } catch (error) {
    form.elements[key].value = frame["active_" + key];
    showError(error.message);
  } finally {
    switching = false;
    rebaseClock();
    updateTransport();
  }
}
for (const key of followControls) form.elements[key].onchange = switchFollowControl;

form.addEventListener("submit", (event) => {
  event.preventDefault();
  restart();
});
$("#play").onclick = () => {
  if (frame?.done) {
    restart();
    return;
  }
  playing = !playing;
  rebaseClock();
  updateTransport();
};
$("#speed").onchange = rebaseClock;
$("#finish").onclick = async () => {
  playing = false;
  finishing = true;
  updateTransport();
  showError("");
  try {
    display(await request("/api/runs/" + runId, { finish: true }));
  } catch (error) {
    showError(error.message);
  } finally {
    finishing = false;
    updateTransport();
  }
};
$("#orbit").onclick = () => field.fit(false);
$("#plan").onclick = () => field.fit(true);
$("#fit").onclick = () => field.fit(field.top, true);
const chartResize = new ResizeObserver(() => drawCharts(meta, frame, trail));
for (const canvas of document.querySelectorAll(".live-panel > canvas")) chartResize.observe(canvas);
document.addEventListener("visibilitychange", () => {
  if (!document.hidden) rebaseClock();
});

async function capturePreview() {
  if (!frame) throw new Error($("#error").textContent || "The preview could not start.");
  field.resize();
  const preview = meta.config.field_preview;
  const settle = meta.stop_at_end ? 0 : (preview?.timeout_s ?? 30);
  const horizon = Math.max(meta.duration + settle,
    meta.config.release_s + meta.config.tail_s);
  const stride = Math.max(1, Math.ceil(Math.max(0.125, horizon / 110) / meta.period));
  while (true) {
    const response = await fetch("/api/capture/frame", {
      method: "POST",
      headers: {"Content-Type": "image/png", "X-Frame-Time": String(frame.sample.time_s)},
      body: await field.captureFrame(),
    });
    if (!response.ok) throw new Error((await response.json()).error || "Could not save a viewer frame.");
    if (frame.done) break;
    display(await request("/api/runs/" + runId, {tick: frame.tick + stride}));
  }
  await request("/api/capture/finish", {});
}

let capture = false;
try {
  const [defaults, options] = await Promise.all([request("/api/defaults"), request("/api/options")]);
  capture = options.capture;
  if (capture) {
    field.stage.style.width = "960px";
    field.stage.style.height = "540px";
  }
  readSettings = configureSettings(form, defaults, options);
  await restart();
  if (capture) await capturePreview();
  else setInterval(poll, 45);
} catch (error) {
  showError(error.message);
  $("#phase").textContent = "Setup failed";
  if (capture) await request("/api/capture/finish", {error: error.message});
}
