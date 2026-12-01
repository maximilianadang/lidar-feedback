// The form uses display units. The server owns the experiment defaults and option lists.
export const followControls = ["estimator", "scan_policy"];

function addVectorControls(group) {
  const description = group.closest("fieldset").querySelector("legend").textContent;
  for (const [i, axis] of ["east", "north", "up"].entries()) {
    const label = document.createElement("label");
    const tag = document.createElement("span");
    tag.textContent = axis[0].toUpperCase();
    const input = document.createElement("input");
    input.type = "number";
    input.step = "any";
    input.required = true;
    input.name = group.dataset.vector + "_" + i;
    input.setAttribute("aria-label", description + ", " + axis);
    label.append(tag, input);
    group.append(label);
  }
}

export function configureSettings(form, defaults, options) {
  const fields = form.elements;
  const vectorFields = new Map();
  for (const group of form.querySelectorAll("[data-vector]")) {
    addVectorControls(group);
    vectorFields.set(group.dataset.vector, [...group.querySelectorAll("input")]);
  }
  for (const name of [...followControls, "measurement_source"]) {
    for (const [value, label] of Object.entries(options[name]))
      fields[name].add(new Option(label, value));
  }

  for (const [key, value] of Object.entries(defaults)) {
    const control = fields[key];
    if (key === "mass_rate_mg_s") fields.mass_rate_g_s.value = value / 1000;
    else if (vectorFields.has(key))
      vectorFields.get(key).forEach((input, i) => { input.value = value[i]; });
    else if (control) control.value = control.hasAttribute("data-json") ? JSON.stringify(value) : value ?? "";
  }

  function setMode() {
    for (const group of form.querySelectorAll("[data-modes]")) {
      const active = group.dataset.modes.split(" ").includes(fields.mode.value);
      group.hidden = group.disabled = !active;
    }
  }
  function showReleaseTotals() {
    const mass = fields.mass_rate_g_s.valueAsNumber * fields.release_s.valueAsNumber;
    const speed = Math.hypot(...vectorFields.get("outlet_velocity_enu_m_s").map(input => input.valueAsNumber));
    fields["release-totals"].value = Number.isFinite(mass) && Number.isFinite(speed)
      ? mass.toLocaleString(undefined, { maximumSignificantDigits: 4 }) + " g per release · " +
        speed.toLocaleString(undefined, { maximumSignificantDigits: 3 }) + " m/s exit speed"
      : "";
  }
  fields.mode.addEventListener("change", setMode);
  for (const input of [fields.mass_rate_g_s, fields.release_s, ...vectorFields.get("outlet_velocity_enu_m_s")])
    input.addEventListener("input", showReleaseTotals);
  fields["csv-file"].addEventListener("change", async event => {
    const file = event.target.files[0];
    if (file) fields.path_csv.value = await file.text();
  });
  setMode();
  showReleaseTotals();

  return function readSettings() {
    const cfg = { ...defaults };
    for (const [key, value] of Object.entries(defaults)) {
      const control = fields[key];
      if (key === "mass_rate_mg_s") cfg[key] = fields.mass_rate_g_s.valueAsNumber * 1000;
      else if (vectorFields.has(key)) cfg[key] = vectorFields.get(key).map(input => input.valueAsNumber);
      else if (control && !control.closest("fieldset[disabled]")) {
        if (control.hasAttribute("data-json")) {
          try { cfg[key] = JSON.parse(control.value); }
          catch { throw new Error("Enter the photon seed as an integer or a list such as [42, 1]."); }
        } else if (typeof value === "boolean") cfg[key] = control.value === "true";
        else if (typeof value === "string") cfg[key] = control.value;
        else cfg[key] = control.value === "" ? null : Number(control.value);
      }
    }
    for (const key of followControls)
      if (cfg.mode !== "follow" || cfg[key] !== defaults[key]) cfg[key + "_switches"] = [];
    if (cfg.mode === "follow") cfg.start_pointing = "outlet";
    else cfg.scan_policy = "centroid";
    return cfg;
  };
}
