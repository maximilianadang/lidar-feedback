import * as THREE from "./vendor/three.module.min.js";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { ink, slabColor } from "./plot-style.js";

// ENU metres → Three.js (east, up, south).
const xyz = ([e, n, u]) => new THREE.Vector3(e, u, -n);
const add = (p, v, s) => p.map((x, i) => x + s * v[i]);
const deg = Math.PI / 180;

function mesh(group, geometry, color, position, metalness = 0.2) {
  const item = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, metalness, roughness: 0.62 }));
  item.position.copy(position);
  group.add(item);
  return item;
}

function segment(group, a, b, radius, color) {
  const delta = b.clone().sub(a);
  const item = mesh(
    group,
    new THREE.CylinderGeometry(radius, radius, delta.length(), 18),
    color,
    a.clone().lerp(b, 0.5)
  );
  item.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), delta.normalize());
  return item;
}

function line(group, points, color, dashed = false, opacity = 1) {
  const options = { color, transparent: opacity < 1, opacity };
  const material = dashed
    ? new THREE.LineDashedMaterial({ ...options, dashSize: 0.22, gapSize: 0.13 })
    : new THREE.LineBasicMaterial(options);
  const item = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
  if (dashed) item.computeLineDistances();
  group.add(item);
  return item;
}

function groundGrid(size) {
  const grid = new THREE.GridHelper(size, Math.min(80, size), 0x465e65, 0x2c434c);
  const positions = grid.geometry.getAttribute("position");
  const colors = grid.geometry.getAttribute("color");
  const vertices = [];
  const rgb = [];
  const start = new THREE.Vector3();
  const end = new THREE.Vector3();
  const point = new THREE.Vector3();

  // Short segments avoid clipping artifacts from long grid lines in software WebGL.
  const segmentsPerLine = 8;
  for (let i = 0; i < positions.count; i += 2) {
    start.fromBufferAttribute(positions, i);
    end.fromBufferAttribute(positions, i + 1);
    const color = [colors.getX(i), colors.getY(i), colors.getZ(i)];
    for (let j = 0; j < segmentsPerLine; j++) {
      vertices.push(
        ...point.lerpVectors(start, end, j / segmentsPerLine).toArray(),
        ...point.lerpVectors(start, end, (j + 1) / segmentsPerLine).toArray()
      );
      rgb.push(...color, ...color);
    }
  }
  grid.geometry.setAttribute("position", new THREE.Float32BufferAttribute(vertices, 3));
  grid.geometry.setAttribute("color", new THREE.Float32BufferAttribute(rgb, 3));
  return grid;
}

function dustTexture() {
  const canvas = document.createElement("canvas");
  canvas.width = canvas.height = 32;
  const ctx = canvas.getContext("2d");
  const gradient = ctx.createRadialGradient(16, 16, 0, 16, 16, 16);
  gradient.addColorStop(0, "#fff");
  gradient.addColorStop(0.45, "#ffffffe9");
  gradient.addColorStop(1, "#fff0");
  ctx.fillStyle = gradient;
  ctx.fillRect(0, 0, 32, 32);
  return new THREE.CanvasTexture(canvas);
}

export class Field {
  constructor(stage) {
    this.stage = stage;
    this.top = false;
    const canvas = document.createElement("canvas");
    canvas.addEventListener("webglcontextcreationerror", (event) => {
      this.rendererError = event.statusMessage;
    }, { once: true });
    try {
      this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
    } catch (error) {
      this.rendererError ||= error.message;
      this.canvas = document.createElement("canvas");
      stage.prepend(this.canvas);
      document.querySelector("#orbit").disabled = true;
      this.top = true;
      document.querySelector("#navigation").textContent = "Plan view · east / north";
      new ResizeObserver(() => this.drawPlan()).observe(stage);
      return;
    }
    stage.prepend(this.renderer.domElement);
    this.renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x132c36);
    this.scene.add(new THREE.HemisphereLight(0xd7f3ff, 0x6c837b, 2.2));
    const sun = new THREE.DirectionalLight(0xffe7c4, 2.5);
    sun.position.set(-6, 12, 5);
    this.scene.add(sun);
    this.camera = new THREE.PerspectiveCamera(38, 1, 0.02, 1000);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.49;
    this.controls.addEventListener("start", () => {
      this.autoFrame = false;
    });
    this.sprite = dustTexture();
    new ResizeObserver(() => this.resize()).observe(stage);
    this.renderer.setAnimationLoop(() => {
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
      for (const [element, position] of this.labels || []) {
        const p = position.clone().project(this.camera);
        element.hidden = p.z > 1 || p.z < -1 || Math.abs(p.x) > 1 || Math.abs(p.y) > 1;
        element.style.left = (1 + p.x) * 50 + "%";
        element.style.top = (1 - p.y) * 50 + "%";
      }
    });
  }

  resize() {
    if (!this.renderer) return;
    const { clientWidth, clientHeight } = this.stage;
    this.renderer.setSize(clientWidth, clientHeight, false);
    this.camera.aspect = clientWidth / Math.max(1, clientHeight);
    this.camera.updateProjectionMatrix();
    if (this.meta) this.fit();
  }

  captureFrame() {
    if (!this.renderer) throw new Error("WebGL initialization failed. " + this.rendererError);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    return new Promise((resolve, reject) => this.renderer.domElement.toBlob(
      blob => blob ? resolve(blob) : reject(new Error("The browser could not capture a viewer frame.")),
      "image/png"
    ));
  }

  setup(meta) {
    this.meta = meta;
    this.frame = null;
    const cfg = meta.config;
    const following = cfg.mode === "follow";
    this.hasOutlet = !(cfg.field_preview && cfg.mode === "csv" && cfg.separation_m === 0);
    const wind = xyz(cfg.wind_enu_m_s);
    const showPath = !following && meta.path.length > 1;
    document.querySelector("#wind-key").hidden = !this.renderer || !wind.lengthSq();
    document.querySelector("#path-key").hidden = !this.renderer || !showPath;
    document.querySelector("#field-hit-key").hidden = !this.renderer || !this.hasOutlet;
    this.span = Math.max(
      7,
      cfg.separation_m,
      (following ? 0 : cfg.section_m) + cfg.width_m,
      cfg.height_m * 2,
      ...meta.path.map((p) => xyz(p).distanceTo(xyz(meta.lidar)))
    );
    if (!this.renderer) {
      this.drawPlan();
      return;
    }
    if (this.world) {
      this.scene.remove(this.world);
      this.world.traverse((obj) => {
        obj.geometry?.dispose();
        obj.material?.dispose();
      });
      this.slabTexture?.dispose();
    }
    const world = (this.world = new THREE.Group());
    this.scene.add(world);
    const lidar = xyz(meta.lidar),
      source = xyz(meta.source),
      center = xyz(meta.center);
    this.framePoints = [
      lidar,
      source,
      center,
      new THREE.Vector3(lidar.x, 0, lidar.z),
      new THREE.Vector3(source.x, 0, source.z),
      ...(following || !this.hasOutlet ? [] :
        [...meta.path.map(xyz), xyz(add(meta.source, meta.normal, cfg.section_m * 1.8))])
    ];
    this.focus = new THREE.Box3().setFromPoints(this.framePoints).getCenter(new THREE.Vector3());
    this.scene.fog = new THREE.FogExp2(0x132c36, 0.08 / this.span);
    const grid = groundGrid(Math.ceil(this.span * 3));
    grid.position.copy(this.focus).y = -0.02;
    world.add(grid);
    const base = Math.min(cfg.height_m * 0.7, cfg.height_m - Math.min(0.35, cfg.height_m * 0.3));
    mesh(world, new THREE.BoxGeometry(1.05, base, 0.9), 0x9aaeb0, new THREE.Vector3(lidar.x, base / 2, lidar.z));
    segment(world, new THREE.Vector3(lidar.x, base, lidar.z), lidar, 0.15, 0x55727a);
    // Local scene coordinates on the mount are front/right/down. The rotation
    // order here is also the order used to calculate the measurement ray.
    const root = new THREE.Group();
    root.position.copy(lidar);
    root.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(...meta.axes.map(xyz)));
    world.add(root);
    this.lower = new THREE.Group();
    root.add(this.lower);
    this.upper = new THREE.Group();
    this.lower.add(this.upper);
    segment(this.lower, new THREE.Vector3(0, -0.24, 0.12), new THREE.Vector3(0, 0.24, 0.12), 0.12, 0x5a777c);
    mesh(this.upper, new THREE.BoxGeometry(0.46, 0.29, 0.23), 0xc3d8d6, new THREE.Vector3(-0.24, 0, 0));
    segment(this.upper, new THREE.Vector3(-0.12, 0, 0), new THREE.Vector3(0, 0, 0), 0.105, 0x23484a);
    segment(this.upper, new THREE.Vector3(-0.005, 0, 0), new THREE.Vector3(0.007, 0, 0), 0.077, 0x67edba);
    if (this.hasOutlet) {
      const exit = xyz(cfg.outlet_velocity_enu_m_s);
      if (!exit.lengthSq()) exit.copy(xyz(meta.normal));
      exit.normalize();
      const rear = source.clone().addScaledVector(exit, -0.45);
      mesh(world, new THREE.BoxGeometry(0.75, base, 0.7), 0xb9885d, new THREE.Vector3(rear.x, base / 2, rear.z));
      segment(world, new THREE.Vector3(rear.x, base, rear.z), rear, 0.1, 0xa98769);
      segment(world, rear, source, cfg.outlet_radius_m, 0xe1ac6c);
    }
    this.windArrow = null;
    if (wind.lengthSq() || cfg.field_preview?.wind_samples?.length) {
      this.windArrow = new THREE.ArrowHelper(
        wind.lengthSq() ? wind.normalize() : new THREE.Vector3(0, 0, 1),
        source.clone().add(new THREE.Vector3(0, 0.75, 0)),
        this.span * 0.15,
        ink.wind,
        0.32,
        0.17
      );
      world.add(this.windArrow);
    }
    const [x0, x1, z0, z1] = meta.extent;
    this.section = new THREE.Group();
    this.section.visible = this.hasOutlet;
    this.section.position.copy(center);
    world.add(this.section);
    const corner = (x, z) =>
      xyz(meta.cross)
        .multiplyScalar(x)
        .add(new THREE.Vector3(0, z, 0));
    const corners = [corner(x0, z0), corner(x1, z0), corner(x1, z1), corner(x0, z1)];
    this.sectionCorners = corners;
    const plane = new THREE.BufferGeometry().setFromPoints(corners);
    plane.setIndex([0, 1, 2, 0, 2, 3]);
    plane.setAttribute("uv", new THREE.Float32BufferAttribute([0, 0, 1, 0, 1, 1, 0, 1], 2));
    this.planePaint = new THREE.MeshBasicMaterial({
      side: THREE.DoubleSide,
      transparent: true,
      depthWrite: false
    });
    this.slabTexture = null;
    this.section.add(new THREE.Mesh(plane, this.planePaint));
    line(this.section, [...corners, corners[0]], ink.plane, false, 0.82);
    for (let i = 1; i < 5; i++) {
      const x = x0 + (i * (x1 - x0)) / 5;
      line(this.section, [corner(x, z0), corner(x, z1)], 0x75a6b5, false, 0.28);
    }
    if (following) {
      const r = Math.min(cfg.width_m, cfg.height_span_m) * 0.12;
      line(this.section, [corner(-r, 0), corner(r, 0)], ink.center);
      line(this.section, [corner(0, -r), corner(0, r)], ink.center);
    }
    if (showPath) line(world, meta.path.map(xyz), ink.path, true, 0.65);
    this.beam = line(world, [lidar, center], ink.achievedBeam);
    this.desired = line(world, [lidar, center], ink.commandedBeam, true, 0.95);
    this.dot = new THREE.Mesh(
      new THREE.SphereGeometry(0.085, 12, 8),
      new THREE.MeshBasicMaterial({ color: ink.hit, depthTest: false })
    );
    world.add(this.dot);
    this.positions = new THREE.Float32BufferAttribute(new Float32Array(2000 * 3), 3);
    this.positions.setUsage(THREE.DynamicDrawUsage);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", this.positions);
    geometry.setDrawRange(0, 0);
    this.dust = new THREE.Points(
      geometry,
      new THREE.PointsMaterial({
        color: ink.dust,
        size: 0.26,
        map: this.sprite,
        transparent: true,
        opacity: 0.94,
        depthWrite: false
      })
    );
    this.dust.frustumCulled = false;
    world.add(this.dust);
    const labels = document.querySelector("#stage-labels");
    labels.replaceChildren();
    this.outletTag = null;
    const labelsWithPositions = [["LiDAR", lidar]];
    if (this.hasOutlet) labelsWithPositions.push(["Outlet", source]);
    this.labels = labelsWithPositions.map(([name, pos]) => {
      const label = document.createElement("span");
      label.textContent = name;
      if (name === "Outlet") this.outletTag = label;
      label.className = "rig-label";
      labels.append(label);
      return [label, pos.clone().add(new THREE.Vector3(0, 0.56, 0))];
    });
    this.fit();
  }

  fit(top = this.top, includePlume = false) {
    this.top = this.renderer ? top : true;
    document.querySelector("#plan").setAttribute("aria-pressed", this.top);
    document.querySelector("#orbit").setAttribute("aria-pressed", !this.top);
    this.fitPlume = includePlume;
    this.autoFrame = this.meta?.config.mode === "follow";
    if (!this.renderer || !this.focus) {
      this.drawPlan();
      return;
    }
    const points = this.framePoints.slice();
    if (this.hasOutlet) points.push(...this.sectionCorners.map((c) => c.clone().add(this.section.position)));
    if (includePlume && this.frame) points.push(...this.frame.particles.map(xyz));
    this.focus = new THREE.Box3().setFromPoints(points).getCenter(new THREE.Vector3());
    const offset = (this.top ? new THREE.Vector3(0, 1, 0.001) : new THREE.Vector3(0.98, 0.53, 0.73)).normalize();
    const right = new THREE.Vector3(0, 1, 0).cross(offset).normalize();
    const up = offset.clone().cross(right);
    const tan = Math.tan((this.camera.fov * deg) / 2);
    const distance = Math.max(
      this.autoFrame ? 3 : this.span * 0.5,
      ...points.map((p) => {
        const v = p.clone().sub(this.focus);
        return (
          v.dot(offset) +
          1.35 * Math.max(Math.abs(v.dot(up)) / tan, Math.abs(v.dot(right)) / (tan * this.camera.aspect))
        );
      })
    );
    this.camera.position.copy(this.focus).addScaledVector(offset, distance);
    this.camera.far = Math.max(1000, distance * 30);
    this.camera.updateProjectionMatrix();
    this.controls.target.copy(this.focus);
    this.controls.maxDistance = distance * 10;
    this.controls.enableRotate = !this.top;
    this.controls.update();
    document.querySelector("#navigation").textContent = this.top
      ? "Top view · north up"
      : "Drag to orbit · scroll to zoom";
  }

  update(frame) {
    this.frame = frame;
    if (!this.renderer) {
      this.drawPlan();
      return;
    }
    this.lower.rotation.y = frame.sample.lower_deg * deg;
    this.upper.rotation.z = -frame.sample.upper_deg * deg;
    if (this.windArrow && frame.replay_wind_enu_m_s) {
      const wind = xyz(frame.replay_wind_enu_m_s);
      this.windArrow.visible = Boolean(wind.lengthSq());
      document.querySelector("#wind-key").hidden = !this.windArrow.visible;
      if (this.windArrow.visible) this.windArrow.setDirection(wind.normalize());
    }
    if (this.outletTag) this.outletTag.textContent = this.outletStatus();
    this.section.position.copy(xyz(frame.section_center));
    if (this.autoFrame) this.fit(this.top, this.fitPlume);
    for (const [item, ray, hit] of [
      [this.beam, frame.ray, frame.hit],
      [this.desired, frame.goal_ray, frame.goal_hit]
    ]) {
      const range = this.beamRange(ray, hit);
      const end = xyz(add(this.meta.lidar, ray, range));
      item.geometry.attributes.position.setXYZ(1, end.x, end.y, end.z);
      item.geometry.attributes.position.needsUpdate = true;
      item.geometry.computeBoundingSphere();
      if (item === this.desired) item.computeLineDistances();
    }
    this.dot.visible = Boolean(
      this.hasOutlet && frame.hit && frame.hit[0] <= this.beamRange(frame.ray, frame.hit) &&
      frame.hit[2] >= -frame.section_center[2]
    );
    if (this.dot.visible) this.dot.position.copy(xyz(add(this.meta.lidar, frame.ray, frame.hit[0])));
    frame.particles.forEach(([e, n, u], i) => this.positions.setXYZ(i, e, u, -n));
    this.positions.needsUpdate = true;
    this.dust.geometry.setDrawRange(0, frame.particles.length);
    const slab = frame.slab,
      nz = slab.length,
      nx = slab[0].length;
    if (!this.slabTexture) {
      this.slabTexture = new THREE.DataTexture(new Uint8Array(nx * nz * 4), nx, nz);
      this.slabTexture.colorSpace = THREE.SRGBColorSpace;
      this.planePaint.map = this.slabTexture;
      this.planePaint.needsUpdate = true;
    }
    const pixels = this.slabTexture.image.data;
    const peak = Math.max(1e-12, ...slab.map((row) => Math.max(...row)));
    slab.forEach((row, z) =>
      row.forEach((value, x) => {
        const f = value / peak,
          i = 4 * (z * nx + x);
        const [r, g, b] = value ? slabColor(f) : [119, 204, 221];
        pixels[i] = r;
        pixels[i + 1] = g;
        pixels[i + 2] = b;
        pixels[i + 3] = value ? 75 + 140 * f : 20;
      })
    );
    this.slabTexture.needsUpdate = true;
  }

  outletStatus() {
    const { release_s, mass_rate_mg_s } = this.meta.config;
    return mass_rate_mg_s > 0 && (this.frame?.sample.time_s || 0) < release_s
      ? "Outlet · releasing"
      : "Outlet · closed";
  }

  beamRange(ray, hit) {
    const base =
      this.meta.config.mode === "follow"
        ? Math.max(1, xyz(this.frame.section_center).distanceTo(xyz(this.meta.lidar)))
        : this.span;
    const length = Math.min(base * 2.5, Math.max(base * 1.12, (hit?.[0] || 0) * 1.06));
    return ray[2] < 0 ? Math.min(length, -this.meta.lidar[2] / ray[2]) : length;
  }

  drawPlan() {
    if (!this.canvas || !this.meta) return;
    const canvas = this.canvas,
      w = this.stage.clientWidth,
      h = this.stage.clientHeight;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    canvas.width = w * ratio;
    canvas.height = h * ratio;
    const ctx = canvas.getContext("2d");
    ctx.scale(ratio, ratio);
    const m = this.meta;
    const section = this.frame?.section_center || m.center;
    const sectionEndpoints = [add(section, m.cross, m.extent[0]), add(section, m.cross, m.extent[1])];
    const pts = [m.lidar];
    if (this.hasOutlet) pts.push(m.source, ...sectionEndpoints);
    if (m.config.mode !== "follow") pts.push(...m.path);
    if (this.fitPlume && this.frame) pts.push(...this.frame.particles);
    const mid = [0, 1].map((i) => (Math.min(...pts.map((p) => p[i])) + Math.max(...pts.map((p) => p[i]))) / 2);
    const bounds = [0, 1].map((i) => Math.max(1, ...pts.map((p) => Math.abs(p[i] - mid[i]) * 2)));
    const scale = Math.min(w / (1.4 * bounds[0]), h / (1.4 * bounds[1]));
    const xy = (p) => [w / 2 + (p[0] - mid[0]) * scale, h / 2 - (p[1] - mid[1]) * scale];
    const stroke = (a, b, color, dash = []) => {
      ctx.strokeStyle = color;
      ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(...xy(a));
      ctx.lineTo(...xy(b));
      ctx.stroke();
    };
    ctx.fillStyle = "#142c35";
    ctx.fillRect(0, 0, w, h);
    for (let i = -10; i <= 10; i++) {
      const d = (this.span * i) / 5;
      stroke([mid[0] + d, mid[1] - 2 * this.span], [mid[0] + d, mid[1] + 2 * this.span], "#2b444e");
      stroke([mid[0] - 2 * this.span, mid[1] + d], [mid[0] + 2 * this.span, mid[1] + d], "#2b444e");
    }
    if (this.hasOutlet) stroke(...sectionEndpoints, ink.plane);
    if (this.frame) {
      ctx.fillStyle = ink.dust + "aa";
      for (const p of this.frame.particles) {
        const [x, y] = xy(p);
        ctx.fillRect(x, y, 2.5, 2.5);
      }
      for (const [ray, hit, color, dash] of [
        [this.frame.goal_ray, this.frame.goal_hit, ink.commandedBeam, [4, 4]],
        [this.frame.ray, this.frame.hit, ink.achievedBeam, []]
      ])
        stroke(m.lidar, add(m.lidar, ray, this.beamRange(ray, hit)), color, dash);
      if (m.config.mode === "follow") {
        const [x, y] = xy(section);
        ctx.fillStyle = ink.center;
        ctx.fillRect(x - 4, y - 0.7, 8, 1.4);
        ctx.fillRect(x - 0.7, y - 4, 1.4, 8);
      }
    }
    ctx.font = "13px system-ui";
    const markers = [["LiDAR", m.lidar, "#8dd8c2"]];
    if (this.hasOutlet) markers.push([this.outletStatus(), m.source, "#f9bb79"]);
    for (const [name, p, color] of markers) {
      const [x, y] = xy(p);
      ctx.fillStyle = color;
      ctx.fillRect(x - 4, y - 4, 8, 8);
      ctx.fillText(name, x + 7, y - 5);
    }
  }
}
