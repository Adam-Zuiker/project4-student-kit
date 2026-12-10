// Project 4 visualizer: draws the loaded robot from the visualizer's OWN math
// (ikmath.js), drives the runtime's IK services, and checks every reply
// against that math. Everything the runtime says is verified, not trusted:
// in the mutation challenge, a red line here points at the planted bug.
"use strict";

const bridge = new Bridge();
watchConnection(bridge);
const $ = (id) => document.getElementById(id);

// ------------------------------------------------------------------ presets
const PRESETS = {
  "Two-link arm (spec worked example)": { urdf: `<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>`, q: { shoulder: 0, elbow: Math.PI / 2 } },

  "Three-link planar arm with tight limits": { urdf: `<robot name="three_link_limits">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-2.8" upper="2.8"/></joint>
  <joint name="elbow" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="wrist" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0.8 0 0"/><axis xyz="0 0 1"/><limit lower="-0.6" upper="0.6"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="l3"/><child link="tip"/>
    <origin xyz="0.5 0 0"/></joint>
</robot>`, q: { shoulder: 0.3, elbow: 0.6, wrist: 0.2 } },

  "Seven-joint spatial arm (full pose)": { urdf: `<robot name="arm7">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/>
  <link name="l5"/><link name="l6"/><link name="l7"/><link name="tool"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0 0 0.15"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 -1 0"/><limit lower="-2.2" upper="2.2"/></joint>
  <joint name="j5" type="revolute"><parent link="l4"/><child link="l5"/>
    <origin xyz="0 0 0.35"/><axis xyz="0 0 1"/><limit lower="-2.9" upper="2.9"/></joint>
  <joint name="j6" type="revolute"><parent link="l5"/><child link="l6"/>
    <origin xyz="0 0 0.08"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0"/></joint>
  <joint name="j7" type="continuous"><parent link="l6"/><child link="l7"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/></joint>
  <joint name="tool_mount" type="fixed"><parent link="l7"/><child link="tool"/>
    <origin xyz="0 0.05 0.12" rpy="0 0 0.3"/></joint>
</robot>`, q: { j2: 0.5, j4: 1.0, j6: 0.6 } },

  "Two arms on a prismatic torso (branches, axis 0 0 2)": { urdf: `<robot name="two_arm_torso">
  <link name="base"/><link name="torso"/><link name="head"/><link name="camera"/>
  <link name="l_shoulder"/><link name="l_upper"/><link name="l_fore"/><link name="l_gripper"/>
  <link name="r_shoulder"/><link name="r_upper"/><link name="r_fore"/><link name="r_gripper"/>
  <joint name="torso_lift" type="prismatic"><parent link="base"/><child link="torso"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 0 2"/><limit lower="0" upper="0.2"/></joint>
  <joint name="head_pan" type="continuous"><parent link="torso"/><child link="head"/>
    <origin xyz="0 0 0.45"/><axis xyz="0 0 1"/></joint>
  <joint name="camera_mount" type="fixed"><parent link="head"/><child link="camera"/>
    <origin xyz="0.1 0 0.05"/><axis xyz="0 0 0"/></joint>
  <joint name="l_pan" type="revolute"><parent link="torso"/><child link="l_shoulder"/>
    <origin xyz="0 0.3 0.3"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="l_lift" type="revolute"><parent link="l_shoulder"/><child link="l_upper"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="l_elbow" type="revolute"><parent link="l_upper"/><child link="l_fore"/>
    <origin xyz="0.4 0 0"/><axis xyz="0 1 0"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="l_grip_mount" type="fixed"><parent link="l_fore"/><child link="l_gripper"/>
    <origin xyz="0.35 0 0"/></joint>
  <joint name="r_pan" type="revolute"><parent link="torso"/><child link="r_shoulder"/>
    <origin xyz="0 -0.3 0.3"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="r_lift" type="revolute"><parent link="r_shoulder"/><child link="r_upper"/>
    <origin xyz="0.1 0 0"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="r_elbow" type="revolute"><parent link="r_upper"/><child link="r_fore"/>
    <origin xyz="0.4 0 0"/><axis xyz="0 1 0"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="r_grip_mount" type="fixed"><parent link="r_fore"/><child link="r_gripper"/>
    <origin xyz="0.35 0 0"/></joint>
</robot>`, q: { torso_lift: 0.1, l_lift: 0.4, l_elbow: 0.8, r_lift: 0.4, r_elbow: 0.8 } },
};

// -------------------------------------------------------------------- state
const state = {
  model: null,        // from IKMath.parseUrdf: the robot as the VISUALIZER understands it
  version: 0,         // robot_description version set_param returned (or get_param reported)
  ee: null,           // end-effector link name
  chain: [],          // joints root -> ee
  q: {},              // every movable joint's position
  startQ: {},         // the pose the robot was loaded in ("Reset pose")
  sliderRows: {},     // joint name -> its slider row (to mark joints at a limit)
  ghost: null,        // configuration drawn faintly: the start of the last step/solve
  trail: [],          // end-effector points visited by "Animate steps"
  jac: null,          // last /ik/robot_jacobian reply values
  history: null,      // plot data
  checks: {},         // group -> [{level, text}]
  reach: 1,           // rough robot size in meters, for arrow and triad lengths
  view: { yaw: 0.6, pitch: 0.45, scale: 150, center: [0, 0, 0], panX: 0, panY: 0, cx: 0, cy: 0 },
  busy: false,
  stopRequested: false,
};

const TOL = 1e-4;  // the spec's tolerance on every graded number
const fmt = (x, d = 4) => (typeof x === "number" && isFinite(x) ? x.toFixed(d) : String(x));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const num = (id) => parseFloat($(id).value);

function setMsg(text, cls = "muted") {
  const el = $("msg");
  el.textContent = text;
  el.className = cls;
}

async function call(service, args, timeout = 10) {
  const reply = await bridge.call(service, args, timeout);
  const text = JSON.stringify(reply, null, 2);
  $("reply").textContent = `${service}\n` + (text.length > 6000 ? text.slice(0, 6000) + "\n... (cut)" : text);
  return reply;
}

// ------------------------------------------------------------------- checks
const CHECK_TITLES = { load: "Loading the description", jacobian: "/ik/robot_jacobian",
                       step: "/ik/solve_robot_step", solve: "/ik/solve_robot", errors: "Error replies" };
const ICONS = { ok: "✓", bad: "✗", warn: "!", info: "i" };

function setChecks(group, items) {
  state.checks[group] = items;
  const root = $("checks");
  root.replaceChildren();
  for (const [key, title] of Object.entries(CHECK_TITLES)) {
    const list = state.checks[key];
    if (!list || !list.length) continue;
    const h = document.createElement("h4");
    h.textContent = title;
    const ul = document.createElement("ul");
    ul.className = "checks";
    for (const item of list) {
      const li = document.createElement("li");
      li.className = item.level;
      li.textContent = `${ICONS[item.level]} ${item.text}`;
      ul.appendChild(li);
    }
    root.append(h, ul);
  }
}
const ok = (cond, good, bad) => (cond ? { level: "ok", text: good } : { level: "bad", text: bad });

function versionCheck(values) {
  const dv = values && values.description_version;
  return ok(typeof dv === "number" && dv >= state.version,
            `description_version ${dv} (loaded v${state.version})`,
            `description_version ${dv}, expected >= v${state.version}`);
}

// ----------------------------------------------------------- loading a robot
async function loadDescription(text, q0 = {}) {
  setMsg("loading...");
  let model = null, parseError = "";
  try { model = IKMath.parseUrdf(text); } catch (error) { parseError = error.message; }

  const reply = await call("/param_server/set_param", { name: "robot_description", value: text });
  if (!reply.result) throw new Error(`set_param failed: ${reply.status}`);
  const version = reply.values.version;
  state.version = version;
  if (text.length < 300000) $("urdf").value = text;

  // Poll until the runtime answers for this version (the spec allows 2 s).
  const probeEE = model ? defaultEndEffector(model) : "__none__";
  const t0 = performance.now();
  let picked = null;
  while (performance.now() - t0 < 3000) {
    const r = await bridge.call("/ik/robot_jacobian",
                                { joint_state: { name: [], position: [] }, endeffector_frame: probeEE });
    if (((r.values || {}).description_version || 0) >= version) { picked = r; break; }
    await sleep(100);
  }
  const ms = Math.round(performance.now() - t0);
  const items = [{ level: "info", text: `set_param returned version ${version} (${(text.length / 1024).toFixed(1)} KiB)` },
                 ok(picked && ms <= 2100, `runtime answered for v${version} after ${ms} ms`,
                    picked ? `pickup took ${ms} ms (spec: within 2 s)` : `runtime never reported v${version} within 3 s`)];
  if (parseError) {
    items.push({ level: "info", text: `visualizer says invalid: ${parseError}` });
    items.push(ok(picked && picked.result === false && picked.status,
                  `runtime rejected it: "${picked && picked.status}"`,
                  "runtime did not reject an invalid description with result false + status"));
    setChecks("load", items);
    setMsg("description is invalid (see checks); the previous drawing is kept", "bad");
    return;
  }
  setChecks("load", items);
  setModel(model, q0);
  setMsg(`loaded ${model.name} (v${version})`, "ok");
}

async function loadFromRuntime() {
  const reply = await call("/param_server/get_param", { name: "robot_description" });
  if (!reply.result) { setMsg("the runtime has no robot_description yet: load a preset", "muted"); return; }
  const text = reply.values.value;
  state.version = reply.values.version;
  setModel(IKMath.parseUrdf(text), {});
  if (typeof text === "string" && text.length < 300000) $("urdf").value = text;
  setChecks("load", [{ level: "info", text: `drew the runtime's robot_description v${state.version}` }]);
  setMsg(`drew the runtime's robot (v${state.version})`, "ok");
}

// The link whose chain has the most movable joints (deepest on a tie).
function defaultEndEffector(model) {
  let best = null, bestScore = -1;
  for (const link of model.links) {
    let chain;
    try { chain = IKMath.chainTo(model, link); } catch (error) { continue; }
    const score = chain.filter((j) => j.movable).length * 1000 + chain.length;
    if (score > bestScore) { best = link; bestScore = score; }
  }
  return best;
}

function setModel(model, q0) {
  state.model = model;
  state.q = Object.fromEntries(model.movable.map((j) => [j.name, q0[j.name] || 0]));
  state.startQ = { ...state.q };
  state.ghost = null;
  state.trail = [];
  state.history = null;
  state.jac = null;
  for (const g of ["jacobian", "step", "solve", "errors"]) state.checks[g] = [];

  const eeSelect = $("ee");
  eeSelect.replaceChildren();
  for (const link of model.links) {
    let chain;
    try { chain = IKMath.chainTo(model, link); } catch (error) { continue; }
    const n = chain.filter((j) => j.movable).length;
    if (!n) continue;
    const opt = document.createElement("option");
    opt.value = link;
    opt.textContent = `${link} (${n} joint${n === 1 ? "" : "s"})`;
    eeSelect.appendChild(opt);
  }
  setEndEffector(defaultEndEffector(model));
  $("robot-status").textContent = `${model.name}: ${model.links.length} links, ${model.joints.length} joints ` +
    `(${model.movable.length} movable), root ${model.root}, v${state.version}`;

  // A planar robot (everything in z = 0, every axis along z) is best seen from the top.
  const planar = model.joints.every((j) => Math.abs(j.xyz[2]) < 1e-12 && Math.abs(j.rpy[0]) < 1e-12 &&
    Math.abs(j.rpy[1]) < 1e-12 && (!j.movable || (Math.abs(j.axis[0]) < 1e-12 && Math.abs(j.axis[1]) < 1e-12)));
  setView(planar ? "top" : "iso");
  fitView();
  randomTarget();
  drawPlot();
  scheduleJacobian();
}

function setEndEffector(link) {
  state.ee = link;
  $("ee").value = link;
  state.chain = IKMath.chainTo(state.model, link);
  buildSliders();
  draw();
}

// ------------------------------------------------------------ joint sliders
function buildSliders() {
  const root = $("joints");
  root.replaceChildren();
  state.sliderRows = {};
  const inChain = new Set(state.chain.map((j) => j.name));
  for (const j of state.model.movable) {
    const lo = j.limited ? j.lower : -Math.PI, hi = j.limited ? j.upper : Math.PI;
    const row = document.createElement("div");
    row.className = "joint" + (inChain.has(j.name) ? " in-chain" : "");
    row.title = `${j.type}, axis ${j.axis.join(" ")}` + (j.limited ? `, limits [${j.lower}, ${j.upper}]` : ", no limits");
    const name = document.createElement("span");
    name.textContent = j.name;
    const range = document.createElement("input");
    Object.assign(range, { type: "range", min: lo, max: hi, step: (hi - lo) / 1000 || 0.001 });
    const box = document.createElement("input");
    Object.assign(box, { type: "number", step: j.type === "prismatic" ? 0.01 : 0.05 });
    range.dataset.joint = box.dataset.joint = j.name;
    range.oninput = () => { state.q[j.name] = parseFloat(range.value); syncSliders(); configChanged(); };
    // The number box accepts values outside the limits: the spec uses positions exactly as given.
    box.onchange = () => { const v = parseFloat(box.value); if (isFinite(v)) { state.q[j.name] = v; syncSliders(); configChanged(); } };
    row.append(name, range, box);
    root.appendChild(row);
    state.sliderRows[j.name] = { row, base: row.className, joint: j };
  }
  syncSliders();
}

function syncSliders() {
  for (const el of $("joints").querySelectorAll("input")) {
    const v = state.q[el.dataset.joint] || 0;
    el.value = el.type === "range" ? v : fmt(v, 3);
  }
  for (const { row, base, joint } of Object.values(state.sliderRows)) {
    row.className = base + (atLimit(joint, state.q) ? " at-limit" : "");
  }
}

function configChanged() {
  draw();
  scheduleJacobian();
}

// A revolute/prismatic joint sitting on one of its limits (where a clamp leaves it).
const atLimit = (j, q) => j.limited && (q[j.name] <= j.lower + 1e-9 || q[j.name] >= j.upper - 1e-9);
function pinnedText(q) {
  const pinned = state.chain.filter((j) => atLimit(j, q))
    .map((j) => `${j.name} at its ${q[j.name] <= j.lower + 1e-9 ? "lower" : "upper"} limit ${q[j.name] <= j.lower + 1e-9 ? j.lower : j.upper}`);
  return pinned.join(", ");
}

const jointState = (q) => ({ name: state.model.movable.map((j) => j.name),
                             position: state.model.movable.map((j) => q[j.name] || 0) });

// ------------------------------------------------------------------- target
function targetQuat() {
  const q = { x: num("qx"), y: num("qy"), z: num("qz"), w: num("qw") };
  const n = Math.hypot(q.x, q.y, q.z, q.w) || 1;
  return { x: q.x / n, y: q.y / n, z: q.z / n, w: q.w / n };
}
const positionOnly = () => $("posonly").checked;
function target() {
  return { p: [num("tx"), num("ty"), num("tz")], R: positionOnly() ? null : IKMath.quatToR(targetQuat()) };
}
function setTargetPose(T) {
  const p = IKMath.posOf(T), q = IKMath.rToQuat(IKMath.rotOf(T));
  [["tx", p[0]], ["ty", p[1]], ["tz", p[2]], ["qx", q.x], ["qy", q.y], ["qz", q.z], ["qw", q.w]]
    .forEach(([id, v]) => { $(id).value = fmt(v, 4); });
  draw();
}
function eePose(q) { return IKMath.chainPose(state.chain, q); }
// FK of a random in-limit configuration is always reachable by SOME pose, but the
// clamped gradient iteration may not get there from the current pose (a joint
// gets pinned at a limit). Keep the first sample the reference iteration, with
// the panel's method, α, λ and tolerances, actually solves from here.
function randomTarget(tries = 25) {
  const sp = { ...solveParams(), maxIterations: Math.min(solveParams().maxIterations, 2000) };
  const params = stepParams();
  let T = null;
  for (let attempt = 1; attempt <= tries; attempt++) {
    const q = { ...state.q };
    for (const j of state.chain) {
      if (!j.movable) continue;
      const lo = j.limited ? j.lower : -Math.PI, hi = j.limited ? j.upper : Math.PI;
      q[j.name] = lo + Math.random() * (hi - lo);
    }
    T = eePose(q);
    const t = { p: IKMath.posOf(T), R: positionOnly() ? null : IKMath.rotOf(T) };
    let reached = false;
    try { reached = IKMath.referenceSolve(state.chain, state.q, t, params, sp).converged; } catch (error) { reached = false; }
    if (reached) {
      setTargetPose(T);
      setMsg(`random target the solver reaches from this pose (sample ${attempt})`, "ok");
      return;
    }
  }
  setTargetPose(T);
  setMsg(`none of ${tries} random targets is reachable from this pose with these solver settings` +
         (pinnedText(state.q) ? ` (${pinnedText(state.q)})` : "") + ": try Reset pose", "warn");
}

// --------------------------------------------------------- /ik/robot_jacobian
let jacobianBusy = false, jacobianAgain = false;
async function scheduleJacobian() {
  if (!state.model || !state.ee) return;
  if (jacobianBusy) { jacobianAgain = true; return; }
  jacobianBusy = true;
  try {
    do { jacobianAgain = false; await refreshJacobian(); } while (jacobianAgain);
  } catch (error) {
    setMsg(String(error.message || error), "bad");
  } finally {
    jacobianBusy = false;
  }
}

async function refreshJacobian() {
  const q = { ...state.q };
  const reply = await call("/ik/robot_jacobian", { joint_state: jointState(q), endeffector_frame: state.ee });
  const fd = IKMath.fdJacobian(state.chain, q);
  const v = reply.values || {};
  const items = [ok(reply.result === true, "result true", `result ${reply.result}: ${reply.status}`), versionCheck(v)];
  state.jac = reply.result ? v : null;
  if (reply.result) {
    const names = v.joint_names || [];
    items.push(ok(JSON.stringify(names) === JSON.stringify(fd.names),
                  `joint_names = the chain's ${fd.names.length} movable joints, root first`,
                  `joint_names ${JSON.stringify(names)}, expected ${JSON.stringify(fd.names)}`));
    let worst = 0, where = "";
    fd.rows.forEach((row, i) => row.forEach((x, k) => {
      const got = ((v.jacobian || [])[i] || [])[k];
      const d = typeof got === "number" ? Math.abs(got - x) : Infinity;
      if (d > worst) { worst = d; where = `${fd.names[i]}, entry ${k}`; }
    }));
    items.push(ok(worst <= TOL, `every entry within ${worst.toExponential(1)} of finite differences`,
                  `differs from finite differences by ${worst.toExponential(2)} (${where})`));
  }
  setChecks("jacobian", items);
  renderJacobian(v, fd);
  draw();
}

function renderJacobian(v, fd) {
  const root = $("jacobian");
  root.replaceChildren();
  if (!v.jacobian) { root.textContent = "no Jacobian in the reply"; return; }
  const table = document.createElement("table");
  const head = table.insertRow();
  for (const h of ["joint", "vx", "vy", "vz", "ωx", "ωy", "ωz"]) {
    const th = document.createElement("th");
    th.textContent = h;
    head.appendChild(th);
  }
  (v.joint_names || []).forEach((name, i) => {
    const tr = table.insertRow();
    const th = document.createElement("th");
    th.textContent = name;
    tr.appendChild(th);
    const want = fd.rows[fd.names.indexOf(name)];
    ((v.jacobian || [])[i] || []).forEach((x, k) => {
      const td = tr.insertCell();
      td.textContent = fmt(x, 4);
      if (want) {
        td.title = `finite differences: ${fmt(want[k], 6)}`;
        if (Math.abs(x - want[k]) > TOL) td.className = "bad-cell";
      }
    });
  });
  root.appendChild(table);
}

// --------------------------------------------------------------- step/solve
function stepParams() {
  return { method: $("method").value, alpha: num("alpha"), lambda: num("lambda") };
}
function solveParams() {
  return { positionTolerance: num("ptol"), orientationTolerance: num("otol"), maxIterations: Math.max(1, Math.round(num("maxit"))) };
}
function stepRequest(q) {
  const t = target(), quat = targetQuat(), p = stepParams();
  return { joint_state: jointState(q), endeffector_frame: state.ee,
           endeffector_pose: { position: { x: t.p[0], y: t.p[1], z: t.p[2] }, orientation: quat },
           ik_position_only: positionOnly(), method: p.method, step_length: p.alpha, damping: p.lambda };
}
function solutionMap(values) {
  const sol = (values || {}).configuration_solution || {};
  const out = {};
  (sol.name || []).forEach((n, i) => { out[n] = (sol.position || [])[i]; });
  return out;
}
function coversChain(map) {
  const missing = state.chain.filter((j) => j.movable && typeof map[j.name] !== "number").map((j) => j.name);
  return ok(!missing.length, "configuration_solution names every chain joint",
            `configuration_solution is missing ${missing.join(", ")}`);
}

async function doStep() {
  const q = { ...state.q };
  const request = stepRequest(q);
  const reply = await call("/ik/solve_robot_step", request);
  const v = reply.values || {};
  const items = [ok(reply.result === true, "result true", `result ${reply.result}: ${reply.status}`), versionCheck(v)];
  if (!reply.result) { setChecks("step", items); return; }
  const got = solutionMap(v);
  items.push(coversChain(got));
  let expected = null;
  try { expected = IKMath.step(state.chain, q, target(), stepParams()); } catch (error) {
    items.push({ level: "info", text: `visualizer's own step failed: ${error.message}` });
  }
  if (expected) {
    const diffs = state.chain.filter((j) => j.movable).map((j) => [j.name, Math.abs((got[j.name] ?? NaN) - expected[j.name])]);
    const [worstName, worst] = diffs.reduce((a, b) => (b[1] > a[1] || isNaN(b[1]) ? b : a), ["", 0]);
    if (positionOnly()) {
      items.push(ok(worst <= TOL, `q + Δq within ${worst.toExponential(1)} of the visualizer's step`,
                    `q + Δq differs by ${fmt(worst, 6)} at ${worstName} (wrong formula, sign, α or λ²?)`));
    } else {
      items.push({ level: worst <= TOL ? "ok" : "info",
                   text: `full-pose step differs by ${worst.toExponential(1)} from the rotation-vector step (not graded exactly)` });
    }
  }
  const again = await bridge.call("/ik/solve_robot_step", request);
  const map2 = solutionMap(again.values);
  const same = Object.keys(got).every((k) => Math.abs((map2[k] ?? NaN) - got[k]) <= 1e-12);
  items.push(ok(same, "the same request twice gives the same answer (stateless)", "a repeated request gave a different answer"));
  setChecks("step", items);
  state.ghost = q;
  for (const j of state.model.movable) if (typeof got[j.name] === "number") state.q[j.name] = got[j.name];
  state.trail = [IKMath.posOf(eePose(q)), IKMath.posOf(eePose(state.q))];
  syncSliders();
  configChanged();
}

async function doSolve() {
  const q0 = { ...state.q }, sp = solveParams(), t = target();
  const request = { ...stepRequest(q0), position_tolerance: sp.positionTolerance,
                    orientation_tolerance: sp.orientationTolerance, max_iterations: sp.maxIterations };
  const t0 = performance.now();
  const reply = await call("/ik/solve_robot", request, 60);
  const seconds = (performance.now() - t0) / 1000;
  const v = reply.values || {};
  const items = [versionCheck(v)];
  if (!v.configuration_solution) {
    items.push({ level: "bad", text: `no configuration_solution: ${reply.status}` });
    setChecks("solve", items);
    return;
  }
  const got = solutionMap(v);
  const q = { ...q0, ...got };
  items.push(coversChain(got));
  items.push(ok(reply.result === v.converged, `result (${reply.result}) equals converged`,
                `result ${reply.result} but converged ${v.converged}`));
  const truth = IKMath.poseError(eePose(q), t);
  const fe = v.final_error || {};
  items.push(ok(typeof fe.position === "number" && Math.abs(fe.position - truth.position) <= TOL,
                `final_error.position ${fmt(fe.position, 6)} is the returned configuration's true error`,
                `final_error.position ${fmt(fe.position, 6)}, but the returned configuration is ${fmt(truth.position, 6)} away`));
  if (truth.orientation === null) {
    items.push(ok(fe.orientation === null, "final_error.orientation is null (position only)",
                  `final_error.orientation should be null, got ${fe.orientation}`));
  } else {
    items.push(ok(typeof fe.orientation === "number" && Math.abs(fe.orientation - truth.orientation) <= TOL,
                  `final_error.orientation ${fmt(fe.orientation, 6)} is true`,
                  `final_error.orientation ${fmt(fe.orientation, 6)}, true ${fmt(truth.orientation, 6)}`));
  }
  if (v.converged) {
    items.push(ok(IKMath.withinTolerance(truth, sp), "converged, and really within tolerance",
                  "claims converged, but the returned configuration is NOT within tolerance"));
  }
  const outside = state.chain.filter((j) => j.limited && !(q[j.name] >= j.lower - TOL && q[j.name] <= j.upper + TOL));
  items.push(ok(!outside.length, "every revolute/prismatic joint within its limits",
                `outside limits: ${outside.map((j) => `${j.name}=${fmt(q[j.name], 4)} ∉ [${j.lower}, ${j.upper}]`).join(", ")}`));

  let ref = null;
  try { ref = IKMath.referenceSolve(state.chain, q0, t, stepParams(), sp); } catch (error) {
    items.push({ level: "info", text: `visualizer's reference solve failed: ${error.message}` });
  }
  if (ref) {
    const refText = `reference iteration: ${ref.converged ? "converged" : "not converged"} after ${ref.iterations} steps` +
                    `${ref.hitLimit ? ", a joint reached a limit" : ""}; runtime: ${v.converged ? "converged" : "not converged"}` +
                    `${typeof v.iterations === "number" ? ` after ${v.iterations}` : ""}`;
    if (ref.converged && !ref.hitLimit && !v.converged) {
      items.push({ level: "bad", text: `${refText}. The spec says this MUST converge.` });
    } else {
      items.push({ level: "info", text: refText });
    }
  }
  items.push({ level: seconds < 5 ? "ok" : "warn", text: `reply in ${seconds.toFixed(2)} s (spec: < 5 s)` });
  setChecks("solve", items);

  state.ghost = q0;
  state.trail = [];
  for (const j of state.model.movable) if (typeof got[j.name] === "number") state.q[j.name] = got[j.name];
  state.history = { title: "Solve: the visualizer's reference iteration (same α, λ, method)",
                    series: ref ? historySeries(ref.history) : [],
                    marker: typeof fe.position === "number" ? { x: v.iterations ?? (ref ? ref.iterations : 0), y: fe.position,
                                                                 label: "runtime's final_error" } : null };
  syncSliders();
  configChanged();
  drawPlot();
  if (v.converged) setMsg(`converged in ${v.iterations ?? "?"} iterations`, "ok");
  else if (pinnedText(state.q)) setMsg(`not converged: ${pinnedText(state.q)}. The clamped iteration cannot go around a limit.`, "warn");
  else setMsg(`not converged after ${v.iterations ?? "?"} iterations (error ${fmt(truth.position, 4)} m)`, "warn");
}

function historySeries(history) {
  const series = [{ name: "position error (m)", color: "#2563eb", values: history.map((e) => e.position) }];
  if (history.length && history[0].orientation !== null) {
    series.push({ name: "orientation error (rad)", color: "#c2410c", dash: [5, 4], values: history.map((e) => e.orientation) });
  }
  return series;
}

async function doAnimate() {
  const sp = solveParams(), t = target();
  const maxSteps = Math.min(sp.maxIterations, 2000);
  state.ghost = { ...state.q };
  state.trail = [IKMath.posOf(eePose(state.q))];
  const history = [];
  state.stopRequested = false;
  $("stop").disabled = false;
  try {
    for (let it = 0; ; it++) {
      const err = IKMath.poseError(eePose(state.q), t);
      history.push(err);
      state.history = { title: "Animate: error after each /ik/solve_robot_step (clamped here)", series: historySeries(history) };
      drawPlot();
      if (IKMath.withinTolerance(err, sp)) { setMsg(`within tolerance after ${it} steps`, "ok"); break; }
      if (it >= maxSteps) { setMsg(`not within tolerance after ${it} steps`, "muted"); break; }
      if (state.stopRequested) { setMsg(`stopped after ${it} steps`, "muted"); break; }
      if (it >= 20 && history[it - 20].position - err.position < 1e-7) {
        const why = pinnedText(state.q);
        setMsg(`stalled after ${it} steps at ${fmt(err.position, 4)} m` +
               (why ? `: ${why}. The clamped iteration cannot go around a limit.` : " (a local minimum)"), "warn");
        break;
      }
      const reply = await bridge.call("/ik/solve_robot_step", stepRequest(state.q));
      if (!reply.result) { setMsg(`step failed: ${reply.status}`, "bad"); break; }
      const got = solutionMap(reply.values);
      for (const j of state.model.movable) if (typeof got[j.name] === "number") state.q[j.name] = got[j.name];
      for (const j of state.chain) if (j.limited) state.q[j.name] = Math.min(Math.max(state.q[j.name], j.lower), j.upper);
      state.trail.push(IKMath.posOf(eePose(state.q)));
      syncSliders();
      draw();
      await new Promise((r) => requestAnimationFrame(r));
    }
  } finally {
    $("stop").disabled = true;
    scheduleJacobian();
  }
}

// --------------------------------------------------------------- error probe
async function probeErrors() {
  const ee = state.ee, js = jointState(state.q);
  const firstChain = state.chain.find((j) => j.movable).name;
  const cases = [
    ["unknown end effector", { joint_state: js, endeffector_frame: "__no_such_link__" }],
    ["name/position lengths differ", { joint_state: { name: [firstChain], position: [0.1, 0.2] }, endeffector_frame: ee }],
    ["non-numeric position", { joint_state: { name: [firstChain], position: ["abc"] }, endeffector_frame: ee }],
    ["boolean position", { joint_state: { name: [firstChain], position: [true] }, endeffector_frame: ee }],
  ];
  const items = [];
  for (const [what, args] of cases) {
    const r = await bridge.call("/ik/robot_jacobian", args);
    const v = r.values || {};
    items.push(ok(r.result === false && r.status && v.description_version === state.version,
                  `${what}: rejected ("${r.status}") with description_version`,
                  `${what}: result ${r.result}, status "${r.status}", description_version ${v.description_version}`));
  }
  const ignored = await bridge.call("/ik/robot_jacobian", {
    joint_state: { name: [...js.name, "__unknown_joint__"], position: [...js.position, "junk"] }, endeffector_frame: ee });
  items.push(ok(ignored.result === true, "names that are not joints of the chain are ignored",
                `an unknown name with a junk position was rejected: ${ignored.status}`));
  for (const service of ["/ik/solve_robot_step", "/ik/solve_robot"]) {
    const args = { ...stepRequest(state.q), endeffector_frame: "__no_such_link__", position_tolerance: 1e-3,
                   orientation_tolerance: 1e-3, max_iterations: 10 };
    const r = await bridge.call(service, args);
    items.push(ok(r.result === false && r.status && (r.values || {}).description_version === state.version,
                  `${service}, unknown link: rejected with description_version`,
                  `${service}, unknown link: result ${r.result}, status "${r.status}"`));
  }
  const after = await bridge.call("/ik/robot_jacobian", { joint_state: js, endeffector_frame: ee });
  items.push(ok(after.result === true, "the service still answers afterwards", `then a good request failed: ${after.status}`));
  setChecks("errors", items);
}

// ------------------------------------------------------------------ drawing
const canvas = $("view"), ctx = canvas.getContext("2d");
const plot = $("plot"), pctx = plot.getContext("2d");
const COLORS = { link: "#9ca3af", chain: "#1d4ed8", prism: "#7c3aed", ghost: "rgba(29, 78, 216, 0.18)",
                 ee: "#059669", target: "#dc2626", grid: "#e5e7eb", trail: "#f59e0b",
                 x: "#dc2626", y: "#16a34a", z: "#2563eb" };

function fitCanvas(c, context, aspect) {
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth || 800, h = Math.round(w * aspect);
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
    c.width = Math.round(w * dpr);
    c.height = Math.round(h * dpr);
    c.style.height = `${h}px`;
  }
  context.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { w, h };
}

// Orthographic orbit camera: root-frame point p -> canvas pixels.
//
// state.view holds: yaw and pitch (radians), scale (pixels per meter),
// center (the root-frame point that appears at the canvas center), and
// cx, cy (that canvas center in pixels; pan is already folded in).
// Return {x, y, depth}: canvas pixels (y grows DOWNWARD) and a depth that is
// larger for points farther from the viewer (used to draw far things first).
//
// Required behavior (checked by projectSelfTest() below):
//   - p = center lands exactly on (cx, cy)
//   - yaw = 0, pitch = 0 ("Front"): root +x points right, +z points up the
//     screen, +y points away from the viewer (into the screen)
//   - yaw = 0, pitch = +π/2 ("Top"): looking down: +x right, +y up the screen
//   - yaw = +π/2, pitch = 0 ("Side"): +y right, +z up
//   - one meter along any direction in the view plane is `scale` pixels
function project(p) {
  const v = state.view;
  const d = [p[0] - v.center[0], p[1] - v.center[1], p[2] - v.center[2]];
  // Yaw: spin the scene about root z by −yaw (the camera orbits by +yaw).
  const cy = Math.cos(v.yaw), sy = Math.sin(v.yaw);
  const u = [cy * d[0] + sy * d[1], -sy * d[0] + cy * d[1], d[2]];
  // Pitch: tilt so that pitch = 0 looks along +y and pitch = π/2 looks down −z.
  const cp = Math.cos(v.pitch), sp = Math.sin(v.pitch);
  const right = u[0], up = cp * u[2] + sp * u[1], depth = cp * u[1] - sp * u[2];
  return { x: v.cx + v.scale * right, y: v.cy - v.scale * up, depth };
}

function projectSelfTest() {
  const saved = { ...state.view };
  const failures = [];
  const expect = (view, p, want, what) => {
    Object.assign(state.view, { scale: 100, center: [0, 0, 0], cx: 0, cy: 0 }, view);
    const got = project(p);
    if (Math.abs(got.x - want.x) > 1e-9 || Math.abs(got.y - want.y) > 1e-9 ||
        (want.depthSign && Math.sign(got.depth) !== want.depthSign)) {
      failures.push(`${what}: got (${fmt(got.x, 1)}, ${fmt(got.y, 1)}, depth ${fmt(got.depth, 2)})`);
    }
  };
  try {
    expect({ yaw: 0.3, pitch: 0.2, center: [1, 2, 3], cx: 40, cy: 50 }, [1, 2, 3], { x: 40, y: 50 }, "center -> (cx, cy)");
    expect({ yaw: 0, pitch: 0 }, [1, 0, 0], { x: 100, y: 0 }, "front: +x right");
    expect({ yaw: 0, pitch: 0 }, [0, 0, 1], { x: 0, y: -100 }, "front: +z up");
    expect({ yaw: 0, pitch: 0 }, [0, 1, 0], { x: 0, y: 0, depthSign: 1 }, "front: +y into the screen");
    expect({ yaw: 0, pitch: Math.PI / 2 }, [0, 1, 0], { x: 0, y: -100 }, "top: +y up");
    expect({ yaw: 0, pitch: Math.PI / 2 }, [1, 0, 0], { x: 100, y: 0 }, "top: +x right");
    expect({ yaw: Math.PI / 2, pitch: 0 }, [0, 1, 0], { x: 100, y: 0 }, "side: +y right");
  } catch (error) {
    failures.push(error.message);
  }
  Object.assign(state.view, saved);
  return failures;
}

function line3(a, b, color, width = 2, dash = []) {
  const A = project(a), B = project(b);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.beginPath();
  ctx.moveTo(A.x, A.y);
  ctx.lineTo(B.x, B.y);
  ctx.stroke();
  ctx.setLineDash([]);
}
function arrow3(a, b, color, width = 2, dash = []) {
  line3(a, b, color, width, dash);
  const A = project(a), B = project(b);
  const ang = Math.atan2(B.y - A.y, B.x - A.x), len = Math.min(10, Math.hypot(B.x - A.x, B.y - A.y) / 2);
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(B.x, B.y);
  ctx.lineTo(B.x - len * Math.cos(ang - 0.4), B.y - len * Math.sin(ang - 0.4));
  ctx.lineTo(B.x - len * Math.cos(ang + 0.4), B.y - len * Math.sin(ang + 0.4));
  ctx.fill();
}
function label3(p, text, color = "#374151", dx = 6, dy = -6) {
  const P = project(p);
  ctx.fillStyle = color;
  ctx.font = "11px system-ui, sans-serif";
  ctx.fillText(text, P.x + dx, P.y + dy);
}
function triad(T, length, dash = [], width = 2) {
  const o = IKMath.posOf(T), R = IKMath.rotOf(T);
  [[0, COLORS.x], [1, COLORS.y], [2, COLORS.z]].forEach(([c, color]) => {
    line3(o, IKMath.add3(o, [R[0][c] * length, R[1][c] * length, R[2][c] * length]), color, width, dash);
  });
}

function niceStep(x) {
  const p = Math.pow(10, Math.floor(Math.log10(x)));
  return [1, 2, 5, 10].map((m) => m * p).find((s) => s >= x) || p;
}

function drawGrid() {
  const r = state.reach * 1.2, s = niceStep(r / 5), n = Math.ceil(r / s);
  for (let i = -n; i <= n; i++) {
    line3([i * s, -n * s, 0], [i * s, n * s, 0], COLORS.grid, 1);
    line3([-n * s, i * s, 0], [n * s, i * s, 0], COLORS.grid, 1);
  }
  triad(IKMath.I4(), state.reach * 0.15, [], 2);
}

function drawRobot(q, ghost) {
  const model = state.model;
  const { poses, frames } = IKMath.forwardKinematics(model, q);
  const inChain = new Set(state.chain.map((j) => j.name));
  for (const j of model.joints) {
    if (!frames.has(j.name)) continue;
    const a = IKMath.posOf(poses.get(j.parent)), b = IKMath.posOf(frames.get(j.name)), c = IKMath.posOf(poses.get(j.child));
    const color = ghost ? COLORS.ghost : inChain.has(j.name) ? COLORS.chain : COLORS.link;
    line3(a, b, color, ghost ? 3 : 5);
    if (j.type === "prismatic") line3(b, c, ghost ? COLORS.ghost : COLORS.prism, ghost ? 3 : 5, [6, 3]);
  }
  const eeT = poses.get(state.ee);
  if (ghost) {
    const P = project(IKMath.posOf(eeT));
    ctx.fillStyle = COLORS.ghost;
    ctx.beginPath(); ctx.arc(P.x, P.y, 5, 0, 2 * Math.PI); ctx.fill();
    return;
  }
  // Joint markers, far ones first.
  const markers = model.movable.filter((j) => frames.has(j.name)).map((j) => ({ j, F: frames.get(j.name) }))
    .map((m) => ({ ...m, P: project(IKMath.posOf(m.F)) })).sort((a, b) => b.P.depth - a.P.depth);
  for (const { j, F, P } of markers) {
    if ($("show-axes").checked) {
      const n = IKMath.norm3(j.axis) || 1, R = IKMath.rotOf(F), o = IKMath.posOf(F);
      const z = IKMath.scale3(IKMath.mv3(R, j.axis), (state.reach * 0.08) / n);
      line3(IKMath.sub3(o, z), IKMath.add3(o, z), j.type === "prismatic" ? COLORS.prism : "#111827", 1.5);
    }
    const pinned = atLimit(j, q);
    ctx.fillStyle = pinned ? "#fee2e2" : "#fff";
    ctx.strokeStyle = pinned ? "#b42318" : inChain.has(j.name) ? COLORS.chain : COLORS.link;
    ctx.lineWidth = pinned ? 3 : 2;
    ctx.beginPath();
    if (j.type === "prismatic") ctx.rect(P.x - 5, P.y - 5, 10, 10);
    else ctx.arc(P.x, P.y, 5.5, 0, 2 * Math.PI);
    ctx.fill(); ctx.stroke();
  }
  if ($("show-names").checked) {
    for (const link of model.links) if (poses.has(link)) label3(IKMath.posOf(poses.get(link)), link);
  }
  triad(eeT, state.reach * 0.12, [], 2);
  const E = project(IKMath.posOf(eeT));
  ctx.fillStyle = COLORS.ee;
  ctx.beginPath(); ctx.arc(E.x, E.y, 6.5, 0, 2 * Math.PI); ctx.fill();
}

function drawTarget() {
  const t = target();
  if (t.p.some((x) => !isFinite(x))) return;
  if (t.R) {
    const T = [[...t.R[0], t.p[0]], [...t.R[1], t.p[1]], [...t.R[2], t.p[2]], [0, 0, 0, 1]];
    triad(T, state.reach * 0.12, [4, 3], 2);
  }
  const P = project(t.p);
  ctx.strokeStyle = COLORS.target;
  ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(P.x, P.y, 9, 0, 2 * Math.PI); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(P.x - 14, P.y); ctx.lineTo(P.x + 14, P.y); ctx.moveTo(P.x, P.y - 14); ctx.lineTo(P.x, P.y + 14); ctx.stroke();
}

function drawTrail() {
  if (state.trail.length < 2) return;
  ctx.strokeStyle = COLORS.trail;
  ctx.lineWidth = 2;
  ctx.beginPath();
  state.trail.forEach((p, i) => { const P = project(p); if (i) ctx.lineTo(P.x, P.y); else ctx.moveTo(P.x, P.y); });
  ctx.stroke();
}

// Each joint's linear velocity column (runtime's, if it answered) drawn at the end effector.
function drawJacobianColumns() {
  const pe = IKMath.posOf(eePose(state.q));
  const fd = IKMath.fdJacobian(state.chain, state.q);
  const rows = state.jac && state.jac.jacobian ? state.jac.jacobian : fd.rows;
  const names = state.jac && state.jac.joint_names ? state.jac.joint_names : fd.names;
  const longest = Math.max(1e-9, ...rows.map((r) => Math.hypot(r[0], r[1], r[2])));
  const s = (state.reach * 0.35) / longest;
  rows.forEach((r, i) => {
    const tip = IKMath.add3(pe, [r[0] * s, r[1] * s, r[2] * s]);
    const color = `hsl(${(i * 67) % 360} 70% 42%)`;
    arrow3(pe, tip, color, 2);
    label3(tip, names[i], color, 4, -4);
  });
}

function draw() {
  const { w, h } = fitCanvas(canvas, ctx, 0.7);
  const v = state.view;
  v.cx = w / 2 + v.panX;
  v.cy = h / 2 + v.panY;
  ctx.clearRect(0, 0, w, h);
  ctx.font = "14px system-ui, sans-serif";
  if (!state.model) {
    ctx.fillStyle = "#6b7280";
    ctx.fillText("Load a robot (Robot panel) to start.", 20, 30);
    return;
  }
  const failures = projectSelfTest();
  if (failures.length) {
    ctx.fillStyle = "#b42318";
    ctx.fillText("project() is not right yet, so nothing is drawn:", 20, 30);
    failures.forEach((f, i) => ctx.fillText(`• ${f}`, 30, 54 + 20 * i));
    return;
  }
  drawGrid();
  if (state.ghost) drawRobot(state.ghost, true);
  drawTrail();
  drawRobot(state.q, false);
  drawTarget();
  if ($("show-jcols").checked) drawJacobianColumns();
}

function drawPlot() {
  const { w, h } = fitCanvas(plot, pctx, 0.25);
  pctx.clearRect(0, 0, w, h);
  pctx.font = "11px system-ui, sans-serif";
  const H = state.history;
  if (!H || !H.series.length || !H.series[0].values.length) {
    pctx.fillStyle = "#6b7280";
    pctx.fillText("Error plot: press Solve or Animate steps.", 12, 20);
    return;
  }
  const sp = solveParams();
  const left = 48, right = w - 12, top = 22, bottom = h - 22;
  const all = H.series.flatMap((s) => s.values).concat([sp.positionTolerance]).filter((x) => x > 0);
  const lo = Math.floor(Math.log10(Math.min(...all)) - 0.5), hi = Math.ceil(Math.log10(Math.max(...all)) + 0.1);
  const n = Math.max(1, ...H.series.map((s) => s.values.length - 1), H.marker ? H.marker.x : 0);
  const X = (i) => left + ((right - left) * i) / n;
  const Y = (val) => bottom - ((bottom - top) * (Math.log10(Math.max(val, 1e-16)) - lo)) / (hi - lo);
  pctx.strokeStyle = "#e5e7eb";
  pctx.fillStyle = "#6b7280";
  for (let d = lo; d <= hi; d++) {
    pctx.beginPath(); pctx.moveTo(left, Y(10 ** d)); pctx.lineTo(right, Y(10 ** d)); pctx.stroke();
    pctx.fillText(`1e${d}`, 6, Y(10 ** d) + 4);
  }
  pctx.fillText(`${n} steps`, right - 50, h - 6);
  pctx.fillText(H.title, left, 14);
  pctx.strokeStyle = "#9ca3af";
  pctx.setLineDash([3, 3]);
  pctx.beginPath(); pctx.moveTo(left, Y(sp.positionTolerance)); pctx.lineTo(right, Y(sp.positionTolerance)); pctx.stroke();
  pctx.setLineDash([]);
  pctx.fillText("pos tol", right - 40, Y(sp.positionTolerance) - 3);
  H.series.forEach((s, k) => {
    pctx.strokeStyle = s.color;
    pctx.lineWidth = 2;
    pctx.setLineDash(s.dash || []);
    pctx.beginPath();
    s.values.forEach((val, i) => (i ? pctx.lineTo(X(i), Y(val)) : pctx.moveTo(X(i), Y(val))));
    pctx.stroke();
    pctx.setLineDash([]);
    pctx.fillStyle = s.color;
    pctx.fillText(s.name, left + 8 + 170 * k, bottom - 4);
  });
  if (H.marker) {
    pctx.fillStyle = COLORS.target;
    pctx.beginPath(); pctx.arc(X(H.marker.x), Y(H.marker.y), 4.5, 0, 2 * Math.PI); pctx.fill();
    pctx.fillText(H.marker.label, Math.min(X(H.marker.x) + 6, right - 110), Y(H.marker.y) - 6);
  }
}

// --------------------------------------------------------------- the camera
const VIEWS = { iso: { yaw: 0.6, pitch: 0.45 }, top: { yaw: 0, pitch: Math.PI / 2 },
                front: { yaw: 0, pitch: 0 }, side: { yaw: Math.PI / 2, pitch: 0 } };
function setView(name) { Object.assign(state.view, VIEWS[name]); draw(); }

function fitView() {
  if (!state.model) return;
  const { poses, frames } = IKMath.forwardKinematics(state.model, state.q);
  const pts = [...poses.values(), ...frames.values()].map(IKMath.posOf);
  const lo = [0, 1, 2].map((i) => Math.min(...pts.map((p) => p[i])));
  const hi = [0, 1, 2].map((i) => Math.max(...pts.map((p) => p[i])));
  const size = Math.max(Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), 0.2);
  state.reach = size / 1.4;
  const { w, h } = fitCanvas(canvas, ctx, 0.7);
  Object.assign(state.view, { center: [0, 1, 2].map((i) => (lo[i] + hi[i]) / 2), panX: 0, panY: 0,
                              scale: (0.75 * Math.min(w, h)) / size });
  draw();
}

let drag = null;
canvas.addEventListener("pointerdown", (e) => {
  drag = { x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button !== 0 };
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener("pointermove", (e) => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  drag.x = e.clientX; drag.y = e.clientY;
  const v = state.view;
  if (drag.pan) { v.panX += dx; v.panY += dy; } else {
    v.yaw += dx * 0.01;
    v.pitch = Math.max(-Math.PI / 2, Math.min(Math.PI / 2, v.pitch + dy * 0.01));
  }
  draw();
});
canvas.addEventListener("pointerup", () => { drag = null; });
canvas.addEventListener("contextmenu", (e) => e.preventDefault());
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  state.view.scale *= Math.exp(-e.deltaY * 0.0015);
  draw();
}, { passive: false });

// ------------------------------------------------------------------ wiring
function guard(fn) {
  return async () => {
    if (state.busy) return;
    if (!state.model && fn !== loadPresetClicked && fn !== loadTextClicked && fn !== loadFromRuntime) {
      setMsg("load a robot first", "bad");
      return;
    }
    state.busy = true;
    document.querySelectorAll("aside button").forEach((b) => { if (b.id !== "stop") b.disabled = true; });
    try { await fn(); } catch (error) { setMsg(String(error.message || error), "bad"); } finally {
      state.busy = false;
      document.querySelectorAll("aside button").forEach((b) => { if (b.id !== "stop") b.disabled = false; });
    }
  };
}
const loadPresetClicked = () => { const p = PRESETS[$("preset").value]; return loadDescription(p.urdf, p.q); };
const loadTextClicked = () => loadDescription($("urdf").value);

for (const name of Object.keys(PRESETS)) {
  const opt = document.createElement("option");
  opt.textContent = name;
  $("preset").appendChild(opt);
}
$("load-preset").onclick = guard(loadPresetClicked);
$("load-text").onclick = guard(loadTextClicked);
$("load-runtime").onclick = guard(loadFromRuntime);
$("urdf-file").onchange = async (e) => {
  const file = e.target.files[0];
  if (!file) return;
  const text = await file.text();
  $("urdf").value = text.length < 300000 ? text : "";
  await guard(() => loadDescription(text))();
};
$("ee").onchange = () => { setEndEffector($("ee").value); scheduleJacobian(); };
$("zero").onclick = () => { if (!state.model) return; for (const k in state.q) state.q[k] = 0; syncSliders(); configChanged(); };
$("reset-pose").onclick = () => {
  if (!state.model) return;
  state.q = { ...state.startQ };
  state.ghost = null;
  state.trail = [];
  syncSliders();
  configChanged();
  setMsg("back to the loaded pose", "muted");
};
$("target-ee").onclick = () => state.model && setTargetPose(eePose(state.q));
$("target-random").onclick = () => state.model && randomTarget();
$("step").onclick = guard(doStep);
$("solve").onclick = guard(doSolve);
$("animate").onclick = guard(doAnimate);
$("stop").onclick = () => { state.stopRequested = true; };
$("probe").onclick = guard(probeErrors);
$("fit").onclick = fitView;
document.querySelectorAll("[data-view]").forEach((b) => { b.onclick = () => setView(b.dataset.view); });
for (const id of ["tx", "ty", "tz", "qx", "qy", "qz", "qw", "show-jcols", "show-axes", "show-names"]) $(id).oninput = draw;
$("posonly").onchange = () => { $("quat-row").classList.toggle("disabled", positionOnly()); draw(); };
$("quat-row").classList.toggle("disabled", positionOnly());
window.addEventListener("resize", () => { draw(); drawPlot(); });

draw();
drawPlot();
guard(loadFromRuntime)();  // show whatever robot the runtime already has
