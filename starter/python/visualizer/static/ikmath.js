// ikmath.js: the visualizer's own kinematics, written independently of src/.
//
// The page compares every runtime reply against what this file computes:
//   - FK of every link (to draw the robot and to measure errors honestly)
//   - the Jacobian by FINITE DIFFERENCES of that FK (not the analytic formula
//     src/ik/jacobian.py uses), so a wrong formula in the runtime shows up
//   - one IK step (JacobianTranspose / JacobianPseudoinverse) and a reference
//     solve loop with clamping, following spec/IK_API.md
//
// Pure functions, no DOM except parseUrdf's DOMParser. Matrices are row-major
// nested arrays M[row][col]; a configuration q is {jointName: position}.
"use strict";

const IKMath = (() => {
  const MOVABLE = ["revolute", "continuous", "prismatic"];
  const LIMITED = ["revolute", "prismatic"];

  // ---------------------------------------------------------------- vectors
  const sub3 = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add3 = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scale3 = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const norm3 = (a) => Math.hypot(a[0], a[1], a[2]);
  const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

  // --------------------------------------------------------------- matrices
  const I3 = () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const I4 = () => [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];

  function mul4(A, B) {
    const C = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
    for (let r = 0; r < 4; r++)
      for (let c = 0; c < 4; c++)
        C[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c] + A[r][3] * B[3][c];
    return C;
  }
  function mul3(A, B) {
    const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let r = 0; r < 3; r++)
      for (let c = 0; c < 3; c++) C[r][c] = A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c];
    return C;
  }
  const tr3 = (A) => [[A[0][0], A[1][0], A[2][0]], [A[0][1], A[1][1], A[2][1]], [A[0][2], A[1][2], A[2][2]]];
  const mv3 = (R, v) => [0, 1, 2].map((r) => R[r][0] * v[0] + R[r][1] * v[1] + R[r][2] * v[2]);
  const fromRT = (R, t) => [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]],
                            [R[2][0], R[2][1], R[2][2], t[2]], [0, 0, 0, 1]];
  const rotOf = (T) => [T[0].slice(0, 3), T[1].slice(0, 3), T[2].slice(0, 3)];
  const posOf = (T) => [T[0][3], T[1][3], T[2][3]];

  // URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) · Ry(pitch) · Rx(roll).
  function rpyToR(roll, pitch, yaw) {
    const cr = Math.cos(roll), sr = Math.sin(roll), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]];
  }

  // Rodrigues: rotation of `angle` about `axis` (normalized here; zero axis -> identity).
  function axisAngleToR(axis, angle) {
    const n = norm3(axis);
    if (n === 0) return I3();
    const [x, y, z] = scale3(axis, 1 / n);
    const c = Math.cos(angle), s = Math.sin(angle), C = 1 - c;
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
  }

  // Quaternion {x, y, z, w} (geometry_msgs order) <-> rotation matrix.
  function quatToR(q) {
    const n = Math.hypot(q.x, q.y, q.z, q.w) || 1;
    const x = q.x / n, y = q.y / n, z = q.z / n, w = q.w / n;
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
  }
  function rToQuat(R) {
    const t = R[0][0] + R[1][1] + R[2][2];
    let x, y, z, w;
    if (t > 0) {
      const s = Math.sqrt(t + 1) * 2;
      w = s / 4; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
      const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2;
      w = (R[2][1] - R[1][2]) / s; x = s / 4; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
      const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2;
      w = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = s / 4; z = (R[1][2] + R[2][1]) / s;
    } else {
      const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2;
      w = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = s / 4;
    }
    return { x, y, z, w };
  }

  // spec/IK_API.md "Rotations": angle in [0, π] and rotation vector θ·u.
  function rotationAngle(R) {
    const v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
    return Math.atan2(norm3(v) / 2, (R[0][0] + R[1][1] + R[2][2] - 1) / 2);
  }
  function rotationVector(R) {
    const theta = rotationAngle(R);
    const v = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
    const s = Math.sin(theta);
    if (s > 1e-6) return scale3(v, theta / (2 * s));
    if (theta < Math.PI / 2) return scale3(v, 0.5);
    const d = [0, 1, 2].map((i) => (R[i][i] + 1) / 2);
    const k = d.indexOf(Math.max(...d));
    const uk = Math.sqrt(Math.max(d[k], 0));
    let u = [0, 1, 2].map((i) => (i === k ? uk : (R[i][k] + R[k][i]) / (4 * uk)));
    u = scale3(u, 1 / norm3(u));
    if (u[0] * v[0] + u[1] * v[1] + u[2] * v[2] < 0) u = scale3(u, -1);
    return scale3(u, theta);
  }

  // ------------------------------------------------------------------- URDF
  const NUMBER = /^[+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?$/;
  function parseNumber(text, what) {
    const t = String(text).trim();
    if (!NUMBER.test(t)) throw new Error(`${what}: ${JSON.stringify(text)} is not a number`);
    return parseFloat(t);
  }
  function parseVec(text, what) {
    const parts = String(text).trim().split(/[ \t\r\n]+/).filter(Boolean);
    if (parts.length !== 3) throw new Error(`${what}: expected 3 numbers, got ${JSON.stringify(text)}`);
    return parts.map((p) => parseNumber(p, what));
  }

  // Text -> model, by the rules of spec/ROBOT_DESCRIPTION.md that matter for
  // drawing (direct children only, local names, defaults). Throws on invalid.
  function parseUrdf(text, ParserImpl) {
    const Parser = ParserImpl || (typeof DOMParser !== "undefined" ? DOMParser : null);
    if (!Parser) throw new Error("no XML parser available");
    if (typeof text !== "string" || !text.trim()) throw new Error("robot_description is not a non-empty string");
    const doc = new Parser().parseFromString(text.replace(/^﻿/, "").trimStart(), "application/xml");
    if (doc.getElementsByTagName("parsererror").length) throw new Error("not well-formed XML");
    const robot = doc.documentElement;
    if (robot.localName !== "robot") throw new Error(`root element is <${robot.localName}>, not <robot>`);
    const kids = (el, name) => Array.from(el.children).filter((c) => c.localName === name);
    const first = (el, name) => kids(el, name)[0] || null;

    const links = kids(robot, "link").map((l) => {
      const name = l.getAttribute("name");
      if (name === null) throw new Error("a <link> has no name");
      return name;
    });
    if (!links.length) throw new Error("<robot> has no <link>");

    const joints = kids(robot, "joint").map((j) => {
      const name = j.getAttribute("name"), type = j.getAttribute("type");
      if (name === null || type === null) throw new Error("a <joint> is missing name or type");
      if (!MOVABLE.includes(type) && type !== "fixed") throw new Error(`joint ${name}: unsupported type ${type}`);
      const end = (tag) => {
        const e = first(j, tag);
        const link = e && e.getAttribute("link");
        if (link === null || link === undefined) throw new Error(`joint ${name}: no <${tag} link=...>`);
        return link;
      };
      const o = first(j, "origin");
      const xyz = o && o.getAttribute("xyz") !== null ? parseVec(o.getAttribute("xyz"), `${name} origin xyz`) : [0, 0, 0];
      const rpy = o && o.getAttribute("rpy") !== null ? parseVec(o.getAttribute("rpy"), `${name} origin rpy`) : [0, 0, 0];
      const a = first(j, "axis");
      const axis = a && a.getAttribute("xyz") !== null ? parseVec(a.getAttribute("xyz"), `${name} axis`) : [1, 0, 0];
      let lower = 0, upper = 0;
      if (LIMITED.includes(type)) {
        const lim = first(j, "limit");
        if (!lim) throw new Error(`joint ${name}: ${type} joint has no <limit>`);
        if (lim.getAttribute("lower") !== null) lower = parseNumber(lim.getAttribute("lower"), `${name} lower`);
        if (lim.getAttribute("upper") !== null) upper = parseNumber(lim.getAttribute("upper"), `${name} upper`);
      }
      return { name, type, parent: end("parent"), child: end("child"), xyz, rpy, axis, lower, upper,
               movable: MOVABLE.includes(type), limited: LIMITED.includes(type) };
    });
    return buildModel(robot.getAttribute("name") || "robot", links, joints);
  }

  function buildModel(name, links, joints) {
    const linkSet = new Set(links);
    const children = new Map(links.map((l) => [l, []]));
    const parentJoint = new Map();
    for (const j of joints) {
      if (!linkSet.has(j.parent) || !linkSet.has(j.child)) throw new Error(`joint ${j.name}: parent or child is not a link`);
      children.get(j.parent).push(j);
      if (!parentJoint.has(j.child)) parentJoint.set(j.child, j);
      j.T_origin = fromRT(rpyToR(j.rpy[0], j.rpy[1], j.rpy[2]), j.xyz);
    }
    const roots = links.filter((l) => !parentJoint.has(l));
    if (roots.length !== 1) throw new Error(`expected exactly one root link, found ${roots.length}`);
    return { name, links, joints, root: roots[0], children, parentJoint, movable: joints.filter((j) => j.movable) };
  }

  // ------------------------------------------------------------- kinematics
  function motion(j, q) {
    if (j.type === "revolute" || j.type === "continuous") return fromRT(axisAngleToR(j.axis, q), [0, 0, 0]);
    if (j.type === "prismatic") return fromRT(I3(), scale3(j.axis, q));  // axis as written
    return I4();
  }

  // Every link's pose and every joint's frame (after origin, before motion),
  // in the root frame. Unnamed movable joints are at 0. Cycles are skipped.
  function forwardKinematics(model, q) {
    const poses = new Map([[model.root, I4()]]);
    const frames = new Map();
    const stack = [model.root];
    while (stack.length) {
      const link = stack.pop();
      const T = poses.get(link);
      for (const j of model.children.get(link)) {
        if (poses.has(j.child)) continue;
        const F = mul4(T, j.T_origin);
        frames.set(j.name, F);
        poses.set(j.child, j.movable ? mul4(F, motion(j, q[j.name] || 0)) : F);
        stack.push(j.child);
      }
    }
    return { poses, frames };
  }

  // Joints (all types) from the root down to `link`, root first.
  function chainTo(model, link) {
    if (!model.links.includes(link)) throw new Error(`${link} is not a link of the robot`);
    const chain = [];
    let current = link;
    while (current !== model.root) {
      const j = model.parentJoint.get(current);
      if (!j || chain.length > model.joints.length) throw new Error(`${link} does not connect to the root`);
      chain.push(j);
      current = j.parent;
    }
    return chain.reverse();
  }

  function chainPose(chain, q) {
    let T = I4();
    for (const j of chain) {
      T = mul4(T, j.T_origin);
      if (j.movable) T = mul4(T, motion(j, q[j.name] || 0));
    }
    return T;
  }

  // N×6 rows [v; ω] per movable chain joint, by central differences of FK.
  function fdJacobian(chain, q, h = 1e-6) {
    const movable = chain.filter((j) => j.movable);
    const rows = movable.map((j) => {
      const q0 = q[j.name] || 0;
      const Tp = chainPose(chain, { ...q, [j.name]: q0 + h });
      const Tm = chainPose(chain, { ...q, [j.name]: q0 - h });
      const v = scale3(sub3(posOf(Tp), posOf(Tm)), 1 / (2 * h));
      const D = mul3(rotOf(Tp), tr3(rotOf(Tm)));  // ≈ I + 2h[ω]×
      const w = [(D[2][1] - D[1][2]) / (4 * h), (D[0][2] - D[2][0]) / (4 * h), (D[1][0] - D[0][1]) / (4 * h)];
      return v.concat(w);
    });
    return { names: movable.map((j) => j.name), rows };
  }

  // ------------------------------------------------------------------- IK
  // target = {p: [x, y, z], R: 3x3 | null (position only)}
  function errorVector(T_e, target) {
    const e = sub3(target.p, posOf(T_e));
    return target.R ? e.concat(rotationVector(mul3(target.R, tr3(rotOf(T_e))))) : e;
  }
  function poseError(T_e, target) {
    return { position: norm3(sub3(target.p, posOf(T_e))),
             orientation: target.R ? rotationAngle(mul3(tr3(target.R), rotOf(T_e))) : null };
  }

  function solveLinear(A, b) {
    const n = A.length;
    const M = A.map((row, r) => row.concat([b[r]]));
    for (let k = 0; k < n; k++) {
      let p = k;
      for (let r = k + 1; r < n; r++) if (Math.abs(M[r][k]) > Math.abs(M[p][k])) p = r;
      if (Math.abs(M[p][k]) < 1e-12) throw new Error("singular system (try damping > 0)");
      [M[k], M[p]] = [M[p], M[k]];
      for (let r = k + 1; r < n; r++) {
        const f = M[r][k] / M[k][k];
        for (let c = k; c <= n; c++) M[r][c] -= f * M[k][c];
      }
    }
    const x = new Array(n).fill(0);
    for (let r = n - 1; r >= 0; r--) {
      let s = M[r][n];
      for (let c = r + 1; c < n; c++) s -= M[r][c] * x[c];
      x[r] = s / M[r][r];
    }
    return x;
  }

  // Δq from N×6 rows (only the first m = e.length entries are used).
  function stepDelta(rows, e, method, alpha, lambda) {
    const m = e.length;
    const Jt = (y) => rows.map((row) => { let s = 0; for (let k = 0; k < m; k++) s += row[k] * y[k]; return s; });
    if (method === "JacobianTranspose") return Jt(e).map((x) => alpha * x);
    const A = [];
    for (let i = 0; i < m; i++) {
      A.push([]);
      for (let k = 0; k < m; k++) {
        let s = i === k ? lambda * lambda : 0;
        for (const row of rows) s += row[i] * row[k];
        A[i].push(s);
      }
    }
    return Jt(solveLinear(A, e)).map((x) => alpha * x);
  }

  // One unclamped step; returns a new q (every key of q kept).
  function step(chain, q, target, params) {
    const T_e = chainPose(chain, q);
    const { names, rows } = fdJacobian(chain, q);
    const dq = stepDelta(rows, errorVector(T_e, target), params.method, params.alpha, params.lambda);
    const out = { ...q };
    names.forEach((n, i) => { out[n] = (q[n] || 0) + dq[i]; });
    return out;
  }

  function withinTolerance(err, sp) {
    return err.position < sp.positionTolerance &&
      (err.orientation === null || err.orientation < sp.orientationTolerance);
  }

  // The spec's iteration: measure, stop if within tolerance or out of steps,
  // else step and clamp. Also records whether any joint ever reached a limit,
  // because the spec's "MUST converge" rule only applies when none did.
  function referenceSolve(chain, q0, target, params, sp) {
    let q = { ...q0 };
    const history = [];
    let hitLimit = false;
    for (let it = 0; ; it++) {
      const err = poseError(chainPose(chain, q), target);
      history.push(err);
      if (withinTolerance(err, sp)) return { q, converged: true, iterations: it, error: err, history, hitLimit };
      if (it >= sp.maxIterations) return { q, converged: false, iterations: it, error: err, history, hitLimit };
      const next = step(chain, q, target, params);
      for (const j of chain) {
        if (!j.limited) continue;
        if (next[j.name] <= j.lower || next[j.name] >= j.upper) hitLimit = true;
        next[j.name] = Math.min(Math.max(next[j.name], j.lower), j.upper);
      }
      q = next;
    }
  }

  return { MOVABLE, I3, I4, mul4, mul3, tr3, mv3, rotOf, posOf, add3, sub3, scale3, norm3, cross3,
           rpyToR, axisAngleToR, quatToR, rToQuat, rotationAngle, rotationVector,
           parseUrdf, buildModel, forwardKinematics, chainTo, chainPose, fdJacobian,
           errorVector, poseError, solveLinear, stepDelta, step, withinTolerance, referenceSolve };
})();

if (typeof module !== "undefined") module.exports = IKMath;
