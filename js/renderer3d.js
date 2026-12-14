/**
 * Zero-dependency 3D perspective lathe renderer for Multi-Axis Kendama Flips.
 * Supports starting-position Tama spheres (Lunar/Lighthouse), Tap contact bullseyes,
 * and 3D per-axis + cumulative Force/Impulse vectors.
 */

import { quatRotateVec, sampleMultiAxisFrame } from "./physics3d.js";
import { getLandmarks } from "./physics.js";

const meshCache = new Map();

function hexToRgb(hex) {
  const c = hex.replace("#", "");
  return [
    parseInt(c.slice(0, 2), 16),
    parseInt(c.slice(2, 4), 16),
    parseInt(c.slice(4, 6), 16),
  ];
}

function hexToRgba(hex, a) {
  const [r, g, b] = hexToRgb(hex);
  return `rgba(${r},${g},${b},${a})`;
}

function downsampleProfile(prof, targetCount) {
  if (prof.length <= targetCount) return prof;
  const out = [prof[0]];
  const step = (prof.length - 1) / (targetCount - 1);
  for (let i = 1; i < targetCount - 1; i++) {
    out.push(prof[Math.round(i * step)]);
  }
  out.push(prof[prof.length - 1]);
  return out;
}

function getShapeMesh3D(shape) {
  if (meshCache.has(shape.id)) return meshCache.get(shape.id);

  const [comX, comY] = shape.physics.com;
  const verts = [];
  const faces = [];

  const segs = 16;
  const addVert = (x, y, z) => {
    verts.push([x - comX, y - comY, z]);
    return verts.length - 1;
  };

  // 1. Ken lathe around Y axis
  const kenProf = downsampleProfile(shape.kenOuter, 26);
  const kenRings = [];
  for (let i = 0; i < kenProf.length; i++) {
    const [y, r] = kenProf[i];
    const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (2 * Math.PI * s) / segs;
      ring.push(addVert(r * Math.cos(a), y, r * Math.sin(a)));
    }
    kenRings.push(ring);
  }
  for (let i = 0; i < kenRings.length - 1; i++) {
    const r0 = kenRings[i];
    const r1 = kenRings[i + 1];
    const isBaseRim = i === 0;
    const isSpikeTip = i >= kenRings.length - 2;
    for (let s = 0; s < segs; s++) {
      const sNext = (s + 1) % segs;
      faces.push({
        idx: [r0[s], r0[sNext], r1[sNext], r1[s]],
        tag: isSpikeTip ? "spike" : isBaseRim ? "baseRim" : "wood",
      });
    }
  }
  const baseCenterIdx = addVert(0, 2.0, 0);
  for (let s = 0; s < segs; s++) {
    const sNext = (s + 1) % segs;
    faces.push({
      idx: [baseCenterIdx, kenRings[0][sNext], kenRings[0][s], baseCenterIdx],
      tag: "cavity",
    });
  }

  // 2. Sarado lathe around X axis at y = saradoSeatY
  const sarY = shape.saradoSeatY;
  const sarProf = downsampleProfile(shape.saradoOuter, 20);
  const sarRings = [];
  for (let i = 0; i < sarProf.length; i++) {
    const [x, r] = sarProf[i];
    const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (2 * Math.PI * s) / segs;
      ring.push(addVert(x, sarY + r * Math.cos(a), r * Math.sin(a)));
    }
    sarRings.push(ring);
  }
  for (let i = 0; i < sarRings.length - 1; i++) {
    const r0 = sarRings[i];
    const r1 = sarRings[i + 1];
    const isSmallRim = i === 0;
    const isBigRim = i === sarRings.length - 2;
    for (let s = 0; s < segs; s++) {
      const sNext = (s + 1) % segs;
      faces.push({
        idx: [r0[s], r1[s], r1[sNext], r0[sNext]],
        tag: isBigRim ? "bigRim" : isSmallRim ? "smallRim" : "wood",
      });
    }
  }
  const smallX = sarProf[0][0];
  const bigX = sarProf[sarProf.length - 1][0];
  const smallCapIdx = addVert(smallX + 6.0, sarY, 0);
  const bigCapIdx = addVert(bigX - 6.0, sarY, 0);
  for (let s = 0; s < segs; s++) {
    const sNext = (s + 1) % segs;
    faces.push({
      idx: [smallCapIdx, sarRings[0][s], sarRings[0][sNext], smallCapIdx],
      tag: "cavity",
    });
    faces.push({
      idx: [bigCapIdx, sarRings[sarRings.length - 1][sNext], sarRings[sarRings.length - 1][s], bigCapIdx],
      tag: "cavity",
    });
  }

  const mesh = { verts, faces };
  meshCache.set(shape.id, mesh);
  return mesh;
}

function makeCamera(yaw, pitch, targetY, camDist, fovScale, cx, cy) {
  const cyaw = Math.cos(yaw);
  const syaw = Math.sin(yaw);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);

  const right = [cyaw, 0, -syaw];
  const up = [-syaw * sp, cp, -cyaw * sp];
  const fwd = [syaw * cp, sp, cyaw * cp];

  return {
    project(wx, wy, wz) {
      const dx = wx;
      const dy = wy - targetY;
      const dz = wz;
      const rx = dx * right[0] + dy * right[1] + dz * right[2];
      const ry = dx * up[0] + dy * up[1] + dz * up[2];
      const rz = dx * fwd[0] + dy * fwd[1] + dz * fwd[2];
      const depth = camDist - rz;
      const persp = fovScale / Math.max(80, depth);
      return {
        x: cx + rx * persp,
        y: cy - ry * persp,
        depth,
        persp,
      };
    },
    lightDir: [0.45, 0.72, 0.52],
  };
}

/** Draw a 3D projected arrow from world point A to world point B with arrowhead & optional label. */
function draw3DArrow(ctx, cam, pA, pB, color, opts = {}) {
  const { width = 2.2, dashed = false, alpha = 1.0, label = "" } = opts;
  const len3d = Math.hypot(pB[0] - pA[0], pB[1] - pA[1], pB[2] - pA[2]);
  if (len3d < 2.0) return;

  const sA = cam.project(pA[0], pA[1], pA[2]);
  const sB = cam.project(pB[0], pB[1], pB[2]);
  const dx = sB.x - sA.x;
  const dy = sB.y - sA.y;
  const screenLen = Math.hypot(dx, dy);
  if (screenLen < 4) return;

  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = width;
  ctx.lineCap = "round";
  if (dashed) ctx.setLineDash([4, 3]);

  ctx.beginPath();
  ctx.moveTo(sA.x, sA.y);
  ctx.lineTo(sB.x, sB.y);
  ctx.stroke();
  ctx.setLineDash([]);

  // Filled arrowhead
  const ux = dx / screenLen;
  const uy = dy / screenLen;
  const headLen = Math.min(10, Math.max(6, width * 3.4));
  const headW = headLen * 0.48;
  ctx.beginPath();
  ctx.moveTo(sB.x, sB.y);
  ctx.lineTo(sB.x - ux * headLen - uy * headW, sB.y - uy * headLen + ux * headW);
  ctx.lineTo(sB.x - ux * headLen + uy * headW, sB.y - uy * headLen - ux * headW);
  ctx.closePath();
  ctx.fill();

  if (label) {
    ctx.font = '700 10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(label, sB.x + ux * 6 + 3, sB.y + uy * 6);
  }
  ctx.restore();
}

/** Draw translucent 3D Tama sphere at launch position for Lunar / Lighthouse start poses. */
function drawStartTama3D(ctx, cam, offsetWorld, radiusMm, tNow) {
  if (!offsetWorld) return;
  const p = cam.project(offsetWorld[0], offsetWorld[1], offsetWorld[2]);
  const rPx = radiusMm * p.persp;
  if (rPx < 3) return;

  // Crisp at launch (t=0), gently fades to a ghost reference as ken lifts off
  const alpha = Math.max(0.22, 0.85 * Math.exp(-tNow * 3.5));

  ctx.save();
  ctx.globalAlpha = alpha;
  const grad = ctx.createRadialGradient(p.x - rPx * 0.3, p.y - rPx * 0.3, rPx * 0.1, p.x, p.y, rPx);
  grad.addColorStop(0.0, "#64748b");
  grad.addColorStop(0.6, "#1e293b");
  grad.addColorStop(1.0, "#0f172a");
  ctx.beginPath();
  ctx.arc(p.x, p.y, rPx, 0, Math.PI * 2);
  ctx.fillStyle = grad;
  ctx.fill();
  ctx.strokeStyle = "rgba(148, 163, 184, 0.55)";
  ctx.lineWidth = 1.2;
  ctx.stroke();
  ctx.restore();
}

/** Draw per-axis & cumulative launch force/impulse vectors acting on the ken at t=0. */
function drawForceVectors3D(ctx, dyn, cam, tNow) {
  // Bright at launch (t=0), remains visible as a clean reference during flight
  const alpha = Math.max(0.38, 0.96 * Math.exp(-tNow * 1.8));
  const origin = [0, 0, 0];

  if (dyn.startPos === "tap" && dyn.tapPointWorld && dyn.tapImpulseWorld) {
    const r = dyn.tapPointWorld;
    const J = dyn.tapImpulseWorld;
    const refJ = dyn.vecScaleRef.refTapJ || 1;
    const scaleMm = 55.0 / refJ; // 100% tap impulse -> 55mm arrow length

    // 1. Lever arm r from CoM to tap point
    ctx.save();
    ctx.globalAlpha = alpha * 0.75;
    const p0 = cam.project(0, 0, 0);
    const pR = cam.project(r[0], r[1], r[2]);
    ctx.strokeStyle = "#e2e8f0";
    ctx.setLineDash([3, 3]);
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    ctx.lineTo(pR.x, pR.y);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    // 2. Per-axis Tap Force components at contact point r
    const vx = J[0] * scaleMm;
    const vy = J[1] * scaleMm;
    const vz = J[2] * scaleMm;
    // Clamp visual max length so huge forces don't shoot off canvas
    const mag = Math.hypot(vx, vy, vz);
    const cap = mag > 115 ? 115 / mag : 1;

    draw3DArrow(ctx, cam, r, [r[0] + vx * cap, r[1], r[2]], "#f87171", {
      width: 1.7,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(vx * cap) > 8 ? "Fx" : "",
    });
    draw3DArrow(ctx, cam, r, [r[0], r[1] + vy * cap, r[2]], "#34d399", {
      width: 1.7,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(vy * cap) > 8 ? "Fy" : "",
    });
    draw3DArrow(ctx, cam, r, [r[0], r[1], r[2] + vz * cap], "#38bdf8", {
      width: 1.7,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(vz * cap) > 8 ? "Fz" : "",
    });

    // 3. Cumulative Tap Force Vector J_net
    draw3DArrow(ctx, cam, r, [r[0] + vx * cap, r[1] + vy * cap, r[2] + vz * cap], "#fde047", {
      width: 3.0,
      alpha,
      label: "F_net",
    });

    // 4. Resulting Torque / Angular Impulse Vector L = r x J at CoM
    const L = dyn.L_world;
    const lScale = 45.0 / (dyn.vecScaleRef.refLz || 1);
    const lx = L[0] * lScale, ly = L[1] * lScale, lz = L[2] * lScale;
    const lMag = Math.hypot(lx, ly, lz);
    const lCap = lMag > 95 ? 95 / lMag : 1;
    if (lMag > 4) {
      draw3DArrow(ctx, cam, origin, [lx * lCap, ly * lCap, lz * lCap], "#e879f9", {
        width: 2.3,
        alpha: alpha * 0.9,
        label: "L=r×F",
      });
    }
  } else {
    // Ken Grip, Lunar Lander, Lighthouse:
    // Show per-axis rotational impulse vectors (in world space, rotated by q0) + cumulative L_net
    const Lb = dyn.L_body;
    const ref = dyn.vecScaleRef;
    // Normalize each axis visually so 100% -> 46mm arrow length
    const sx = (Lb[0] / (ref.refLx || 1)) * 46.0;
    const sy = (Lb[1] / (ref.refLy || 1)) * 46.0;
    const sz = (Lb[2] / (ref.refLz || 1)) * 46.0;

    const totalMag = Math.hypot(sx, sy, sz);
    const cap = totalMag > 115 ? 115 / totalMag : 1;

    const vX = quatRotateVec(dyn.q0, [sx * cap, 0, 0]);
    const vY = quatRotateVec(dyn.q0, [0, sy * cap, 0]);
    const vZ = quatRotateVec(dyn.q0, [0, 0, sz * cap]);
    const vNet = [vX[0] + vY[0] + vZ[0], vX[1] + vY[1] + vZ[1], vX[2] + vY[2] + vZ[2]];

    draw3DArrow(ctx, cam, origin, vX, "#f87171", {
      width: 1.8,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(sx * cap) > 7 ? "Kenflop (X)" : "",
    });
    draw3DArrow(ctx, cam, origin, vY, "#34d399", {
      width: 1.8,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(sy * cap) > 7 ? "Barrel (Y)" : "",
    });
    draw3DArrow(ctx, cam, origin, vZ, "#38bdf8", {
      width: 1.8,
      dashed: true,
      alpha: alpha * 0.85,
      label: Math.abs(sz * cap) > 7 ? "KenFlip (Z)" : "",
    });

    if (totalMag > 4) {
      draw3DArrow(ctx, cam, origin, vNet, "#fde047", {
        width: 3.0,
        alpha,
        label: "L_net",
      });
    }
  }
}

/** Draw the Tap target bullseye on the ken's current pose. */
function drawTapMarker3D(ctx, cam, dyn, frame) {
  if (dyn.startPos !== "tap" || !dyn.tapPointBody) return;
  const rv = quatRotateVec(frame.q, dyn.tapPointBody);
  const p = cam.project(rv[0] + frame.comWorldX, rv[1] + frame.comWorldY, rv[2] + frame.comWorldZ);

  ctx.save();
  ctx.beginPath();
  ctx.arc(p.x, p.y, 7.5, 0, Math.PI * 2);
  ctx.strokeStyle = "#fde047";
  ctx.lineWidth = 2;
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(p.x, p.y, 3.0, 0, Math.PI * 2);
  ctx.fillStyle = "#f87171";
  ctx.fill();
  ctx.restore();
}

function draw3DMesh(ctx, shape, frame, cam, overlayMode) {
  const mesh = getShapeMesh3D(shape);
  const q = frame.q;
  const cx = frame.comWorldX;
  const cy = frame.comWorldY;
  const cz = frame.comWorldZ;
  const accentRgb = hexToRgb(shape.accentColor);

  const worldVerts = new Array(mesh.verts.length);
  const projVerts = new Array(mesh.verts.length);
  for (let i = 0; i < mesh.verts.length; i++) {
    const rv = quatRotateVec(q, mesh.verts[i]);
    const wx = rv[0] + cx;
    const wy = rv[1] + cy;
    const wz = rv[2] + cz;
    worldVerts[i] = [wx, wy, wz];
    projVerts[i] = cam.project(wx, wy, wz);
  }

  const drawList = [];
  const [lx, ly, lz] = cam.lightDir;

  for (let f = 0; f < mesh.faces.length; f++) {
    const face = mesh.faces[f];
    const [i0, i1, i2, i3] = face.idx;
    const p0 = projVerts[i0];
    const p1 = projVerts[i1];
    const p2 = projVerts[i2];
    const p3 = projVerts[i3];

    const cross2d = (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
    if (!overlayMode && face.tag !== "cavity" && cross2d > 0) continue;

    const v0 = worldVerts[i0];
    const v1 = worldVerts[i1];
    const v2 = worldVerts[i2];
    const e1x = v1[0] - v0[0], e1y = v1[1] - v0[1], e1z = v1[2] - v0[2];
    const e2x = v2[0] - v0[0], e2y = v2[1] - v0[1], e2z = v2[2] - v0[2];
    let nx = e1y * e2z - e1z * e2y;
    let ny = e1z * e2x - e1x * e2z;
    let nz = e1x * e2y - e1y * e2x;
    const nlen = Math.hypot(nx, ny, nz) || 1;
    nx /= nlen; ny /= nlen; nz /= nlen;

    const ndl = Math.max(0, Math.abs(nx * lx + ny * ly + nz * lz));
    const shade = 0.34 + 0.66 * ndl;
    const depth = (p0.depth + p1.depth + p2.depth + p3.depth) * 0.25;

    drawList.push({ p0, p1, p2, p3, depth, shade, tag: face.tag });
  }

  drawList.sort((a, b) => b.depth - a.depth);

  for (let i = 0; i < drawList.length; i++) {
    const item = drawList[i];
    ctx.beginPath();
    ctx.moveTo(item.p0.x, item.p0.y);
    ctx.lineTo(item.p1.x, item.p1.y);
    ctx.lineTo(item.p2.x, item.p2.y);
    ctx.lineTo(item.p3.x, item.p3.y);
    ctx.closePath();

    if (overlayMode) {
      const a = item.tag === "bigRim" || item.tag === "spike" ? 0.55 : 0.22 * item.shade;
      ctx.fillStyle = `rgba(${accentRgb[0]},${accentRgb[1]},${accentRgb[2]},${a.toFixed(3)})`;
      ctx.fill();
      if (item.tag === "bigRim" || item.tag === "spike") {
        ctx.strokeStyle = hexToRgba(shape.accentColor, 0.75);
        ctx.lineWidth = 0.8;
        ctx.stroke();
      }
    } else {
      let r, g, b;
      if (item.tag === "bigRim" || item.tag === "spike") {
        r = Math.round(accentRgb[0] * (0.45 + 0.55 * item.shade));
        g = Math.round(accentRgb[1] * (0.45 + 0.55 * item.shade));
        b = Math.round(accentRgb[2] * (0.45 + 0.55 * item.shade));
      } else if (item.tag === "cavity") {
        r = Math.round(78 * item.shade);
        g = Math.round(56 * item.shade);
        b = Math.round(36 * item.shade);
      } else {
        r = Math.round((216 * 0.88 + accentRgb[0] * 0.12) * item.shade);
        g = Math.round((176 * 0.88 + accentRgb[1] * 0.12) * item.shade);
        b = Math.round((124 * 0.88 + accentRgb[2] * 0.12) * item.shade);
      }
      ctx.fillStyle = `rgb(${r},${g},${b})`;
      ctx.fill();
      ctx.strokeStyle = `rgba(${r},${g},${b},0.35)`;
      ctx.lineWidth = 0.5;
      ctx.stroke();
    }
  }
}

function draw3DTrails(ctx, shape, shapeDyn, tNow, motionMode, cam) {
  const lm = getLandmarks(shape);
  const [comX, comY] = shape.physics.com;
  const frames = shapeDyn.frames;
  if (!frames.length || tNow <= 1e-4) return;
  const isToss = motionMode === "toss";

  const drawRibbon = (pt, maxW, baseAlpha, colorHex) => {
    const localV = [pt.x - comX, pt.y - comY, 0];
    const pts = [];
    for (let i = 0; i < frames.length; i++) {
      const f = frames[i];
      if (f.t > tNow) break;
      const rv = quatRotateVec(f.q, localV);
      pts.push(
        cam.project(
          rv[0] + (isToss ? f.comWorldX : 0),
          rv[1] + (isToss ? f.comWorldY : 0),
          rv[2] + (isToss ? f.comWorldZ : 0)
        )
      );
    }
    const cur = sampleMultiAxisFrame(shapeDyn, tNow, motionMode);
    const rvCur = quatRotateVec(cur.q, localV);
    pts.push(cam.project(rvCur[0] + cur.comWorldX, rvCur[1] + cur.comWorldY, rvCur[2] + cur.comWorldZ));

    for (let i = 1; i < pts.length; i++) {
      const frac = i / (pts.length - 1);
      ctx.beginPath();
      ctx.moveTo(pts[i - 1].x, pts[i - 1].y);
      ctx.lineTo(pts[i].x, pts[i].y);
      ctx.strokeStyle = hexToRgba(colorHex, baseAlpha * Math.pow(frac, 1.4));
      ctx.lineWidth = 0.6 + maxW * frac;
      ctx.lineCap = "round";
      ctx.stroke();
    }
    const head = pts[pts.length - 1];
    ctx.beginPath();
    ctx.arc(head.x, head.y, maxW * 0.8, 0, Math.PI * 2);
    ctx.fillStyle = hexToRgba(colorHex, Math.min(1, baseAlpha * 1.25));
    ctx.fill();
  };

  drawRibbon(lm.spikeTip, 2.8, 0.92, shape.accentColor);
  drawRibbon(lm.bigCupRim, 1.6, 0.45, "#f8fafc");
  drawRibbon(lm.baseCenter, 1.5, 0.32, shape.accentColor);
}

function draw3DGroundGrid(ctx, cam, motionMode, sim) {
  const yFloor = motionMode === "toss" ? -105 : -115;
  const size = 120;
  const step = 30;
  ctx.save();
  ctx.strokeStyle = "rgba(148, 163, 184, 0.12)";
  ctx.lineWidth = 1;
  for (let v = -size; v <= size; v += step) {
    const a = cam.project(v, yFloor, -size);
    const b = cam.project(v, yFloor, size);
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();

    const c = cam.project(-size, yFloor, v);
    const d = cam.project(size, yFloor, v);
    ctx.beginPath();
    ctx.moveTo(c.x, c.y);
    ctx.lineTo(d.x, d.y);
    ctx.stroke();
  }

  const topY = motionMode === "toss" ? sim.tossHeightMm + 40 : 100;
  const p0 = cam.project(0, yFloor, 0);
  const p1 = cam.project(0, topY, 0);
  ctx.strokeStyle = "rgba(255, 255, 255, 0.08)";
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.moveTo(p0.x, p0.y);
  ctx.lineTo(p1.x, p1.y);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.restore();
}

function drawLaneHeader3D(ctx, shape, frame, dyn, box) {
  ctx.save();
  const padX = box.x + 14;
  const padY = box.y + 18;
  ctx.beginPath();
  ctx.arc(padX + 4, padY, 4.5, 0, Math.PI * 2);
  ctx.fillStyle = shape.accentColor;
  ctx.fill();

  ctx.font = '600 13px -apple-system, BlinkMacSystemFont, "Inter", sans-serif';
  ctx.fillStyle = "#eef2f8";
  ctx.textAlign = "left";
  ctx.textBaseline = "middle";
  ctx.fillText(shape.name, padX + 15, padY);

  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "#8b98ae";
  ctx.fillText(
    `Ix ${(dyn.eff.Ixx / 1000).toFixed(0)}k · Iy ${(dyn.eff.Iyy / 1000).toFixed(0)}k · Iz ${(dyn.eff.Izz / 1000).toFixed(0)}k`,
    padX + 15,
    padY + 16
  );

  ctx.textAlign = "right";
  ctx.font = '700 14px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = shape.accentColor;
  ctx.fillText(`${frame.cumRotations.toFixed(2)}×`, box.x + box.w - 14, padY);
  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "#8b98ae";
  ctx.fillText(`wobble ${dyn.maxWobbleDeg.toFixed(0)}°`, box.x + box.w - 14, padY + 16);
  ctx.restore();
}

export function renderMultiAxisScene(canvas, state) {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const W = Math.max(100, Math.floor(rect.width));
  const H = Math.max(100, Math.floor(rect.height));

  if (canvas.width !== Math.floor(W * dpr) || canvas.height !== Math.floor(H * dpr)) {
    canvas.width = Math.floor(W * dpr);
    canvas.height = Math.floor(H * dpr);
  }

  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  const {
    shapes,
    enabledIds,
    sim3d,
    tNow,
    viewMode,
    motionMode,
    showTrails,
    showGuides,
    showVectors,
    camYaw,
    camPitch,
  } = state;

  const activeShapes = shapes.filter((s) => enabledIds.has(s.id));
  if (!activeShapes.length || !sim3d) return;

  const isOverlay = viewMode === "overlay";
  const targetY = motionMode === "toss" ? sim3d.tossHeightMm * 0.45 : 0;
  const worldSpanMm = motionMode === "toss" ? sim3d.tossHeightMm + 245 : 250;
  const camDist = 720;

  if (isOverlay) {
    const fovScale = Math.min(W, H) * (camDist / (worldSpanMm * 1.15));
    const cam = makeCamera(camYaw, camPitch, targetY, camDist, fovScale, W * 0.5, H * 0.54);
    if (showGuides) draw3DGroundGrid(ctx, cam, motionMode, sim3d);

    // Draw start Tama once in overlay if Lunar / Lighthouse
    const firstDyn = sim3d.perShape[activeShapes[0].id];
    if (firstDyn.tamaOffsetWorld) {
      drawStartTama3D(ctx, cam, firstDyn.tamaOffsetWorld, firstDyn.tamaRadius, tNow);
    }

    for (const sh of activeShapes) {
      const dyn = sim3d.perShape[sh.id];
      if (showTrails) draw3DTrails(ctx, sh, dyn, tNow, motionMode, cam);
    }
    for (const sh of activeShapes) {
      const dyn = sim3d.perShape[sh.id];
      const frame = sampleMultiAxisFrame(dyn, tNow, motionMode);
      draw3DMesh(ctx, sh, frame, cam, true);
      drawTapMarker3D(ctx, cam, dyn, frame);
    }
    if (showVectors) {
      drawForceVectors3D(ctx, firstDyn, cam, tNow);
    }
  } else {
    const n = activeShapes.length;
    const laneW = W / n;
    const fovScale = Math.min(laneW * 1.05, H) * (camDist / (worldSpanMm * 1.2));

    activeShapes.forEach((sh, idx) => {
      const box = { x: idx * laneW, y: 0, w: laneW, h: H };
      if (idx > 0) {
        ctx.strokeStyle = "rgba(255,255,255,0.07)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(box.x, 12);
        ctx.lineTo(box.x, H - 12);
        ctx.stroke();
      }

      const cam = makeCamera(camYaw, camPitch, targetY, camDist, fovScale, box.x + box.w * 0.5, H * 0.55);
      const dyn = sim3d.perShape[sh.id];
      const frame = sampleMultiAxisFrame(dyn, tNow, motionMode);

      ctx.save();
      ctx.beginPath();
      ctx.rect(box.x, box.y, box.w, box.h);
      ctx.clip();

      if (showGuides) draw3DGroundGrid(ctx, cam, motionMode, sim3d);
      if (dyn.tamaOffsetWorld) {
        drawStartTama3D(ctx, cam, dyn.tamaOffsetWorld, dyn.tamaRadius, tNow);
      }
      if (showTrails) draw3DTrails(ctx, sh, dyn, tNow, motionMode, cam);
      draw3DMesh(ctx, sh, frame, cam, false);
      drawTapMarker3D(ctx, cam, dyn, frame);
      if (showVectors) drawForceVectors3D(ctx, dyn, cam, tNow);
      ctx.restore();

      drawLaneHeader3D(ctx, sh, frame, dyn, box);
    });
  }

  ctx.save();
  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "rgba(148, 163, 184, 0.55)";
  ctx.textAlign = "right";
  ctx.fillText("Drag canvas to orbit 3D view", W - 14, H - 12);
  ctx.restore();
}
