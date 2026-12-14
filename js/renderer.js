/**
 * High-DPI Canvas 2D visualization engine for Kenflip Lab.
 * Supports Side-by-Side, CoM Overlay, and Stroboscopic views in both Toss Arc and In-Place Spin modes.
 */

import { evaluatePose, localToWorld, getLandmarks } from "./physics.js";

function hexToRgba(hex, alpha) {
  const clean = hex.replace("#", "");
  const r = parseInt(clean.slice(0, 2), 16);
  const g = parseInt(clean.slice(2, 4), 16);
  const b = parseInt(clean.slice(4, 6), 16);
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

/**
 * Build a closed 2D Canvas Path2D for the Ken (sword) outer silhouette in local CAD coords (mm, Y-up).
 * We draw in screen-Y-down by negating Y when transforming, or applying ctx.scale(scale, -scale).
 */
function traceKenOuter(ctx, kenOuter) {
  ctx.beginPath();
  // Right edge: base -> spike tip
  ctx.moveTo(kenOuter[0][1], kenOuter[0][0]);
  for (let i = 1; i < kenOuter.length; i++) {
    ctx.lineTo(kenOuter[i][1], kenOuter[i][0]);
  }
  // Left edge: spike tip -> base
  for (let i = kenOuter.length - 1; i >= 0; i--) {
    ctx.lineTo(-kenOuter[i][1], kenOuter[i][0]);
  }
  ctx.closePath();
}

function traceKenInner(ctx, kenInner) {
  if (!kenInner || kenInner.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(kenInner[0][1], kenInner[0][0]);
  for (let i = 1; i < kenInner.length; i++) {
    ctx.lineTo(kenInner[i][1], kenInner[i][0]);
  }
  for (let i = kenInner.length - 1; i >= 0; i--) {
    ctx.lineTo(-kenInner[i][1], kenInner[i][0]);
  }
  ctx.closePath();
}

function traceSaradoOuter(ctx, saradoOuter, seatY) {
  ctx.beginPath();
  // Top edge: small cup (-X) -> big cup (+X)
  ctx.moveTo(saradoOuter[0][0], seatY + saradoOuter[0][1]);
  for (let i = 1; i < saradoOuter.length; i++) {
    ctx.lineTo(saradoOuter[i][0], seatY + saradoOuter[i][1]);
  }
  // Bottom edge: big cup (+X) -> small cup (-X)
  for (let i = saradoOuter.length - 1; i >= 0; i--) {
    ctx.lineTo(saradoOuter[i][0], seatY - saradoOuter[i][1]);
  }
  ctx.closePath();
}

function traceCupScoop(ctx, scoop, seatY) {
  if (!scoop || scoop.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(scoop[0][0], seatY + scoop[0][1]);
  for (let i = 1; i < scoop.length; i++) {
    ctx.lineTo(scoop[i][0], seatY + scoop[i][1]);
  }
  for (let i = scoop.length - 1; i >= 0; i--) {
    ctx.lineTo(scoop[i][0], seatY - scoop[i][1]);
  }
  ctx.closePath();
}

/**
 * Render a single kendama shape at a given pose.
 * Assumes ctx is already in world-mm space with Y-up (scale applied, origin at release CoM).
 */
function drawKendama(ctx, shape, pose, opts) {
  const {
    style = "wood", // 'wood' | 'overlay' | 'ghost'
    alpha = 1.0,
    showXray = true,
    showCom = true,
    pxScale = 2.0,
  } = opts;

  const [comX, comY] = shape.physics.com;
  const accent = shape.accentColor;
  const linePx = 1.0 / pxScale;

  ctx.save();
  ctx.globalAlpha = alpha;

  // Move to world CoM, rotate by clockwise theta (note: in Y-up coords, clockwise is -theta!)
  ctx.translate(pose.comWorldX, pose.comWorldY);
  ctx.rotate(-pose.theta);
  ctx.translate(-comX, -comY);

  // --- 1. KEN (SWORD) ---
  traceKenOuter(ctx, shape.kenOuter);
  if (style === "wood") {
    const grad = ctx.createLinearGradient(-22, 0, 22, 0);
    grad.addColorStop(0.0, "#85623d");
    grad.addColorStop(0.28, "#d4ae7d");
    grad.addColorStop(0.52, "#f0d4a8");
    grad.addColorStop(0.78, "#b68b5b");
    grad.addColorStop(1.0, "#6e4e2e");
    ctx.fillStyle = grad;
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.92);
    ctx.lineWidth = 1.6 * linePx;
    ctx.stroke();
  } else if (style === "overlay") {
    ctx.fillStyle = hexToRgba(accent, 0.14);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.95);
    ctx.lineWidth = 1.9 * linePx;
    ctx.stroke();
  } else {
    // ghost (stroboscopic)
    ctx.fillStyle = hexToRgba(accent, 0.12);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.72);
    ctx.lineWidth = 1.2 * linePx;
    ctx.stroke();
  }

  // --- 2. SARADO (CUPS) ---
  const seatY = shape.saradoSeatY;
  traceSaradoOuter(ctx, shape.saradoOuter, seatY);
  if (style === "wood") {
    const sGrad = ctx.createLinearGradient(0, seatY - 26, 0, seatY + 26);
    sGrad.addColorStop(0.0, "#755433");
    sGrad.addColorStop(0.28, "#c79e6c");
    sGrad.addColorStop(0.55, "#edd0a3");
    sGrad.addColorStop(0.82, "#a97e50");
    sGrad.addColorStop(1.0, "#644628");
    ctx.fillStyle = sGrad;
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.92);
    ctx.lineWidth = 1.6 * linePx;
    ctx.stroke();
  } else if (style === "overlay") {
    ctx.fillStyle = hexToRgba(accent, 0.16);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.95);
    ctx.lineWidth = 1.9 * linePx;
    ctx.stroke();
  } else {
    ctx.fillStyle = hexToRgba(accent, 0.13);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.72);
    ctx.lineWidth = 1.2 * linePx;
    ctx.stroke();
  }

  // Subtle Big Cup indicator pip on +X cup rim so player can track orientation!
  if (style !== "ghost") {
    const bigEnd = shape.saradoOuter[shape.saradoOuter.length - 1];
    ctx.beginPath();
    ctx.arc(bigEnd[0] - 2.2, seatY, 2.2, 0, Math.PI * 2);
    ctx.fillStyle = accent;
    ctx.fill();
  }

  // --- 3. X-RAY INTERNAL CAVITIES (Base hole & cup scoops) ---
  if (showXray && style !== "ghost") {
    ctx.save();
    ctx.setLineDash([3.5 * linePx, 2.8 * linePx]);
    ctx.lineWidth = 1.15 * linePx;
    ctx.strokeStyle = style === "wood" ? "rgba(15, 23, 42, 0.72)" : hexToRgba(accent, 0.55);
    ctx.fillStyle = style === "wood" ? "rgba(15, 23, 42, 0.28)" : hexToRgba(accent, 0.08);

    traceKenInner(ctx, shape.kenInner);
    ctx.fill();
    ctx.stroke();

    traceCupScoop(ctx, shape.saradoInnerSmall, seatY);
    ctx.fill();
    ctx.stroke();

    traceCupScoop(ctx, shape.saradoInnerBig, seatY);
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  // --- 4. CENTER OF MASS CROSSHAIR ---
  if (showCom && style !== "ghost") {
    const r = 5.0 * linePx;
    ctx.save();
    ctx.translate(comX, comY);
    ctx.beginPath();
    ctx.arc(0, 0, r * 0.75, 0, Math.PI * 2);
    ctx.fillStyle = "#0b0e14";
    ctx.fill();
    ctx.lineWidth = 1.5 * linePx;
    ctx.strokeStyle = accent;
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(-r * 1.6, 0);
    ctx.lineTo(r * 1.6, 0);
    ctx.moveTo(0, -r * 1.6);
    ctx.lineTo(0, r * 1.6);
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.1 * linePx;
    ctx.stroke();
    ctx.restore();
  }

  ctx.restore();
}

/**
 * Draw glowing motion trails for Spike Tip & Base Cup over [tStart, tNow].
 */
function drawTrails(ctx, shape, shapeDyn, sim, tNow, motionMode, pxScale, alphaMul = 1.0) {
  const lm = getLandmarks(shape);
  const accent = shape.accentColor;
  const linePx = 1.0 / pxScale;

  // Trail window: full flight in toss mode, or last 0.85 revolution in in-place mode
  const revTime = (2 * Math.PI) / Math.max(shapeDyn.omega, 0.1);
  const windowS = motionMode === "toss" ? tNow : Math.min(tNow, revTime * 0.85);
  const tStart = Math.max(0, tNow - windowS);
  const steps = Math.max(24, Math.min(180, Math.ceil((tNow - tStart) * 240)));

  if (tNow <= 1e-4) return;

  // Helper to draw a tapered fading ribbon
  const drawRibbon = (pt, maxWidthPx, baseAlpha, colorHex) => {
    const pts = [];
    for (let i = 0; i <= steps; i++) {
      const t = tStart + ((tNow - tStart) * i) / steps;
      const pose = evaluatePose(shape, shapeDyn, sim, t, motionMode);
      pts.push(localToWorld(shape, pt.x, pt.y, pose));
    }
    for (let i = 1; i < pts.length; i++) {
      const frac = i / (pts.length - 1);
      ctx.beginPath();
      ctx.moveTo(pts[i - 1].x, pts[i - 1].y);
      ctx.lineTo(pts[i].x, pts[i].y);
      ctx.strokeStyle = hexToRgba(colorHex, baseAlpha * Math.pow(frac, 1.5) * alphaMul);
      ctx.lineWidth = (0.6 + maxWidthPx * frac) * linePx;
      ctx.lineCap = "round";
      ctx.stroke();
    }
    // Bright tip dot
    const head = pts[pts.length - 1];
    ctx.beginPath();
    ctx.arc(head.x, head.y, (maxWidthPx * 0.72) * linePx, 0, Math.PI * 2);
    ctx.fillStyle = hexToRgba(colorHex, Math.min(1, baseAlpha * 1.25 * alphaMul));
    ctx.fill();
  };

  // Spike tip trail (primary bright)
  drawRibbon(lm.spikeTip, 3.2, 0.92, accent);
  // Base cup trail (softer secondary)
  drawRibbon(lm.baseCenter, 1.8, 0.36, accent);
}

/**
 * Draw launch force/impulse vectors (per-axis + cumulative) in 2D End-Over-End mode.
 * Assumes ctx is in world-mm Y-up coordinates centered at release CoM (0, 0).
 */
function drawForceVectors2D(ctx, shape, dyn, sim, tNow, pxScale, motionMode) {
  const linePx = 1 / pxScale;
  const alpha = Math.max(0.35, 0.95 * Math.exp(-tNow * 2.0));

  const drawArrow = (x0, y0, x1, y1, color, widthPx, dashed, label) => {
    const dx = x1 - x0;
    const dy = y1 - y0;
    const len = Math.hypot(dx, dy);
    if (len < 3) return;
    const ux = dx / len;
    const uy = dy / len;
    const head = Math.min(11, Math.max(6, widthPx * 3.5)) * linePx;
    const hw = head * 0.48;

    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = widthPx * linePx;
    ctx.lineCap = "round";
    if (dashed) ctx.setLineDash([4 * linePx, 3 * linePx]);
    ctx.beginPath();
    ctx.moveTo(x0, y0);
    ctx.lineTo(x1, y1);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x1 - ux * head - uy * hw, y1 - uy * head + ux * hw);
    ctx.lineTo(x1 - ux * head + uy * hw, y1 - uy * head - ux * hw);
    ctx.closePath();
    ctx.fill();

    if (label) {
      ctx.save();
      ctx.translate(x1 + ux * 6 * linePx, y1 + uy * 6 * linePx);
      ctx.scale(1, -1); // flip text upright since world Y is up
      ctx.font = `700 ${10 * linePx}px ui-monospace, SFMono-Regular, Menlo, monospace`;
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillText(label, 3 * linePx, 0);
      ctx.restore();
    }
    ctx.restore();
  };

  // Vertical Toss impulse proportional to vy0 (only in toss mode)
  const fyLen = motionMode === "toss" ? Math.min(95, (sim.vy0 / 2500) * 65) : 0;
  // Tangential KenFlip flick impulse proportional to impulse / meanIzz
  const fxLen = Math.min(95, (dyn.omega / 12.3) * 52);

  if (fyLen > 3) {
    drawArrow(0, 0, 0, fyLen, "#34d399", 1.8, true, "Toss (Y)");
  }
  if (fxLen > 3) {
    drawArrow(0, 0, fxLen, 0, "#38bdf8", 1.8, true, "Flick (Z)");
  }
  if (fyLen > 3 && fxLen > 3) {
    drawArrow(0, 0, fxLen, fyLen, "#fde047", 2.8, false, "F_net");
  }
}

/**
 * Draw concentric rotation sweep envelopes around the CoM.
 */
function drawSweepEnvelopes(ctx, shape, pose, pxScale, alpha = 1.0) {
  const linePx = 1.0 / pxScale;
  const rSpike = shape.physics.dimensions.spikeReachFromCom;
  const rBase = shape.physics.dimensions.baseReachFromCom;
  const accent = shape.accentColor;

  ctx.save();
  ctx.translate(pose.comWorldX, pose.comWorldY);

  // Outer spike sweep circle
  ctx.beginPath();
  ctx.arc(0, 0, rSpike, 0, Math.PI * 2);
  ctx.setLineDash([5 * linePx, 4 * linePx]);
  ctx.strokeStyle = hexToRgba(accent, 0.32 * alpha);
  ctx.lineWidth = 1.15 * linePx;
  ctx.stroke();

  // Inner base cup sweep circle
  ctx.beginPath();
  ctx.arc(0, 0, rBase, 0, Math.PI * 2);
  ctx.setLineDash([2.5 * linePx, 4 * linePx]);
  ctx.strokeStyle = hexToRgba(accent, 0.2 * alpha);
  ctx.lineWidth = 1.0 * linePx;
  ctx.stroke();

  ctx.restore();
}

/**
 * Draw subtle CAD studio background grid / polar reticle / elevation markers.
 */
function drawStageBackdrop(ctx, originX, originY, pxScale, box, sim, motionMode) {
  const { x, y, w, h } = box;
  ctx.save();
  ctx.beginPath();
  ctx.rect(x, y, w, h);
  ctx.clip();

  // Subtle 20mm grid
  const stepMm = 20;
  const stepPx = stepMm * pxScale;
  if (stepPx >= 12) {
    ctx.strokeStyle = "rgba(255, 255, 255, 0.032)";
    ctx.lineWidth = 1;
    const startX = originX + Math.floor((x - originX) / stepPx) * stepPx;
    for (let gx = startX; gx <= x + w; gx += stepPx) {
      ctx.beginPath();
      ctx.moveTo(gx, y);
      ctx.lineTo(gx, y + h);
      ctx.stroke();
    }
    const startY = originY + Math.floor((y - originY) / stepPx) * stepPx;
    for (let gy = startY; gy <= y + h; gy += stepPx) {
      ctx.beginPath();
      ctx.moveTo(x, gy);
      ctx.lineTo(x + w, gy);
      ctx.stroke();
    }
  }

  if (motionMode === "toss") {
    // Release line (y_world = 0)
    ctx.strokeStyle = "rgba(148, 163, 184, 0.22)";
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x + 12, originY);
    ctx.lineTo(x + w - 12, originY);
    ctx.stroke();

    // Peak height line (y_world = tossHeightMm)
    const peakPy = originY - sim.tossHeightMm * pxScale;
    ctx.strokeStyle = "rgba(56, 189, 248, 0.18)";
    ctx.beginPath();
    ctx.moveTo(x + 12, peakPy);
    ctx.lineTo(x + w - 12, peakPy);
    ctx.stroke();
    ctx.setLineDash([]);

    // Elevation labels
    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = "rgba(148, 163, 184, 0.55)";
    ctx.textAlign = "left";
    ctx.fillText("RELEASE / CATCH", x + 14, originY + 13);
    ctx.fillStyle = "rgba(125, 211, 252, 0.55)";
    ctx.fillText(`PEAK +${(sim.tossHeightMm / 10).toFixed(0)} cm`, x + 14, peakPy - 5);

    // Vertical CoM trajectory axis
    ctx.strokeStyle = "rgba(255, 255, 255, 0.08)";
    ctx.beginPath();
    ctx.moveTo(originX, originY + 8);
    ctx.lineTo(originX, peakPy - 8);
    ctx.stroke();
  } else {
    // In-place polar degree reticle around CoM
    const reticleR = 100 * pxScale;
    ctx.strokeStyle = "rgba(255, 255, 255, 0.07)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(originX, originY, reticleR, 0, Math.PI * 2);
    ctx.stroke();

    // Degree ticks every 30 deg
    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.fillStyle = "rgba(148, 163, 184, 0.45)";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (let deg = 0; deg < 360; deg += 30) {
      const rad = ((deg - 90) * Math.PI) / 180;
      const r0 = reticleR - (deg % 90 === 0 ? 7 : 4);
      const r1 = reticleR + 2;
      ctx.beginPath();
      ctx.moveTo(originX + r0 * Math.cos(rad), originY + r0 * Math.sin(rad));
      ctx.lineTo(originX + r1 * Math.cos(rad), originY + r1 * Math.sin(rad));
      ctx.stroke();
      if (deg % 90 === 0) {
        const lr = reticleR + 15;
        ctx.fillText(`${deg}°`, originX + lr * Math.cos(rad), originY + lr * Math.sin(rad));
      }
    }
  }

  ctx.restore();
}

/**
 * Draw lane header label & live angle badge in Side-by-Side / Strobe modes.
 */
function drawLaneLabel(ctx, shape, pose, shapeDyn, box) {
  ctx.save();
  const padX = box.x + 14;
  const padY = box.y + 18;

  // Color dot + name
  ctx.beginPath();
  ctx.arc(padX + 4, padY, 4.5, 0, Math.PI * 2);
  ctx.fillStyle = shape.accentColor;
  ctx.fill();

  ctx.font = '600 13px -apple-system, BlinkMacSystemFont, "Inter", sans-serif';
  ctx.fillStyle = "#eef2f8";
  ctx.textAlign = "left";
  ctx.textBaseline = "middle";
  ctx.fillText(shape.name, padX + 15, padY);

  // Subtitle (dimensions & inertia)
  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "#8b98ae";
  ctx.fillText(
    `${shape.physics.dimensions.kenHeight.toFixed(1)}mm · ${shapeDyn.eff.massG.toFixed(1)}g · Izz ${(shapeDyn.eff.Izz / 1000).toFixed(1)}k`,
    padX + 15,
    padY + 16
  );

  // Live rotation badge top-right of lane
  const flipsStr = `${pose.rotations.toFixed(2)}×`;
  const degStr = `${Math.round((pose.theta * 180) / Math.PI)}°`;
  ctx.textAlign = "right";
  ctx.font = '700 14px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = shape.accentColor;
  ctx.fillText(flipsStr, box.x + box.w - 14, padY);
  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "#8b98ae";
  ctx.fillText(degStr, box.x + box.w - 14, padY + 16);

  ctx.restore();
}

/**
 * Main render entry point.
 */
export function renderScene(canvas, state) {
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
    sim,
    tNow,
    viewMode,
    motionMode,
    showXray,
    showTrails,
    showGuides,
    showVectors,
    strobeCount,
  } = state;

  const activeShapes = shapes.filter((s) => enabledIds.has(s.id));
  if (activeShapes.length === 0) {
    ctx.fillStyle = "#8b98ae";
    ctx.font = "14px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("Select at least one kendama shape above to simulate.", W / 2, H / 2);
    return;
  }

  // Compute world vertical extent (mm) needed so every ken fits comfortably
  const maxReachMm = Math.max(...activeShapes.map((s) => Math.max(s.physics.dimensions.spikeReachFromCom, s.physics.dimensions.baseReachFromCom)));
  const worldTopMm = (motionMode === "toss" ? sim.tossHeightMm : 0) + maxReachMm + 22;
  const worldBotMm = -(maxReachMm + 22);
  const worldHeightMm = worldTopMm - worldBotMm;
  const worldWidthMm = maxReachMm * 2.5 + 30;

  if (viewMode === "overlay") {
    // Single unified stage with all active shapes aligned at CoM
    const box = { x: 0, y: 0, w: W, h: H };
    const topPad = 48;
    const botPad = 24;
    const availH = H - topPad - botPad;
    const availW = W - 48;
    const pxScale = Math.min(availH / worldHeightMm, availW / worldWidthMm);
    const originX = W * 0.5;
    const originY = topPad + worldTopMm * pxScale;

    drawStageBackdrop(ctx, originX, originY, pxScale, box, sim, motionMode);

    ctx.save();
    ctx.translate(originX, originY);
    ctx.scale(pxScale, -pxScale);

    // 1. Guides & Trails behind shapes
    for (const sh of activeShapes) {
      const dyn = sim.perShape[sh.id];
      const pose = evaluatePose(sh, dyn, sim, tNow, motionMode);
      if (showGuides) drawSweepEnvelopes(ctx, sh, pose, pxScale, 0.9);
      if (showTrails) drawTrails(ctx, sh, dyn, sim, tNow, motionMode, pxScale, 0.95);
    }

    // 2. Shapes overlaid
    for (const sh of activeShapes) {
      const dyn = sim.perShape[sh.id];
      const pose = evaluatePose(sh, dyn, sim, tNow, motionMode);
      drawKendama(ctx, sh, pose, {
        style: "overlay",
        alpha: 1.0,
        showXray,
        showCom: showGuides,
        pxScale,
      });
    }

    if (showVectors) {
      const sh0 = activeShapes[0];
      drawForceVectors2D(ctx, sh0, sim.perShape[sh0.id], sim, tNow, pxScale, motionMode);
    }

    ctx.restore();
  } else if (viewMode === "side-by-side" || viewMode === "strobe") {
    // One synchronized lane per active shape
    const n = activeShapes.length;
    const laneW = W / n;
    const topPad = 56;
    const botPad = 22;
    const availH = H - topPad - botPad;
    const availW = laneW - 28;
    const pxScale = Math.min(availH / worldHeightMm, availW / worldWidthMm);

    activeShapes.forEach((sh, idx) => {
      const box = { x: idx * laneW, y: 0, w: laneW, h: H };
      const originX = box.x + box.w * 0.5;
      const originY = topPad + worldTopMm * pxScale;

      // Lane divider
      if (idx > 0) {
        ctx.strokeStyle = "rgba(255, 255, 255, 0.07)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(box.x, 12);
        ctx.lineTo(box.x, H - 12);
        ctx.stroke();
      }

      drawStageBackdrop(ctx, originX, originY, pxScale, box, sim, motionMode);

      const dyn = sim.perShape[sh.id];
      const livePose = evaluatePose(sh, dyn, sim, tNow, motionMode);

      ctx.save();
      ctx.beginPath();
      ctx.rect(box.x, box.y, box.w, box.h);
      ctx.clip();
      ctx.translate(originX, originY);
      ctx.scale(pxScale, -pxScale);

      if (viewMode === "strobe") {
        // Chronophotography: N evenly-spaced freeze frames across the full flight
        const totalSpan = sim.airTime;
        const count = Math.max(3, strobeCount);

        // Full flight spike-tip trail underneath
        if (showTrails) {
          drawTrails(ctx, sh, dyn, sim, totalSpan, motionMode, pxScale, 0.55);
        }

        for (let k = 0; k < count; k++) {
          const frac = k / (count - 1);
          const tk = frac * totalSpan;
          const poseK = evaluatePose(sh, dyn, sim, tk, motionMode);
          const isFuture = tk > tNow + 0.002;
          const ghostAlpha = isFuture ? 0.14 : 0.18 + 0.52 * frac;
          drawKendama(ctx, sh, poseK, {
            style: "ghost",
            alpha: ghostAlpha,
            showXray: false,
            showCom: false,
            pxScale,
          });
        }

        // Crisp live ken at current scrub time tNow
        if (showGuides) drawSweepEnvelopes(ctx, sh, livePose, pxScale, 0.75);
        drawKendama(ctx, sh, livePose, {
          style: "wood",
          alpha: 1.0,
          showXray,
          showCom: showGuides,
          pxScale,
        });
      } else {
        // Side-by-Side live studio bay
        if (showGuides) drawSweepEnvelopes(ctx, sh, livePose, pxScale, 1.0);
        if (showTrails) drawTrails(ctx, sh, dyn, sim, tNow, motionMode, pxScale, 1.0);
        drawKendama(ctx, sh, livePose, {
          style: "wood",
          alpha: 1.0,
          showXray,
          showCom: showGuides,
          pxScale,
        });
      }

      if (showVectors) {
        drawForceVectors2D(ctx, sh, dyn, sim, tNow, pxScale, motionMode);
      }

      ctx.restore();

      drawLaneLabel(ctx, sh, livePose, dyn, box);
    });
  }
}
