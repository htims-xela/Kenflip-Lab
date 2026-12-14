/**
 * Exact Lunar Balance & Tilt Physics + Canvas 2D Visualizer.
 * Computes exact cup-rim seating on a spherical tama, natural equilibrium lunar tilt angle,
 * static tipping cone [thetaMin, thetaMax], CoM plumb-line margin, and realistic 2D rigid-body
 * drop -> lock/pivot -> lift-off -> ballistic free-fall physics.
 */

import { GRAVITY_MM_S2, getEffectiveInertia } from "./physics.js";

function hexToRgba(hex, a) {
  const c = hex.replace("#", "");
  const r = parseInt(c.slice(0, 2), 16);
  const g = parseInt(c.slice(2, 4), 16);
  const b = parseInt(c.slice(4, 6), 16);
  return `rgba(${r},${g},${b},${a})`;
}

/**
 * Compute exact Lunar balance geometry for a shape on a spherical tama.
 */
export function computeLunarMetrics(shape, params) {
  const { cup = "big", tamaDiaMm = 62.0, massMode = "same-density" } = params;
  const R = tamaDiaMm / 2.0;
  const isBig = cup === "big";
  const sign = isBig ? 1 : -1;

  const sarOut = shape.saradoOuter;
  const rimEnd = isBig ? sarOut[sarOut.length - 1] : sarOut[0];
  const xRim = rimEnd[0];
  const rOuterRim = rimEnd[1];

  const scoop = isBig ? shape.saradoInnerBig : shape.saradoInnerSmall;
  let rInnerRim = rOuterRim - 2.3;
  if (scoop && scoop.length >= 2) {
    const scoopEnd = isBig ? scoop[scoop.length - 1] : scoop[0];
    if (scoopEnd[1] > 10 && scoopEnd[1] < rOuterRim) {
      rInnerRim = scoopEnd[1];
    }
  }
  const rContact = Math.min(R - 0.5, rInnerRim + (rOuterRim - rInnerRim) * 0.25);
  const dSeat = Math.sqrt(Math.max(0, R * R - rContact * rContact));

  const [comX, comY] = shape.physics.com;
  const sarY = shape.saradoSeatY;

  const xTama = xRim + sign * dSeat;
  const x0Com = comY - sarY; // negative (mm, toward base cup)
  const y0Com = sign * (xTama - comX); // positive (mm, above tama center)
  const hComAboveRim = sign * (xRim - comX);
  const offsetTowardBase = sarY - comY;

  const eqAngleRad = Math.atan2(offsetTowardBase, y0Com);
  const eqAngleDeg = (eqAngleRad * 180) / Math.PI;

  const minTiltRad = Math.atan2(offsetTowardBase - rContact, hComAboveRim);
  const maxTiltRad = Math.atan2(offsetTowardBase + rContact, hComAboveRim);
  const minTiltDeg = (minTiltRad * 180) / Math.PI;
  const maxTiltDeg = (maxTiltRad * 180) / Math.PI;
  const stabilityWindowDeg = maxTiltDeg - minTiltDeg;
  const comDistFromTama = Math.hypot(x0Com, y0Com);
  const eff = getEffectiveInertia(shape, massMode);

  return {
    cup,
    sign,
    tamaRadius: R,
    xRim,
    rOuterRim,
    rInnerRim,
    rContact,
    dSeat,
    xTama,
    sarY,
    x0Com,
    y0Com,
    hComAboveRim,
    offsetTowardBase,
    comDistFromTama,
    eqAngleDeg,
    minTiltDeg,
    maxTiltDeg,
    stabilityWindowDeg,
    eff,
  };
}

/**
 * Evaluate static seated geometry & stability at a given sword tilt angle (deg, spike-down).
 */
export function evaluateLunarAtTilt(metrics, tiltDeg) {
  const rad = (tiltDeg * Math.PI) / 180;
  const c = Math.cos(rad);
  const s = Math.sin(rad);

  const comWx = metrics.x0Com * c + metrics.y0Com * s;
  const comWy = -metrics.x0Com * s + metrics.y0Com * c;

  const baseRimWx = -metrics.rContact * c + metrics.dSeat * s;
  const baseRimWy = metrics.rContact * s + metrics.dSeat * c;
  const spikeRimWx = metrics.rContact * c + metrics.dSeat * s;
  const spikeRimWy = -metrics.rContact * s + metrics.dSeat * c;

  const marginBaseMm = comWx - baseRimWx;
  const marginSpikeMm = spikeRimWx - comWx;
  const minMarginMm = Math.min(marginBaseMm, marginSpikeMm);

  let status = "balanced";
  if (marginBaseMm < -0.05) status = "tip-base";
  else if (marginSpikeMm < -0.05) status = "tip-spike";

  return {
    tiltDeg,
    comWx,
    comWy,
    baseRimWx,
    baseRimWy,
    spikeRimWx,
    spikeRimWy,
    marginBaseMm,
    marginSpikeMm,
    minMarginMm,
    status,
  };
}

/**
 * Create realistic 2D rigid-body dynamic drop/balance/tip state for all shapes.
 * Phases: 'drop' -> 'locked' (balanced) OR 'pivoting' -> 'falling' -> 'fallen'.
 */
export function createLunarDynamicState(shapes, lunarMetricsMap, startTiltDeg) {
  const dyn = {};
  for (const sh of shapes) {
    const m = lunarMetricsMap[sh.id];
    const startAngle = startTiltDeg === "eq" ? m.eqAngleDeg : startTiltDeg;
    const ev = evaluateLunarAtTilt(m, startAngle);
    dyn[sh.id] = {
      phase: "drop",
      startAngleDeg: startAngle,
      angleDeg: startAngle,
      omegaRad: 0, // clockwise rad/s
      comWx: ev.comWx,
      comWy: ev.comWy + 7.5, // 7.5mm realistic catch drop onto the tama
      seatedComWx: ev.comWx,
      seatedComWy: ev.comWy,
      vx: 0,
      vy: 0,
      pivotSide: null, // 'base' | 'spike'
      pivotX: 0,
      pivotY: 0,
      pivotRelX0: 0,
      pivotRelY0: 0,
      rockOffsetDeg: 0,
      rockVelDeg: 0,
      trail: [],
      tipDirection: null, // 'base' | 'spike'
    };
  }
  return dyn;
}

/**
 * Advance the realistic 2D Lunar physics by dt seconds (sub-stepped for accuracy).
 */
export function stepLunarDynamic(shapes, lunarMetricsMap, dynState, dt) {
  const subSteps = 4;
  const h = Math.min(0.03, dt) / subSteps;

  for (const sh of shapes) {
    const m = lunarMetricsMap[sh.id];
    const st = dynState[sh.id];
    if (!st || st.phase === "fallen") continue;

    for (let s = 0; s < subSteps; s++) {
      if (st.phase === "drop") {
        st.vy -= GRAVITY_MM_S2 * h;
        st.comWy += st.vy * h;

        if (st.comWy <= st.seatedComWy) {
          st.comWy = st.seatedComWy;
          st.vy = 0;
          const ev = evaluateLunarAtTilt(m, st.startAngleDeg);

          if (ev.status === "balanced") {
            st.phase = "locked";
            // Subtle realistic micro-wobble proportional to how close to rim edge it landed
            const bias = (st.startAngleDeg - m.eqAngleDeg) * 0.14;
            st.rockVelDeg = -bias * 7.0;
          } else {
            // Unbalanced! Begin pivoting around the tipping rim edge so the opposite rim lifts off!
            st.phase = "pivoting";
            st.pivotSide = ev.status === "tip-base" ? "base" : "spike";
            st.tipDirection = st.pivotSide;
            st.pivotX = st.pivotSide === "base" ? ev.baseRimWx : ev.spikeRimWx;
            st.pivotY = st.pivotSide === "base" ? ev.baseRimWy : ev.spikeRimWy;
            st.pivotRelX0 = st.comWx - st.pivotX;
            st.pivotRelY0 = st.comWy - st.pivotY;
            // Small initial tipping kick from the drop impact
            st.omegaRad = st.pivotSide === "base" ? -0.35 : 0.35;
          }
        }
      } else if (st.phase === "locked") {
        // Gentle damped micro-settle on the tama paint
        const kSpring = 85.0;
        const cDamp = 9.5;
        const acc = -kSpring * st.rockOffsetDeg - cDamp * st.rockVelDeg;
        st.rockVelDeg += acc * h;
        st.rockOffsetDeg += st.rockVelDeg * h;
        st.angleDeg = st.startAngleDeg + st.rockOffsetDeg;
        const evNow = evaluateLunarAtTilt(m, st.angleDeg);
        st.comWx = evNow.comWx;
        st.comWy = evNow.comWy;
      } else if (st.phase === "pivoting") {
        // True rigid-body rotation about the cup-rim pivot edge under gravity!
        const dTheta = ((st.angleDeg - st.startAngleDeg) * Math.PI) / 180;
        const c = Math.cos(dTheta);
        const sn = Math.sin(dTheta);
        // Clockwise rotation of vector (pivotRelX0, pivotRelY0)
        const rx = st.pivotRelX0 * c + st.pivotRelY0 * sn;
        const ry = -st.pivotRelX0 * sn + st.pivotRelY0 * c;
        st.comWx = st.pivotX + rx;
        st.comWy = st.pivotY + ry;

        const rPivotSq = rx * rx + ry * ry;
        const Ipivot = m.eff.Izz + m.eff.massG * rPivotSq;
        // Gravity torque about pivot (clockwise positive when rx > 0)
        const alphaRad = (m.eff.massG * GRAVITY_MM_S2 * rx) / Ipivot;
        st.omegaRad += alphaRad * h;
        st.angleDeg += ((st.omegaRad * 180) / Math.PI) * h;

        // Recompute CoM after step
        const dTheta2 = ((st.angleDeg - st.startAngleDeg) * Math.PI) / 180;
        const c2 = Math.cos(dTheta2);
        const sn2 = Math.sin(dTheta2);
        const rx2 = st.pivotRelX0 * c2 + st.pivotRelY0 * sn2;
        const ry2 = -st.pivotRelX0 * sn2 + st.pivotRelY0 * c2;
        st.comWx = st.pivotX + rx2;
        st.comWy = st.pivotY + ry2;

        // Once the cup lifts off past ~16 deg, static friction breaks & ken detaches into free fall!
        if (Math.abs(st.angleDeg - st.startAngleDeg) >= 16.0) {
          st.phase = "falling";
          // Exact tangential velocity of CoM at detach: v = omega x r (clockwise omega)
          st.vx = st.omegaRad * ry2 + (st.pivotSide === "base" ? -35 : 35);
          st.vy = -st.omegaRad * rx2;
        }
      } else if (st.phase === "falling") {
        // Free ballistic rigid-body fall under gravity — completely detached from tama!
        st.vy -= GRAVITY_MM_S2 * h;
        st.comWx += st.vx * h;
        st.comWy += st.vy * h;
        st.angleDeg += ((st.omegaRad * 180) / Math.PI) * h;

        if (st.comWy < -230) {
          st.phase = "fallen";
          st.vx = 0;
          st.vy = 0;
          st.omegaRad = 0;
        }
      }
    }

    // Record CoM fall trail during pivoting/falling
    if (st.phase === "pivoting" || st.phase === "falling") {
      const last = st.trail[st.trail.length - 1];
      if (!last || Math.hypot(st.comWx - last.x, st.comWy - last.y) > 2.5) {
        st.trail.push({ x: st.comWx, y: st.comWy });
        if (st.trail.length > 60) st.trail.shift();
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Lunar Balance Canvas 2D Renderer
// ---------------------------------------------------------------------------

function traceKenPath(ctx, kenOuter) {
  ctx.beginPath();
  ctx.moveTo(kenOuter[0][1], kenOuter[0][0]);
  for (let i = 1; i < kenOuter.length; i++) ctx.lineTo(kenOuter[i][1], kenOuter[i][0]);
  for (let i = kenOuter.length - 1; i >= 0; i--) ctx.lineTo(-kenOuter[i][1], kenOuter[i][0]);
  ctx.closePath();
}

function traceKenInner(ctx, kenInner) {
  if (!kenInner || kenInner.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(kenInner[0][1], kenInner[0][0]);
  for (let i = 1; i < kenInner.length; i++) ctx.lineTo(kenInner[i][1], kenInner[i][0]);
  for (let i = kenInner.length - 1; i >= 0; i--) ctx.lineTo(-kenInner[i][1], kenInner[i][0]);
  ctx.closePath();
}

function traceSaradoPath(ctx, sarOut, seatY) {
  ctx.beginPath();
  ctx.moveTo(sarOut[0][0], seatY + sarOut[0][1]);
  for (let i = 1; i < sarOut.length; i++) ctx.lineTo(sarOut[i][0], seatY + sarOut[i][1]);
  for (let i = sarOut.length - 1; i >= 0; i--) ctx.lineTo(sarOut[i][0], seatY - sarOut[i][1]);
  ctx.closePath();
}

function traceCupScoop(ctx, scoop, seatY) {
  if (!scoop || scoop.length < 2) return;
  ctx.beginPath();
  ctx.moveTo(scoop[0][0], seatY + scoop[0][1]);
  for (let i = 1; i < scoop.length; i++) ctx.lineTo(scoop[i][0], seatY + scoop[i][1]);
  for (let i = scoop.length - 1; i >= 0; i--) ctx.lineTo(scoop[i][0], seatY - scoop[i][1]);
  ctx.closePath();
}

function drawTama(ctx, R, pxScale) {
  const linePx = 1 / pxScale;
  ctx.save();
  const grad = ctx.createRadialGradient(-R * 0.3, R * 0.35, R * 0.1, 0, 0, R);
  grad.addColorStop(0.0, "#475569");
  grad.addColorStop(0.55, "#1e293b");
  grad.addColorStop(1.0, "#0f172a");
  ctx.beginPath();
  ctx.arc(0, 0, R, 0, Math.PI * 2);
  ctx.fillStyle = grad;
  ctx.fill();
  ctx.strokeStyle = "rgba(148, 163, 184, 0.45)";
  ctx.lineWidth = 1.4 * linePx;
  ctx.stroke();

  ctx.beginPath();
  ctx.moveTo(-R * 0.96, 0);
  ctx.lineTo(R * 0.96, 0);
  ctx.strokeStyle = "rgba(255, 255, 255, 0.12)";
  ctx.lineWidth = 2.2 * linePx;
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(0, 0, 2.5 * linePx, 0, Math.PI * 2);
  ctx.fillStyle = "rgba(148, 163, 184, 0.65)";
  ctx.fill();
  ctx.restore();
}

/**
 * Draw the kendama at an arbitrary 2D world pose (comWx, comWy, angleDeg).
 * Works seamlessly for seated, dropping, pivoting-off-rim, and free-falling states!
 */
function drawKenAtPose(ctx, shape, m, comWx, comWy, angleDeg, opts) {
  const { overlay = false, showXray = true, pxScale = 2.0, alpha = 1.0 } = opts;
  const linePx = 1 / pxScale;
  const rad = (angleDeg * Math.PI) / 180;
  const accent = shape.accentColor;
  const [cadComX, cadComY] = shape.physics.com;

  ctx.save();
  ctx.globalAlpha = alpha;
  ctx.translate(comWx, comWy);
  ctx.rotate(-rad);
  // Map local CAD (x_cad, y_cad) relative to (cadComX, cadComY) -> horizontal-sword frame:
  // x' = y_cad - cadComY, y' = sign * (cadComX - x_cad)
  ctx.transform(0, -m.sign, 1, 0, -cadComY, m.sign * cadComX);

  traceKenPath(ctx, shape.kenOuter);
  if (overlay) {
    ctx.fillStyle = hexToRgba(accent, 0.14);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.95);
    ctx.lineWidth = 1.8 * linePx;
    ctx.stroke();
  } else {
    const grad = ctx.createLinearGradient(-22, 0, 22, 0);
    grad.addColorStop(0.0, "#85623d");
    grad.addColorStop(0.3, "#d4ae7d");
    grad.addColorStop(0.55, "#f0d4a8");
    grad.addColorStop(1.0, "#6e4e2e");
    ctx.fillStyle = grad;
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.92);
    ctx.lineWidth = 1.5 * linePx;
    ctx.stroke();
  }

  traceSaradoPath(ctx, shape.saradoOuter, shape.saradoSeatY);
  if (overlay) {
    ctx.fillStyle = hexToRgba(accent, 0.16);
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.95);
    ctx.lineWidth = 1.8 * linePx;
    ctx.stroke();
  } else {
    const sGrad = ctx.createLinearGradient(0, shape.saradoSeatY - 26, 0, shape.saradoSeatY + 26);
    sGrad.addColorStop(0.0, "#755433");
    sGrad.addColorStop(0.3, "#c79e6c");
    sGrad.addColorStop(0.55, "#edd0a3");
    sGrad.addColorStop(1.0, "#644628");
    ctx.fillStyle = sGrad;
    ctx.fill();
    ctx.strokeStyle = hexToRgba(accent, 0.92);
    ctx.lineWidth = 1.5 * linePx;
    ctx.stroke();
  }

  if (showXray) {
    ctx.save();
    ctx.setLineDash([3.5 * linePx, 2.8 * linePx]);
    ctx.lineWidth = 1.1 * linePx;
    ctx.strokeStyle = overlay ? hexToRgba(accent, 0.5) : "rgba(15, 23, 42, 0.72)";
    ctx.fillStyle = overlay ? hexToRgba(accent, 0.08) : "rgba(15, 23, 42, 0.28)";
    traceKenInner(ctx, shape.kenInner);
    ctx.fill();
    ctx.stroke();
    traceCupScoop(ctx, shape.saradoInnerSmall, shape.saradoSeatY);
    ctx.fill();
    ctx.stroke();
    traceCupScoop(ctx, shape.saradoInnerBig, shape.saradoSeatY);
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  ctx.restore();
}

function drawLunarGuides(ctx, shape, m, ev, dynSt, pxScale, overlay) {
  const linePx = 1 / pxScale;
  const isDetached = dynSt && (dynSt.phase === "falling" || dynSt.phase === "fallen");
  const isBalanced = dynSt ? dynSt.phase === "locked" || (dynSt.phase === "drop" && ev.status === "balanced") : ev.status === "balanced";
  const statusColor = isBalanced ? "#34d399" : "#f87171";

  ctx.save();

  // Draw CoM fall trail if tipping/falling
  if (dynSt && dynSt.trail.length > 1) {
    for (let i = 1; i < dynSt.trail.length; i++) {
      const frac = i / (dynSt.trail.length - 1);
      ctx.beginPath();
      ctx.moveTo(dynSt.trail[i - 1].x, dynSt.trail[i - 1].y);
      ctx.lineTo(dynSt.trail[i].x, dynSt.trail[i].y);
      ctx.strokeStyle = hexToRgba("#f87171", 0.65 * frac);
      ctx.lineWidth = (0.8 + 1.8 * frac) * linePx;
      ctx.stroke();
    }
  }

  // Cup-rim contact span on tama (only when seated/pivoting)
  if (!isDetached) {
    ctx.beginPath();
    ctx.moveTo(ev.baseRimWx, ev.baseRimWy);
    ctx.lineTo(ev.spikeRimWx, ev.spikeRimWy);
    ctx.strokeStyle = hexToRgba(statusColor, overlay ? 0.55 : 0.85);
    ctx.lineWidth = 2.6 * linePx;
    ctx.stroke();

    for (const [rx, ry] of [
      [ev.baseRimWx, ev.baseRimWy],
      [ev.spikeRimWx, ev.spikeRimWy],
    ]) {
      ctx.beginPath();
      ctx.arc(rx, ry, 3.2 * linePx, 0, Math.PI * 2);
      ctx.fillStyle = statusColor;
      ctx.fill();
    }
  }

  const comX = dynSt ? dynSt.comWx : ev.comWx;
  const comY = dynSt ? dynSt.comWy : ev.comWy;

  // Vertical gravity plumb line from CoM (when not already fallen off screen)
  if (!dynSt || dynSt.phase !== "fallen") {
    const plumbEnd = Math.min(comY - 24, -m.tamaRadius - 12);
    ctx.beginPath();
    ctx.moveTo(comX, comY);
    ctx.lineTo(comX, plumbEnd);
    ctx.setLineDash([4 * linePx, 3.5 * linePx]);
    ctx.strokeStyle = hexToRgba(statusColor, overlay ? 0.65 : 0.9);
    ctx.lineWidth = 1.5 * linePx;
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.beginPath();
    ctx.moveTo(comX, plumbEnd - 5 * linePx);
    ctx.lineTo(comX - 3.5 * linePx, plumbEnd + 2 * linePx);
    ctx.lineTo(comX + 3.5 * linePx, plumbEnd + 2 * linePx);
    ctx.closePath();
    ctx.fillStyle = statusColor;
    ctx.fill();

    // CoM crosshair
    const r = 5 * linePx;
    ctx.beginPath();
    ctx.arc(comX, comY, r * 0.8, 0, Math.PI * 2);
    ctx.fillStyle = "#0b0e14";
    ctx.fill();
    ctx.strokeStyle = shape.accentColor;
    ctx.lineWidth = 1.6 * linePx;
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(comX - r * 1.6, comY);
    ctx.lineTo(comX + r * 1.6, comY);
    ctx.moveTo(comX, comY - r * 1.6);
    ctx.lineTo(comX, comY + r * 1.6);
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.1 * linePx;
    ctx.stroke();
  }

  ctx.restore();
}

function drawLunarLaneHeader(ctx, shape, m, ev, dynSt, box) {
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
    `Eq ${m.eqAngleDeg.toFixed(1)}° · Window ${m.minTiltDeg.toFixed(1)}°–${m.maxTiltDeg.toFixed(1)}°`,
    padX + 15,
    padY + 16
  );

  let isBal = ev.status === "balanced";
  let badgeText = isBal
    ? `BALANCED (${ev.tiltDeg.toFixed(1)}°)`
    : ev.status === "tip-base"
    ? `TIPS BASE (${ev.tiltDeg.toFixed(1)}°)`
    : `TIPS SPIKE (${ev.tiltDeg.toFixed(1)}°)`;
  let subText =
    ev.minMarginMm >= 0
      ? `+${ev.minMarginMm.toFixed(1)} mm inside rim`
      : `${ev.minMarginMm.toFixed(1)} mm past rim`;

  if (dynSt) {
    if (dynSt.phase === "locked") {
      isBal = true;
      badgeText = `LOCKED (${dynSt.angleDeg.toFixed(1)}°)`;
    } else if (dynSt.phase === "pivoting") {
      isBal = false;
      badgeText = dynSt.tipDirection === "base" ? "TIPPING BASE" : "TIPPING SPIKE";
      subText = "pivoting off cup rim";
    } else if (dynSt.phase === "falling" || dynSt.phase === "fallen") {
      isBal = false;
      badgeText = dynSt.tipDirection === "base" ? "FELL OFF (BASE)" : "FELL OFF (SPIKE)";
      subText = "detached from tama";
    }
  }

  ctx.textAlign = "right";
  ctx.font = '700 11.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = isBal ? "#34d399" : "#f87171";
  ctx.fillText(badgeText, box.x + box.w - 14, padY);

  ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
  ctx.fillStyle = "#8b98ae";
  ctx.fillText(subText, box.x + box.w - 14, padY + 16);

  ctx.restore();
}

export function renderLunarScene(canvas, state) {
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
    lunarMetrics,
    lunarMode,
    lunarTiltDeg,
    lunarDynamic,
    viewMode,
    showXray,
    showGuides,
  } = state;

  const activeShapes = shapes.filter((s) => enabledIds.has(s.id));
  if (!activeShapes.length || !lunarMetrics) return;

  const isDynamic = lunarMode === "dynamic" && lunarDynamic;
  const isOverlay = viewMode === "overlay";

  const getPose = (sh) => {
    const m = lunarMetrics[sh.id];
    if (isDynamic && lunarDynamic[sh.id]) {
      const st = lunarDynamic[sh.id];
      const ev = evaluateLunarAtTilt(m, st.startAngleDeg);
      return { m, ev, dynSt: st, comWx: st.comWx, comWy: st.comWy, angleDeg: st.angleDeg };
    }
    const tilt = lunarMode === "equilibrium" ? m.eqAngleDeg : lunarTiltDeg;
    const ev = evaluateLunarAtTilt(m, tilt);
    return { m, ev, dynSt: null, comWx: ev.comWx, comWy: ev.comWy, angleDeg: tilt };
  };

  if (isOverlay) {
    const pxScale = Math.min((W - 60) / 250, (H - 80) / 230);
    const originX = W * 0.5;
    const originY = H * 0.62;

    ctx.strokeStyle = "rgba(255,255,255,0.07)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(20, originY);
    ctx.lineTo(W - 20, originY);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.save();
    ctx.translate(originX, originY);
    ctx.scale(pxScale, -pxScale);

    drawTama(ctx, lunarMetrics[activeShapes[0].id].tamaRadius, pxScale);

    for (const sh of activeShapes) {
      const p = getPose(sh);
      const alpha = p.dynSt && p.dynSt.phase === "fallen" ? 0.0 : 1.0;
      if (alpha > 0) {
        drawKenAtPose(ctx, sh, p.m, p.comWx, p.comWy, p.angleDeg, { overlay: true, showXray, pxScale, alpha });
      }
      if (showGuides) drawLunarGuides(ctx, sh, p.m, p.ev, p.dynSt, pxScale, true);
    }

    ctx.restore();
  } else {
    const n = activeShapes.length;
    const laneW = W / n;
    const pxScale = Math.min((laneW - 24) / 225, (H - 96) / 225);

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

      const originX = box.x + box.w * 0.5;
      const originY = H * 0.63;
      const p = getPose(sh);

      ctx.save();
      ctx.beginPath();
      ctx.rect(box.x, box.y, box.w, box.h);
      ctx.clip();

      ctx.strokeStyle = "rgba(255,255,255,0.06)";
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(box.x + 12, originY);
      ctx.lineTo(box.x + box.w - 12, originY);
      ctx.moveTo(originX, box.y + 48);
      ctx.lineTo(originX, H - 16);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.translate(originX, originY);
      ctx.scale(pxScale, -pxScale);

      drawTama(ctx, p.m.tamaRadius, pxScale);
      if (!p.dynSt || p.dynSt.phase !== "fallen") {
        drawKenAtPose(ctx, sh, p.m, p.comWx, p.comWy, p.angleDeg, { overlay: false, showXray, pxScale });
      }
      if (showGuides) drawLunarGuides(ctx, sh, p.m, p.ev, p.dynSt, pxScale, false);

      ctx.restore();

      drawLunarLaneHeader(ctx, sh, p.m, p.ev, p.dynSt, box);
    });
  }
}
