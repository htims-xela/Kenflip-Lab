/**
 * True 3D rigid-body Euler rotation engine for Multi-Axis Kendama Flips.
 * Supports 4 physical starting positions:
 *   - ken_grip   : Held in hand (full 3-axis torque authority)
 *   - lunar      : Resting on Big Cup on 62mm tama (tama contact; friction-limited Y barrel roll)
 *   - lighthouse : Standing upright on Base Cup on 62mm tama (tama contact; friction-limited Y spin)
 *   - tap        : User-orientable start pose + selectable contact point & 3D tap impulse vector (L = r x J)
 *
 * Integrates body-frame Euler equations: I * dw/dt + w x (I * w) = 0
 * coupled with unit quaternion kinematics: dq/dt = 0.5 * q * (0, w) using RK4.
 */

import { GRAVITY_MM_S2, getEffectiveInertia } from "./physics.js";
import { computeLunarMetrics } from "./lunar.js";

export const START_POSITIONS = {
  ken_grip: {
    id: "ken_grip",
    name: "Ken Grip",
    hint: "Hand grips sword — full 3-axis KenFlip, Kenflop & high-speed Barrel Roll authority",
    maxLx: 500,
    maxLy: 1200,
    maxLz: 500,
  },
  lunar: {
    id: "lunar",
    name: "Lunar Lander",
    hint: "Resting on tama (no hand grip) — Barrel Roll driven by tama contact friction (±250%)",
    maxLx: 450,
    maxLy: 250,
    maxLz: 450,
  },
  lighthouse: {
    id: "lighthouse",
    name: "Lighthouse",
    hint: "Balanced on base cup on tama (no hand grip) — Barrel Roll driven by base-rim friction (±300%)",
    maxLx: 450,
    maxLy: 300,
    maxLz: 450,
  },
  tap: {
    id: "tap",
    name: "Tap",
    hint: "Direct impact impulse J at chosen point r on ken — torque computed from L = r × J",
    maxLx: 500,
    maxLy: 1200,
    maxLz: 500,
  },
};

export const TAP_ZONES = {
  base:   { name: "Base Cup",   swordPct: 3,   saradoPct: 0 },
  slip:   { name: "Slip Stop",  swordPct: 24,  saradoPct: 0 },
  com:    { name: "Handle/CoM", swordPct: 48,  saradoPct: 0 },
  big:    { name: "Big Cup",    swordPct: 68,  saradoPct: 100 },
  small:  { name: "Small Cup",  swordPct: 68,  saradoPct: -100 },
  spike:  { name: "Spike Tip",  swordPct: 98,  saradoPct: 0 },
};

export const MULTI_AXIS_PRESETS = {
  twister: {
    name: "KenFlip + Barrel",
    desc: "End-over-end KenFlip with a Barrel Roll spin",
    lxPct: 0,
    lyPct: 35,
    lzPct: 100,
    tossHeightCm: 36,
  },
  barrel: {
    name: "Kenflop",
    desc: "Sideways Kenflop around the sarado axis",
    lxPct: 110,
    lyPct: 15,
    lzPct: 20,
    tossHeightCm: 36,
  },
  diagonal: {
    name: "Diagonal 3-Axis",
    desc: "Coupled 3-axis tumble showing Euler precession",
    lxPct: 90,
    lyPct: 60,
    lzPct: 110,
    tossHeightCm: 42,
  },
  dzhanibekov: {
    name: "Axis Instability",
    desc: "High-speed Kenflop near intermediate axis (Ixx) — watch Euler wobble!",
    lxPct: 180,
    lyPct: 12,
    lzPct: 10,
    tossHeightCm: 48,
  },
};

// ---------------- Quaternion Helpers [w, x, y, z] ----------------

export function quatNormalize(q) {
  const len = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / len, q[1] / len, q[2] / len, q[3] / len];
}

export function quatConjugate(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

export function quatFromAxisAngle(ax, ay, az, rad) {
  const len = Math.hypot(ax, ay, az) || 1;
  const half = rad * 0.5;
  const s = Math.sin(half) / len;
  return [Math.cos(half), ax * s, ay * s, az * s];
}

/**
 * Build quaternion from intrinsic/extrinsic Euler angles in degrees:
 *   pitchZDeg: KenFlip pitch (clockwise around +Z when viewed from +Z -> negative math Z angle)
 *   rollXDeg : Kenflop roll around +X
 *   yawYDeg  : Barrel Roll spin around +Y
 */
export function quatFromEulerDeg(pitchZDeg, rollXDeg, yawYDeg) {
  const qz = quatFromAxisAngle(0, 0, 1, (-pitchZDeg * Math.PI) / 180);
  const qx = quatFromAxisAngle(1, 0, 0, (rollXDeg * Math.PI) / 180);
  const qy = quatFromAxisAngle(0, 1, 0, (yawYDeg * Math.PI) / 180);
  return quatNormalize(quatMul(quatMul(qz, qx), qy));
}

/** Rotate 3D vector v = [x, y, z] by unit quaternion q = [w, x, y, z]. */
export function quatRotateVec(q, v) {
  const [qw, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

/** Compute local CoM-relative 3D point [x, y, z] on the ken for Tap mode. */
export function getTapPointBody(shape, swordPct, saradoPct) {
  const [comX, comY] = shape.physics.com;
  const kenH = shape.physics.dimensions.kenHeight;
  const sarY = shape.saradoSeatY;
  const sarOut = shape.saradoOuter;
  const minX = sarOut[0][0];
  const maxX = sarOut[sarOut.length - 1][0];

  let localX = 0;
  let localY = (swordPct / 100.0) * kenH;

  // If user moves sarado slider away from 0, place point along the sarado arm!
  if (Math.abs(saradoPct) > 2) {
    localX = saradoPct > 0 ? (saradoPct / 100.0) * maxX : (-saradoPct / 100.0) * minX;
    // Blend Y toward saradoSeatY as |saradoPct| increases
    const blend = Math.min(1, Math.abs(saradoPct) / 30);
    localY = localY * (1 - blend) + sarY * blend;
  }

  return [localX - comX, localY - comY, 0];
}

/** Body-frame angular acceleration from Euler's equations (principal axes Ixx, Iyy, Izz). */
function eulerDw(w, Ixx, Iyy, Izz) {
  const [wx, wy, wz] = w;
  return [
    ((Iyy - Izz) * wy * wz) / Ixx,
    ((Izz - Ixx) * wz * wx) / Iyy,
    ((Ixx - Iyy) * wx * wy) / Izz,
  ];
}

function quatDeriv(q, w) {
  const [qw, qx, qy, qz] = q;
  const [wx, wy, wz] = w;
  return [
    0.5 * (-qx * wx - qy * wy - qz * wz),
    0.5 * (qw * wx + qy * wz - qz * wy),
    0.5 * (qw * wy - qx * wz + qz * wx),
    0.5 * (qw * wz + qx * wy - qy * wx),
  ];
}

function rk4Step(q, w, dt, Ixx, Iyy, Izz) {
  const add4 = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s, a[3] + b[3] * s];
  const add3 = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];

  const k1q = quatDeriv(q, w);
  const k1w = eulerDw(w, Ixx, Iyy, Izz);

  const q2 = add4(q, k1q, dt * 0.5);
  const w2 = add3(w, k1w, dt * 0.5);
  const k2q = quatDeriv(q2, w2);
  const k2w = eulerDw(w2, Ixx, Iyy, Izz);

  const q3 = add4(q, k2q, dt * 0.5);
  const w3 = add3(w, k2w, dt * 0.5);
  const k3q = quatDeriv(q3, w3);
  const k3w = eulerDw(w3, Ixx, Iyy, Izz);

  const q4 = add4(q, k3q, dt);
  const w4 = add3(w, k3w, dt);
  const k4q = quatDeriv(q4, w4);
  const k4w = eulerDw(w4, Ixx, Iyy, Izz);

  const qNext = quatNormalize([
    q[0] + (dt / 6) * (k1q[0] + 2 * k2q[0] + 2 * k3q[0] + k4q[0]),
    q[1] + (dt / 6) * (k1q[1] + 2 * k2q[1] + 2 * k3q[1] + k4q[1]),
    q[2] + (dt / 6) * (k1q[2] + 2 * k2q[2] + 2 * k3q[2] + k4q[2]),
    q[3] + (dt / 6) * (k1q[3] + 2 * k2q[3] + 2 * k3q[3] + k4q[3]),
  ]);

  const wNext = [
    w[0] + (dt / 6) * (k1w[0] + 2 * k2w[0] + 2 * k3w[0] + k4w[0]),
    w[1] + (dt / 6) * (k1w[1] + 2 * k2w[1] + 2 * k3w[1] + k4w[1]),
    w[2] + (dt / 6) * (k1w[2] + 2 * k2w[2] + 2 * k3w[2] + k4w[2]),
  ];

  return { q: qNext, w: wNext };
}

/**
 * Pre-integrate the full 3D flight trajectory for every shape.
 */
export function computeMultiAxisSim(shapes, params) {
  const {
    startPos = "ken_grip",
    tossHeightCm = 36,
    lxPct = 0,
    lyPct = 35,
    lzPct = 100,
    // Tap mode parameters
    tapPitchDeg = 35,
    tapRollDeg = 0,
    tapYawDeg = 0,
    tapSwordPct = 5,
    tapSaradoPct = 0,
    tapFxPct = 0,
    tapFyPct = 140,
    tapFzPct = 0,
    compareBasis = "same-impulse",
    massMode = "same-density",
  } = params;

  const posSpec = START_POSITIONS[startPos] || START_POSITIONS.ken_grip;
  const effList = shapes.map((s) => getEffectiveInertia(s, massMode));
  const meanMass = effList.reduce((a, e) => a + e.massG, 0) / effList.length;
  const meanIxx = effList.reduce((a, e) => a + e.Ixx, 0) / effList.length;
  const meanIyy = effList.reduce((a, e) => a + e.Iyy, 0) / effList.length;
  const meanIzz = effList.reduce((a, e) => a + e.Izz, 0) / effList.length;

  const refAirTime = (2.0 * Math.sqrt(2.0 * GRAVITY_MM_S2 * 320.0)) / GRAVITY_MM_S2;
  const refOmega = (2.0 * Math.PI) / refAirTime;

  // Clamp inputs to physically realistic limits for the chosen start position
  const effLxPct = Math.max(-posSpec.maxLx, Math.min(posSpec.maxLx, lxPct));
  const effLyPct = Math.max(-posSpec.maxLy, Math.min(posSpec.maxLy, lyPct));
  const effLzPct = Math.max(-posSpec.maxLz, Math.min(posSpec.maxLz, lzPct));

  // Base vertical toss height
  let baseTossMm = tossHeightCm * 10.0;
  if (startPos === "tap") {
    // Scale airtime from upward tap impulse (with a sensible floor so downward/side taps still animate cleanly)
    const upScale = Math.max(0.45, Math.abs(tapFyPct) / 100.0);
    baseTossMm = Math.max(160, Math.min(620, 260 * upScale));
  }
  const baseVy0 = Math.sqrt(2.0 * GRAVITY_MM_S2 * baseTossMm);
  const airTime = (2.0 * baseVy0) / GRAVITY_MM_S2;

  const steps = 560;
  const dt = airTime / steps;

  // Reference tap linear impulse scale: 100% tap at r=60mm -> ~1 full kenflip on mean shape
  const refTapImpulse = (meanIzz * refOmega) / 60.0; // g * mm / s

  const perShape = {};
  shapes.forEach((shape, idx) => {
    const eff = effList[idx];

    // 1. Compute starting orientation q0 & optional Tama center offset (in world coords relative to CoM=0)
    let q0 = [1, 0, 0, 0];
    let tamaOffsetWorld = null;
    let tamaRadius = 31.0;

    if (startPos === "lunar") {
      // Big Cup down on tama: rotate +90° clockwise around Z so Big Cup (+X) points down (-Y)
      // and spike (+Y) points right (+X), then pitch spike down by natural equilibrium lunar angle!
      const lm = computeLunarMetrics(shape, { cup: "big", tamaDiaMm: 62.0, massMode });
      const totalPitchDeg = 90.0 + lm.eqAngleDeg;
      q0 = quatFromEulerDeg(totalPitchDeg, 0, 0);
      // In local body coords relative to CoM, Tama center is at (xTama - comX, sarY - comY, 0)
      const [comX, comY] = shape.physics.com;
      tamaOffsetWorld = quatRotateVec(q0, [lm.xTama - comX, lm.sarY - comY, 0]);
      tamaRadius = lm.tamaRadius;
    } else if (startPos === "lighthouse") {
      // Upright on base cup on tama
      q0 = [1, 0, 0, 0];
      const baseR = (shape.physics.dimensions.baseCupDia * 0.5) - 1.5;
      const dSeat = Math.sqrt(Math.max(0, 31.0 * 31.0 - baseR * baseR));
      const [comX, comY] = shape.physics.com;
      // Tama center sits dSeat below y=0 (base rim) -> relative to CoM: (-comX, -comY - dSeat, 0)
      tamaOffsetWorld = [-comX, -(comY + dSeat), 0];
      tamaRadius = 31.0;
    } else if (startPos === "tap") {
      q0 = quatFromEulerDeg(tapPitchDeg, tapRollDeg, tapYawDeg);
    }

    // 2. Compute initial angular velocity w0 (body frame) & force vector descriptors
    let w0 = [0, 0, 0];
    let L_body = [0, 0, 0];
    let L_world = [0, 0, 0];
    let tapPointBody = null;
    let tapPointWorld = null;
    let tapImpulseWorld = null;
    let vy0 = baseVy0;
    let vx0 = 0;
    let vz0 = 0;

    if (startPos === "tap") {
      tapPointBody = getTapPointBody(shape, tapSwordPct, tapSaradoPct);
      tapPointWorld = quatRotateVec(q0, tapPointBody);
      // User tap impulse J in world coordinates [Jx, Jy, Jz]
      tapImpulseWorld = [
        (tapFxPct / 100.0) * refTapImpulse,
        (tapFyPct / 100.0) * refTapImpulse,
        (tapFzPct / 100.0) * refTapImpulse,
      ];
      // Exact rigid-body angular impulse L = r x J (world frame)
      L_world = cross3(tapPointWorld, tapImpulseWorld);
      L_body = quatRotateVec(quatConjugate(q0), L_world);

      if (compareBasis === "same-impulse") {
        w0 = [L_body[0] / eff.Ixx, L_body[1] / eff.Iyy, L_body[2] / eff.Izz];
      } else {
        w0 = [L_body[0] / meanIxx, L_body[1] / meanIyy, L_body[2] / meanIzz];
      }

      // Slight horizontal drift from off-vertical tap (scaled subtly so ken stays nicely framed)
      const invM = compareBasis === "same-impulse" ? 1.0 / eff.massG : 1.0 / meanMass;
      vx0 = tapImpulseWorld[0] * invM * 0.08;
      vz0 = tapImpulseWorld[2] * invM * 0.08;
    } else {
      // Ken Grip, Lunar, Lighthouse: angular impulse components in body frame
      const Lx = (effLxPct / 100.0) * meanIxx * refOmega;
      const Ly = (effLyPct / 100.0) * meanIyy * refOmega;
      const Lz = -(effLzPct / 100.0) * meanIzz * refOmega;
      L_body = [Lx, Ly, Lz];
      L_world = quatRotateVec(q0, L_body);

      if (compareBasis === "same-impulse") {
        w0 = [Lx / eff.Ixx, Ly / eff.Iyy, Lz / eff.Izz];
      } else {
        w0 = [Lx / meanIxx, Ly / meanIyy, Lz / meanIzz];
      }
    }

    // 3. Integrate RK4 trajectory
    const frames = [];
    let q = [...q0];
    let w = [...w0];
    let cumAngle = 0;

    for (let i = 0; i <= steps; i++) {
      const t = i * dt;
      const comWorldX = vx0 * t;
      const comWorldY = vy0 * t - 0.5 * GRAVITY_MM_S2 * t * t;
      const comWorldZ = vz0 * t;
      const wMag = Math.hypot(w[0], w[1], w[2]);
      frames.push({
        t,
        q,
        w,
        wMag,
        comWorldX,
        comWorldY,
        comWorldZ,
        cumRotations: cumAngle / (2 * Math.PI),
      });
      if (i < steps) {
        const next = rk4Step(q, w, dt, eff.Ixx, eff.Iyy, eff.Izz);
        cumAngle += 0.5 * (wMag + Math.hypot(next.w[0], next.w[1], next.w[2])) * dt;
        q = next.q;
        w = next.w;
      }
    }

    const rotEnergyMJ =
      0.5 * (eff.Ixx * w0[0] ** 2 + eff.Iyy * w0[1] ** 2 + eff.Izz * w0[2] ** 2) * 1e-6;
    const totalRotations = frames[frames.length - 1].cumRotations;
    const omega0Mag = Math.hypot(w0[0], w0[1], w0[2]);

    let maxWobbleDeg = 0;
    if (omega0Mag > 1e-4) {
      const u0 = [w0[0] / omega0Mag, w0[1] / omega0Mag, w0[2] / omega0Mag];
      for (const f of frames) {
        const wm = f.wMag || 1;
        const dot = Math.max(-1, Math.min(1, (f.w[0] * u0[0] + f.w[1] * u0[1] + f.w[2] * u0[2]) / wm));
        const deg = (Math.acos(dot) * 180) / Math.PI;
        if (deg > maxWobbleDeg) maxWobbleDeg = deg;
      }
    }

    perShape[shape.id] = {
      eff,
      startPos,
      q0,
      w0,
      L_body,
      L_world,
      tapPointBody,
      tapPointWorld,
      tapImpulseWorld,
      tamaOffsetWorld,
      tamaRadius,
      omega0Mag,
      rpm: (omega0Mag * 60) / (2 * Math.PI),
      rotEnergyMJ,
      totalRotations,
      maxWobbleDeg,
      frames,
      // Normalized vector magnitudes for clean visual rendering
      vecScaleRef: {
        refLx: meanIxx * refOmega,
        refLy: meanIyy * refOmega,
        refLz: meanIzz * refOmega,
        refTapJ: refTapImpulse,
      },
    };
  });

  return {
    startPos,
    tossHeightMm: baseTossMm,
    vy0: baseVy0,
    airTime,
    steps,
    perShape,
  };
}

/** Sample interpolated 3D frame at arbitrary time t in [0, airTime]. */
export function sampleMultiAxisFrame(shapeDyn, t, motionMode) {
  const frames = shapeDyn.frames;
  if (frames.length === 0) return null;
  const airTime = frames[frames.length - 1].t || 1;
  const u = Math.max(0, Math.min(1, t / airTime)) * (frames.length - 1);
  const i0 = Math.floor(u);
  const i1 = Math.min(frames.length - 1, i0 + 1);
  const frac = u - i0;
  const f0 = frames[i0];
  const f1 = frames[i1];

  const dot = f0.q[0] * f1.q[0] + f0.q[1] * f1.q[1] + f0.q[2] * f1.q[2] + f0.q[3] * f1.q[3];
  const s = dot < 0 ? -1 : 1;
  const q = quatNormalize([
    f0.q[0] + (s * f1.q[0] - f0.q[0]) * frac,
    f0.q[1] + (s * f1.q[1] - f0.q[1]) * frac,
    f0.q[2] + (s * f1.q[2] - f0.q[2]) * frac,
    f0.q[3] + (s * f1.q[3] - f0.q[3]) * frac,
  ]);

  const isToss = motionMode === "toss";
  return {
    t,
    q,
    w: [
      f0.w[0] + (f1.w[0] - f0.w[0]) * frac,
      f0.w[1] + (f1.w[1] - f0.w[1]) * frac,
      f0.w[2] + (f1.w[2] - f0.w[2]) * frac,
    ],
    comWorldX: isToss ? f0.comWorldX + (f1.comWorldX - f0.comWorldX) * frac : 0,
    comWorldY: isToss ? f0.comWorldY + (f1.comWorldY - f0.comWorldY) * frac : 0,
    comWorldZ: isToss ? f0.comWorldZ + (f1.comWorldZ - f0.comWorldZ) * frac : 0,
    cumRotations: f0.cumRotations + (f1.cumRotations - f0.cumRotations) * frac,
  };
}
