/**
 * Rigid-body end-over-end kenflip physics engine.
 * All length units in millimeters (mm), time in seconds (s), mass in grams (g).
 */

export const GRAVITY_MM_S2 = 9810.0; // 9.81 m/s^2 in mm/s^2
export const TARGET_EQUAL_MASS_G = 75.0;

export const PRESETS = {
  single: {
    name: "Single Flip",
    impulsePct: 100,
    tossHeightCm: 32,
  },
  double: {
    name: "Double Flip",
    impulsePct: 196,
    tossHeightCm: 38,
  },
  float: {
    name: "High Float",
    impulsePct: 78,
    tossHeightCm: 54,
  },
  whip: {
    name: "Fast Low Whip",
    impulsePct: 138,
    tossHeightCm: 19,
  },
};

/**
 * Compute effective mass and inertia for a shape under the chosen weighting mode.
 * @param {object} shape - Shape object from data/shapes.json
 * @param {'same-density'|'equal-mass'} massMode
 */
export function getEffectiveInertia(shape, massMode) {
  const p = shape.physics;
  const scale = massMode === "equal-mass" ? TARGET_EQUAL_MASS_G / p.totalMassG : 1.0;
  return {
    massG: p.totalMassG * scale,
    kenMassG: p.kenMassG * scale,
    saradoMassG: p.saradoMassG * scale,
    Izz: p.inertia.Izz * scale, // g * mm^2
    Ixx: p.inertia.Ixx * scale,
    Iyy: p.inertia.Iyy * scale,
    radiusOfGyrationZ: p.inertia.radiusOfGyrationZ, // invariant under uniform mass scaling!
  };
}

/**
 * Compute flight & angular dynamics for all shapes given current sim parameters.
 */
export function computeSimState(shapes, params) {
  const { tossHeightCm, impulsePct, compareBasis, massMode } = params;
  const tossHeightMm = tossHeightCm * 10.0;

  // Vertical projectile kinematics
  const vy0 = Math.sqrt(2.0 * GRAVITY_MM_S2 * tossHeightMm); // mm/s
  const airTime = (2.0 * vy0) / GRAVITY_MM_S2; // s

  // Reference inertia = mean Izz of all shapes in the current massMode
  const effList = shapes.map((s) => getEffectiveInertia(s, massMode));
  const meanIzz = effList.reduce((acc, e) => acc + e.Izz, 0) / effList.length;

  // Calibrate 100% impulse so the mean shape completes 1.00 full flip over a 32 cm toss
  const refAirTime = (2.0 * Math.sqrt(2.0 * GRAVITY_MM_S2 * 320.0)) / GRAVITY_MM_S2;
  const refOmega = (2.0 * Math.PI) / refAirTime; // rad/s (~12.3 rad/s)
  const appliedImpulse = (impulsePct / 100.0) * meanIzz * refOmega; // g * mm^2 * rad/s

  const perShape = {};
  shapes.forEach((shape, idx) => {
    const eff = effList[idx];
    let omega; // rad/s (positive = standard forward kenflip, clockwise on screen)
    let impulse;

    if (compareBasis === "same-impulse") {
      impulse = appliedImpulse;
      omega = impulse / eff.Izz;
    } else {
      // Same angular velocity across all shapes (calibrated to mean shape)
      omega = appliedImpulse / meanIzz;
      impulse = eff.Izz * omega;
    }

    // Rotational kinetic energy in milliJoules (mJ):
    // 1 g * mm^2 * (rad/s)^2 = 1e-9 J = 1e-6 mJ
    const rotEnergyMJ = 0.5 * eff.Izz * omega * omega * 1e-6;
    const totalRotations = (omega * airTime) / (2.0 * Math.PI);

    // Linear tip speed due to rotation (m/s)
    const spikeReachMm = shape.physics.dimensions.spikeReachFromCom;
    const spikeTipSpeedMs = (omega * spikeReachMm) / 1000.0;

    perShape[shape.id] = {
      eff,
      omega,
      rpm: (omega * 60.0) / (2.0 * Math.PI),
      impulse,
      impulseRatioPct: (impulse / appliedImpulse) * 100.0,
      rotEnergyMJ,
      totalRotations,
      spikeTipSpeedMs,
    };
  });

  return {
    tossHeightMm,
    vy0,
    airTime,
    meanIzz,
    appliedImpulse,
    perShape,
  };
}

/**
 * Evaluate the pose of a shape at time t (seconds).
 * Returns world CoM offset (mm) and rotation angle theta (radians).
 * Positive theta = forward end-over-end kenflip (spike pitches toward Big Cup / clockwise).
 */
export function evaluatePose(shape, shapeDyn, sim, t, motionMode) {
  const theta = shapeDyn.omega * t;
  let comWorldY = 0;
  if (motionMode === "toss") {
    comWorldY = sim.vy0 * t - 0.5 * GRAVITY_MM_S2 * t * t;
  }
  return {
    comWorldX: 0,
    comWorldY,
    theta,
    rotations: theta / (2.0 * Math.PI),
  };
}

/**
 * Transform a local CAD point (x_mm, y_mm) on a shape into world coordinates (mm)
 * relative to the release CoM origin, given pose { comWorldX, comWorldY, theta }.
 * Note: +Y is UP in world space; positive theta rotates clockwise (spike -> +X -> -Y).
 */
export function localToWorld(shape, localX, localY, pose) {
  const [cx, cy] = shape.physics.com;
  const dx = localX - cx;
  const dy = localY - cy;
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  // Clockwise rotation in math (X right, Y up):
  // x' =  dx * cos(t) + dy * sin(t)
  // y' = -dx * sin(t) + dy * cos(t)
  return {
    x: pose.comWorldX + dx * c + dy * s,
    y: pose.comWorldY - dx * s + dy * c,
  };
}

/**
 * Key landmark points in local CAD coordinates (mm) for trails & envelopes.
 */
export function getLandmarks(shape) {
  const kenH = shape.physics.dimensions.kenHeight;
  const sarY = shape.saradoSeatY;
  const sarOut = shape.saradoOuter;
  const smallCupX = sarOut[0][0];
  const bigCupX = sarOut[sarOut.length - 1][0];
  return {
    spikeTip: { x: 0, y: kenH },
    baseCenter: { x: 0, y: 0 },
    bigCupRim: { x: bigCupX, y: sarY },
    smallCupRim: { x: smallCupX, y: sarY },
  };
}
