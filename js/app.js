import { PRESETS, computeSimState, evaluatePose } from "./physics.js";
import { renderScene } from "./renderer.js";
import {
  START_POSITIONS,
  TAP_ZONES,
  MULTI_AXIS_PRESETS,
  computeMultiAxisSim,
  sampleMultiAxisFrame,
} from "./physics3d.js";
import { renderMultiAxisScene } from "./renderer3d.js";
import {
  computeLunarMetrics,
  evaluateLunarAtTilt,
  createLunarDynamicState,
  stepLunarDynamic,
  renderLunarScene,
} from "./lunar.js";

const state = {
  shapes: [],
  enabledIds: new Set(),
  labMode: "kenflip",       // 'kenflip' | 'multiaxis' | 'lunar'
  viewMode: "side-by-side", // 'side-by-side' | 'overlay' | 'strobe'
  motionMode: "toss",       // 'toss' | 'inplace'
  compareBasis: "same-impulse",
  massMode: "same-density",

  // Kenflip params
  impulsePct: PRESETS.single.impulsePct,
  tossHeightCm: PRESETS.single.tossHeightCm,
  strobeCount: 9,

  // Multi-Axis 3D params
  startPos: "ken_grip", // 'ken_grip' | 'lunar' | 'lighthouse' | 'tap'
  lxPct: MULTI_AXIS_PRESETS.twister.lxPct,
  lyPct: MULTI_AXIS_PRESETS.twister.lyPct,
  lzPct: MULTI_AXIS_PRESETS.twister.lzPct,
  tossHeight3dCm: MULTI_AXIS_PRESETS.twister.tossHeightCm,
  // Tap mode params
  tapPitchDeg: 35,
  tapRollDeg: 0,
  tapYawDeg: 0,
  tapSwordPct: 3,
  tapSaradoPct: 0,
  tapFxPct: 0,
  tapFyPct: 140,
  tapFzPct: 0,
  camYaw: 0.42,
  camPitch: 0.24,

  // Lunar Balance params
  lunarCup: "big",
  lunarMode: "equilibrium", // 'equilibrium' | 'manual' | 'dynamic'
  lunarTiltDeg: 26.0,
  tamaDiaMm: 62.0,
  lunarMetrics: null,
  lunarDynamic: null,

  // Visual toggles
  showXray: true,
  showTrails: true,
  showVectors: true,
  showGuides: true,

  // Playback
  playing: true,
  repeat: false, // Default OFF: stops at last frame unless Repeat is enabled
  speed: 0.25,
  tNow: 0,
  holdTimer: 0,
  sim: null,
  sim3d: null,
};

const els = {
  canvas: document.getElementById("simCanvas"),
  canvasHud: document.getElementById("canvasHud"),
  shapePills: document.getElementById("shapePills"),
  telemetryCards: document.getElementById("telemetryCards"),
  telemetryHeading: document.getElementById("telemetryHeading"),
  metricsHeading: document.getElementById("metricsHeading"),
  metricBars: document.getElementById("metricBars"),

  labModeGroup: document.getElementById("labModeGroup"),
  viewModeGroup: document.getElementById("viewModeGroup"),
  btnStrobe: document.getElementById("btnStrobe"),
  motionModeGroup: document.getElementById("motionModeGroup"),
  playbackBar: document.getElementById("playbackBar"),

  panelKenflip: document.getElementById("panelKenflip"),
  panelMultiAxis: document.getElementById("panelMultiAxis"),
  panelLunar: document.getElementById("panelLunar"),

  // Kenflip controls
  presetGrid: document.getElementById("presetGrid"),
  compareBasis: document.getElementById("compareBasis"),
  massMode: document.getElementById("massMode"),
  impulseSlider: document.getElementById("impulseSlider"),
  impulseVal: document.getElementById("impulseVal"),
  tossHeightSlider: document.getElementById("tossHeightSlider"),
  tossHeightVal: document.getElementById("tossHeightVal"),
  strobeCountRow: document.getElementById("strobeCountRow"),
  strobeCountSlider: document.getElementById("strobeCountSlider"),
  strobeCountVal: document.getElementById("strobeCountVal"),

  // Multi-Axis 3D controls
  startPosGrid: document.getElementById("startPosGrid"),
  startPosHint: document.getElementById("startPosHint"),
  multiGripControls: document.getElementById("multiGripControls"),
  multiTapControls: document.getElementById("multiTapControls"),
  multiPresetGrid: document.getElementById("multiPresetGrid"),
  lzSlider: document.getElementById("lzSlider"),
  lzVal: document.getElementById("lzVal"),
  lxSlider: document.getElementById("lxSlider"),
  lxVal: document.getElementById("lxVal"),
  lyLabel: document.getElementById("lyLabel"),
  lySlider: document.getElementById("lySlider"),
  lyVal: document.getElementById("lyVal"),
  tossHeight3dSlider: document.getElementById("tossHeight3dSlider"),
  tossHeight3dVal: document.getElementById("tossHeight3dVal"),
  compareBasis3d: document.getElementById("compareBasis3d"),
  btnResetCam: document.getElementById("btnResetCam"),

  // Tap controls
  tapPitchSlider: document.getElementById("tapPitchSlider"),
  tapPitchVal: document.getElementById("tapPitchVal"),
  tapRollSlider: document.getElementById("tapRollSlider"),
  tapRollVal: document.getElementById("tapRollVal"),
  tapYawSlider: document.getElementById("tapYawSlider"),
  tapYawVal: document.getElementById("tapYawVal"),
  tapZoneGrid: document.getElementById("tapZoneGrid"),
  tapSwordSlider: document.getElementById("tapSwordSlider"),
  tapSwordVal: document.getElementById("tapSwordVal"),
  tapSaradoSlider: document.getElementById("tapSaradoSlider"),
  tapSaradoVal: document.getElementById("tapSaradoVal"),
  tapFxSlider: document.getElementById("tapFxSlider"),
  tapFxVal: document.getElementById("tapFxVal"),
  tapFySlider: document.getElementById("tapFySlider"),
  tapFyVal: document.getElementById("tapFyVal"),
  tapFzSlider: document.getElementById("tapFzSlider"),
  tapFzVal: document.getElementById("tapFzVal"),

  // Lunar controls
  lunarCupGroup: document.getElementById("lunarCupGroup"),
  lunarModeGroup: document.getElementById("lunarModeGroup"),
  lunarTiltSlider: document.getElementById("lunarTiltSlider"),
  lunarTiltVal: document.getElementById("lunarTiltVal"),
  tamaDiaSlider: document.getElementById("tamaDiaSlider"),
  tamaDiaVal: document.getElementById("tamaDiaVal"),
  btnLunarDrop: document.getElementById("btnLunarDrop"),

  // Visual toggles
  wrapToggleXray: document.getElementById("wrapToggleXray"),
  wrapToggleTrails: document.getElementById("wrapToggleTrails"),
  wrapToggleVectors: document.getElementById("wrapToggleVectors"),
  toggleXray: document.getElementById("toggleXray"),
  toggleTrails: document.getElementById("toggleTrails"),
  toggleVectors: document.getElementById("toggleVectors"),
  toggleGuides: document.getElementById("toggleGuides"),

  // Playback
  btnPlayPause: document.getElementById("btnPlayPause"),
  iconPause: document.getElementById("iconPause"),
  iconPlay: document.getElementById("iconPlay"),
  btnRestart: document.getElementById("btnRestart"),
  btnRepeat: document.getElementById("btnRepeat"),
  timelineSlider: document.getElementById("timelineSlider"),
  timeReadout: document.getElementById("timeReadout"),
  phaseReadout: document.getElementById("phaseReadout"),
  speedGroup: document.getElementById("speedGroup"),
};

function getActiveAirTime() {
  if (state.labMode === "multiaxis") return state.sim3d ? state.sim3d.airTime : 0.5;
  return state.sim ? state.sim.airTime : 0.5;
}

function syncStartPosUI() {
  const spec = START_POSITIONS[state.startPos] || START_POSITIONS.ken_grip;
  els.startPosHint.textContent = spec.hint;

  const isTap = state.startPos === "tap";
  els.multiGripControls.style.display = isTap ? "none" : "";
  els.multiTapControls.style.display = isTap ? "" : "none";

  // Update axis limits based on physical grip/contact authority
  els.lxSlider.min = -spec.maxLx; els.lxSlider.max = spec.maxLx;
  els.lySlider.min = -spec.maxLy; els.lySlider.max = spec.maxLy;
  els.lzSlider.min = -spec.maxLz; els.lzSlider.max = spec.maxLz;

  state.lxPct = Math.max(-spec.maxLx, Math.min(spec.maxLx, state.lxPct));
  state.lyPct = Math.max(-spec.maxLy, Math.min(spec.maxLy, state.lyPct));
  state.lzPct = Math.max(-spec.maxLz, Math.min(spec.maxLz, state.lzPct));

  els.lxSlider.value = state.lxPct; els.lxVal.textContent = `${state.lxPct}%`;
  els.lySlider.value = state.lyPct; els.lyVal.textContent = `${state.lyPct}%`;
  els.lzSlider.value = state.lzPct; els.lzVal.textContent = `${state.lzPct}%`;

  els.lyLabel.textContent =
    spec.maxLy < 1000
      ? `Barrel Roll (Y · max ±${spec.maxLy}%)`
      : "Barrel Roll (Y-axis)";
}

function recomputeAll() {
  state.sim = computeSimState(state.shapes, {
    tossHeightCm: state.tossHeightCm,
    impulsePct: state.impulsePct,
    compareBasis: state.compareBasis,
    massMode: state.massMode,
  });

  state.sim3d = computeMultiAxisSim(state.shapes, {
    startPos: state.startPos,
    tossHeightCm: state.tossHeight3dCm,
    lxPct: state.lxPct,
    lyPct: state.lyPct,
    lzPct: state.lzPct,
    tapPitchDeg: state.tapPitchDeg,
    tapRollDeg: state.tapRollDeg,
    tapYawDeg: state.tapYawDeg,
    tapSwordPct: state.tapSwordPct,
    tapSaradoPct: state.tapSaradoPct,
    tapFxPct: state.tapFxPct,
    tapFyPct: state.tapFyPct,
    tapFzPct: state.tapFzPct,
    compareBasis: state.compareBasis,
    massMode: state.massMode,
  });

  state.lunarMetrics = {};
  for (const sh of state.shapes) {
    state.lunarMetrics[sh.id] = computeLunarMetrics(sh, {
      cup: state.lunarCup,
      tamaDiaMm: state.tamaDiaMm,
      massMode: state.massMode,
    });
  }

  const airTime = getActiveAirTime();
  if (state.tNow > airTime) state.tNow = airTime;

  renderMetricBars();
  updateHudAndTelemetry();
}

function drawCurrentScene() {
  if (state.labMode === "kenflip") {
    renderScene(els.canvas, state);
  } else if (state.labMode === "multiaxis") {
    renderMultiAxisScene(els.canvas, state);
  } else {
    renderLunarScene(els.canvas, state);
  }
}

function syncModeChrome() {
  const isKen = state.labMode === "kenflip";
  const is3D = state.labMode === "multiaxis";
  const isLunar = state.labMode === "lunar";

  els.panelKenflip.style.display = isKen ? "" : "none";
  els.panelMultiAxis.style.display = is3D ? "" : "none";
  els.panelLunar.style.display = isLunar ? "" : "none";

  els.btnStrobe.style.display = isKen ? "" : "none";
  if (!isKen && state.viewMode === "strobe") {
    state.viewMode = "side-by-side";
    els.viewModeGroup.querySelectorAll(".seg-btn").forEach((b) =>
      b.classList.toggle("active", b.dataset.view === "side-by-side")
    );
  }
  els.strobeCountRow.style.display = isKen && state.viewMode === "strobe" ? "" : "none";

  els.motionModeGroup.style.display = isLunar ? "none" : "";
  els.playbackBar.style.display = isLunar ? "none" : "";

  els.wrapToggleXray.style.display = is3D ? "none" : "";
  els.wrapToggleTrails.style.display = isLunar ? "none" : "";
  els.wrapToggleVectors.style.display = isLunar ? "none" : "";

  els.canvas.classList.toggle("orbitable", is3D);

  els.telemetryHeading.textContent = isLunar
    ? "Live Lunar Balance"
    : is3D
    ? "3D Euler Telemetry"
    : "Live Flip Telemetry";
  els.metricsHeading.textContent = isLunar
    ? "Lunar Geometry Comparison"
    : is3D
    ? "3-Axis Inertia Breakdown"
    : "Shape Physics Breakdown";
}

function buildShapePills() {
  els.shapePills.innerHTML = "";
  for (const sh of state.shapes) {
    const btn = document.createElement("button");
    btn.className = "shape-pill" + (state.enabledIds.has(sh.id) ? "" : " off");
    btn.dataset.id = sh.id;
    btn.innerHTML = `
      <span class="shape-dot" style="background:${sh.accentColor}; color:${sh.accentColor}"></span>
      <span>${sh.name}</span>
      <span class="shape-pill-meta">${sh.physics.dimensions.kenHeight.toFixed(1)}mm</span>
    `;
    btn.addEventListener("click", () => {
      if (state.enabledIds.has(sh.id)) {
        if (state.enabledIds.size > 1) state.enabledIds.delete(sh.id);
      } else {
        state.enabledIds.add(sh.id);
      }
      buildShapePills();
      updateHudAndTelemetry();
      drawCurrentScene();
    });
    els.shapePills.appendChild(btn);
  }
}

function updatePlayButton() {
  els.iconPause.style.display = state.playing ? "" : "none";
  els.iconPlay.style.display = state.playing ? "none" : "";
}

function updateRepeatButton() {
  els.btnRepeat.classList.toggle("active", state.repeat);
  els.btnRepeat.setAttribute("aria-pressed", String(state.repeat));
}

function togglePlayPause() {
  const airTime = getActiveAirTime();
  if (!state.playing && state.tNow >= airTime - 1e-4) {
    // Re-launch cleanly from start when pressing Play at the last frame
    state.tNow = 0;
    state.holdTimer = 0;
  }
  state.playing = !state.playing;
  updatePlayButton();
}

function updateHudAndTelemetry() {
  const airTime = getActiveAirTime();
  const pct = airTime > 0 ? Math.min(100, (state.tNow / airTime) * 100) : 0;
  els.timelineSlider.value = Math.round(pct * 10);
  els.timeReadout.textContent = `t = ${state.tNow.toFixed(3)} s / ${airTime.toFixed(3)} s`;
  els.phaseReadout.textContent =
    state.motionMode === "toss" ? `${pct.toFixed(0)}% of airtime` : `spin (${pct.toFixed(0)}%)`;

  const active = state.shapes.filter((s) => state.enabledIds.has(s.id));

  if (state.labMode === "kenflip") {
    const sim = state.sim;
    if (!sim) return;

    els.canvasHud.innerHTML =
      state.viewMode === "overlay"
        ? active
            .map((sh) => {
              const dyn = sim.perShape[sh.id];
              const pose = evaluatePose(sh, dyn, sim, state.tNow, state.motionMode);
              return `<div class="hud-pill" style="border-color:${sh.accentColor}55">
                <span style="color:${sh.accentColor}">●</span>
                <strong>${sh.shortName}</strong> ${pose.rotations.toFixed(2)}× (${Math.round((pose.theta * 180) / Math.PI)}°)
              </div>`;
            })
            .join("")
        : "";

    els.telemetryCards.innerHTML = state.shapes
      .map((sh) => {
        const dyn = sim.perShape[sh.id];
        const pose = evaluatePose(sh, dyn, sim, state.tNow, state.motionMode);
        const muted = !state.enabledIds.has(sh.id) ? " muted" : "";
        const lbl = state.compareBasis === "same-impulse" ? "At Catch" : "Req. Flick";
        const val =
          state.compareBasis === "same-impulse"
            ? `${dyn.totalRotations.toFixed(2)}×`
            : `${dyn.impulseRatioPct.toFixed(0)}%`;
        return `
          <div class="t-card${muted}" style="--card-accent:${sh.accentColor}">
            <div class="t-card-top">
              <span class="t-card-name">${sh.name}</span>
              <span class="t-card-flips">${pose.rotations.toFixed(2)}× · ${Math.round((pose.theta * 180) / Math.PI)}°</span>
            </div>
            <div class="t-card-grid">
              <div class="t-stat"><span class="t-stat-k">Spin Rate</span><span class="t-stat-v">${dyn.rpm.toFixed(0)} rpm</span></div>
              <div class="t-stat"><span class="t-stat-k">Spike Speed</span><span class="t-stat-v">${dyn.spikeTipSpeedMs.toFixed(2)} m/s</span></div>
              <div class="t-stat"><span class="t-stat-k">${lbl}</span><span class="t-stat-v">${val}</span></div>
            </div>
          </div>`;
      })
      .join("");
  } else if (state.labMode === "multiaxis") {
    const sim3d = state.sim3d;
    if (!sim3d) return;

    els.canvasHud.innerHTML =
      state.viewMode === "overlay"
        ? active
            .map((sh) => {
              const dyn = sim3d.perShape[sh.id];
              const f = sampleMultiAxisFrame(dyn, state.tNow, state.motionMode);
              return `<div class="hud-pill" style="border-color:${sh.accentColor}55">
                <span style="color:${sh.accentColor}">●</span>
                <strong>${sh.shortName}</strong> ${f.cumRotations.toFixed(2)}× (wobble ${dyn.maxWobbleDeg.toFixed(0)}°)
              </div>`;
            })
            .join("")
        : "";

    els.telemetryCards.innerHTML = state.shapes
      .map((sh) => {
        const dyn = sim3d.perShape[sh.id];
        const f = sampleMultiAxisFrame(dyn, state.tNow, state.motionMode);
        const muted = !state.enabledIds.has(sh.id) ? " muted" : "";
        return `
          <div class="t-card${muted}" style="--card-accent:${sh.accentColor}">
            <div class="t-card-top">
              <span class="t-card-name">${sh.name}</span>
              <span class="t-card-flips">${f.cumRotations.toFixed(2)}× / ${dyn.totalRotations.toFixed(2)}×</span>
            </div>
            <div class="t-card-grid">
              <div class="t-stat"><span class="t-stat-k">3D Spin</span><span class="t-stat-v">${dyn.rpm.toFixed(0)} rpm</span></div>
              <div class="t-stat"><span class="t-stat-k">Euler Wobble</span><span class="t-stat-v">${dyn.maxWobbleDeg.toFixed(1)}°</span></div>
              <div class="t-stat"><span class="t-stat-k">Energy</span><span class="t-stat-v">${dyn.rotEnergyMJ.toFixed(1)} mJ</span></div>
            </div>
          </div>`;
      })
      .join("");
  } else {
    const lm = state.lunarMetrics;
    if (!lm) return;

    const getTilt = (sh) => {
      if (state.lunarMode === "equilibrium") return lm[sh.id].eqAngleDeg;
      if (state.lunarMode === "dynamic" && state.lunarDynamic?.[sh.id]) {
        return state.lunarDynamic[sh.id].angleDeg;
      }
      return state.lunarTiltDeg;
    };

    els.canvasHud.innerHTML =
      state.viewMode === "overlay"
        ? active
            .map((sh) => {
              const m = lm[sh.id];
              const ev = evaluateLunarAtTilt(m, getTilt(sh));
              const col = ev.status === "balanced" ? "#34d399" : "#f87171";
              return `<div class="hud-pill" style="border-color:${sh.accentColor}55">
                <span style="color:${sh.accentColor}">●</span>
                <strong>${sh.shortName}</strong> ${ev.tiltDeg.toFixed(1)}° <span style="color:${col}">${ev.status === "balanced" ? "OK" : "TIP"}</span>
              </div>`;
            })
            .join("")
        : "";

    els.telemetryCards.innerHTML = state.shapes
      .map((sh) => {
        const m = lm[sh.id];
        const dynSt = state.lunarMode === "dynamic" ? state.lunarDynamic?.[sh.id] : null;
        const ev = evaluateLunarAtTilt(m, dynSt ? dynSt.startAngleDeg : getTilt(sh));
        const muted = !state.enabledIds.has(sh.id) ? " muted" : "";
        let isBal = ev.status === "balanced";
        let statusLabel =
          ev.status === "balanced" ? "BALANCED" : ev.status === "tip-base" ? "TIPS BASE" : "TIPS SPIKE";
        if (dynSt) {
          if (dynSt.phase === "locked") { isBal = true; statusLabel = "LOCKED"; }
          else if (dynSt.phase === "pivoting") { isBal = false; statusLabel = "TIPPING"; }
          else if (dynSt.phase === "falling" || dynSt.phase === "fallen") { isBal = false; statusLabel = "FELL OFF"; }
        }
        const statusColor = isBal ? "#34d399" : "#f87171";
        return `
          <div class="t-card${muted}" style="--card-accent:${sh.accentColor}">
            <div class="t-card-top">
              <span class="t-card-name">${sh.name}</span>
              <span class="t-card-flips" style="color:${statusColor}">${statusLabel}</span>
            </div>
            <div class="t-card-grid">
              <div class="t-stat"><span class="t-stat-k">Natural Tilt</span><span class="t-stat-v">${m.eqAngleDeg.toFixed(1)}°</span></div>
              <div class="t-stat"><span class="t-stat-k">Safe Window</span><span class="t-stat-v">${m.stabilityWindowDeg.toFixed(1)}°</span></div>
              <div class="t-stat"><span class="t-stat-k">Rim Margin</span><span class="t-stat-v">${ev.minMarginMm >= 0 ? "+" : ""}${ev.minMarginMm.toFixed(1)} mm</span></div>
            </div>
          </div>`;
      })
      .join("");
  }
}

function renderMetricBars() {
  let metrics = [];
  if (state.labMode === "kenflip") {
    const sim = state.sim;
    metrics = [
      {
        title: "Kenflip Inertia (Izz)",
        unit: "k g·mm² · lower = faster",
        getVal: (sh) => sim.perShape[sh.id].eff.Izz / 1000,
        fmt: (v) => `${v.toFixed(1)}k`,
      },
      {
        title: "Radius of Gyration (kz)",
        unit: "mm · mass spread",
        getVal: (sh) => sim.perShape[sh.id].eff.radiusOfGyrationZ,
        fmt: (v) => `${v.toFixed(2)}`,
      },
      {
        title: "Spike Reach from CoM",
        unit: "mm · sweep radius",
        getVal: (sh) => sh.physics.dimensions.spikeReachFromCom,
        fmt: (v) => `${v.toFixed(1)}`,
      },
      {
        title: "Sarado Mass Share",
        unit: "% of total mass",
        getVal: (sh) => sh.physics.saradoMassRatio * 100,
        fmt: (v) => `${v.toFixed(1)}%`,
      },
      {
        title: "Rotational Energy",
        unit: "mJ",
        getVal: (sh) => sim.perShape[sh.id].rotEnergyMJ,
        fmt: (v) => `${v.toFixed(1)}`,
      },
    ];
  } else if (state.labMode === "multiaxis") {
    const sim3d = state.sim3d;
    metrics = [
      {
        title: "KenFlip Inertia (Izz)",
        unit: "k g·mm² · Z-axis",
        getVal: (sh) => sim3d.perShape[sh.id].eff.Izz / 1000,
        fmt: (v) => `${v.toFixed(1)}k`,
      },
      {
        title: "Kenflop Inertia (Ixx)",
        unit: "k g·mm² · X-axis",
        getVal: (sh) => sim3d.perShape[sh.id].eff.Ixx / 1000,
        fmt: (v) => `${v.toFixed(1)}k`,
      },
      {
        title: "Barrel Roll Inertia (Iyy)",
        unit: "k g·mm² · Y-axis",
        getVal: (sh) => sim3d.perShape[sh.id].eff.Iyy / 1000,
        fmt: (v) => `${v.toFixed(1)}k`,
      },
      {
        title: "Total 3D Rotations",
        unit: "flips during toss",
        getVal: (sh) => sim3d.perShape[sh.id].totalRotations,
        fmt: (v) => `${v.toFixed(2)}×`,
      },
      {
        title: "Euler Axis Wobble",
        unit: "deg · precession",
        getVal: (sh) => sim3d.perShape[sh.id].maxWobbleDeg,
        fmt: (v) => `${v.toFixed(1)}°`,
      },
    ];
  } else {
    const lm = state.lunarMetrics;
    metrics = [
      {
        title: "Natural Lunar Angle",
        unit: "deg · lower = flatter lunar",
        getVal: (sh) => lm[sh.id].eqAngleDeg,
        fmt: (v) => `${v.toFixed(1)}°`,
      },
      {
        title: "Min Tilt Before Base Tip",
        unit: "deg · lower = easier flat catch",
        getVal: (sh) => Math.max(0.1, lm[sh.id].minTiltDeg),
        fmt: (v) => `${v.toFixed(1)}°`,
      },
      {
        title: "Static Balance Window",
        unit: "deg · wider = more forgiving",
        getVal: (sh) => lm[sh.id].stabilityWindowDeg,
        fmt: (v) => `${v.toFixed(1)}°`,
      },
      {
        title: "CoM Offset Below Sarado",
        unit: "mm · lower = more lunar-honed",
        getVal: (sh) => lm[sh.id].offsetTowardBase,
        fmt: (v) => `${v.toFixed(1)}`,
      },
      {
        title: "Cup Contact Diameter",
        unit: "mm · wider = more stable",
        getVal: (sh) => lm[sh.id].rContact * 2,
        fmt: (v) => `${v.toFixed(1)}`,
      },
    ];
  }

  els.metricBars.innerHTML = metrics
    .map((m) => {
      const vals = state.shapes.map((sh) => m.getVal(sh));
      const maxVal = Math.max(...vals, 1e-6);
      const rows = state.shapes
        .map((sh, i) => {
          const v = vals[i];
          const wPct = Math.max(8, (v / maxVal) * 100);
          return `
            <div class="bar-row">
              <span class="bar-label">${sh.shortName}</span>
              <div class="bar-track">
                <div class="bar-fill" style="width:${wPct.toFixed(1)}%; background:${sh.accentColor}"></div>
              </div>
              <span class="bar-val">${m.fmt(v)}</span>
            </div>`;
        })
        .join("");
      return `
        <div class="metric-group">
          <div class="metric-title-row">
            <span class="metric-title">${m.title}</span>
            <span class="metric-unit">${m.unit}</span>
          </div>
          ${rows}
        </div>`;
    })
    .join("");
}

function wireControls() {
  // Primary Lab Mode switcher
  els.labModeGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".seg-btn");
    if (!btn) return;
    state.labMode = btn.dataset.lab;
    els.labModeGroup.querySelectorAll(".seg-btn").forEach((b) => b.classList.toggle("active", b === btn));
    state.tNow = 0;
    state.holdTimer = 0;
    state.playing = true;
    updatePlayButton();
    syncModeChrome();
    renderMetricBars();
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  // View mode
  els.viewModeGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".seg-btn");
    if (!btn) return;
    state.viewMode = btn.dataset.view;
    els.viewModeGroup.querySelectorAll(".seg-btn").forEach((b) => b.classList.toggle("active", b === btn));
    syncModeChrome();
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  // Motion mode
  els.motionModeGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".seg-btn");
    if (!btn) return;
    state.motionMode = btn.dataset.motion;
    els.motionModeGroup.querySelectorAll(".seg-btn").forEach((b) => b.classList.toggle("active", b === btn));
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  const clearPreset = (grid) => grid.querySelectorAll(".preset-btn").forEach((b) => b.classList.remove("active"));

  // --- Kenflip Controls ---
  els.presetGrid.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    const p = PRESETS[btn.dataset.preset];
    if (!p) return;
    els.presetGrid.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    state.impulsePct = p.impulsePct;
    state.tossHeightCm = p.tossHeightCm;
    els.impulseSlider.value = p.impulsePct;
    els.impulseVal.textContent = `${p.impulsePct}%`;
    els.tossHeightSlider.value = p.tossHeightCm;
    els.tossHeightVal.textContent = `${p.tossHeightCm} cm`;
    state.tNow = 0;
    state.holdTimer = 0;
    state.playing = true;
    updatePlayButton();
    recomputeAll();
    drawCurrentScene();
  });

  els.compareBasis.addEventListener("change", () => {
    state.compareBasis = els.compareBasis.value;
    els.compareBasis3d.value = state.compareBasis;
    recomputeAll();
    drawCurrentScene();
  });

  els.compareBasis3d.addEventListener("change", () => {
    state.compareBasis = els.compareBasis3d.value;
    els.compareBasis.value = state.compareBasis;
    recomputeAll();
    drawCurrentScene();
  });

  els.massMode.addEventListener("change", () => {
    state.massMode = els.massMode.value;
    recomputeAll();
    drawCurrentScene();
  });

  els.impulseSlider.addEventListener("input", () => {
    clearPreset(els.presetGrid);
    state.impulsePct = Number(els.impulseSlider.value);
    els.impulseVal.textContent = `${state.impulsePct}%`;
    recomputeAll();
    drawCurrentScene();
  });

  els.tossHeightSlider.addEventListener("input", () => {
    clearPreset(els.presetGrid);
    state.tossHeightCm = Number(els.tossHeightSlider.value);
    els.tossHeightVal.textContent = `${state.tossHeightCm} cm`;
    recomputeAll();
    drawCurrentScene();
  });

  els.strobeCountSlider.addEventListener("input", () => {
    state.strobeCount = Number(els.strobeCountSlider.value);
    els.strobeCountVal.textContent = `${state.strobeCount} frames`;
    drawCurrentScene();
  });

  // --- Multi-Axis 3D Starting Position ---
  els.startPosGrid.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    state.startPos = btn.dataset.startpos;
    els.startPosGrid.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    syncStartPosUI();
    state.tNow = 0;
    state.holdTimer = 0;
    // Pause at t=0 when entering Tap so user can see/aim the tap point & force vector before launching!
    state.playing = state.startPos !== "tap";
    updatePlayButton();
    recomputeAll();
    drawCurrentScene();
  });

  // --- Multi-Axis 3D Grip/Tama Controls ---
  els.multiPresetGrid.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    const p = MULTI_AXIS_PRESETS[btn.dataset.mpreset];
    if (!p) return;
    els.multiPresetGrid.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    state.lxPct = p.lxPct;
    state.lyPct = p.lyPct;
    state.lzPct = p.lzPct;
    state.tossHeight3dCm = p.tossHeightCm;
    syncStartPosUI();
    els.tossHeight3dSlider.value = p.tossHeightCm;
    els.tossHeight3dVal.textContent = `${p.tossHeightCm} cm`;
    state.tNow = 0;
    state.holdTimer = 0;
    state.playing = true;
    updatePlayButton();
    recomputeAll();
    drawCurrentScene();
  });

  const bind3DSlider = (slider, label, key, suffix) => {
    slider.addEventListener("input", () => {
      clearPreset(els.multiPresetGrid);
      state[key] = Number(slider.value);
      label.textContent = `${state[key]}${suffix}`;
      recomputeAll();
      drawCurrentScene();
    });
  };
  bind3DSlider(els.lzSlider, els.lzVal, "lzPct", "%");
  bind3DSlider(els.lxSlider, els.lxVal, "lxPct", "%");
  bind3DSlider(els.lySlider, els.lyVal, "lyPct", "%");
  bind3DSlider(els.tossHeight3dSlider, els.tossHeight3dVal, "tossHeight3dCm", " cm");

  // --- Tap Mode Controls (pause at t=0 while aiming so user sees start pose & tap vector live!) ---
  const bindTapSlider = (slider, label, key, suffix, clearZones = false) => {
    slider.addEventListener("input", () => {
      if (clearZones) clearPreset(els.tapZoneGrid);
      state[key] = Number(slider.value);
      label.textContent = `${state[key]}${suffix}`;
      state.tNow = 0;
      state.holdTimer = 0;
      state.playing = false;
      updatePlayButton();
      recomputeAll();
      drawCurrentScene();
    });
  };
  bindTapSlider(els.tapPitchSlider, els.tapPitchVal, "tapPitchDeg", "°");
  bindTapSlider(els.tapRollSlider, els.tapRollVal, "tapRollDeg", "°");
  bindTapSlider(els.tapYawSlider, els.tapYawVal, "tapYawDeg", "°");
  bindTapSlider(els.tapSwordSlider, els.tapSwordVal, "tapSwordPct", "%", true);
  bindTapSlider(els.tapSaradoSlider, els.tapSaradoVal, "tapSaradoPct", "%", true);
  bindTapSlider(els.tapFxSlider, els.tapFxVal, "tapFxPct", "%");
  bindTapSlider(els.tapFySlider, els.tapFyVal, "tapFyPct", "%");
  bindTapSlider(els.tapFzSlider, els.tapFzVal, "tapFzPct", "%");

  els.tapZoneGrid.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    const z = TAP_ZONES[btn.dataset.zone];
    if (!z) return;
    els.tapZoneGrid.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    state.tapSwordPct = z.swordPct;
    state.tapSaradoPct = z.saradoPct;
    els.tapSwordSlider.value = z.swordPct; els.tapSwordVal.textContent = `${z.swordPct}%`;
    els.tapSaradoSlider.value = z.saradoPct; els.tapSaradoVal.textContent = `${z.saradoPct}%`;
    state.tNow = 0;
    state.holdTimer = 0;
    state.playing = false;
    updatePlayButton();
    recomputeAll();
    drawCurrentScene();
  });

  els.btnResetCam.addEventListener("click", () => {
    state.camYaw = 0.42;
    state.camPitch = 0.24;
    drawCurrentScene();
  });

  // 3D Orbit Drag on Canvas
  let dragging = false;
  let lastX = 0, lastY = 0;
  els.canvas.addEventListener("pointerdown", (e) => {
    if (state.labMode !== "multiaxis") return;
    dragging = true;
    lastX = e.clientX;
    lastY = e.clientY;
    els.canvas.setPointerCapture(e.pointerId);
  });
  els.canvas.addEventListener("pointermove", (e) => {
    if (!dragging || state.labMode !== "multiaxis") return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    state.camYaw += dx * 0.008;
    state.camPitch = Math.max(-1.1, Math.min(1.1, state.camPitch + dy * 0.008));
    drawCurrentScene();
  });
  els.canvas.addEventListener("pointerup", () => { dragging = false; });
  els.canvas.addEventListener("pointercancel", () => { dragging = false; });

  // --- Lunar Balance Controls ---
  els.lunarCupGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    state.lunarCup = btn.dataset.cup;
    els.lunarCupGroup.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    if (state.lunarMode === "dynamic") state.lunarMode = "equilibrium";
    recomputeAll();
    drawCurrentScene();
  });

  els.lunarModeGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".preset-btn");
    if (!btn) return;
    state.lunarMode = btn.dataset.lmode;
    els.lunarModeGroup.querySelectorAll(".preset-btn").forEach((b) => b.classList.toggle("active", b === btn));
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  els.lunarTiltSlider.addEventListener("input", () => {
    state.lunarTiltDeg = Number(els.lunarTiltSlider.value);
    els.lunarTiltVal.textContent = `${state.lunarTiltDeg.toFixed(1)}°`;
    state.lunarMode = "manual";
    els.lunarModeGroup.querySelectorAll(".preset-btn").forEach((b) =>
      b.classList.toggle("active", b.dataset.lmode === "manual")
    );
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  els.tamaDiaSlider.addEventListener("input", () => {
    state.tamaDiaMm = Number(els.tamaDiaSlider.value);
    els.tamaDiaVal.textContent = `${state.tamaDiaMm.toFixed(1)} mm`;
    recomputeAll();
    drawCurrentScene();
  });

  els.btnLunarDrop.addEventListener("click", () => {
    state.lunarMode = "dynamic";
    els.lunarModeGroup.querySelectorAll(".preset-btn").forEach((b) => b.classList.remove("active"));
    state.lunarDynamic = createLunarDynamicState(state.shapes, state.lunarMetrics, state.lunarTiltDeg);
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  // --- Visual toggles ---
  els.toggleXray.addEventListener("change", () => {
    state.showXray = els.toggleXray.checked;
    drawCurrentScene();
  });
  els.toggleTrails.addEventListener("change", () => {
    state.showTrails = els.toggleTrails.checked;
    drawCurrentScene();
  });
  els.toggleVectors.addEventListener("change", () => {
    state.showVectors = els.toggleVectors.checked;
    drawCurrentScene();
  });
  els.toggleGuides.addEventListener("change", () => {
    state.showGuides = els.toggleGuides.checked;
    drawCurrentScene();
  });

  // --- Playback ---
  els.btnPlayPause.addEventListener("click", togglePlayPause);

  els.btnRestart.addEventListener("click", () => {
    state.tNow = 0;
    state.holdTimer = 0;
    state.playing = true;
    updatePlayButton();
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  els.btnRepeat.addEventListener("click", () => {
    state.repeat = !state.repeat;
    updateRepeatButton();
  });

  els.timelineSlider.addEventListener("input", () => {
    state.playing = false;
    state.holdTimer = 0;
    updatePlayButton();
    const frac = Number(els.timelineSlider.value) / 1000;
    state.tNow = frac * getActiveAirTime();
    updateHudAndTelemetry();
    drawCurrentScene();
  });

  els.speedGroup.addEventListener("click", (e) => {
    const btn = e.target.closest(".speed-btn");
    if (!btn) return;
    state.speed = Number(btn.dataset.speed);
    els.speedGroup.querySelectorAll(".speed-btn").forEach((b) => b.classList.toggle("active", b === btn));
  });

  // Keyboard shortcuts
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    if (e.code === "Space" && state.labMode !== "lunar") {
      e.preventDefault();
      togglePlayPause();
    } else if (e.key === "r" || e.key === "R") {
      state.tNow = 0;
      state.holdTimer = 0;
      state.playing = true;
      updatePlayButton();
      updateHudAndTelemetry();
      drawCurrentScene();
    } else if (e.code === "ArrowRight" && state.labMode !== "lunar") {
      e.preventDefault();
      state.playing = false;
      updatePlayButton();
      const at = getActiveAirTime();
      state.tNow = Math.min(at, state.tNow + at * 0.02);
      updateHudAndTelemetry();
      drawCurrentScene();
    } else if (e.code === "ArrowLeft" && state.labMode !== "lunar") {
      e.preventDefault();
      state.playing = false;
      updatePlayButton();
      const at = getActiveAirTime();
      state.tNow = Math.max(0, state.tNow - at * 0.02);
      updateHudAndTelemetry();
      drawCurrentScene();
    }
  });

  window.addEventListener("resize", () => drawCurrentScene());
}

let lastTs = null;
function tick(ts) {
  if (lastTs === null) lastTs = ts;
  const dtReal = Math.min(0.05, (ts - lastTs) / 1000);
  lastTs = ts;

  if (state.labMode === "lunar") {
    if (state.lunarMode === "dynamic" && state.lunarDynamic) {
      stepLunarDynamic(state.shapes, state.lunarMetrics, state.lunarDynamic, dtReal);
      updateHudAndTelemetry();
      drawCurrentScene();
    }
  } else if (state.playing) {
    const airTime = getActiveAirTime();
    const dtSim = dtReal * state.speed;
    if (state.holdTimer > 0) {
      state.holdTimer -= dtReal;
      if (state.holdTimer <= 0) {
        state.tNow = 0;
        state.holdTimer = 0;
      }
    } else {
      state.tNow += dtSim;
      if (state.tNow >= airTime) {
        state.tNow = airTime;
        if (state.repeat) {
          if (state.motionMode === "toss") {
            state.holdTimer = 0.55;
          } else {
            state.tNow = 0;
          }
        } else {
          // Stop cleanly on the last frame when Repeat is off
          state.playing = false;
          updatePlayButton();
        }
      }
    }
    updateHudAndTelemetry();
    drawCurrentScene();
  }

  requestAnimationFrame(tick);
}

async function init() {
  const res = await fetch("data/shapes.json");
  const data = await res.json();
  state.shapes = data.shapes;
  state.shapes.forEach((s) => state.enabledIds.add(s.id));

  buildShapePills();
  wireControls();
  syncStartPosUI();
  syncModeChrome();
  recomputeAll();
  updatePlayButton();
  updateRepeatButton();
  drawCurrentScene();
  requestAnimationFrame(tick);
}

init().catch((err) => {
  console.error("Failed to initialize Kenflip Lab:", err);
});
