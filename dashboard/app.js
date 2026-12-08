/* Phase 3 dashboard client.
 *
 * Talks to scripts/phase3_dashboard.py, which launches the real native
 * adaptive executables. The client never invents metrics: every number comes
 * from the generated CSV output or the process stdout of the selected backend.
 */
(() => {
  "use strict";

  // ---------------------------------------------------------------------------
  // Constants
  // ---------------------------------------------------------------------------
  const BASE_FPS = 14;
  const STATUS_POLL_MS = 650;
  const FRAME_POLL_MS = 400;

  const EXIT_FALLBACK = ["#37c5e0", "#ff9d4d", "#a78bfa", "#52d68a", "#ffd166", "#ff6b8a"];

  // Only the hand-authored demo layouts belong in the Building picker. The
  // benchmark_hall_* variants are generated stress-test geometry and would
  // otherwise clutter the menu with near-identical entries.
  const DEMO_BUILDINGS = ["phase3_civic_center", "phase3_atrium", "three_room"];

  // ---------------------------------------------------------------------------
  // DOM helpers
  // ---------------------------------------------------------------------------
  const $ = (id) => document.getElementById(id);
  const $$ = (selector, root = document) => Array.from(root.querySelectorAll(selector));
  // Keep a stable reference: compareGrid is cleared with innerHTML, which would
  // otherwise detach this node and make later lookups return null.
  const compareEmptyNode = $("compareEmpty");
  const fmt = (value, digits = 1) => {
    if (value === null || value === undefined || Number.isNaN(Number(value))) return "\u2014";
    return Number(value).toLocaleString(undefined, {
      minimumFractionDigits: digits, maximumFractionDigits: digits,
    });
  };
  const fmtInt = (value) => {
    if (value === null || value === undefined || Number.isNaN(Number(value))) return "\u2014";
    return Math.round(Number(value)).toLocaleString();
  };
  const pct = (value, digits = 1) => `${fmt((value || 0) * 100, digits)}%`;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const escapeHtml = (s) => String(s).replace(/[&<>"']/g, (c) => (
    { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  const state = {
    catalog: null,
    strategyMap: new Map(),
    buildingMap: new Map(),
    previewCache: new Map(),

    mode: "preview",          // preview | run
    selectedBuildingId: "",
    geometry: null,
    hazards: [],

    runId: null,
    runActive: false,
    runStatus: "idle",
    runMeta: {},
    runRequest: {},
    analytics: null,
    chartData: null,
    stdout: "",
    stderr: "",
    command: "",

    frames: [],
    frameIndex: 0,
    playing: true,
    speed: 1,
    animClock: 0,
    lastTs: 0,
    frameAcc: 0,
    liveSeries: [],

    statusTimer: null,
    frameTimer: null,

    compare: {
      runs: [],
      timer: null,
    },

    toggles: {
      routes: true,
      congestion: true,
      hazards: true,
      labels: true,
      evacuated: true,
    },
  };

  // ---------------------------------------------------------------------------
  // API
  // ---------------------------------------------------------------------------
  async function api(path, options = {}) {
    const response = await fetch(path, {
      headers: { "Content-Type": "application/json" },
      ...options,
    });
    let data = null;
    const text = await response.text();
    try { data = text ? JSON.parse(text) : {}; } catch { data = { error: text }; }
    if (!response.ok) {
      throw new Error((data && data.error) || `HTTP ${response.status}`);
    }
    return data;
  }

  // ---------------------------------------------------------------------------
  // Toast / server pill
  // ---------------------------------------------------------------------------
  let toastTimer = null;
  function toast(message, isError = false) {
    const el = $("toast");
    el.textContent = message;
    el.classList.toggle("error", !!isError);
    el.hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.hidden = true; }, 4200);
  }

  function setServer(ok) {
    const pill = $("serverPill");
    pill.classList.toggle("ok", ok === true);
    pill.classList.toggle("bad", ok === false);
    $("serverText").textContent = ok === true ? "Server connected" :
      ok === false ? "Server offline" : "Connecting\u2026";
  }

  // ---------------------------------------------------------------------------
  // Catalog & form
  // ---------------------------------------------------------------------------
  function fillSelect(select, items, valueKey, labelFn) {
    select.innerHTML = "";
    for (const item of items) {
      const option = document.createElement("option");
      option.value = item[valueKey];
      option.textContent = labelFn(item);
      select.appendChild(option);
    }
  }

  async function loadCatalog() {
    const catalog = await api("/api/catalog");
    state.catalog = catalog;
    state.strategyMap = new Map(catalog.strategies.map((s) => [s.id, s]));
    state.buildingMap = new Map(catalog.buildings.map((b) => [b.id, b]));

    const demoBuildings = catalog.buildings.filter((b) => DEMO_BUILDINGS.includes(b.id));
    fillSelect($("buildingSelect"), demoBuildings.length ? demoBuildings : catalog.buildings,
      "id", (b) => {
        if (b.error) return `${b.name} (invalid)`;
        return `${b.name} \u00b7 ${b.rooms}R/${b.corridors}C \u00b7 ${b.exits} exits`;
      });
    for (const option of $("buildingSelect").options) {
      const entry = state.buildingMap.get(option.value);
      if (entry && entry.error) option.disabled = true;
    }

    fillSelect($("strategySelect"), catalog.strategies, "id", (s) => s.label);
    fillSelect($("backendSelect"), catalog.backends, "id", (b) => b.label);
    fillSelect($("configSelect"), catalog.configs, "id", (c) => c.label);

    const defaults = catalog.defaults;
    if (defaults.building) $("buildingSelect").value = defaults.building;
    if (defaults.strategy) $("strategySelect").value = defaults.strategy;
    if (defaults.backend) $("backendSelect").value = defaults.backend;
    if (defaults.config) $("configSelect").value = defaults.config;
    $("crowdInput").value = defaults.pedestrians;
    $("crowdRange").value = clamp(defaults.pedestrians, 25, 2000);
    $("seedInput").value = defaults.seed;
    $("stepsInput").value = defaults.max_steps;
    $("threadsInput").value = defaults.threads;
    $("blockInput").value = defaults.block_size;
    $("crowdValue").textContent = fmtInt(defaults.pedestrians);
    $("crowdHint").textContent = `${fmtInt(defaults.pedestrians)} people`;

    updateBackendRows();
    updateBuildingNote();
    updateStrategyNote();
    await selectBuilding($("buildingSelect").value, true);
  }

  function updateBackendRows() {
    const backend = $("backendSelect").value;
    $("threadRow").hidden = backend !== "openmp";
    $("blockRow").hidden = backend !== "cuda";
  }

  function updateBuildingNote() {
    const entry = state.buildingMap.get($("buildingSelect").value);
    const note = $("buildingNote");
    if (!entry) { note.textContent = "\u00a0"; return; }
    if (entry.error) { note.textContent = `Invalid file: ${entry.error}`; return; }
    note.textContent = `${entry.rooms} rooms \u00b7 ${entry.corridors} corridors \u00b7 ` +
      `${entry.exits} exits \u00b7 ${entry.doors} doors \u00b7 ${entry.obstacles} obstacles`;
  }

  function updateStrategyNote() {
    const strategy = state.strategyMap.get($("strategySelect").value);
    $("strategyNote").textContent = strategy ? strategy.description : "\u00a0";
  }

  // ---------------------------------------------------------------------------
  // Building preview
  // ---------------------------------------------------------------------------
  async function getPreview(buildingId) {
    if (state.previewCache.has(buildingId)) return state.previewCache.get(buildingId);
    const data = await api(`/api/buildings/${encodeURIComponent(buildingId)}`);
    state.previewCache.set(buildingId, data);
    return data;
  }

  async function selectBuilding(buildingId, initial = false) {
    state.selectedBuildingId = buildingId;
    let preview;
    try {
      preview = await getPreview(buildingId);
    } catch (error) {
      toast(`Could not load building: ${error.message}`, true);
      return;
    }
    if (!state.runActive || initial) {
      state.mode = "preview";
      state.runId = null;
      state.runStatus = "idle";
      state.geometry = preview.geometry;
      state.hazards = preview.hazards || [];
      state.frames = [];
      state.frameIndex = 0;
      state.liveSeries = [];
      state.analytics = null;
      state.chartData = null;
      state.stdout = "";
      state.stderr = "";
      state.command = "";
      stopRunPolling();
      computeTransform();
      updateStageChrome();
      updateAnalyticsUI();
      updateTimelineUI();
    }
  }

  // ---------------------------------------------------------------------------
  // Run lifecycle
  // ---------------------------------------------------------------------------
  function readForm() {
    return {
      building: $("buildingSelect").value,
      strategy: $("strategySelect").value,
      backend: $("backendSelect").value,
      config: $("configSelect").value,
      pedestrians: parseInt($("crowdInput").value, 10),
      seed: parseInt($("seedInput").value, 10),
      max_steps: parseInt($("stepsInput").value, 10),
      threads: parseInt($("threadsInput").value, 10) || 4,
      block_size: parseInt($("blockInput").value, 10) || 256,
      snapshot_interval: $("snapshotInput").value === "" ? null :
        parseInt($("snapshotInput").value, 10),
    };
  }

  async function startRun() {
    const payload = readForm();
    if (!payload.building) { toast("Choose a building first.", true); return; }
    if (!Number.isFinite(payload.pedestrians) || payload.pedestrians < 1) {
      toast("Crowd size must be at least 1.", true); return;
    }
    const button = $("runButton");
    button.disabled = true;
    setRunHint("Creating run\u2026", false);
    try {
      const created = await api("/api/runs", {
        method: "POST", body: JSON.stringify(payload),
      });
      state.runId = created.id;
      state.runActive = true;
      state.runStatus = created.status;
      state.mode = "run";
      state.frames = [];
      state.frameIndex = 0;
      state.liveSeries = [];
      state.analytics = null;
      state.chartData = null;
      state.stdout = "";
      state.stderr = "";
      state.command = "";
      state.playing = true;
      state.frameAcc = 0;
      state.runRequest = payload;
      setRunHint("Run started. Streaming real snapshots and metrics\u2026", false);
      $("cancelButton").disabled = false;
      $("runLog").textContent = "Starting backend process\u2026";
      await refreshRunData();
      startRunPolling();
      updateStageChrome();
      updateAnalyticsUI();
    } catch (error) {
      toast(`Could not start run: ${error.message}`, true);
      setRunHint(`Could not start run: ${error.message}`, true);
    } finally {
      button.disabled = false;
    }
  }

  function startRunPolling() {
    stopRunPolling();
    state.statusTimer = setInterval(refreshRunStatus, STATUS_POLL_MS);
    state.frameTimer = setInterval(fetchFrames, FRAME_POLL_MS);
    refreshRunStatus();
    fetchFrames();
  }

  function stopRunPolling() {
    if (state.statusTimer) clearInterval(state.statusTimer);
    if (state.frameTimer) clearInterval(state.frameTimer);
    state.statusTimer = null;
    state.frameTimer = null;
  }

  async function refreshRunStatus() {
    if (!state.runId) return;
    try {
      const data = await api(`/api/runs/${state.runId}`);
      state.runStatus = data.status;
      state.runMeta = data.run_metadata || {};
      state.runRequest = data.request || state.runRequest;
      state.command = data.command || state.command;
      state.stdout = data.stdout || "";
      state.stderr = data.stderr || "";
      if (data.hazards) state.hazards = data.hazards;
      if (data.analytics && Object.keys(data.analytics).length) {
        state.analytics = data.analytics;
      }
      updateStageChrome();
      updateAnalyticsUI();

      const finished = ["done", "error", "cancelled"].includes(data.status);
      if (finished) {
        state.runActive = false;
        $("cancelButton").disabled = true;
        if (data.status === "done") {
          setRunHint("Run complete. Playback and analytics are final.", false);
        } else if (data.status === "cancelled") {
          setRunHint("Run stopped.", false);
        } else {
          setRunHint(`Run failed: ${data.error || "see run log"}`, true);
        }
        stopRunPolling();
        await fetchFrames(true);
        await refreshRunData();
      }
    } catch (error) {
      setRunHint(`Status error: ${error.message}`, true);
    }
  }

  async function refreshRunData() {
    if (!state.runId) return;
    try {
      const data = await api(`/api/runs/${state.runId}/data`);
      if (data.geometry) {
        state.geometry = data.geometry;
        computeTransform();
      }
      if (data.hazards) state.hazards = data.hazards;
      if (data.analytics && Object.keys(data.analytics).length) {
        state.analytics = data.analytics;
      }
      if (data.chart && data.chart.points && data.chart.points.length) {
        state.chartData = data.chart;
      }
      updateStageChrome();
      updateAnalyticsUI();
    } catch (error) {
      // Data endpoint can briefly race with process startup; status polling
      // retries on the next tick.
    }
  }

  async function fetchFrames(final = false) {
    if (!state.runId) return;
    try {
      const data = await api(`/api/runs/${state.runId}/frames?from=${state.frames.length}`);
      if (Array.isArray(data.frames) && data.frames.length) {
        const before = state.frames.length;
        state.frames.push(...data.frames);
        for (let i = before; i < state.frames.length; i += 1) {
          const frame = state.frames[i];
          state.liveSeries.push({
            t: frame.time,
            active: frame.counts ? frame.counts.active : 0,
            exited: frame.counts ? frame.counts.evacuated : 0,
          });
        }
        updateTimelineUI();
      }
      if (data.complete && final) {
        // The server writes all remaining rows before reporting completion, so
        // this fetch already includes them. A final data refresh is triggered by
        // the status poller.
        updateTimelineUI();
      }
    } catch (error) {
      // Ignore transient fetch errors while files are being written.
    }
  }

  async function cancelRun() {
    if (!state.runId) return;
    try {
      await api(`/api/runs/${state.runId}/cancel`, { method: "POST", body: "{}" });
      setRunHint("Stopping run\u2026", false);
    } catch (error) {
      toast(`Could not stop run: ${error.message}`, true);
    }
  }

  function resetPlayback() {
    state.frameIndex = 0;
    state.playing = true;
    state.frameAcc = 0;
    updateTimelineUI();
    updatePlayButton();
  }

  function setRunHint(text, isError) {
    const hint = $("runHint");
    hint.textContent = text;
    hint.classList.toggle("error", !!isError);
  }

  // ---------------------------------------------------------------------------
  // Stage chrome / KPIs
  // ---------------------------------------------------------------------------
  function currentRunLabel() {
    const strategy = state.strategyMap.get(state.runRequest.strategy);
    return strategy ? strategy.label : (state.runRequest.strategy || "Run");
  }

  function updateStageChrome() {
    const badge = $("canvasBadge");
    const meta = state.runMeta || {};
    if (state.mode === "run") {
      $("stageTitle").textContent = state.runRequest.building_name ||
        meta.building_name || currentRunLabel() || "Simulation";
      const parts = [
        state.runRequest.building_name || state.selectedBuildingId,
        `${fmtInt(state.runRequest.pedestrians)} people`,
      ];
      $("stageSubtitle").textContent = parts.filter(Boolean).join(" \u00b7 ");
      $("chipBackend").textContent = `backend ${state.runRequest.backend || "\u2014"}`;
      $("chipStrategy").textContent = `strategy ${state.strategyMap.get(state.runRequest.strategy)?.short || state.runRequest.strategy || "\u2014"}`;
      $("chipAgents").textContent = `${fmtInt(state.runRequest.pedestrians)} people`;
      badge.hidden = false;
      const a = state.analytics;
      // A finished process is not necessarily a fully evacuated building. If
      // people are still active (or not everyone has exited), the run hit the
      // max-step limit and must not be labelled COMPLETE.
      const partial = a && a.total_agents > 0 && a.exited < a.total_agents;
      badge.textContent = state.runStatus === "running"
        ? `RUNNING \u00b7 ${fmtInt(state.frameIndex)} / ${fmtInt(Math.max(0, state.frames.length - 1))} frames`
        : state.runStatus === "done" ? (partial ? "MAX STEPS REACHED" : "COMPLETE")
          : state.runStatus === "error" ? "FAILED"
            : state.runStatus === "cancelled" ? "STOPPED" : state.runStatus.toUpperCase();
    } else {
      const entry = state.buildingMap.get(state.selectedBuildingId);
      $("stageTitle").textContent = entry ? entry.name : "Floor plan preview";
      $("stageSubtitle").textContent = entry
        ? `${entry.rooms} rooms \u00b7 ${entry.corridors} corridors \u00b7 ${entry.exits} exits`
        : "Floor plan preview";
      $("chipBackend").textContent = `backend ${$("backendSelect").value || "\u2014"}`;
      $("chipStrategy").textContent = `strategy ${state.strategyMap.get($("strategySelect").value)?.short || "\u2014"}`;
      $("chipAgents").textContent = `${fmtInt(state.runRequest.pedestrians || 0)} people`;
      badge.hidden = true;
    }
    // The prompt is only for the idle preview. Hide it as soon as a run is
    // started or any real frame/run data is loaded, and never show it over
    // live or completed playback.
    $("canvasEmpty").hidden = state.mode === "run" || state.frames.length > 0;
    updatePlayButton();
  }

  function kpiCard(label, value, sub, tone) {
    return `<div class="kpi ${tone || ""}">
      <div class="kpi-label">${escapeHtml(label)}</div>
      <div class="kpi-value">${value}</div>
      <div class="kpi-sub">${escapeHtml(sub || "")}</div>
    </div>`;
  }

  function updateKpis() {
    const a = state.analytics;
    const grid = $("kpiGrid");
    if (!a) {
      const frame = state.frames[state.frameIndex];
      const counts = frame && frame.counts ? frame.counts : null;
      grid.innerHTML = [
        kpiCard("Completion", "\u2014", "waiting for run", "green"),
        kpiCard("Evacuation Time", "\u2014", "sim seconds", ""),
        kpiCard("Hazard Exposure", "\u2014", "avg intensity", "red"),
        kpiCard("Trapped / Unsafe", counts
          ? `${fmtInt(counts.trapped)} / ${fmtInt(counts.unsafe)}`
          : "\u2014", counts ? "live frame" : "waiting for run", "yellow"),
      ].join("");
      return;
    }
    const evacuationTime = a.evacuation_time_s !== null && a.evacuation_time_s !== undefined
      ? `${fmt(a.evacuation_time_s, 1)}s` : `${fmt(a.sim_time_s, 1)}s`;
    const evacuationSub = a.completed ? "building cleared" : "still evacuating";
    grid.innerHTML = [
      kpiCard("Completion", pct(a.completion, 1),
        `${fmtInt(a.exited)} of ${fmtInt(a.total_agents)} evacuated`, "green"),
      kpiCard("Evacuation Time", evacuationTime, evacuationSub, ""),
      kpiCard("Hazard Exposure", fmt(a.average_hazard_exposure, 2),
        `${fmt(a.average_hazard_exposure_seconds, 1)}s exposed`, "red"),
      kpiCard("Trapped / Unsafe", `${fmtInt(a.trapped)} / ${fmtInt(a.unsafe_routes)}`,
        `fallbacks ${fmtInt(a.fallback_decisions)}`, "yellow"),
    ].join("");
  }

  function metricRow(label, value, tone = "") {
    return `<div class="metric-row"><span class="m-label">${escapeHtml(label)}</span>` +
      `<span class="m-value ${tone}">${value}</span></div>`;
  }

  function updateOverview() {
    const a = state.analytics;
    const container = $("overviewMetrics");
    if (!a) {
      container.innerHTML = metricRow("Status", escapeHtml(state.runStatus === "running" ? "Running\u2026" : "No run"));
      return;
    }
    const rows = [
      metricRow("Total people", fmtInt(a.total_agents)),
      metricRow("Evacuated", `${fmtInt(a.exited)} <small>(${pct(a.completion, 1)})</small>`, "green"),
      metricRow("Evacuation time", a.evacuation_time_s !== null ? `${fmt(a.evacuation_time_s, 2)} s` : "not cleared"),
      metricRow("Average per person", `${fmt(a.average_evacuation_time_s, 2)} s`),
      metricRow("Peak congestion", fmt(a.peak_exit_congestion, 2), "orange"),
      metricRow("Reroutes", fmtInt(a.reroutes)),
      metricRow("Avg. hazard exposure", fmt(a.average_hazard_exposure, 3), "red"),
    ];
    container.innerHTML = rows.join("");
  }

  function exitColor(exitId) {
    const exits = (state.geometry && state.geometry.exits) || [];
    const found = exits.find((e) => e.id === exitId);
    if (found && found.color) return found.color;
    const index = exits.findIndex((e) => e.id === exitId);
    return EXIT_FALLBACK[Math.max(0, index) % EXIT_FALLBACK.length];
  }

  function updateExits() {
    const container = $("exitList");
    const a = state.analytics;
    const exits = (state.geometry && state.geometry.exits) || [];
    if (!exits.length) {
      container.innerHTML = `<p class="field-note">Load a building to see exits.</p>`;
      return;
    }
    const analyticsExits = new Map(((a && a.exits) || []).map((e) => [e.id, e]));
    const max = Math.max(1, ...((a && a.exits) || []).map((e) => e.count));
    container.innerHTML = exits.map((exitRecord) => {
      const stats = analyticsExits.get(exitRecord.id);
      const color = exitRecord.color || exitColor(exitRecord.id);
      const count = stats ? stats.count : 0;
      const share = stats ? stats.share : 0;
      const width = Math.round((count / max) * 100);
      return `<div class="exit-card">
        <div class="exit-top">
          <span class="exit-name"><span class="exit-swatch" style="background:${color}"></span>${escapeHtml(exitRecord.name || exitRecord.id)}</span>
          <span class="exit-count">${fmtInt(count)} <span style="color:var(--text-faint)">(${pct(share, 0)})</span></span>
        </div>
        <div class="exit-bar"><span style="width:${width}%;background:${color}"></span></div>
        <div class="exit-stats">
          <span>peak queue ${stats ? fmt(stats.peak_queue, 1) : "\u2014"}</span>
          <span>peak congestion ${stats ? fmt(stats.peak_congestion, 1) : "\u2014"}</span>
        </div>
      </div>`;
    }).join("");
    if (a && a.bottleneck_exit) {
      const bottleneck = exits.find((e) => e.id === a.bottleneck_exit);
      container.insertAdjacentHTML("beforeend",
        `<p class="field-note">Bottleneck: <b style="color:var(--orange)">${escapeHtml(bottleneck ? bottleneck.name : a.bottleneck_exit)}</b></p>`);
    }
  }

  function updateBackend() {
    const a = state.analytics;
    const container = $("backendMetrics");
    const backend = state.runRequest.backend || "\u2014";
    if (!a) {
      container.innerHTML = metricRow("Backend", escapeHtml(backend)) +
        metricRow("Status", escapeHtml(state.runStatus));
      return;
    }
    const b = a.backend || {};
    const rows = [
      metricRow("Backend", escapeHtml(backend)),
      metricRow("Total wall time", `${fmt(b.total_ms, 1)} ms`),
      metricRow("Controller", `${fmt(b.controller_ms, 1)} ms`),
      metricRow("Physics kernel", b.kernel_ms ? `${fmt(b.kernel_ms, 2)} ms` : "n/a"),
      metricRow("Transfers", b.transfer_ms ? `${fmt(b.transfer_ms, 1)} ms` : "n/a"),
      metricRow("Steps / second", fmt(a.throughput_steps_per_s, 1), "purple"),
      metricRow("People / second", fmt(a.throughput_agents_per_s, 1), "green"),
      metricRow("Sim seconds / wall", fmt(a.sim_seconds_per_wall_second, 2)),
      metricRow("Snapshot dt", `${fmt(a.dt, 3)} s`),
    ];
    if (state.runRequest.backend === "openmp") {
      rows.splice(1, 0, metricRow("Threads", fmtInt(state.runRequest.threads)));
    }
    if (state.runRequest.backend === "cuda") {
      rows.splice(1, 0, metricRow("Block size", fmtInt(state.runRequest.block_size)));
    }
    container.innerHTML = rows.join("");
    $("commandLog").textContent = state.command || "No command yet.";
    $("logStatus").textContent = state.runStatus;
  }

  function updateRunLog() {
    let text = state.stdout || "";
    if (state.stderr) text += `\n[stderr]\n${state.stderr}`;
    $("runLog").textContent = text.trim() || "Waiting for process output\u2026";
    $("logStatus").textContent = state.runStatus;
    $("commandLog").textContent = state.command || "No command yet.";
  }

  function updateAnalyticsUI() {
    updateKpis();
    updateOverview();
    updateExits();
    updateBackend();
    updateRunLog();
    drawAnalyticCharts();
  }

  // ---------------------------------------------------------------------------
  // Canvas charts (dependency-free)
  // ---------------------------------------------------------------------------
  function fitCanvas(canvas) {
    const dpr = window.devicePixelRatio || 1;
    const width = Math.max(80, canvas.clientWidth || 240);
    // The logical (CSS) height must be cached in a data attribute: writing
    // canvas.height below also rewrites the "height" attribute, so reading the
    // attribute back on the next redraw would feed the pixel-buffer size into
    // itself and make the canvas grow without bound.
    if (!canvas.dataset.chartHeight) {
      const initial = Number(canvas.getAttribute("height")) || 140;
      canvas.dataset.chartHeight = String(initial);
    }
    const height = Number(canvas.dataset.chartHeight) || 140;
    if (canvas.width !== Math.floor(width * dpr) ||
        canvas.height !== Math.floor(height * dpr)) {
      canvas.width = Math.floor(width * dpr);
      canvas.height = Math.floor(height * dpr);
    }
    canvas.style.height = `${height}px`;
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    return { ctx, width, height };
  }

  function niceMax(value) {
    if (!Number.isFinite(value) || value <= 0) return 1;
    const exp = Math.floor(Math.log10(value));
    const base = Math.pow(10, exp);
    const norm = value / base;
    const step = norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 5 ? 5 : 10;
    return step * base;
  }

  function drawLineChart(canvas, series, options = {}) {
    const { ctx, width, height } = fitCanvas(canvas);
    const pad = { l: 34, r: 10, t: 8, b: 18 };
    const plotW = width - pad.l - pad.r;
    const plotH = height - pad.t - pad.b;
    const allPoints = series.flatMap((s) => s.points);
    if (!allPoints.length) {
      ctx.fillStyle = "rgba(147,166,196,0.55)";
      ctx.font = "11px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("Waiting for run data\u2026", width / 2, height / 2);
      return;
    }
    let xmin = Infinity, xmax = -Infinity, ymin = Infinity, ymax = -Infinity;
    for (const [x, y] of allPoints) {
      if (x < xmin) xmin = x;
      if (x > xmax) xmax = x;
      if (y < ymin) ymin = y;
      if (y > ymax) ymax = y;
    }
    if (options.zeroY) ymin = 0;
    if (xmax - xmin < 1e-9) xmax = xmin + 1;
    if (ymax - ymin < 1e-9) ymax = ymin + 1;
    ymax = niceMax(ymax);
    const xToPx = (x) => pad.l + ((x - xmin) / (xmax - xmin)) * plotW;
    const yToPx = (y) => pad.t + plotH - ((y - ymin) / (ymax - ymin)) * plotH;

    ctx.strokeStyle = "rgba(120,160,220,0.12)";
    ctx.fillStyle = "rgba(147,166,196,0.7)";
    ctx.font = "9px system-ui, sans-serif";
    ctx.lineWidth = 1;
    const gridLines = 4;
    for (let i = 0; i <= gridLines; i++) {
      const value = ymin + (ymax - ymin) * (i / gridLines);
      const y = yToPx(value);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(width - pad.r, y); ctx.stroke();
      ctx.textAlign = "right"; ctx.textBaseline = "middle";
      ctx.fillText(value >= 1000 ? `${(value / 1000).toFixed(1)}k` : value.toFixed(value < 10 ? 1 : 0), pad.l - 5, y);
    }

    for (const s of series) {
      if (!s.points.length) continue;
      if (s.fill) {
        ctx.beginPath();
        ctx.moveTo(xToPx(s.points[0][0]), yToPx(ymin));
        for (const [x, y] of s.points) ctx.lineTo(xToPx(x), yToPx(y));
        ctx.lineTo(xToPx(s.points[s.points.length - 1][0]), yToPx(ymin));
        ctx.closePath();
        const gradient = ctx.createLinearGradient(0, pad.t, 0, pad.t + plotH);
        gradient.addColorStop(0, s.fill);
        gradient.addColorStop(1, "rgba(55,197,224,0)");
        ctx.fillStyle = gradient; ctx.fill();
      }
      ctx.beginPath();
      s.points.forEach(([x, y], index) => {
        const px = xToPx(x), py = yToPx(y);
        if (index === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = s.color; ctx.lineWidth = s.width || 2;
      ctx.stroke();
    }

    ctx.fillStyle = "rgba(147,166,196,0.7)";
    ctx.textAlign = "left"; ctx.textBaseline = "bottom";
    ctx.fillText(`${xmin.toFixed(0)}s`, pad.l, height - 2);
    ctx.textAlign = "right";
    ctx.fillText(`${xmax.toFixed(0)}s`, width - pad.r, height - 2);
  }

  function drawBarChart(canvas, items, options = {}) {
    const { ctx, width, height } = fitCanvas(canvas);
    const pad = { l: 10, r: 10, t: 16, b: 30 };
    const plotW = width - pad.l - pad.r;
    const plotH = height - pad.t - pad.b;
    if (!items.length) {
      ctx.fillStyle = "rgba(147,166,196,0.55)";
      ctx.font = "11px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("No data", width / 2, height / 2);
      return;
    }
    const max = Math.max(options.minMax || 1, ...items.map((i) => i.value || 0));
    const slot = plotW / items.length;
    const barW = Math.min(52, slot * 0.5);
    ctx.textAlign = "center";
    items.forEach((item, index) => {
      const centre = pad.l + slot * (index + 0.5);
      const barH = Math.max(2, (item.value / max) * plotH);
      const y = pad.t + plotH - barH;
      ctx.fillStyle = item.color;
      ctx.beginPath();
      const radius = Math.min(6, barW / 2);
      ctx.moveTo(centre - barW / 2, y + barH);
      ctx.lineTo(centre - barW / 2, y + radius);
      ctx.quadraticCurveTo(centre - barW / 2, y, centre - barW / 2 + radius, y);
      ctx.lineTo(centre + barW / 2 - radius, y);
      ctx.quadraticCurveTo(centre + barW / 2, y, centre + barW / 2, y + radius);
      ctx.lineTo(centre + barW / 2, y + barH);
      ctx.closePath();
      ctx.fill();
      ctx.fillStyle = "rgba(232,240,251,0.9)";
      ctx.font = "10px system-ui, sans-serif";
      ctx.textBaseline = "bottom";
      ctx.fillText(options.format ? options.format(item.value) : fmt(item.value, 1), centre, y - 3);
      ctx.fillStyle = "rgba(147,166,196,0.8)";
      ctx.font = "9px system-ui, sans-serif";
      ctx.textAlign = "center";
      const label = item.short || item.label || "";
      ctx.fillText(label.length > 12 ? label.slice(0, 11) + "\u2026" : label,
        centre, height - pad.b + 12);
      ctx.textAlign = "center";
    });
  }

  function drawAnalyticCharts() {
    const chart = state.chartData;
    const live = state.liveSeries;

    // Active people.
    let activeSeries;
    if (chart && chart.points && chart.points.length) {
      const points = chart.points.map((p) => [p[0], p[1]]);
      activeSeries = [{ name: "Active", color: "#37c5e0", points, fill: "rgba(55,197,224,0.28)", width: 2 }];
    } else if (live.length) {
      activeSeries = [{ name: "Active", color: "#37c5e0",
        points: live.map((p) => [p.t, p.active]), fill: "rgba(55,197,224,0.28)", width: 2 }];
    } else {
      activeSeries = [];
    }
    drawLineChart($("chartActive"), activeSeries, { zeroY: true });

    if (chart && chart.points && chart.points.length) {
      drawLineChart($("chartExposure"), [
        { name: "Exposure", color: "#ff5d73",
          points: chart.points.map((p) => [p[0], p[5]]), fill: "rgba(255,93,115,0.22)", width: 2 },
      ], { zeroY: true });
    } else {
      drawLineChart($("chartExposure"), [], { zeroY: true });
    }

    if (state.analytics) {
      const a = state.analytics;
      drawBarChart($("chartThroughput"), [
        { label: "Steps/s", short: "Steps/s", value: a.throughput_steps_per_s, color: "#7c9cff" },
        { label: "People/s", short: "People/s", value: a.throughput_agents_per_s, color: "#52d68a" },
        { label: "Sim s/wall s", short: "Sim/wall", value: a.sim_seconds_per_wall_second, color: "#37c5e0" },
      ], { minMax: 1, format: (v) => fmt(v, 1) });
    } else {
      drawBarChart($("chartThroughput"), []);
    }
  }

  // ---------------------------------------------------------------------------
  // Main canvas renderer
  // ---------------------------------------------------------------------------
  const view = { W: 0, H: 0, scale: 1, ox: 0, oy: 0, bounds: null, dpr: 1 };

  function computeTransform() {
    const geo = state.geometry;
    if (!geo || !geo.bounds) return;
    const b = geo.bounds;
    const pad = 26;
    const bw = Math.max(1e-6, b[2] - b[0]);
    const bh = Math.max(1e-6, b[3] - b[1]);
    const scale = Math.min((view.W - pad * 2) / bw, (view.H - pad * 2) / bh);
    view.bounds = b;
    view.scale = scale > 0 ? scale : 1;
    view.ox = (view.W - bw * view.scale) / 2;
    view.oy = (view.H - bh * view.scale) / 2;
  }

  function toScreen(x, y) {
    const b = view.bounds;
    return [view.ox + (x - b[0]) * view.scale, view.oy + (b[3] - y) * view.scale];
  }

  function resizeCanvas() {
    const canvas = $("simCanvas");
    const wrap = $("canvasWrap");
    const dpr = window.devicePixelRatio || 1;
    const W = Math.max(200, wrap.clientWidth);
    const H = Math.max(160, wrap.clientHeight);
    canvas.width = Math.floor(W * dpr);
    canvas.height = Math.floor(H * dpr);
    canvas.style.width = `${W}px`;
    canvas.style.height = `${H}px`;
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    view.W = W; view.H = H; view.dpr = dpr;
    computeTransform();
  }

  function heatColor(t) {
    // 0 -> cool blue, 0.5 -> amber, 1 -> red.
    const hue = 210 - 210 * clamp(t, 0, 1);
    const alpha = 0.05 + 0.48 * clamp(t, 0, 1);
    return `hsla(${hue}, 92%, 54%, ${alpha})`;
  }

  function currentFrame() {
    if (!state.frames.length) return null;
    return state.frames[clamp(state.frameIndex, 0, state.frames.length - 1)];
  }

  function hazardAt(hazard, time) {
    const peak = hazard.peak_intensity ?? 1;
    const intensity = clamp((hazard.initial_intensity ?? 0) + (hazard.growth_rate ?? 0) * time, 0, peak);
    let radius = (hazard.radius ?? 1) + (hazard.spread_rate ?? 0) * time;
    if (hazard.max_radius > 0) radius = Math.min(hazard.max_radius, radius);
    return { intensity, radius };
  }

  function drawBackground(ctx) {
    const { W, H } = view;
    const gradient = ctx.createRadialGradient(W * 0.5, H * 0.4, 20, W * 0.5, H * 0.4, Math.max(W, H) * 0.8);
    gradient.addColorStop(0, "#0b1526");
    gradient.addColorStop(1, "#050810");
    ctx.fillStyle = gradient;
    ctx.fillRect(0, 0, W, H);

    // Measurement grid.
    if (!view.bounds) return;
    const b = view.bounds;
    const grid = 10;
    ctx.strokeStyle = "rgba(120,160,220,0.055)";
    ctx.lineWidth = 1;
    for (let x = Math.ceil(b[0] / grid) * grid; x <= b[2]; x += grid) {
      const [sx] = toScreen(x, b[1]);
      ctx.beginPath(); ctx.moveTo(sx, view.oy); ctx.lineTo(sx, view.oy + (b[3] - b[1]) * view.scale); ctx.stroke();
    }
    for (let y = Math.ceil(b[1] / grid) * grid; y <= b[3]; y += grid) {
      const [, sy] = toScreen(b[0], y);
      ctx.beginPath(); ctx.moveTo(view.ox, sy); ctx.lineTo(view.ox + (b[2] - b[0]) * view.scale, sy); ctx.stroke();
    }
  }

  function drawRooms(ctx) {
    const geo = state.geometry;
    for (const room of geo.rooms) {
      const [x0, y0] = toScreen(room.x0, room.y1);
      const [x1, y1] = toScreen(room.x1, room.y0);
      const w = x1 - x0, h = y1 - y0;
      ctx.fillStyle = room.kind === "corridor" ? "rgba(24,42,70,0.66)" : "rgba(19,34,58,0.72)";
      ctx.fillRect(x0, y0, w, h);
      ctx.strokeStyle = "rgba(120,160,220,0.07)";
      ctx.lineWidth = 1;
      ctx.strokeRect(x0 + 0.5, y0 + 0.5, w - 1, h - 1);
    }
  }

  function drawHeatmap(ctx, frame) {
    if (!frame || !state.toggles.congestion) return;
    const geo = state.geometry;
    const b = geo.bounds;
    const cell = Math.max(1.4, Math.min(3.2, Math.min(b[2] - b[0], b[3] - b[1]) / 26));
    const counts = new Map();
    let max = 0;
    for (const agent of frame.agents) {
      if (!agent[2]) continue;
      const gx = Math.floor((agent[0] - b[0]) / cell);
      const gy = Math.floor((agent[1] - b[1]) / cell);
      const key = `${gx},${gy}`;
      const value = (counts.get(key) || 0) + 1;
      counts.set(key, value);
      if (value > max) max = value;
    }
    if (!max) return;
    for (const [key, value] of counts) {
      const [gx, gy] = key.split(",").map(Number);
      const [sx, sy] = toScreen(b[0] + gx * cell, b[1] + (gy + 1) * cell);
      const size = cell * view.scale;
      ctx.fillStyle = heatColor(value / max);
      ctx.fillRect(sx, sy, size + 0.6, size + 0.6);
    }
  }

  function drawHazards(ctx, time) {
    if (!state.toggles.hazards) return;
    for (const hazard of state.hazards || []) {
      const { intensity, radius } = hazardAt(hazard, time);
      if (radius <= 0.01) continue;
      const [cx, cy] = toScreen(hazard.x, hazard.y);
      const r = Math.max(2, radius * view.scale);
      const fire = hazard.kind === "fire";
      const gradient = ctx.createRadialGradient(cx, cy, r * 0.1, cx, cy, r);
      if (fire) {
        gradient.addColorStop(0, `rgba(255, 214, 120, ${0.30 + 0.42 * intensity})`);
        gradient.addColorStop(0.5, `rgba(255, 120, 40, ${0.14 + 0.32 * intensity})`);
        gradient.addColorStop(1, "rgba(255, 60, 40, 0)");
      } else {
        gradient.addColorStop(0, `rgba(190, 160, 255, ${0.10 + 0.28 * intensity})`);
        gradient.addColorStop(0.6, `rgba(130, 120, 180, ${0.06 + 0.18 * intensity})`);
        gradient.addColorStop(1, "rgba(80, 80, 120, 0)");
      }
      ctx.fillStyle = gradient;
      ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.fill();
      ctx.strokeStyle = fire ? "rgba(255,140,70,0.55)" : "rgba(180,160,255,0.4)";
      ctx.setLineDash([4, 4]);
      ctx.lineWidth = 1.2;
      ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function drawRoutes(ctx, frame) {
    if (!state.toggles.routes || !frame) return;
    const geo = state.geometry;
    if (!geo.routes) return;
    const used = new Set();
    for (const agent of frame.agents) {
      if (!agent[2]) continue;
      const room = geo.rooms[agent[3]];
      const exitRecord = geo.exits[agent[4]];
      if (!room || !exitRecord) continue;
      used.add(`${room.id}|${exitRecord.id}`);
    }
    const dash = (state.animClock * 14) % 12;
    for (const key of used) {
      const [roomId, exitId] = key.split("|");
      const polyline = geo.routes[roomId] && geo.routes[roomId][exitId];
      if (!polyline || polyline.length < 2) continue;
      ctx.beginPath();
      polyline.forEach(([x, y], index) => {
        const [sx, sy] = toScreen(x, y);
        if (index === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      });
      ctx.strokeStyle = exitColor(exitId);
      ctx.globalAlpha = 0.24;
      ctx.lineWidth = 1.4;
      ctx.setLineDash([5, 7]);
      ctx.lineDashOffset = -dash;
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    }
  }

  function drawWalls(ctx) {
    const geo = state.geometry;
    ctx.lineCap = "round";
    for (const wall of geo.walls) {
      const [x1, y1] = toScreen(wall.x1, wall.y1);
      const [x2, y2] = toScreen(wall.x2, wall.y2);
      ctx.strokeStyle = "rgba(4,8,16,0.95)";
      ctx.lineWidth = 4;
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
      ctx.strokeStyle = "rgba(120,160,220,0.30)";
      ctx.lineWidth = 1.1;
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
    ctx.lineCap = "butt";
  }

  function drawDoors(ctx) {
    const geo = state.geometry;
    for (const door of geo.doors) {
      const [x1, y1] = toScreen(door.x1, door.y1);
      const [x2, y2] = toScreen(door.x2, door.y2);
      ctx.strokeStyle = door.open ? "rgba(82,214,138,0.85)" : "rgba(255,93,115,0.85)";
      ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    }
  }

  function drawExits(ctx) {
    const geo = state.geometry;
    for (const exitRecord of geo.exits) {
      const color = exitRecord.color || exitColor(exitRecord.id);
      const [x1, y1] = toScreen(exitRecord.x1, exitRecord.y1);
      const [x2, y2] = toScreen(exitRecord.x2, exitRecord.y2);
      ctx.strokeStyle = color;
      ctx.lineWidth = 5;
      ctx.shadowColor = color;
      ctx.shadowBlur = 12;
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
      ctx.shadowBlur = 0;
    }
  }

  function drawObstacles(ctx) {
    const geo = state.geometry;
    for (const obstacle of geo.obstacles || []) {
      const [cx, cy] = toScreen(obstacle.x, obstacle.y);
      ctx.fillStyle = "rgba(10,16,28,0.9)";
      ctx.strokeStyle = "rgba(120,160,220,0.4)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(cx, cy, Math.max(2, obstacle.radius * view.scale), 0, Math.PI * 2);
      ctx.fill(); ctx.stroke();
    }
  }

  function agentColor(agent) {
    const flags = agent[6];
    if (flags & 8) return "#ff5d73";
    if (flags & 2) return "#ffd166";
    if (flags & 4) return "#a78bfa";
    if (flags & 1) return "#ff9d4d";
    const exitRecord = state.geometry.exits[agent[4]];
    return (exitRecord && exitRecord.color) || "#eaf6ff";
  }

  function drawAgents(ctx, frame) {
    if (!frame) return;
    const baseRadius = clamp(view.scale * 0.22, 1.5, 3.2);
    // Evacuated agents first so active agents sit on top.
    if (state.toggles.evacuated) {
      ctx.fillStyle = "rgba(82,214,138,0.34)";
      for (const agent of frame.agents) {
        if (agent[2]) continue;
        const [sx, sy] = toScreen(agent[0], agent[1]);
        ctx.beginPath(); ctx.arc(sx, sy, 1.1, 0, Math.PI * 2); ctx.fill();
      }
    }
    for (const agent of frame.agents) {
      if (!agent[2]) continue;
      const [sx, sy] = toScreen(agent[0], agent[1]);
      const color = agentColor(agent);
      const flags = agent[6];
      const trapped = (flags & 8) !== 0;
      const pulse = trapped ? 1 + 0.35 * Math.sin(state.animClock * 6) : 1;
      ctx.fillStyle = color;
      ctx.globalAlpha = trapped ? 0.95 : 0.88;
      ctx.beginPath();
      ctx.arc(sx, sy, baseRadius * pulse, 0, Math.PI * 2);
      ctx.fill();
      ctx.globalAlpha = 1;
      if (trapped || (flags & 1) || (flags & 4)) {
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.1;
        ctx.globalAlpha = 0.8;
        ctx.beginPath(); ctx.arc(sx, sy, baseRadius + 2.2, 0, Math.PI * 2); ctx.stroke();
        ctx.globalAlpha = 1;
      }
    }
  }

  function drawLabels(ctx) {
    if (!state.toggles.labels) return;
    const geo = state.geometry;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (const room of geo.rooms) {
      const [sx, sy] = toScreen((room.x0 + room.x1) / 2, (room.y0 + room.y1) / 2);
      ctx.fillStyle = room.kind === "corridor"
        ? "rgba(120,160,220,0.34)" : "rgba(147,166,196,0.42)";
      ctx.font = `${room.kind === "corridor" ? 9 : 10}px system-ui, sans-serif`;
      ctx.fillText(room.name, sx, sy);
    }
    for (const exitRecord of geo.exits) {
      const color = exitRecord.color || exitColor(exitRecord.id);
      const [sx, sy] = toScreen((exitRecord.x1 + exitRecord.x2) / 2,
        (exitRecord.y1 + exitRecord.y2) / 2);
      const nx = exitRecord.nx || 0, ny = exitRecord.ny || 0;
      const offset = 16;
      const lx = sx - nx * offset, ly = sy + ny * offset;
      ctx.fillStyle = color;
      ctx.font = "bold 9px system-ui, sans-serif";
      ctx.fillText(exitRecord.name || exitRecord.id, lx, ly);
    }
  }

  function drawEmptyPlan(ctx) {
    const { W, H } = view;
    ctx.fillStyle = "rgba(55,197,224,0.16)";
    ctx.font = "12px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("Floor plan loads here", W / 2, H / 2);
  }

  function draw() {
    const canvas = $("simCanvas");
    const ctx = canvas.getContext("2d");
    ctx.save();
    ctx.clearRect(0, 0, view.W, view.H);
    drawBackground(ctx);
    if (!state.geometry || !state.geometry.bounds) {
      drawEmptyPlan(ctx);
      ctx.restore();
      return;
    }
    if (!view.bounds) computeTransform();
    const frame = currentFrame();
    const time = frame ? frame.time : 0;

    drawRooms(ctx);
    drawHeatmap(ctx, frame);
    drawHazards(ctx, time);
    drawRoutes(ctx, frame);
    drawWalls(ctx);
    drawDoors(ctx);
    drawExits(ctx);
    drawObstacles(ctx);
    drawAgents(ctx, frame);
    drawLabels(ctx);
    ctx.restore();
  }

  // ---------------------------------------------------------------------------
  // Playback loop + controls
  // ---------------------------------------------------------------------------
  function updatePlayButton() {
    const button = $("playPause");
    button.disabled = state.frames.length < 2;
    button.textContent = state.playing ? "\u275A\u275A" : "\u25B6";
  }

  function updateTimelineUI() {
    const timeline = $("timeline");
    const maxIndex = Math.max(0, state.frames.length - 1);
    timeline.max = String(maxIndex);
    timeline.value = String(clamp(state.frameIndex, 0, maxIndex));
    timeline.disabled = state.frames.length < 2;
    $("resetBtn").disabled = state.frames.length < 2;
    const frame = state.frames[state.frameIndex];
    $("frameLabel").textContent = state.frames.length
      ? `Frame ${fmtInt(clamp(state.frameIndex, 0, maxIndex))} / ${fmtInt(maxIndex)}`
      : "Frame 0 / 0";
    $("timeLabel").textContent = frame ? `t = ${fmt(frame.time, 2)} s` : "t = 0.0 s";
    updatePlayButton();
    updateStageChrome();
    if (frame && frame.counts) {
      const chip = $("chipAgents");
      if (chip && state.mode === "run") {
        chip.textContent = `${fmtInt(frame.counts.active)} active \u00b7 ${fmtInt(frame.counts.evacuated)} out`;
      }
    }
  }

  function playLoop(ts) {
    if (!state.lastTs) state.lastTs = ts;
    const dt = Math.min(0.1, (ts - state.lastTs) / 1000);
    state.lastTs = ts;
    state.animClock += dt;
    if (state.playing && state.frames.length > 1) {
      state.frameAcc += dt * state.speed * BASE_FPS;
      if (state.frameAcc >= 1) {
        const advance = Math.floor(state.frameAcc);
        state.frameAcc -= advance;
        let next = state.frameIndex + advance;
        const maxIndex = state.frames.length - 1;
        if (next >= maxIndex) {
          if (state.runActive) {
            next = maxIndex;
          } else {
            next = 0;
          }
        }
        if (next !== state.frameIndex) {
          state.frameIndex = next;
          updateTimelineUI();
        }
      }
    }
    draw();
    requestAnimationFrame(playLoop);
  }

  // ---------------------------------------------------------------------------
  // Comparison mode
  // ---------------------------------------------------------------------------
  function compareStrategies() {
    return $$("#compareView .check-chip input:checked").map((input) => input.value);
  }

  function strategyMeta(id) {
    return state.strategyMap.get(id) || { label: id, short: id, color: "#37c5e0" };
  }

  async function runComparison() {
    const strategies = compareStrategies();
    if (strategies.length < 2) {
      toast("Select at least two strategies to compare.", true);
      return;
    }
    stopComparePolling();
    switchView("compare");
    const base = readForm();
    state.compare.runs = strategies.map((id) => ({
      strategy: id, meta: strategyMeta(id), id: null, status: "queued",
      progress: 0, error: "", analytics: null, chart: null,
    }));
    renderCompareRuns();
    compareEmptyNode.hidden = true;
    $("compareGrid").innerHTML = "";
    $("compareGrid").appendChild(compareEmptyNode);
    $("compareChartCard").classList.add("hidden");
    $("compareClearButton").disabled = false;
    $("compareRunButton").disabled = true;

    let failures = 0;
    for (const run of state.compare.runs) {
      try {
        const created = await api("/api/runs", {
          method: "POST",
          body: JSON.stringify({ ...base, strategy: run.strategy }),
        });
        run.id = created.id;
        run.status = created.status;
      } catch (error) {
        run.status = "error";
        run.error = error.message;
        failures += 1;
      }
    }
    renderCompareRuns();
    if (failures) toast(`${failures} comparison run(s) failed to start.`, true);
    state.compare.timer = setInterval(pollComparison, STATUS_POLL_MS);
    pollComparison();
  }

  function stopComparePolling() {
    if (state.compare.timer) clearInterval(state.compare.timer);
    state.compare.timer = null;
  }

  async function pollComparison() {
    const runs = state.compare.runs;
    if (!runs.length) return;
    let pending = 0;
    for (const run of runs) {
      if (!run.id) continue;
      if (!["queued", "running"].includes(run.status)) continue;
      pending += 1;
      try {
        const data = await api(`/api/runs/${run.id}`);
        run.status = data.status;
        run.progress = data.progress || 0;
        run.steps = data.step || 0;
        run.maxSteps = data.max_steps || 0;
        run.error = data.error || "";
      } catch (error) {
        run.status = "error";
        run.error = error.message;
      }
    }
    renderCompareRuns();

    const stillActive = runs.some((run) => ["queued", "running"].includes(run.status));
    if (!stillActive) {
      stopComparePolling();
      $("compareRunButton").disabled = false;
      await loadComparisonData();
    }
  }

  async function loadComparisonData() {
    const runs = state.compare.runs;
    await Promise.all(runs.filter((run) => run.id).map(async (run) => {
      try {
        const data = await api(`/api/runs/${run.id}/data`);
        run.analytics = data.analytics && Object.keys(data.analytics).length ? data.analytics : null;
        run.chart = data.chart && data.chart.points && data.chart.points.length ? data.chart : null;
        run.runMeta = data.run_metadata || {};
      } catch (error) {
        run.error = error.message;
      }
    }));
    renderCompareResults();
  }

  function renderCompareRuns() {
    const container = $("compareRuns");
    const allDone = state.compare.runs.length > 0 &&
      state.compare.runs.every((run) => run.status === "done");
    container.classList.toggle("compact", allDone);
    container.innerHTML = state.compare.runs.map((run) => {
      const status = run.status || "queued";
      const progress = Math.round((run.progress || 0) * 100);
      const stepText = run.maxSteps
        ? `step ${fmtInt(run.steps || 0)} / ${fmtInt(run.maxSteps)} \u00b7 ${progress}%`
        : `${progress}%`;
      return `<div class="compare-run">
        <div class="compare-run-top">
          <span class="compare-run-name"><span class="exit-swatch" style="background:${run.meta.color}"></span>${escapeHtml(run.meta.label)}</span>
          <span class="compare-run-status ${status}">${escapeHtml(status)}</span>
        </div>
        <div class="compare-progress"><span style="width:${progress}%"></span></div>
        <div class="compare-run-meta">
          ${run.id ? stepText : (run.error || "starting\u2026")}
        </div>
      </div>`;
    }).join("");
  }

  function compareTable(runs) {
    const columns = [
      { key: "completion", label: "Completion", better: "high", format: (a) => pct(a.completion, 1) },
      { key: "evacuation", label: "Evac. time", better: "low", format: (a) => a.evacuation_time_s !== null ? `${fmt(a.evacuation_time_s, 1)}s` : "n/c" },
      { key: "average", label: "Avg/person", better: "low", format: (a) => `${fmt(a.average_evacuation_time_s, 1)}s` },
      { key: "exposure", label: "Exposure", better: "low", format: (a) => fmt(a.average_hazard_exposure, 3) },
      { key: "congestion", label: "Peak cong.", better: "low", format: (a) => fmt(a.peak_exit_congestion, 1) },
      { key: "trapped", label: "Trapped", better: "low", format: (a) => fmtInt(a.trapped) },
      { key: "throughput", label: "Steps/s", better: "high", format: (a) => fmt(a.throughput_steps_per_s, 1) },
    ];
    const valueFor = (run, key) => {
      const a = run.analytics;
      if (!a) return null;
      if (key === "completion") return a.completion;
      if (key === "evacuation") return a.evacuation_time_s === null ? Infinity : a.evacuation_time_s;
      if (key === "average") return a.average_evacuation_time_s;
      if (key === "exposure") return a.average_hazard_exposure;
      if (key === "congestion") return a.peak_exit_congestion;
      if (key === "trapped") return a.trapped;
      if (key === "throughput") return a.throughput_steps_per_s;
      return null;
    };
    const best = {};
    for (const column of columns) {
      const values = runs.map((run) => valueFor(run, column.key)).filter((v) => v !== null && Number.isFinite(v));
      if (!values.length) continue;
      best[column.key] = column.better === "high" ? Math.max(...values) : Math.min(...values);
    }
    const head = `<tr><th>Strategy</th>${columns.map((c) => `<th>${c.label}</th>`).join("")}</tr>`;
    const rows = runs.map((run) => {
      const a = run.analytics;
      const cells = columns.map((column) => {
        if (!a) return `<td>\u2014</td>`;
        const value = valueFor(run, column.key);
        const isBest = value !== null && Number.isFinite(value) &&
          Math.abs(value - best[column.key]) < 1e-9;
        const isNc = column.key === "evacuation" && a.evacuation_time_s === null;
        const classes = [isBest ? "best" : "", isNc ? "nc" : ""].filter(Boolean).join(" ");
        const title = isNc
          ? ' title="n/c = did not reach 100% evacuation within max steps"'
          : "";
        return `<td class="${classes}"${title}>${column.format(a)}</td>`;
      }).join("");
      return `<tr><td><span class="compare-swatch" style="background:${run.meta.color}"></span>${escapeHtml(run.meta.label)}</td>${cells}</tr>`;
    }).join("");
    return `<table class="compare-table">${head}${rows}</table>`;
  }

  function renderCompareResults() {
    const runs = state.compare.runs.filter((run) => run.analytics);
    const grid = $("compareGrid");
    grid.innerHTML = "";
    if (!runs.length) {
      grid.appendChild(compareEmptyNode);
      compareEmptyNode.hidden = false;
      $("compareChartCard").classList.add("hidden");
      return;
    }
    compareEmptyNode.hidden = true;

    const tableCard = document.createElement("div");
    tableCard.className = "compare-card";
    tableCard.style.gridColumn = "1 / -1";
    tableCard.innerHTML = `<h3>Outcome comparison</h3>
      <div class="sub">Same building, crowd and seed. Green cells mark the best value in each column.</div>
      ${compareTable(runs)}
      <p class="compare-footnote">n/c = did not reach 100% evacuation within max steps.</p>`;
    grid.appendChild(tableCard);

    // The table already lists exposure and congestion, so only the two headline
    // outcomes keep a bar chart. This trims the page without hiding any result.
    const charts = [
      { title: "Completion rate", key: "completion", format: (v) => `${fmt(v * 100, 0)}%`,
        value: (a) => a.completion },
      { title: "Evacuation time", key: "evac", format: (v) => `${fmt(v, 0)}s`,
        value: (a) => a.evacuation_time_s === null ? a.sim_time_s : a.evacuation_time_s },
    ];
    for (const spec of charts) {
      const card = document.createElement("div");
      card.className = "compare-card";
      const canvasId = `compareBar_${spec.key}`;
      const subtitle = spec.key === "completion" ? "Higher is better" : "Lower is better";
      card.innerHTML = `<h3>${spec.title}</h3><div class="sub">${subtitle}</div>
        <canvas class="mini-chart" id="${canvasId}" height="170"></canvas>`;
      grid.appendChild(card);
      const items = runs.map((run) => ({
        label: run.meta.short || run.meta.label,
        short: run.meta.short || run.meta.label,
        color: run.meta.color,
        value: spec.value(run.analytics),
      }));
      drawBarChart($(canvasId), items, {
        minMax: 0,
        format: spec.format,
      });
    }

    const card = $("compareChartCard");
    card.classList.remove("hidden");
    const series = runs.filter((run) => run.chart).map((run) => ({
      name: run.meta.short,
      color: run.meta.color,
      points: run.chart.points.map((p) => [p[0], p[1]]),
      width: 2,
    }));
    drawLineChart($("compareChart"), series, { zeroY: true });
    $("compareChartLegend").textContent = runs.map((run) => run.meta.short).join(" \u00b7 ");
  }

  function clearComparison() {
    stopComparePolling();
    state.compare.runs = [];
    $("compareRuns").innerHTML = "";
    $("compareGrid").innerHTML = "";
    $("compareGrid").appendChild(compareEmptyNode);
    compareEmptyNode.hidden = false;
    $("compareChartCard").classList.add("hidden");
    $("compareClearButton").disabled = true;
    $("compareRunButton").disabled = false;
  }

  // ---------------------------------------------------------------------------
  // View switching
  // ---------------------------------------------------------------------------
  function switchView(viewName) {
    $$("#mainTabs .tab").forEach((tab) => {
      tab.classList.toggle("active", tab.dataset.view === viewName);
    });
    $("simulateView").classList.toggle("hidden", viewName !== "simulate");
    $("compareView").classList.toggle("hidden", viewName !== "compare");
    if (viewName === "simulate") {
      resizeCanvas();
      draw();
    }
  }

  // ---------------------------------------------------------------------------
  // Event wiring
  // ---------------------------------------------------------------------------
  function wireEvents() {
    $$("#mainTabs .tab").forEach((tab) => {
      tab.addEventListener("click", () => switchView(tab.dataset.view));
    });

    $("buildingSelect").addEventListener("change", async () => {
      updateBuildingNote();
      const id = $("buildingSelect").value;
      if (state.runActive) {
        toast("A run is active. The new building applies to the next run.");
        return;
      }
      await selectBuilding(id);
      updateStageChrome();
      updateTimelineUI();
      updateAnalyticsUI();
      draw();
    });
    $("strategySelect").addEventListener("change", updateStrategyNote);
    $("backendSelect").addEventListener("change", updateBackendRows);

    $("crowdRange").addEventListener("input", () => {
      const value = parseInt($("crowdRange").value, 10);
      $("crowdInput").value = value;
      $("crowdValue").textContent = fmtInt(value);
      $("crowdHint").textContent = `${fmtInt(value)} people`;
    });
    $("crowdInput").addEventListener("input", () => {
      const value = clamp(parseInt($("crowdInput").value, 10) || 0, 1, 5000);
      $("crowdValue").textContent = fmtInt(value);
      $("crowdHint").textContent = `${fmtInt(value)} people`;
      $("crowdRange").value = clamp(value, 25, 2000);
    });

    $("runButton").addEventListener("click", startRun);
    $("cancelButton").addEventListener("click", cancelRun);
    $("resetBtn").addEventListener("click", resetPlayback);
    $("logToggle").addEventListener("click", () => {
      const pre = $("runLog");
      const expanded = pre.hidden;
      pre.hidden = !expanded;
      $("logToggle").textContent = expanded ? "Hide Run Log" : "Show Run Log";
      $("logToggle").setAttribute("aria-expanded", String(expanded));
    });
    $("playPause").addEventListener("click", () => {
      state.playing = !state.playing;
      updatePlayButton();
    });
    $("timeline").addEventListener("input", () => {
      state.frameIndex = parseInt($("timeline").value, 10) || 0;
      updateTimelineUI();
    });
    $("speedRange").addEventListener("input", () => {
      state.speed = parseFloat($("speedRange").value) || 1;
      $("speedValue").textContent = `${fmt(state.speed, 2)}\u00d7`;
    });

    const toggleMap = {
      toggleRoutes: "routes", toggleCongestion: "congestion",
      toggleHazards: "hazards", toggleLabels: "labels",
      toggleEvacuated: "evacuated",
    };
    for (const [id, key] of Object.entries(toggleMap)) {
      $(id).addEventListener("change", () => {
        state.toggles[key] = $(id).checked;
        draw();
      });
    }

    $$("#analyticTabs .mini-tab").forEach((tab) => {
      tab.addEventListener("click", () => {
        $$("#analyticTabs .mini-tab").forEach((t) => t.classList.remove("active"));
        tab.classList.add("active");
        $$(".analytic-pane").forEach((pane) => pane.classList.remove("active"));
        $(`pane-${tab.dataset.tab}`).classList.add("active");
        drawAnalyticCharts();
      });
    });

    $("compareRunButton").addEventListener("click", runComparison);
    $("compareClearButton").addEventListener("click", clearComparison);

    window.addEventListener("resize", () => {
      resizeCanvas();
      drawAnalyticCharts();
      if (state.compare.runs.length) renderCompareResults();
    });

    // Redraw mini charts when their panel becomes visible.
    const observer = new ResizeObserver(() => {
      resizeCanvas();
    });
    observer.observe($("canvasWrap"));
  }

  // ---------------------------------------------------------------------------
  // Boot
  // ---------------------------------------------------------------------------
  async function boot() {
    try {
      await api("/api/health");
      setServer(true);
    } catch (error) {
      setServer(false);
      toast("Dashboard server is not responding.", true);
      return;
    }
    try {
      await loadCatalog();
      wireEvents();
      resizeCanvas();
      updateStageChrome();
      updateAnalyticsUI();
      updateTimelineUI();
      requestAnimationFrame(playLoop);
      setInterval(async () => {
        try { await api("/api/health"); setServer(true); }
        catch { setServer(false); }
      }, 6000);
    } catch (error) {
      setServer(false);
      toast(`Startup error: ${error.message}`, true);
      console.error(error);
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", boot);
  } else {
    boot();
  }
})();
