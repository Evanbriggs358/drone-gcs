/* Aircraft link, pre-flight gating, mission upload, and the live map.
 *
 * The laptop has no wire to the flight controller — everything here travels
 * through the companion computer over WiFi. That link is expected to drop out
 * over the far end of a survey, so a dropout is reported and recovered from
 * rather than treated as a failure. The aircraft is flying the mission itself. */

(function () {
  "use strict";

  const POLL_MS = 2000;          // faster than the 5 s the brief asked for
  const STALE_AFTER_MS = 12000;  // after this, say so plainly
  const MAX_TRACK_POINTS = 5000; // roughly three hours of movement at this rate

  const fly = {
    connected: false,
    lastFix: 0,
    marker: null,
    track: null,
    trackPoints: [],
    timer: null,
    polling: false,
    lastBatteryWarn: null,
    seenMessages: 0,
    staleLevel: 0,
  };

  const el = (id) => document.getElementById(id);

  const TELE_LABELS = ["Mode", "Altitude", "Speed", "Battery", "GPS", "Wind", "Photos", "HDOP"];

  function renderSkeleton() {
    const panel = el("telemetry");
    panel.innerHTML = TELE_LABELS
      .map((k) => `<div class="tele"><span>${k}</span><b>&mdash;</b></div>`)
      .join("");
  }
  renderSkeleton();

  // -- connection ---------------------------------------------------------

  el("btn-connect").addEventListener("click", async () => {
    const url = el("in-companion").value.trim();
    setLink("Connecting…", "muted");
    clearReadiness("The connection was made again.");
    try {
      const response = await fetch("api/companion/connect", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ url: url || null }),
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.detail || "connection failed");

      fly.connected = true;
      if (window.planner) {
        window.planner.flyState = window.planner.flyState || {};
        window.planner.flyState.connected = true;
        window.planner.updateSteps();
      }
      el("in-companion").value = data.url;
      const h = data.health;
      setAircraftBanner(h);
      setLink(
        `Connected to ${data.url} — ${h.camera}, ${h.free_disk_gb} GB free, ` +
        `flight controller ${h.link.connected ? "up" : "DOWN"}.`,
        h.link.connected ? "good" : "warn"
      );
      el("camera-preview-container").classList.remove("hidden");
      startPolling();
    } catch (error) {
      setLink(String(error.message || error), "bad");
    }
  });

  el("btn-disconnect").addEventListener("click", async () => {
    await fetch("api/companion/disconnect", { method: "POST" });
    fly.connected = false;
    if (window.planner) {
      window.planner.flyState = window.planner.flyState || {};
      window.planner.flyState.connected = false;
      window.planner.flyState.missionUploaded = false;
      window.planner.updateSteps();
    }
    stopPolling();
    setLink("Not connected.", "muted");
    setAircraftBanner(null);
    showPhotoState(null);
    el("telemetry").classList.add("skeleton");
    renderSkeleton();
    el("preflight").innerHTML = "";
    fly.readyAt = null;
    latestCheck++;
    showThrottle(null);
    fly.checkedPlan = null;
    updateUpload();
    el("diag-link").innerHTML = '<span class="muted">No data yet</span>';
    el("diag-log").innerHTML = "";
    el("flight-controls").classList.add("hidden");
    stopPreview();
    el("camera-preview-container").classList.add("hidden");
    if (urgent) {
      showMode({ tone: "bad", text: `Disconnected while ${urgent.label} was NOT CONFIRMED. ` +
        "Use your RC transmitter." });
      urgent = null;
    } else {
      showMode(null);
    }
    fly.seenMessages = 0;
    clearAircraft();
  });

  function setLink(text, tone) {
    const node = el("link-status");
    node.textContent = text;
    node.className = `link-status ${tone}`;
  }

  function setAircraftBanner(data) {
    const banner = el("sim-banner");
    const say = data && Rules.aircraftBanner(data);
    banner.classList.toggle("hidden", !say);
    if (!say) return;
    banner.querySelector("b").textContent = say.title;
    banner.querySelector("span").textContent = say.text;
  }

  function showCamera(camera) {
    const banner = el("camera-banner");
    const down = !!camera && !camera.ok;
    banner.classList.toggle("hidden", !down);
    if (down) {
      banner.textContent =
        `CAMERA NOT RESPONDING for ${Math.round(camera.down_s)} s: photos are being missed. ` +
        `Trying to restart it (${camera.problem}). The drone is still flying its mission; ` +
        `whether to carry on or land is your decision.`;
    }
    if (down && !fly.cameraDown) toast("Camera not responding", "bad");
    if (!down && fly.cameraDown) toast("Camera working again", "good");
    fly.cameraDown = down;
  }

  // Called with nothing whenever the Pi has not just answered: an old "Safe to power
  // off" must not stay on the page.
  function showPhotoState(data) {
    const photos = data && (data.session || data.last_session);
    const warning = Rules.photoWarning(photos);
    el("photo-warning").textContent = warning || "";
    el("photo-warning").classList.toggle("hidden", !warning);
    const saving = data && Rules.savingMessage(data.saving, photos, data.vehicle);
    el("saving-banner").textContent = saving ? saving.text : "";
    const urgent = !!(saving && saving.urgent);
    if (urgent && !fly.cardSlow) toast(saving.text, "bad");
    if (data) fly.cardSlow = urgent;
    el("saving-banner").className = `saving-banner ${saving ? saving.tone : "hidden"}`;
  }

  function showThrottle(vehicle) {
    const warning = vehicle && Rules.throttleWarning(vehicle);
    const node = el("throttle-warning");
    node.textContent = warning || "";
    node.classList.toggle("hidden", !warning);
    const paused = vehicle && Rules.pausedMessage(vehicle);
    el("paused-banner").textContent = paused || "";
    el("paused-banner").classList.toggle("hidden", !paused);
  }

  // What to show for photos, counting every folder of a flight split by a restart.
  function photoCount(s) {
    if (!s) return "—";
    const missed = s.flight_missed ? ` (${s.flight_missed} missed)` : "";
    const split = s.part > 1 ? ` · one flight in ${s.part} folders` : "";
    return `${s.flight_captured}${missed}${split}`;
  }

  // -- telemetry polling --------------------------------------------------

  function startPolling() {
    stopPolling();
    showPhotoState(null);
    poll();
    fly.timer = setInterval(poll, POLL_MS);
  }

  function stopPolling() {
    if (fly.timer) clearInterval(fly.timer);
    fly.timer = null;
    fly.connection = (fly.connection || 0) + 1;
  }

  async function poll() {
    // A slow or hanging request must not let the next tick start another. On a
    // degraded link requests take longer than the interval, and without this
    // they pile up until the browser is doing nothing else.
    // First: a laptop that slept still shows what was true before.
    if (Date.now() - (fly.lastFix || 0) > STALE_AFTER_MS) showPhotoState(null);
    if (fly.polling) return;
    fly.polling = true;
    const connection = fly.connection, asked = Date.now();

    let data;
    try {
      data = await (await fetch("api/companion/status")).json();
    } catch {
      data = null;
    } finally {
      fly.polling = false;
    }
    // Disconnected, or connected to something else, while this was on its way.
    if (connection !== fly.connection) return;
    // An answer that slept along with the laptop says nothing about now.
    if (!data || Date.now() - asked > STALE_AFTER_MS) return showStale();

    if (!data.connected) return showStale(data.error, data.reconnecting);

    fly.lastFix = Date.now();
    fly.staleLevel = 0;
    setAircraftBanner(data);
    showTelemetry(data);
    showCamera(data.camera);
    showPhotoState(data);
    showThrottle(data.vehicle);
    showUrgentElsewhere(data.urgent);
    fly.armed = data.vehicle.armed;
    if (data.link && data.link.connected) fly.lastHeard = Date.now();  // from the drone itself
    if (fly.armed) checkReadiness();
    updateDiagnostics(data);
    updateAircraft(data.vehicle);
    updateFlightControls(data.vehicle.mode);
  }

  function showStale(detail, reconnecting) {
    showPhotoState(null);
    const age = fly.lastFix ? (Date.now() - fly.lastFix) / 1000 : null;
    if (age === null || age * 1000 > STALE_AFTER_MS) {
      const suffix = reconnecting
        ? " Reconnecting…"
        : " The aircraft is flying the mission from its own memory and will return on its own.";
      setLink(
        `Link lost${age != null ? " (" + Math.round(age) + "s)" : ""}${detail ? " — " + detail : ""}.${suffix}`,
        age != null && age > 60 ? "bad" : "warn"
      );

      if (age != null && age > 15 && fly.staleLevel < 1) {
        fly.staleLevel = 1;
        toast("No telemetry for 15 seconds — link may be down", "warn");
      }
      if (age != null && age > 60 && fly.staleLevel < 2) {
        fly.staleLevel = 2;
        toast("No telemetry for 60 seconds — consider RTL", "bad");
      }
    }
  }

  function batteryGauge(pct, voltage) {
    if (pct == null && voltage == null) return "—";
    const level = pct != null ? pct : null;
    const tone = level == null ? "muted" : level > 40 ? "good" : level > 20 ? "warn" : "bad";
    const fill = level != null ? Math.max(0, Math.min(100, level)) : 0;
    const vStr = voltage != null ? voltage.toFixed(1) + " V" : "";
    const pStr = level != null ? level + "%" : "";
    const label = [pStr, vStr].filter(Boolean).join(" · ");
    return `<span class="batt-gauge"><span class="batt-shell"><span class="batt-fill ${tone}" style="width:${fill}%"></span></span></span>${label}`;
  }

  function checkBatteryWarning(v) {
    const pct = v.battery_remaining_pct;
    if (pct == null) return;
    if (pct <= 15 && fly.lastBatteryWarn !== "critical") {
      fly.lastBatteryWarn = "critical";
      toast("BATTERY CRITICAL — " + pct + "% — LAND NOW", "bad");
    } else if (pct <= 30 && pct > 15 && fly.lastBatteryWarn == null) {
      fly.lastBatteryWarn = "low";
      toast("Battery low — " + pct + "% remaining", "warn");
    } else if (pct > 40) {
      fly.lastBatteryWarn = null;
    }
  }

  function showTelemetry(data) {
    const v = data.vehicle;
    // After landing the session closes; keep showing its totals and failures.
    const s = data.session || data.last_session;
    const panel = el("telemetry");
    panel.classList.remove("skeleton");

    checkBatteryWarning(v);

    const cells = [
      ["Mode", v.mode + (v.armed ? " · ARMED" : "")],
      ["Altitude", v.relative_alt_m == null ? "—" : `${v.relative_alt_m.toFixed(1)} m`],
      ["Speed", v.ground_speed_ms == null ? "—" : `${v.ground_speed_ms.toFixed(1)} m/s`],
      ["Battery", batteryGauge(v.battery_remaining_pct, v.battery_v)],
      ["GPS", `${v.gps_fix} · ${v.satellites} sats`],
      ["Wind", v.wind_speed_ms != null ? `${v.wind_speed_ms.toFixed(1)} m/s` : "—"],
      ["Photos", photoCount(s) +
        (data.saving && data.saving.waiting ? ` · ${data.saving.waiting} waiting` : "")],
      ["HDOP", v.hdop == null ? "—" : v.hdop.toFixed(1)],
    ];

    panel.innerHTML = cells
      .map(([k, val]) => `<div class="tele"><span>${k}</span><b>${val}</b></div>`)
      .join("");
  }

  function updateDiagnostics(data) {
    const v = data.vehicle;
    const link = el("diag-link");
    const log = el("diag-log");

    const current = v.battery_current_a != null ? v.battery_current_a.toFixed(1) + " A" : "—";
    const pct = v.battery_remaining_pct != null ? v.battery_remaining_pct + "%" : "—";
    const voltage = v.battery_v != null ? v.battery_v.toFixed(2) + " V" : "—";
    link.innerHTML =
      `<b>Power</b> ${voltage} · ${current} · ${pct}` +
      (v.hdop != null ? ` &nbsp; <b>HDOP</b> ${v.hdop.toFixed(2)}` : "") +
      (data.session ? ` &nbsp; <b>Session</b> ${data.session.elapsed_s}s` : "");

    const messages = v.messages || [];
    if (messages.length > fly.seenMessages) {
      const newMsgs = messages.slice(fly.seenMessages);
      for (const msg of newMsgs) {
        const div = document.createElement("div");
        const lower = msg.toLowerCase();
        div.className = "msg" + (lower.includes("error") || lower.includes("fail") ? " err"
          : lower.includes("warn") || lower.includes("bad") ? " warn" : "");
        div.textContent = msg;
        log.appendChild(div);
      }
      log.scrollTop = log.scrollHeight;
      fly.seenMessages = messages.length;
    }
  }

  // -- live map -----------------------------------------------------------

  function updateAircraft(v) {
    if (v.lat == null || v.lon == null) return;
    const map = window.planner.map;
    const position = [v.lat, v.lon];

    if (!fly.marker) {
      fly.marker = L.marker(position, {
        // The arrow lives in a child element. Leaflet owns the marker's own
        // transform for positioning, so rotating that fights it — and writing
        // to it repeatedly appends rather than replaces, which grows the style
        // string without limit until the renderer stalls.
        icon: L.divIcon({
          className: "aircraft",
          html: '<div class="aircraft-arrow"></div>',
          iconSize: [18, 18],
          iconAnchor: [9, 9],
        }),
        zIndexOffset: 2000,
      }).addTo(map);
      fly.track = L.polyline([], { color: "#3fb950", weight: 2 }).addTo(map);
      map.setView(position, Math.max(map.getZoom(), 17));
    }

    fly.marker.setLatLng(position);
    if (v.heading_deg != null) {
      const arrow = fly.marker.getElement()?.querySelector(".aircraft-arrow");
      if (arrow) arrow.style.transform = `rotate(${v.heading_deg}deg)`;
    }

    // Only record real movement, so a stationary aircraft does not accumulate
    // thousands of identical points.
    const last = fly.trackPoints[fly.trackPoints.length - 1];
    if (!last || Math.abs(last[0] - v.lat) > 1e-6 || Math.abs(last[1] - v.lon) > 1e-6) {
      fly.trackPoints.push(position);
      // Bound the track. A long survey would otherwise grow it without limit,
      // and redrawing a polyline of many thousands of points every couple of
      // seconds gets expensive.
      if (fly.trackPoints.length > MAX_TRACK_POINTS) {
        fly.trackPoints.splice(0, fly.trackPoints.length - MAX_TRACK_POINTS);
      }
      fly.track.setLatLngs(fly.trackPoints);
    }
  }

  function clearAircraft() {
    const map = window.planner.map;
    if (fly.marker) map.removeLayer(fly.marker);
    if (fly.track) map.removeLayer(fly.track);
    fly.marker = fly.track = null;
    fly.trackPoints = [];
  }

  // -- flight controls ----------------------------------------------------

  let latestMode = 0;
  let urgent = null;  // the Land or Return still being sent, if any

  // Land and Return: kept up until the drone confirms, across WiFi dropouts. The Pi does
  // the same on its side, so one that has reached it no longer needs this page.
  async function sendUrgent(mode, label) {
    if (urgent && urgent.mode === mode) return;
    const order = urgent = { mode, label, id: String(Math.random()).slice(2), since: performance.now() };
    ++latestMode;  // a Pause or Resume still waiting has been overtaken
    let result = null;
    showMode({ tone: "warn", text: `${label} sent. Waiting for the drone…` });
    while (urgent === order) {
      let status = null, reply = {};
      try {
        const response = await fetch("api/companion/mode", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ mode, press: order.id, ago_s: (performance.now() - order.since) / 1000 }),
        });
        reply = await response.json();
        status = response.status;
      } catch { /* the server could not be reached: keep trying */ }
      if (urgent !== order) return;  // the other one was pressed instead
      const why = reply.detail || "no answer";
      if (Rules.urgentFinished(status, reply)) {
        result = status === 200 ? Rules.modeMessage(label, reply)
          : { tone: "bad", text: `${label} FAILED: ${why}` };
        break;
      }
      const seconds = Math.round((performance.now() - order.since) / 1000);
      showMode({
        tone: "bad",
        text: `${label} NOT CONFIRMED after ${seconds} s: ${why}. Still trying.`,
      });
      await new Promise((done) => setTimeout(done, 500));
    }
    if (urgent !== order) return;
    urgent = null;
    showMode(result);
    toast(result.text, result.tone);
  }

  // A Land or Return the Pi is still sending, which this page did not start.
  let elsewhere = false;

  function showUrgentElsewhere(order) {
    if (urgent) { elsewhere = false; return; }
    const say = Rules.urgentElsewhere(order, elsewhere);
    if (!say) return;
    elsewhere = order.state === "sending";
    showMode(say);
  }

  // Until it reaches the Pi, only this page knows about it.
  window.addEventListener("beforeunload", (event) => {
    if (urgent) event.preventDefault();
  });

  async function sendMode(mode, label) {
    if (urgent) {
      toast(`${label} not sent: ${urgent.label} is still being sent.`, "bad");
      return;
    }
    const thisOne = ++latestMode;
    let result;
    showMode({ tone: "warn", text: `${label} sent. Waiting for the drone…` });
    try {
      const response = await fetch("api/companion/mode", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ mode }),
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.detail || "it could not be sent");
      result = Rules.modeMessage(label, data);
    } catch (error) {
      result = Rules.modeFailed(label, error.message || error);
    }
    if (thisOne !== latestMode) return;  // a newer button has taken over
    showMode(result);
    toast(result.text, result.tone);
  }

  // Stays on screen, unlike a toast: a landing that did not start must not be missed.
  function showMode(message) {
    const node = el("mode-result");
    node.textContent = message ? message.text : "";
    node.className = `link-status ${message ? message.tone : ""}`;
  }

  el("btn-fc-pause").addEventListener("click", () => sendMode("BRAKE", "Pause"));
  el("btn-fc-resume").addEventListener("click", () => sendMode("AUTO", "Resume"));
  el("btn-fc-rtl").addEventListener("click", () => sendUrgent("RTL", "Return"));
  el("btn-fc-land").addEventListener("click", () => sendUrgent("LAND", "Land"));

  function updateFlightControls(mode) {
    var panel = el("flight-controls");
    if (!fly.connected) { panel.classList.add("hidden"); return; }
    panel.classList.remove("hidden");

    var map = { BRAKE: "btn-fc-pause", AUTO: "btn-fc-resume", RTL: "btn-fc-rtl", LAND: "btn-fc-land" };
    document.querySelectorAll(".fc-btn.pause,.fc-btn.resume,.fc-btn.rtl,.fc-btn.land").forEach(function (btn) { btn.classList.remove("active-mode"); });
    var active = map[mode];
    if (active) el(active).classList.add("active-mode");
  }

  // -- camera preview -----------------------------------------------------

  let preview = 0;  // counts up, so a frame asked for before Stop is ignored

  el("btn-preview-start").addEventListener("click", function () {
    el("btn-preview-start").classList.add("hidden");
    el("btn-preview-stop").classList.remove("hidden");
    pollPreview(++preview);
  });

  el("btn-preview-stop").addEventListener("click", stopPreview);

  function stopPreview() {
    preview++;
    el("btn-preview-stop").classList.add("hidden");
    el("btn-preview-start").classList.remove("hidden");
    el("camera-preview").classList.add("hidden");
    el("preview-message").textContent = "";
  }

  // One frame at a time. Asking again before the last one arrived would pile requests
  // up on a slow link, and could hold up Pause, Return and Land.
  async function pollPreview(run) {
    let picture = null, message = "";
    try {
      const response = await fetch("api/companion/preview", { cache: "no-store" });
      if (response.ok) picture = await response.blob();
      else message = (await response.json()).detail || "No preview.";
    } catch {
      message = "No preview: could not reach the server.";
    }
    if (run !== preview) return;

    const image = el("camera-preview");
    if (picture) {
      const old = image.src;
      image.src = URL.createObjectURL(picture);
      if (old) URL.revokeObjectURL(old);
    }
    image.classList.toggle("hidden", !picture);
    el("preview-message").textContent = message;
    setTimeout(() => { if (run === preview) pollPreview(run); }, 1000);
  }

  // -- pre-flight ---------------------------------------------------------

  el("btn-preflight").addEventListener("click", runPreflight);

  let latestCheck = 0;

  // "Ready to arm" describes one moment, so take it away once it may no longer be true.
  function checkReadiness() {
    if (!fly.readyAt) return;
    const why = Rules.readinessExpired(fly.readyAt, Date.now(), fly.lastHeard || 0, fly.armed);
    if (!why) return;
    fly.readyAt = null;
    el("preflight").innerHTML = '<p class="check warn"><b>Pre-flight result cleared</b>' +
      `<span>${why} Run the checks again before you arm.</span></p>`;
  }
  setInterval(checkReadiness, 1000);

  function clearReadiness(why) {
    latestCheck++;  // also drops a check that is still running
    fly.readyAt = null;
    if (el("preflight").textContent.trim()) {
      el("preflight").innerHTML = '<p class="check warn"><b>Pre-flight result cleared</b>' +
        `<span>${why} Run the checks again before you arm.</span></p>`;
    }
  }

  async function runPreflight() {
    const thisCheck = ++latestCheck;
    fly.everChecked = true;
    fly.readyAt = null;
    const started = Date.now();
    const plan = window.planner.lastPlan;
    const photos = plan ? plan.stats.photo_count : 0;
    const panel = el("preflight");
    panel.innerHTML = '<p class="muted">Checking…</p>';
    fly.checkedPlan = null;
    updateUpload();

    let report;
    try {
      const response = await fetch("api/companion/preflight", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ plan: Rules.missionFrom(plan), estimated_photos: photos }),
      });
      report = await response.json();
      if (thisCheck !== latestCheck) return;  // a newer check has replaced this one
      if (!response.ok) throw new Error(report.detail || "check failed");
    } catch (error) {
      if (thisCheck !== latestCheck) return;
      panel.innerHTML = `<p class="check bad">${error.message || error}</p>`;
      return;
    }

    setAircraftBanner(report);

    panel.innerHTML =
      `<p class="preflight-summary ${report.ready_to_arm ? "good" : "bad"}">
         ${report.summary}
       </p>` +
      report.checks
        .map(
          (c) => `<div class="check ${c.passed ? "good" : c.blocking ? "bad" : "warn"}">
            <b>${c.name}</b><span>${c.detail}</span></div>`
        )
        .join("");

    // Only "ready" goes out of date. What was wrong stays until it is checked again.
    fly.readyAt = report.ready_to_arm ? started : null;

    // Upload is gated on the plan existing, not on the checklist passing: a
    // mission can legitimately be loaded before GPS has settled. Arming is what
    // the checklist actually guards, and that happens on the aircraft.
    fly.checkedPlan = plan;
    updateUpload();
  }

  function uploadProblem() {
    return Rules.uploadProblem(
      window.planner.lastPlan, window.planner.currentRequest(), fly.checkedPlan
    );
  }

  function updateUpload() {
    el("btn-upload").disabled = !!uploadProblem();
  }

  // Anything that changes the plan means checking again before it can be uploaded.
  document.addEventListener("planchange", () => {
    fly.checkedPlan = null;
    latestCheck++;  // a check still running was about the old plan
    updateUpload();
    if (!fly.everChecked) return;
    fly.readyAt = null;
    el("preflight").innerHTML = '<p class="check warn"><b>The plan has changed</b><span>' +
      "Look at the new plan on the map, then run the pre-flight checks again. " +
      "Upload is off until then.</span></p>";
    el("upload-result").innerHTML = "";
    if (window.planner.flyState) window.planner.flyState.missionUploaded = false;
    window.planner.updateSteps();
  });

  // -- mission upload -----------------------------------------------------

  el("btn-upload").addEventListener("click", async () => {
    const plan = window.planner.lastPlan;
    const result = el("upload-result");
    const problem = uploadProblem();
    if (problem) {
      updateUpload();
      result.innerHTML = `<p class="check bad"><b>Not uploaded</b><span>${problem}</span></p>`;
      return;
    }
    const mission = Rules.missionFrom(plan);
    result.innerHTML = '<p class="muted">Uploading and verifying…</p>';
    clearReadiness("The mission on the drone is being replaced.");

    try {
      const response = await fetch("api/companion/mission", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(mission),
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.detail || "upload failed");
      if (window.planner.lastPlan !== plan) {
        result.innerHTML = `<p class="check bad"><b>The plan changed during the upload</b>
          <span>The drone holds the earlier one. Check and upload again.</span></p>`;
        return;
      }

      const fence = data.fence
        ? data.fence.enabled
          ? `<p class="check good"><b>Geofence active</b><span>${data.fence.vertices}
             corners, exactly as drawn on the map, ceiling
             ${data.fence.max_altitude_m} m. The autopilot enforces this itself —
             no link required.</span></p>`
          : `<p class="check warn"><b>Fence stored but not fully enabled</b>
             <span>Unconfirmed: ${data.fence.unconfirmed_parameters.join(", ")}.
             Check these on the aircraft before flying.</span></p>`
        : `<p class="check warn"><b>No geofence</b><span>The mission was uploaded
           without a boundary.</span></p>`;

      // The mission carries the speed, but Pause then Resume drops back to the
      // aircraft's own setting, so that has to match too.
      const settings = data.failsafes || {};
      const confirmed = (name) => settings.set && !settings.unconfirmed.includes(name);
      const speed = (confirmed("WP_SPD") ? "" :
        `<p class="check warn"><b>Speed after Pause and Resume not confirmed</b>
         <span>The aircraft may fly faster than planned after resuming. Check that
         WP_SPD is ${data.ground_speed_ms} before flying.</span></p>`) +
        (confirmed("RTL_SPEED_MS") ? "" :
        `<p class="check warn"><b>Return speed not confirmed</b>
         <span>The aircraft may return home at survey speed, even on a low battery.
         Check RTL_SPEED_MS before flying.</span></p>`) +
        (confirmed("BATT_LOW_VOLT") && confirmed("BATT_CRT_VOLT") ? "" :
        `<p class="check warn"><b>Battery limits not confirmed</b>
         <span>The aircraft may not come home in time on a low battery. Check BATT_LOW_VOLT
         and BATT_CRT_VOLT before flying.</span></p>`);

      result.innerHTML = `<p class="check good"><b>Mission uploaded</b>
        <span>${data.items} items, verified by readback. At ${mission.altitude_m} m, camera
        every ${data.trigger_distance_m} m, flying at ${data.ground_speed_ms} m/s.</span></p>`
        + speed + fence;
      if (window.planner) {
        window.planner.flyState = window.planner.flyState || {};
        window.planner.flyState.missionUploaded = true;
        window.planner.updateSteps();
      }
      runPreflight();  // the result on screen was from before this upload
    } catch (error) {
      result.innerHTML = `<p class="check bad"><b>Upload failed</b>
        <span>${error.message || error}</span></p>`;
    }
  });
  // -- post-flight: offload -------------------------------------------------

  el("btn-offload").addEventListener("click", async () => {
    if (!fly.connected) { toast("Connect to the companion first.", "warn"); return; }

    try {
      const r = await fetch("api/companion/status");
      const status = await r.json();
      if (!status.connected) { toast("Companion not connected.", "warn"); return; }
    } catch { toast("Could not reach the server.", "bad"); return; }

    const sessionName = prompt("Flight to download (leave blank for the latest):");
    if (sessionName === null) return;

    const body = { session: sessionName.trim() };
    const panel = el("offload-status");
    panel.innerHTML = '<span>Starting offload&hellip;</span>';
    el("btn-offload").disabled = true;

    try {
      const r = await fetch("api/offload", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      if (!r.ok) {
        const err = await r.json();
        throw new Error(err.detail || "offload failed");
      }
      pollOffload(panel);
    } catch (e) {
      panel.innerHTML = `<span style="color:var(--bad)">${e.message}</span>`;
      el("btn-offload").disabled = false;
    }
  });

  function pollOffload(panel) {
    const poll = async () => {
      try {
        const r = await fetch("api/offload/status");
        const s = await r.json();
        if (s.running) {
          const pct = s.total ? Math.round((s.downloaded + s.skipped) / s.total * 100) : 0;
          panel.innerHTML = `<span>Offloading: ${s.downloaded + s.skipped}/${s.total} photos (${pct}%)</span>` +
            `<div class="bar"><div style="width:${pct}%"></div></div>`;
          setTimeout(poll, 1000);
        } else if (s.error) {
          panel.innerHTML = `<span style="color:var(--bad)">Offload failed: ${s.error}</span>`;
          el("btn-offload").disabled = false;
          toast("Offload failed.", "bad");
        } else {
          const tone = s.complete ? "good" : "bad";
          panel.innerHTML = `<span style="color:var(--${tone})">${s.summary || "Offload complete."}</span>`;
          el("btn-offload").disabled = false;
          toast(s.complete ? "Photo offload complete." : "Offload finished with problems.", tone);
        }
      } catch {
        panel.innerHTML = '<span style="color:var(--bad)">Lost connection during offload.</span>';
        el("btn-offload").disabled = false;
      }
    };
    poll();
  }

  // -- post-flight: reconstruct ---------------------------------------------

  el("btn-reconstruct").addEventListener("click", async () => {
    const projectName = prompt("Project name to reconstruct:");
    if (!projectName) return;

    const panel = el("reconstruct-status");
    panel.innerHTML = '<span>Starting reconstruction&hellip;</span>';
    el("btn-reconstruct").disabled = true;

    try {
      const r = await fetch("api/reconstruct", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ project: projectName }),
      });
      if (!r.ok) {
        const err = await r.json();
        throw new Error(err.detail || "reconstruction failed");
      }
      pollReconstruct(panel);
    } catch (e) {
      panel.innerHTML = `<span style="color:var(--bad)">${e.message}</span>`;
      el("btn-reconstruct").disabled = false;
    }
  });

  function pollReconstruct(panel) {
    const poll = async () => {
      try {
        const r = await fetch("api/reconstruct/status");
        const s = await r.json();
        if (s.running) {
          panel.innerHTML = `<span>${s.description || "Processing"}  (${s.percent}%)</span>` +
            `<div class="bar"><div style="width:${s.percent}%"></div></div>`;
          setTimeout(poll, 2000);
        } else if (s.error) {
          panel.innerHTML = `<span style="color:var(--bad)">Reconstruction failed: ${s.error}</span>`;
          el("btn-reconstruct").disabled = false;
          toast("Reconstruction failed.", "bad");
        } else if (s.complete) {
          panel.innerHTML = `<span style="color:var(--good)">Reconstruction complete.</span>`;
          el("btn-reconstruct").disabled = false;
          toast("Reconstruction complete.", "good");
        } else {
          panel.innerHTML = '';
          el("btn-reconstruct").disabled = false;
        }
      } catch {
        panel.innerHTML = '<span style="color:var(--bad)">Lost connection.</span>';
        el("btn-reconstruct").disabled = false;
      }
    };
    poll();
  }
})();
