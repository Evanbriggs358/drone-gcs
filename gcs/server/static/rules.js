/* Decisions the page makes, kept apart from the page itself so they can be tested. */

var Rules = (function () {
  "use strict";

  /* What to say about whether this is a real drone, or null for nothing.
   * Anything but a clear answer counts as unknown, including an older Pi service
   * that does not report it. */
  function aircraftBanner(data) {
    var fakeCamera = data.camera_is_fake
      ? " The camera is simulated too, so no real photos will be taken." : "";
    if (data.aircraft === "simulator") {
      return {
        title: "SIMULATION — THIS IS NOT A REAL AIRCRAFT.",
        text: "Every reading below describes a simulation." + fakeCamera,
      };
    }
    if (data.aircraft !== "real") {
      return {
        title: "UNKNOWN — REAL DRONE OR SIMULATOR?",
        text: "The flight controller has not said which it is. Treat it as real and keep " +
          "clear of the propellers, but do not trust the readings below." + fakeCamera,
      };
    }
    if (data.camera_is_fake) {
      return {
        title: "SIMULATED CAMERA.",
        text: "The aircraft is real, but no real photos will be taken.",
      };
    }
    return null;
  }

  /* The mission for a plan, using only what that plan was made from. The sliders are
   * never read here: they may have moved since. */
  function missionFrom(plan) {
    if (!plan) return null;
    var made = plan.request;
    return {
      waypoints: plan.waypoints,
      altitude_m: made.altitude_m,
      trigger_distance_m: plan.stats.photo_spacing_m,
      ground_speed_ms: made.ground_speed_ms,
      home: plan.waypoints[0],
      // The very fence on the map, so the Pi has nothing to work out for itself.
      boundary: plan.fence && plan.fence.vertices,
      fence_max_altitude_m: plan.fence && plan.fence.max_altitude_m,
    };
  }

  /* Why this plan must not be uploaded, or null. `settings` is what the page says now
   * and `checked` the plan that the last pre-flight check was about. */
  function uploadProblem(plan, settings, checked) {
    if (!plan) return "There is no up-to-date plan on the map.";
    if (JSON.stringify(comparable(plan.request)) !== JSON.stringify(comparable(settings))) {
      return "The settings have changed since this plan was made.";
    }
    if (!plan.waypoints.length) return "This area is too small to survey at this speed.";
    if (!plan.fence) return "No geofence could be drawn around this plan.";
    if (!plan.fence.encloses_flight) return "The flight does not fit safely inside the fence.";
    if (plan !== checked) {
      return "This plan has not been checked yet. Run the pre-flight checks.";
    }
    return null;
  }

  function comparable(request) {
    var copy = Object.assign({}, request);
    // With auto-align on, planning moves this slider itself.
    if (copy.auto_heading) delete copy.heading_deg;
    return copy;
  }

  // Pause is BRAKE, which ignores the sticks. The flight controller only acts when the
  // switch moves, so one that is already on Loiter does nothing.
  var TAKE_OVER = "centre the throttle, then move the mode switch to Loiter. If it is " +
    "already on Loiter, move it off and back";

  /* What to show for as long as the drone is paused, or null. */
  function pausedMessage(vehicle) {
    if (!vehicle.armed || vehicle.mode !== "BRAKE") return null;
    return "PAUSED: the sticks do nothing. To take over, " + TAKE_OVER + ".";
  }

  /* The drone climbs or sinks with the throttle stick in LOITER, which is where the pilot
   * takes over. Null when there is nothing to say. */
  function throttleWarning(vehicle) {
    if (!vehicle.armed || !vehicle.airborne || vehicle.throttle === "centred") return null;
    var moving = vehicle.throttle === "low" ? "sink" : "climb";
    if (vehicle.throttle !== "low" && vehicle.throttle !== "high") {
      if (["AUTO", "LOITER", "RTL", "BRAKE"].indexOf(vehicle.mode) < 0) return null;
      return "Cannot tell where the throttle stick is. Centre it, or the drone may climb or " +
        "sink in Loiter.";
    }
    if (vehicle.mode === "LOITER") {
      return "THROTTLE NOT CENTRED: the drone will " + moving + ". Centre the stick to hold height.";
    }
    if (["AUTO", "RTL", "BRAKE"].indexOf(vehicle.mode) >= 0) {
      return "THROTTLE NOT CENTRED: the drone will " + moving + " once you switch to Loiter. " +
        "Centre the stick now.";
    }
    return null;
  }

  /* Why a pre-flight result can no longer be trusted, or null. */
  function readinessExpired(checkedAt, now, lastHeard, armed) {
    if (armed) return "The drone has been armed since these checks.";
    if (now - Math.max(lastHeard, checkedAt) > 12000) return "The drone has not been heard from since.";
    if (now - checkedAt > 120000) return "These checks are more than 2 minutes old.";
    return null;
  }

  /* Land and Return are asked about again until this says they are finished. `status` is
   * null if the server could not be reached at all. */
  function urgentFinished(status, reply) {
    if (status === 200) return reply.confirmed === true || reply.sending !== true;
    return status === 409 || status === 400 || status === 422;
  }

  /* What to say about a Land or Return this page did not press itself, or was reloaded
   * during. `shown` is the last thing said about it, so each is said only once. */
  function urgentElsewhere(order, shown) {
    if (!order || (order.state !== "sending" && !shown)) return null;
    if (order.state === "sending") {
      return { tone: "bad", text: order.label + " NOT CONFIRMED yet" +
        (order.detail ? ": " + order.detail : "") + ". The Pi is still sending it." };
    }
    if (order.state === "confirmed") {
      return { tone: "good", text: order.label + " confirmed by the drone." };
    }
    return { tone: "bad", text: order.label + " STOPPED: " + order.detail + "." };
  }

  /* What to say about a flight button. Success only if the aircraft reported it. */
  function modeMessage(label, reply) {
    if (reply.confirmed === true) {
      return { tone: "good", text: label + " confirmed by the drone." };
    }
    if (label === "Pause") {
      return modeFailed(label, (reply.detail || "no answer") + ". The drone last reported " +
        (reply.current || "nothing"));
    }
    return {
      tone: "bad",
      text: label + " NOT CONFIRMED: " + (reply.detail || "no answer") +
        ". The drone last reported " + (reply.current || "nothing") +
        ". Be ready to take over with your RC transmitter.",
    };
  }

  /* A Pause or Resume that did not happen. Loiter needs GPS just as Pause does, so it may
   * be refused for the same reason. */
  function modeFailed(label, why) {
    return {
      tone: "bad",
      text: label + " FAILED: " + why + ". Use your RC transmitter" + (label === "Pause" ?
        " now: " + TAKE_OVER + ". If Loiter does not hold it, switch to AltHold. Stabilize is the last resort." :
        "."),
    };
  }

  /* What to say about photos not yet on the Pi's card, or null. `photos` is the current or
   * last session. "Safe to power off" appears only when the Pi itself says so: silence,
   * an older Pi service or a lost link must never look like it. */
  var MANY_WAITING = 10;

  function savingMessage(saving, photos, vehicle) {
    if (!saving || !saving.power_off) return null;
    var state = saving.power_off.state, waiting = saving.waiting;
    // Counted since the Pi started, so a new session cannot hide what was lost.
    var lost = "";
    if (saving.unsaved) lost = " " + count(saving.unsaved) + " could NOT be saved";
    if (saving.failed_writes) {
      lost += (lost ? ", and " : " ") + "the photo records are INCOMPLETE";
    }
    if (lost) lost += ": " + saving.last_error + ".";
    if (waiting > MANY_WAITING) {
      // Only ever advice: the page never changes the drone's mode by itself.
      var advice = " Do not power off.";
      if (vehicle && vehicle.armed) {
        advice = ["RTL", "LAND"].indexOf(vehicle.mode) >= 0
          ? " It is already on its way down. Do not power off after landing until this clears."
          : " Press Return to bring the drone back before photos are missed.";
      }
      return { tone: "bad", urgent: true, text: "THE CARD CAN'T KEEP UP: " + count(waiting) +
        " waiting to be saved." + advice + lost };
    }
    if (state === "saving" && waiting) {
      return { tone: lost ? "bad" : "info", text: "DO NOT POWER OFF THE PI: " +
        count(waiting) + " waiting to be saved." + lost };
    }
    if (!lost && !photos) return null;
    if (state === "armed" || state === "recording") {
      return lost ? { tone: "bad", text: lost.trim() } : null;
    }
    if (state === "safe") {
      return { tone: lost ? "bad" : "good",
        text: "Safe to power off." + (lost || " Every photo is saved.") };
    }
    if (state === "saving") {
      return { tone: lost ? "bad" : "info",
        text: "DO NOT POWER OFF THE PI: it is still finishing." + lost };
    }
    return { tone: lost ? "bad" : "info",
      text: "Do not power off yet: " + saving.power_off.detail + "." + lost };
  }

  function count(n) {
    return n + (n === 1 ? " photo" : " photos");
  }

  var PHOTO_PROBLEMS = {
    dark: ["TOO DARK", "The camera is at its limit, so wait for more light"],
    bright: ["TOO BRIGHT", "Parts may be pure white, with nothing to match"],
    blurry: ["TOO BLURRED for the planned speed", "Fly slower or higher, or wait for more light"],
  };

  /* What to say if photos are coming out badly, or null. */
  function photoWarning(photos) {
    var found = ((photos && photos.quality) || []).filter(function (q) {
      return PHOTO_PROBLEMS[q.kind];
    });
    if (!found.length) return null;
    return found.map(function (q) {
      var words = PHOTO_PROBLEMS[q.kind];
      return "PHOTOS " + words[0] + ": " + q.recent + " of the last " + q.recent_of + ", " +
        q.total + " of " + q.checked + " this flight. " + words[1] + ".";
    }).join(" ");
  }

  return {
    savingMessage: savingMessage,
    photoWarning: photoWarning,
    aircraftBanner: aircraftBanner,
    missionFrom: missionFrom,
    uploadProblem: uploadProblem,
    modeMessage: modeMessage,
    modeFailed: modeFailed,
    pausedMessage: pausedMessage,
    throttleWarning: throttleWarning,
    readinessExpired: readinessExpired,
    urgentFinished: urgentFinished,
    urgentElsewhere: urgentElsewhere,
  };
})();
