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
    if (!plan.fence) return "No geofence could be drawn around this plan.";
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

  /* What to say about a flight button. Success only if the aircraft reported it. */
  function modeMessage(label, reply) {
    if (reply.confirmed === true) {
      return { tone: "good", text: label + " confirmed by the drone." };
    }
    return {
      tone: "bad",
      text: label + " NOT CONFIRMED: " + (reply.detail || "no answer") +
        ". The drone last reported " + (reply.current || "nothing") +
        ". Be ready to take over with your RC transmitter.",
    };
  }

  return {
    aircraftBanner: aircraftBanner,
    missionFrom: missionFrom,
    uploadProblem: uploadProblem,
    modeMessage: modeMessage,
  };
})();
