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

  return { aircraftBanner: aircraftBanner };
})();
