// What one browser tab asks the gateway to send it, per page. Display only: fusion, recording and device health are
// computed from every sample whatever a browser subscribes to (backend/subscriptions.py).
'use strict';

const Subscriptions = (() => {
  // o: page, main (what the large picture shows), scanLayer (the raw scans are drawn on the cloud), rgbPlanes (cameras
  // drawn in the cloud view), lidarIds, rgbIds, thermalIds.
  function forPage(o) {
    const isLidar = (o.lidarIds || []).includes(o.main);
    // The temperature chart of a pass has no gaps when another page is open, so the thermal pictures keep coming.
    const base = { presentation: false, scans: false, rgb_streams: [], thermal_streams: o.thermalIds || [], robot: false };
    const page = {
      live: { presentation: true, scans: isLidar || Boolean(o.simScans), rgb_streams: o.rgbIds || [], robot: true },
      robot: { presentation: true, robot: true },
      fusion: { scans: Boolean(o.scanLayer), rgb_streams: o.rgbPlanes || [] },
      sensors: { scans: true, rgb_streams: o.rgbIds || [] },
      perf: { thermal_streams: [] },                    // measures the system, so it adds no pictures to the load
    }[o.page] || {};
    const out = { ...base, ...page };
    return { ...out, rgb_streams: [...out.rgb_streams].sort(), thermal_streams: [...out.thermal_streams].sort() };
  }

  return { forPage };
})();

if (typeof module !== 'undefined') module.exports = Subscriptions;
