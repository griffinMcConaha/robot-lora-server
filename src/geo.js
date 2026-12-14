/**
 * geo.js
 *
 * Small geometry helpers for short-range local conversions. These functions
 * intentionally use simple meter-per-degree approximations because the robot
 * operates inside small work envelopes, not across long geodesic distances.
 */
/** Degrees to radians. */
function degToRad(value) {
  return (value * Math.PI) / 180;
}

/** Metres per degree of latitude (constant approximation, 111,320 m). */
function metersPerDegLat() {
  return 111_320;
}

/** Metres per degree of longitude at the given latitude (shrinks with cos(lat)). */
function metersPerDegLon(latDeg) {
  return 111_320 * Math.cos(degToRad(latDeg));
}

/**
 * Convert {lat, lon} to flat local metres {x: east, y: north} relative to origin.
 * Accurate to well under a metre over the few hundred metres the robot covers.
 */
function latLonToLocal(point, origin) {
  // Treat the chosen origin as a temporary tangent-plane anchor.
  const mx = (point.lon - origin.lon) * metersPerDegLon(origin.lat);
  const my = (point.lat - origin.lat) * metersPerDegLat();
  return { x: mx, y: my };
}

/** Inverse of latLonToLocal(): local metres {x, y} back to {lat, lon}. */
function localToLatLon(localPoint, origin) {
  return {
    lat: origin.lat + localPoint.y / metersPerDegLat(),
    lon: origin.lon + localPoint.x / metersPerDegLon(origin.lat),
  };
}

/**
 * Ray-casting test: true if point {x, y} is inside polygon (array of {x, y}).
 * Works in any planar frame; points exactly on an edge may go either way.
 */
function pointInPolygon(point, polygon) {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const xi = polygon[i].x;
    const yi = polygon[i].y;
    const xj = polygon[j].x;
    const yj = polygon[j].y;

    const intersects =
      // Standard ray-casting toggle: each crossing flips the inside flag.
      yi > point.y !== yj > point.y &&
      point.x < ((xj - xi) * (point.y - yi)) / (yj - yi + Number.EPSILON) + xi;

    if (intersects) inside = !inside;
  }
  return inside;
}

module.exports = {
  latLonToLocal,
  localToLatLon,
  pointInPolygon,
};
