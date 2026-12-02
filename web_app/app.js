/**
 * @file app.js
 * @brief MotoLogger Offline PWA Controller — Web Bluetooth GATT Client,
 *        18-byte little-endian DataView decoder, 5-second Last-Corner Peak Hold,
 *        Wake Lock API, and built-in Demo Mode simulator.
 */

'use strict';

// ============================================================================
// 1. BLE GATT CONSTANTS (Must match `include/config.h` & `telemetry_packet.h`)
// ============================================================================
const BLE_SERVICE_UUID        = '4fafc201-1fb5-459e-8fcc-c5c9c331914b';
const BLE_CHAR_TELEMETRY_UUID = 'beb5483e-36e1-4688-b7f5-ea07361b26a8';
const BLE_CHAR_CONTROL_UUID   = 'cba1d466-344c-4be3-ab3f-189f80dd7518';

// 1-byte control commands sent from PWA -> ESP32
const CMD_TOGGLE_REC     = 0x01;
const CMD_RESET_PEAKS    = 0x02;
const CMD_CALIBRATE_ZERO = 0x03;

// Status flags inside byte 17 of the 18-byte telemetry packet
const FLAG_RECORDING = 1 << 0;
const FLAG_GPS_FIX   = 1 << 1;
const FLAG_SD_OK     = 1 << 2;
const FLAG_SIM_MODE  = 1 << 3;

// Lean angle color thresholds (degrees)
const THRESHOLD_YELLOW_DEG = 20.0;
const THRESHOLD_RED_DEG    = 35.0;
const GAUGE_MAX_DEG        = 60.0;

// Last-corner Peak Hold behavior (computed in JavaScript so BLE packet stays 18 B)
const CORNER_ENTRY_DEG = 10.0;  // Lean above 10 deg starts tracking a corner
const CORNER_EXIT_DEG  = 6.0;   // Returning below 6 deg starts the 5-second hold timer
const CORNER_HOLD_MS   = 5000;  // Hold last corner peak for 5 seconds on the straight

// ============================================================================
// 2. DOM REFERENCES
// ============================================================================
const el = {
  badgeBle:        document.getElementById('badge-ble'),
  badgeGps:        document.getElementById('badge-gps'),
  badgeSd:         document.getElementById('badge-sd'),
  badgeRec:        document.getElementById('badge-rec'),
  badgeWake:       document.getElementById('badge-wakelock'),

  btnConnect:      document.getElementById('btn-connect'),
  btnDemo:         document.getElementById('btn-demo'),
  btnFullscreen:   document.getElementById('btn-fullscreen'),
  btnRec:          document.getElementById('btn-rec'),
  btnRecLabel:     document.getElementById('btn-rec-label'),
  btnResetPeaks:   document.getElementById('btn-reset-peaks'),
  btnZero:         document.getElementById('btn-zero'),

  arcActive:       document.getElementById('arc-active'),
  gaugeTicks:      document.getElementById('gauge-ticks'),
  horizonGroup:    document.getElementById('horizon-group'),
  needleTip:       document.getElementById('needle-tip'),
  markerCorner:    document.getElementById('marker-corner-peak'),

  valLeanDir:      document.getElementById('val-lean-dir'),
  valLeanDeg:      document.getElementById('val-lean-deg'),
  valCornerLeft:   document.getElementById('val-corner-left'),
  valCornerRight:  document.getElementById('val-corner-right'),
  valSessionLeft:  document.getElementById('val-session-left'),
  valSessionRight: document.getElementById('val-session-right'),
  tagHoldLeft:     document.getElementById('corner-hold-left-tag'),
  tagHoldRight:    document.getElementById('corner-hold-right-tag'),

  valSpeed:        document.getElementById('val-speed'),
  valBrakeG:       document.getElementById('val-brake-g'),
  valLatG:         document.getElementById('val-lat-g'),
  gbarAccel:       document.getElementById('gbar-accel-fill'),
  gbarBrake:       document.getElementById('gbar-brake-fill'),

  toast:           document.getElementById('toast')
};

// ============================================================================
// 3. RUNTIME STATE
// ============================================================================
let bleDevice       = null;
let bleServer       = null;
let telemChar       = null;
let controlChar     = null;
let manualDisconnect = false;
let reconnectTimer  = null;

let wakeLockSentinel = null;
let toastTimer       = null;

// Demo mode simulator state
let demoActive       = false;
let demoTimer        = null;
let demoStartMs      = 0;
let demoRecording    = false;
let demoPeakLeft     = 0;
let demoPeakRight    = 0;
let demoLeanOffset   = 0;
let lastSpeedKmh     = 0;

// Last-corner Peak Hold state (tracks separate Left & Right corner holds)
const cornerState = {
  leftActivePeak:  0,
  leftHeldPeak:    0,
  leftHoldUntilMs: 0,
  inLeftCorner:    false,

  rightActivePeak:  0,
  rightHeldPeak:    0,
  rightHoldUntilMs: 0,
  inRightCorner:    false,

  lastDir: 0 // -1 left, +1 right, 0 none
};

// ============================================================================
// 4. SVG GAUGE GEOMETRY HELPERS
// ============================================================================
const GAUGE_CX = 210;
const GAUGE_CY = 206;
const GAUGE_R  = 172;

/**
 * Converts a lean angle (-60..+60 deg, where 0 is straight up) into SVG (x, y).
 */
function polarPoint(deg, radius) {
  const rad = ((deg - 90) * Math.PI) / 180;
  return {
    x: GAUGE_CX + radius * Math.cos(rad),
    y: GAUGE_CY + radius * Math.sin(rad)
  };
}

/**
 * Builds an SVG arc path from 0 deg to `leanDeg`.
 */
function buildLeanArcPath(leanDeg) {
  const clamped = Math.max(-GAUGE_MAX_DEG, Math.min(GAUGE_MAX_DEG, leanDeg));
  if (Math.abs(clamped) < 0.4) {
    return '';
  }
  const start = polarPoint(0, GAUGE_R);
  const end   = polarPoint(clamped, GAUGE_R);
  const sweepFlag = clamped >= 0 ? 1 : 0;
  return `M ${start.x.toFixed(1)} ${start.y.toFixed(1)} A ${GAUGE_R} ${GAUGE_R} 0 0 ${sweepFlag} ${end.x.toFixed(1)} ${end.y.toFixed(1)}`;
}

/**
 * Returns the exact color for any lean magnitude per project thresholds:
 *   < 20 deg  -> Green
 *   20-35 deg -> Yellow
 *   > 35 deg  -> Red
 */
function getLeanColor(absDeg) {
  if (absDeg >= THRESHOLD_RED_DEG) return '#ef4444';
  if (absDeg >= THRESHOLD_YELLOW_DEG) return '#facc15';
  return '#22c55e';
}

/**
 * Generates clean degree tick marks (-60 to +60 in 5-deg increments) once at load.
 */
function initGaugeTicks() {
  const ns = 'http://www.w3.org/2000/svg';
  for (let deg = -60; deg <= 60; deg += 5) {
    const isMajor = deg % 10 === 0;
    const p1 = polarPoint(deg, GAUGE_R - 14);
    const p2 = polarPoint(deg, GAUGE_R - (isMajor ? 28 : 21));

    const line = document.createElementNS(ns, 'line');
    line.setAttribute('x1', p1.x.toFixed(1));
    line.setAttribute('y1', p1.y.toFixed(1));
    line.setAttribute('x2', p2.x.toFixed(1));
    line.setAttribute('y2', p2.y.toFixed(1));
    line.setAttribute('stroke', isMajor ? '#94a3b8' : '#475569');
    line.setAttribute('stroke-width', isMajor ? '3' : '2');
    line.setAttribute('stroke-linecap', 'round');
    el.gaugeTicks.appendChild(line);

    if (deg % 20 === 0) {
      const tp = polarPoint(deg, GAUGE_R - 44);
      const text = document.createElementNS(ns, 'text');
      text.setAttribute('x', tp.x.toFixed(1));
      text.setAttribute('y', (tp.y + 5).toFixed(1));
      text.setAttribute('text-anchor', 'middle');
      text.setAttribute('fill', '#94a3b8');
      text.setAttribute('font-size', '14');
      text.setAttribute('font-weight', '800');
      text.textContent = `${Math.abs(deg)}°`;
      el.gaugeTicks.appendChild(text);
    }
  }
}

// ============================================================================
// 5. LAST-CORNER PEAK HOLD LOGIC (5-SECOND HOLD IN JAVASCRIPT)
// ============================================================================
function updateCornerPeakHold(leanDeg, nowMs) {
  // --- LEFT CORNER TRACKING (leanDeg < 0) ---
  if (leanDeg <= -CORNER_ENTRY_DEG) {
    const mag = -leanDeg;
    if (!cornerState.inLeftCorner) {
      cornerState.inLeftCorner = true;
      cornerState.leftActivePeak = mag;
    } else if (mag > cornerState.leftActivePeak) {
      cornerState.leftActivePeak = mag;
    }
    cornerState.leftHeldPeak = cornerState.leftActivePeak;
    cornerState.leftHoldUntilMs = nowMs + CORNER_HOLD_MS;
    cornerState.lastDir = -1;
  } else if (cornerState.inLeftCorner && leanDeg > -CORNER_EXIT_DEG) {
    // Rider stood the motorcycle back up -> hold this peak for 5 seconds
    cornerState.inLeftCorner = false;
    cornerState.leftHoldUntilMs = nowMs + CORNER_HOLD_MS;
  }

  // --- RIGHT CORNER TRACKING (leanDeg > 0) ---
  if (leanDeg >= CORNER_ENTRY_DEG) {
    const mag = leanDeg;
    if (!cornerState.inRightCorner) {
      cornerState.inRightCorner = true;
      cornerState.rightActivePeak = mag;
    } else if (mag > cornerState.rightActivePeak) {
      cornerState.rightActivePeak = mag;
    }
    cornerState.rightHeldPeak = cornerState.rightActivePeak;
    cornerState.rightHoldUntilMs = nowMs + CORNER_HOLD_MS;
    cornerState.lastDir = 1;
  } else if (cornerState.inRightCorner && leanDeg < CORNER_EXIT_DEG) {
    cornerState.inRightCorner = false;
    cornerState.rightHoldUntilMs = nowMs + CORNER_HOLD_MS;
  }

  // Expire holds cleanly after 5 seconds so straights reset smoothly
  if (!cornerState.inLeftCorner && nowMs > cornerState.leftHoldUntilMs) {
    cornerState.leftHeldPeak = 0;
  }
  if (!cornerState.inRightCorner && nowMs > cornerState.rightHoldUntilMs) {
    cornerState.rightHeldPeak = 0;
  }
}

function resetLocalCornerPeaks() {
  cornerState.leftActivePeak = 0;
  cornerState.leftHeldPeak = 0;
  cornerState.leftHoldUntilMs = 0;
  cornerState.inLeftCorner = false;
  cornerState.rightActivePeak = 0;
  cornerState.rightHeldPeak = 0;
  cornerState.rightHoldUntilMs = 0;
  cornerState.inRightCorner = false;
  cornerState.lastDir = 0;
}

// ============================================================================
// 6. 18-BYTE LITTLE-ENDIAN `DataView` DECODER & UI RENDERER
// ============================================================================
/**
 * Decodes the exact 18-byte packed TelemetryPacket transmitted by ESP32 NimBLE.
 * @param {DataView} view
 */
function decodeTelemetryPacket(view) {
  if (view.byteLength < 18) {
    return null;
  }
  return {
    timestampMs: view.getUint32(0, true),
    leanDeg:     view.getInt16(4, true) / 10.0,
    peakLeft:    Math.abs(view.getInt16(6, true)) / 10.0,
    peakRight:   Math.abs(view.getInt16(8, true)) / 10.0,
    speedKmh:    view.getUint16(10, true) / 10.0,
    brakeG:      view.getInt16(12, true) / 100.0,
    latG:        view.getInt16(14, true) / 100.0,
    sats:        view.getUint8(16),
    statusFlags: view.getUint8(17)
  };
}

/**
 * Updates every gauge, peak readout, G-bar, and status badge at 20 Hz.
 */
function renderTelemetry(data) {
  const nowMs = performance.now();
  lastSpeedKmh = data.speedKmh;

  const absLean = Math.abs(data.leanDeg);
  const clampedGauge = Math.max(-GAUGE_MAX_DEG, Math.min(GAUGE_MAX_DEG, data.leanDeg));
  const color = getLeanColor(absLean);

  // 1. Update central semicircular lean gauge & artificial horizon
  el.arcActive.setAttribute('d', buildLeanArcPath(clampedGauge));
  el.arcActive.setAttribute('stroke', color);
  el.horizonGroup.setAttribute('transform', `rotate(${clampedGauge.toFixed(1)} ${GAUGE_CX} ${GAUGE_CY})`);
  el.needleTip.setAttribute('fill', color);

  // 2. Central digital readout
  el.valLeanDeg.textContent = `${absLean.toFixed(1)}°`;
  el.valLeanDeg.style.color = color;
  if (absLean < 0.8) {
    el.valLeanDir.textContent = 'CTR';
    el.valLeanDir.style.color = '#94a3b8';
  } else if (data.leanDeg < 0) {
    el.valLeanDir.textContent = 'L';
    el.valLeanDir.style.color = color;
  } else {
    el.valLeanDir.textContent = 'R';
    el.valLeanDir.style.color = color;
  }

  // 3. Last-Corner Peak Hold (5 s) + Session Max Peaks (always positive magnitudes)
  updateCornerPeakHold(data.leanDeg, nowMs);

  el.valCornerLeft.textContent = `${cornerState.leftHeldPeak.toFixed(1)}°`;
  el.valCornerLeft.style.color = cornerState.leftHeldPeak > 0
    ? getLeanColor(cornerState.leftHeldPeak)
    : '#64748b';
  el.tagHoldLeft.classList.toggle('holding', cornerState.leftHeldPeak > 0);

  el.valCornerRight.textContent = `${cornerState.rightHeldPeak.toFixed(1)}°`;
  el.valCornerRight.style.color = cornerState.rightHeldPeak > 0
    ? getLeanColor(cornerState.rightHeldPeak)
    : '#64748b';
  el.tagHoldRight.classList.toggle('holding', cornerState.rightHeldPeak > 0);

  el.valSessionLeft.textContent  = `${data.peakLeft.toFixed(1)}°`;
  el.valSessionRight.textContent = `${data.peakRight.toFixed(1)}°`;

  // Show cyan peak-hold dot on the outer gauge arc for the most recent corner
  const activeHoldDeg = cornerState.lastDir < 0
    ? -cornerState.leftHeldPeak
    : cornerState.lastDir > 0
      ? cornerState.rightHeldPeak
      : 0;

  if (Math.abs(activeHoldDeg) >= CORNER_ENTRY_DEG) {
    const mp = polarPoint(Math.max(-GAUGE_MAX_DEG, Math.min(GAUGE_MAX_DEG, activeHoldDeg)), GAUGE_R);
    el.markerCorner.setAttribute('cx', mp.x.toFixed(1));
    el.markerCorner.setAttribute('cy', mp.y.toFixed(1));
    el.markerCorner.setAttribute('opacity', '0.95');
  } else {
    el.markerCorner.setAttribute('opacity', '0');
  }

  // 4. Speedometer & Lateral G
  el.valSpeed.textContent = Math.round(data.speedKmh).toString();
  el.valLatG.textContent = `${Math.abs(data.latG).toFixed(2)} G`;

  // 5. Bidirectional Braking / Acceleration G-Bar (full scale = 1.2 G each side)
  const maxScaleG = 1.2;
  const pct = Math.min(50, (Math.abs(data.brakeG) / maxScaleG) * 50);
  if (data.brakeG >= 0.02) {
    el.gbarBrake.style.width = `${pct.toFixed(1)}%`;
    el.gbarAccel.style.width = '0%';
    el.valBrakeG.textContent = `${data.brakeG.toFixed(2)} G BRK`;
    el.valBrakeG.style.color = '#f87171';
  } else if (data.brakeG <= -0.02) {
    el.gbarAccel.style.width = `${pct.toFixed(1)}%`;
    el.gbarBrake.style.width = '0%';
    el.valBrakeG.textContent = `${Math.abs(data.brakeG).toFixed(2)} G ACC`;
    el.valBrakeG.style.color = '#4ade80';
  } else {
    el.gbarBrake.style.width = '0%';
    el.gbarAccel.style.width = '0%';
    el.valBrakeG.textContent = '0.00 G';
    el.valBrakeG.style.color = '#94a3b8';
  }

  // 6. Status Flags (Byte 17 bitmask)
  const isRecording = (data.statusFlags & FLAG_RECORDING) !== 0;
  const hasGpsFix   = (data.statusFlags & FLAG_GPS_FIX) !== 0;
  const isSdOk      = (data.statusFlags & FLAG_SD_OK) !== 0;
  const isEspSim    = (data.statusFlags & FLAG_SIM_MODE) !== 0;

  if (bleDevice && bleDevice.gatt && bleDevice.gatt.connected) {
    setPill(el.badgeBle, isEspSim ? 'BLE SIM' : 'BLE LIVE', 'pill-ok');
  }

  setPill(
    el.badgeGps,
    hasGpsFix ? `GPS 3D · ${data.sats} SAT` : `GPS SEARCH · ${data.sats}`,
    hasGpsFix ? 'pill-ok' : 'pill-warn'
  );

  setPill(el.badgeSd, isSdOk ? 'SD OK' : 'SD ERR', isSdOk ? 'pill-ok' : 'pill-danger');

  setPill(el.badgeRec, isRecording ? 'REC ACTIVE' : 'STANDBY', isRecording ? 'pill-rec-active' : 'pill-muted');
  el.btnRec.classList.toggle('recording', isRecording);
  el.btnRecLabel.textContent = isRecording ? 'STOP REC' : 'REC / STOP';
}

function setPill(node, text, className) {
  node.textContent = text;
  node.className = `status-pill ${className}`;
}

function showToast(message) {
  el.toast.textContent = message;
  el.toast.classList.add('visible');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    el.toast.classList.remove('visible');
  }, 2400);
}

// ============================================================================
// 7. WEB BLUETOOTH CONNECTION & AUTO-RECONNECT
// ============================================================================
async function connectBluetooth() {
  if (!navigator.bluetooth) {
    showToast('Web Bluetooth requires Chrome on Android or desktop over HTTPS / localhost.');
    return;
  }

  // If already connected, tapping the button cleanly disconnects
  if (bleDevice && bleDevice.gatt && bleDevice.gatt.connected) {
    manualDisconnect = true;
    clearTimeout(reconnectTimer);
    bleDevice.gatt.disconnect();
    onDisconnectedUi();
    showToast('Disconnected from MotoLogger.');
    return;
  }

  // Stop Demo Mode if running so real telemetry takes over cleanly
  if (demoActive) {
    toggleDemoMode();
  }

  try {
    manualDisconnect = false;
    setPill(el.badgeBle, 'SCANNING...', 'pill-warn');

    // Filter strictly by our custom Service UUID so only MotoLogger-BLE appears
    bleDevice = await navigator.bluetooth.requestDevice({
      filters: [{ services: [BLE_SERVICE_UUID] }]
    });

    bleDevice.addEventListener('gattserverdisconnected', handleGattDisconnected);
    await establishGattLink();
    await requestWakeLock();
    showToast(`Connected to ${bleDevice.name || 'MotoLogger-BLE'}`);
  } catch (err) {
    console.warn('[BLE] Connection cancelled or failed:', err);
    onDisconnectedUi();
    if (err.name !== 'NotFoundError') {
      showToast(`BLE Error: ${err.message}`);
    }
  }
}

async function establishGattLink() {
  if (!bleDevice) return;

  bleServer = await bleDevice.gatt.connect();
  const service = await bleServer.getPrimaryService(BLE_SERVICE_UUID);

  telemChar   = await service.getCharacteristic(BLE_CHAR_TELEMETRY_UUID);
  controlChar = await service.getCharacteristic(BLE_CHAR_CONTROL_UUID);

  telemChar.addEventListener('characteristicvaluechanged', onTelemetryNotification);
  await telemChar.startNotifications();

  el.btnConnect.textContent = 'Disconnect';
  el.btnConnect.classList.add('connected');
  setPill(el.badgeBle, 'BLE LIVE', 'pill-ok');
}

function onTelemetryNotification(event) {
  const decoded = decodeTelemetryPacket(event.target.value);
  if (decoded) {
    renderTelemetry(decoded);
  }
}

function handleGattDisconnected() {
  telemChar = null;
  controlChar = null;
  onDisconnectedUi();

  if (manualDisconnect || !bleDevice) {
    return;
  }

  // Attempt automatic reconnection if the link dropped momentarily on the bike
  setPill(el.badgeBle, 'RECONNECTING...', 'pill-warn');
  showToast('BLE link lost — attempting auto-reconnect...');
  attemptReconnect(1);
}

async function attemptReconnect(attempt) {
  if (manualDisconnect || !bleDevice || attempt > 6) {
    setPill(el.badgeBle, 'BLE OFF', 'pill-muted');
    return;
  }

  reconnectTimer = setTimeout(async () => {
    try {
      await establishGattLink();
      showToast('Reconnected to MotoLogger-BLE!');
    } catch (err) {
      console.warn(`[BLE] Reconnect attempt ${attempt} failed:`, err);
      attemptReconnect(attempt + 1);
    }
  }, 1500);
}

function onDisconnectedUi() {
  el.btnConnect.textContent = 'Connect MotoLogger';
  el.btnConnect.classList.remove('connected');
  setPill(el.badgeBle, 'BLE OFF', 'pill-muted');
  setPill(el.badgeRec, 'STANDBY', 'pill-muted');
  el.btnRec.classList.remove('recording');
  el.btnRecLabel.textContent = 'REC / STOP';
}

/**
 * Writes a 1-byte control command (0x01 / 0x02 / 0x03) to the ESP32 or Demo simulator.
 */
async function sendControlCommand(cmdByte) {
  if (demoActive) {
    handleDemoCommand(cmdByte);
    return;
  }

  if (!controlChar || !bleDevice || !bleDevice.gatt.connected) {
    showToast('Connect MotoLogger (or start Demo Mode) first.');
    return;
  }

  // Client-side safety hint matching the ESP32 firmware > 2 km/h lock
  if (cmdByte === CMD_CALIBRATE_ZERO && lastSpeedKmh > 2.0) {
    showToast('ZERO 0° blocked: stop the motorcycle (< 2 km/h) first!');
    return;
  }

  try {
    const payload = new Uint8Array([cmdByte]);
    if (typeof controlChar.writeValueWithoutResponse === 'function') {
      await controlChar.writeValueWithoutResponse(payload);
    } else {
      await controlChar.writeValue(payload);
    }

    if (cmdByte === CMD_TOGGLE_REC) {
      showToast('Toggling microSD recording...');
    } else if (cmdByte === CMD_RESET_PEAKS) {
      resetLocalCornerPeaks();
      showToast('Session & corner peaks reset.');
    } else if (cmdByte === CMD_CALIBRATE_ZERO) {
      showToast('0° upright reference saved to ESP32 NVS.');
    }
  } catch (err) {
    console.error('[BLE] Command write failed:', err);
    showToast(`Command failed: ${err.message}`);
  }
}

// ============================================================================
// 8. SCREEN WAKE LOCK API (KEEPS HANDLEBAR SCREEN ALWAYS ON)
// ============================================================================
async function requestWakeLock() {
  if (!('wakeLock' in navigator)) {
    setPill(el.badgeWake, 'WAKE N/A', 'pill-muted');
    return;
  }
  try {
    wakeLockSentinel = await navigator.wakeLock.request('screen');
    setPill(el.badgeWake, 'SCREEN ON', 'pill-ok');

    wakeLockSentinel.addEventListener('release', () => {
      setPill(el.badgeWake, 'WAKE OFF', 'pill-muted');
    });
  } catch (err) {
    console.warn('[WakeLock] Could not acquire screen wake lock:', err);
    setPill(el.badgeWake, 'WAKE OFF', 'pill-muted');
  }
}

// Re-acquire Wake Lock automatically if the user switches back to MotoLogger
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && (demoActive || (bleDevice && bleDevice.gatt.connected))) {
    requestWakeLock();
  }
});

// ============================================================================
// 9. BUILT-IN 20 Hz DEMO / SIMULATION MODE (VALIDATE UI WITHOUT ESP32)
// ============================================================================
function toggleDemoMode() {
  if (demoActive) {
    demoActive = false;
    clearInterval(demoTimer);
    demoTimer = null;
    el.btnDemo.classList.remove('active');
    el.btnDemo.textContent = 'Demo Mode';
    setPill(el.badgeBle, 'BLE OFF', 'pill-muted');
    setPill(el.badgeRec, 'STANDBY', 'pill-muted');
    el.btnRec.classList.remove('recording');
    el.btnRecLabel.textContent = 'REC / STOP';
    showToast('Demo Mode stopped.');
    return;
  }

  // Disconnect live BLE if active
  if (bleDevice && bleDevice.gatt && bleDevice.gatt.connected) {
    manualDisconnect = true;
    bleDevice.gatt.disconnect();
    onDisconnectedUi();
  }

  demoActive = true;
  demoStartMs = performance.now();
  demoPeakLeft = 0;
  demoPeakRight = 0;
  demoLeanOffset = 0;
  demoRecording = false;
  resetLocalCornerPeaks();

  el.btnDemo.classList.add('active');
  el.btnDemo.textContent = 'Stop Demo';
  setPill(el.badgeBle, 'DEMO 20Hz', 'pill-ok');
  requestWakeLock();
  showToast('Demo Mode active — simulating curves, straights, and braking.');

  demoTimer = setInterval(stepDemoTelemetry, 50); // 20 Hz matching ESP32 BLE rate
}

function stepDemoTelemetry() {
  const elapsedSec = (performance.now() - demoStartMs) / 1000.0;
  // 18-second repeating canyon lap:
  //   0..4s   : Fast right corner (~43 deg)
  //   4..8s   : Straight + hard braking zone (lets you watch the 5 s Peak Hold!)
  //   8..12s  : Deep left corner (~39 deg)
  //   12..18s : Straight + acceleration out + medium chicane
  const phase = elapsedSec % 18.0;

  let lean = 0;
  let speed = 82;
  let brakeG = 0;

  if (phase < 4.5) {
    // Sweeping right-hander up to +43 deg
    const u = phase / 4.5;
    lean = 43.0 * Math.sin(u * Math.PI);
    speed = 86 - 14 * Math.sin(u * Math.PI);
    brakeG = u < 0.35 ? 0.55 * Math.sin((u / 0.35) * Math.PI) : -0.30 * Math.sin(((u - 0.35) / 0.65) * Math.PI);
  } else if (phase < 8.5) {
    // Straightaway -> bike upright (< 2 deg) so Last-Corner Peak Hold stays visible!
    const u = (phase - 4.5) / 4.0;
    lean = 1.5 * Math.sin(u * Math.PI * 2);
    speed = 92 + 26 * Math.sin(u * Math.PI * 0.65);
    brakeG = u > 0.62 ? 0.88 * Math.sin(((u - 0.62) / 0.38) * Math.PI) : -0.45;
  } else if (phase < 13.0) {
    // Deep left-hander down to -39.5 deg
    const u = (phase - 8.5) / 4.5;
    lean = -39.5 * Math.sin(u * Math.PI);
    speed = 78 - 12 * Math.sin(u * Math.PI);
    brakeG = u < 0.3 ? 0.42 : -0.38;
  } else {
    // Exit straight + gentle right sweep (~24 deg yellow zone)
    const u = (phase - 13.0) / 5.0;
    lean = u > 0.45 ? 24.5 * Math.sin(((u - 0.45) / 0.55) * Math.PI) : 0.8;
    speed = 84 + 22 * Math.sin(u * Math.PI);
    brakeG = u < 0.45 ? -0.52 : 0.15;
  }

  lean -= demoLeanOffset;
  if (lean < 0 && -lean > demoPeakLeft) demoPeakLeft = -lean;
  if (lean > 0 && lean > demoPeakRight) demoPeakRight = lean;

  const latG = Math.tan((lean * Math.PI) / 180);
  let flags = FLAG_GPS_FIX | FLAG_SD_OK | FLAG_SIM_MODE;
  if (demoRecording) flags |= FLAG_RECORDING;

  // Build an ACTUAL 18-byte binary DataView so Demo Mode also exercises our binary decoder!
  const buf = new ArrayBuffer(18);
  const view = new DataView(buf);
  view.setUint32(0, Math.floor(performance.now()), true);
  view.setInt16(4, Math.round(lean * 10), true);
  view.setInt16(6, Math.round(demoPeakLeft * 10), true);
  view.setInt16(8, Math.round(demoPeakRight * 10), true);
  view.setUint16(10, Math.round(speed * 10), true);
  view.setInt16(12, Math.round(brakeG * 100), true);
  view.setInt16(14, Math.round(latG * 100), true);
  view.setUint8(16, 11);
  view.setUint8(17, flags);

  renderTelemetry(decodeTelemetryPacket(view));
}

function handleDemoCommand(cmdByte) {
  if (cmdByte === CMD_TOGGLE_REC) {
    demoRecording = !demoRecording;
    showToast(demoRecording ? 'Demo recording STARTED.' : 'Demo recording STOPPED.');
  } else if (cmdByte === CMD_RESET_PEAKS) {
    demoPeakLeft = 0;
    demoPeakRight = 0;
    resetLocalCornerPeaks();
    showToast('Demo session & corner peaks reset.');
  } else if (cmdByte === CMD_CALIBRATE_ZERO) {
    demoLeanOffset = 0;
    showToast('Demo 0° upright reference calibrated.');
  }
}

// ============================================================================
// 10. EVENT BINDINGS, FULLSCREEN & SERVICE WORKER REGISTRATION
// ============================================================================
el.btnConnect.addEventListener('click', connectBluetooth);
el.btnDemo.addEventListener('click', toggleDemoMode);

el.btnRec.addEventListener('click', () => sendControlCommand(CMD_TOGGLE_REC));
el.btnResetPeaks.addEventListener('click', () => sendControlCommand(CMD_RESET_PEAKS));
el.btnZero.addEventListener('click', () => sendControlCommand(CMD_CALIBRATE_ZERO));

el.btnFullscreen.addEventListener('click', async () => {
  try {
    if (!document.fullscreenElement) {
      await document.documentElement.requestFullscreen();
      if (screen.orientation && typeof screen.orientation.lock === 'function') {
        screen.orientation.lock('landscape').catch(() => {});
      }
    } else {
      await document.exitFullscreen();
    }
  } catch (err) {
    console.warn('[UI] Fullscreen toggle unavailable:', err);
  }
});

// Initialize gauge ticks and register offline Service Worker
initGaugeTicks();

if ('serviceWorker' in navigator) {
  window.addEventListener('load', () => {
    navigator.serviceWorker
      .register('./sw.js')
      .then(() => console.log('[PWA] Offline Service Worker registered.'))
      .catch((err) => console.warn('[PWA] Service Worker registration failed:', err));
  });
}
