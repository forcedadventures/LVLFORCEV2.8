import { Capacitor, CapacitorHttp } from '@capacitor/core';
import { BleClient, numbersToDataView } from '@capacitor-community/bluetooth-le';
import { KeepAwake } from '@capacitor-community/keep-awake';
import { Haptics } from '@capacitor/haptics';
import { Geolocation } from '@capacitor/geolocation';

// LVLFORCE V2 BLE UUIDs (ASCII "LVL2" = 4c564c32)
const SVC_V2 = '20200000-5c1e-4b6a-9c1d-4c564c320000';
const V2_CHARS = {
  telem:  '20200001-5c1e-4b6a-9c1d-4c564c320000',
  cmd:    '20200002-5c1e-4b6a-9c1d-4c564c320000',
  config: '20200003-5c1e-4b6a-9c1d-4c564c320000',
  info:   '20200004-5c1e-4b6a-9c1d-4c564c320000',
  ota:    '20200005-5c1e-4b6a-9c1d-4c564c320000',
};

const LS_BLE_ID = 'lvl_v2_ble_id';
const LS_BLE_NAME = 'lvl_v2_ble_name';
const LS_SAVED_UNITS = 'lvl_v2_saved_units';

const state = {
  initialized: false,
  connecting: false,
  switching: false,
  connected: false,
  deviceId: null,
  name: null,
  fw: null,
  hw: null,
  factoryLocked: false,
  factoryPitch: 0,
  factoryRoll: 0,
  whoAmI: '',
  kind: 'v2',
  svcUuid: SVC_V2,
  chars: V2_CHARS,
  hasOta: false,
  otaRebooting: false,
  cfg: { jockey: 0, track: 0, f: 0, r: 2, u: 4 },
  telem: null,
  telemAt: 0,
  phoneRssi: null,
  cmdReplyWaiter: null,
  cmdChain: Promise.resolve(),
};

const $ = (id) => document.getElementById(id);

function loadSavedUnits() {
  try {
    const raw = JSON.parse(localStorage.getItem(LS_SAVED_UNITS) || '[]');
    return Array.isArray(raw) ? raw.filter((u) => u && u.id) : [];
  } catch (_) {
    return [];
  }
}

function saveSavedUnits(list) {
  try {
    localStorage.setItem(LS_SAVED_UNITS, JSON.stringify(list));
  } catch (_) {}
}

function upsertSavedUnit(rec) {
  if (!rec || !rec.id) return;
  const list = loadSavedUnits();
  const idx = list.findIndex((u) => u.id === rec.id);
  const existing = idx >= 0 ? list[idx] : {};
  const merged = {
    id: rec.id,
    name: rec.name || existing.name || 'LVLFORCE V2',
    label: existing.label || '',
    kind: rec.kind || existing.kind || 'v2',
    fw: rec.fw || existing.fw || '',
    hw: rec.hw || existing.hw || '',
    lastSeen: Date.now(),
  };
  if (idx >= 0) list[idx] = merged;
  else list.unshift(merged);
  saveSavedUnits(list.slice(0, 12));
}

function getUnitLabel(id) {
  if (!id) return '';
  const u = loadSavedUnits().find((x) => x.id === id);
  return (u && u.label) ? u.label : '';
}

function renameSavedUnit(id, label) {
  if (!id) return;
  const list = loadSavedUnits();
  const idx = list.findIndex((u) => u.id === id);
  if (idx >= 0) {
    list[idx].label = String(label || '').trim().slice(0, 24);
    saveSavedUnits(list);
  }
}

function removeSavedUnit(id) {
  if (!id) return;
  const next = loadSavedUnits().filter((u) => u.id !== id);
  saveSavedUnits(next);
  try {
    if (localStorage.getItem(LS_BLE_ID) === id) {
      localStorage.removeItem(LS_BLE_ID);
      localStorage.removeItem(LS_BLE_NAME);
    }
  } catch (_) {}
}

function renderOverlayUnits(disabled) {
  const box = $('bleSaved');
  if (!box) return;
  box.innerHTML = '';
  if (disabled) return;
  const list = loadSavedUnits();
  if (!list.length) return;
  list.forEach((u) => {
    const b = document.createElement('button');
    b.className = 'bleSavedBtn';
    const title = u.label || u.name || 'Saved unit';
    b.textContent = `CONNECT: ${title} (${u.fw || 'V2'})`;
    b.onclick = () => switchToUnit(u.id).catch(() => {});
    box.appendChild(b);
  });
}

function setOverlay(visible, message, buttonDisabled) {
  const ov = $('bleOverlay');
  const msg = $('bleMsg');
  const btn = $('bleBtn');
  if (msg && message !== undefined) msg.textContent = message;
  if (btn && buttonDisabled !== undefined) btn.disabled = !!buttonDisabled;
  if (ov) ov.classList.toggle('hide', !visible);
  if (visible) renderOverlayUnits(!!buttonDisabled);
}

function activeSsidPass() {
  return { ssid: 'LVLFORCE_V2_7', pass: 'level1234' };
}

function parseInfoString(str) {
  const out = {};
  String(str || '')
    .split(';')
    .forEach((part) => {
      const idx = part.indexOf('=');
      if (idx > 0) {
        out[part.slice(0, idx).trim()] = part.slice(idx + 1).trim();
      }
    });
  return out;
}

function applyInfoKv(kv) {
  if (!kv) return;
  if (kv.fw) state.fw = kv.fw;
  if (kv.hw) state.hw = kv.hw;
  if (kv.name) state.name = kv.name;
  state.factoryLocked = kv.flk === '1';
  state.factoryPitch = kv.fp !== undefined ? parseFloat(kv.fp) || 0 : 0;
  state.factoryRoll = kv.fr !== undefined ? parseFloat(kv.fr) || 0 : 0;
  state.whoAmI = kv.who ? ('0x' + kv.who) : '';
}

async function readInfo() {
  if (!state.connected || !state.deviceId) return getInfo();
  try {
    const infoDv = await BleClient.read(state.deviceId, state.svcUuid, state.chars.info);
    applyInfoKv(parseInfoString(decodeText(infoDv)));
  } catch (_) {}
  return getInfo();
}

function decodeText(dv) {
  const bytes = new Uint8Array(dv.buffer, dv.byteOffset, dv.byteLength);
  let s = '';
  for (let i = 0; i < bytes.length; i++) {
    if (bytes[i] === 0) break;
    s += String.fromCharCode(bytes[i]);
  }
  return s;
}

function parseConfig(dv) {
  if (!dv || dv.byteLength < 4) return state.cfg;
  const jockey = dv.getUint16(0, true);
  const track = dv.getUint16(2, true);
  const f = dv.byteLength >= 7 ? dv.getUint8(4) : state.cfg.f;
  const r = dv.byteLength >= 7 ? dv.getUint8(5) : state.cfg.r;
  const u = dv.byteLength >= 7 ? dv.getUint8(6) : state.cfg.u;
  state.cfg = { jockey, track, f, r, u };
  return { ...state.cfg };
}

function parseTelemetry(dv) {
  if (!dv || dv.byteLength < 17) return;
  const flags = dv.getUint8(1);
  const pitch = dv.getInt16(2, true) / 100;
  const roll = dv.getInt16(4, true) / 100;
  const temp = dv.getInt16(6, true) / 10;
  const motion = dv.getUint16(8, true) / 100;
  const pitchOffset = dv.getInt16(10, true) / 100;
  const rollOffset = dv.getInt16(12, true) / 100;
  const seq = dv.getUint16(14, true);
  const pktRssi = dv.getInt8(16);

  const sensorOk = !!(flags & 0x01);
  const tempValid = !!(flags & 0x02);
  const pitchLocked = !!(flags & 0x04);
  const rollLocked = !!(flags & 0x08);

  // Optional extended telemetry (bytes 17..19 on XIAO nRF52840 Build 2; 17-byte C6/V2 untouched)
  const hasExt = dv.byteLength >= 20;
  const hdr0 = dv.getUint8(0);
  const usbPower = hasExt && !!(hdr0 & 0x10);
  const charging = hasExt && !!(hdr0 & 0x20);
  const hasHumidityFlag = hasExt && !!(flags & 0x10);
  const hasBatteryFlag = hasExt && !!(flags & 0x20);
  const lowPower = hasExt && !!(flags & 0x40);
  const tempFromDht = hasExt && !!(flags & 0x80);

  let humidity = null;
  if (hasHumidityFlag) {
    const rhRaw = dv.getUint16(17, true);
    if (rhRaw <= 1000) humidity = rhRaw / 10;
  }

  let batteryV = null;
  let batteryPct = null;
  if (hasBatteryFlag) {
    const bRaw = dv.getUint8(19);
    if (bRaw < 255) {
      batteryV = Math.round((2.50 + bRaw / 100) * 100) / 100;
      const pts = [
        [3.20, 0], [3.50, 10], [3.68, 25], [3.75, 40],
        [3.82, 55], [3.90, 70], [4.00, 82], [4.10, 92], [4.20, 100]
      ];
      if (batteryV <= pts[0][0]) batteryPct = 0;
      else if (batteryV >= pts[pts.length - 1][0]) batteryPct = 100;
      else {
        for (let i = 1; i < pts.length; i++) {
          if (batteryV <= pts[i][0]) {
            const v0 = pts[i - 1][0], p0 = pts[i - 1][1];
            const v1 = pts[i][0], p1 = pts[i][1];
            batteryPct = Math.round(p0 + ((batteryV - v0) / (v1 - v0)) * (p1 - p0));
            break;
          }
        }
      }
    }
  }

  const rad = Math.PI / 180;
  const jockeyMm = state.cfg.jockey >= 500 ? Math.round(Math.sin(pitch * rad) * state.cfg.jockey) : null;
  const rollMm = state.cfg.track >= 500 ? Math.round(Math.sin(roll * rad) * state.cfg.track) : null;
  const rssi = (pktRssi < 0 && pktRssi > -120) ? pktRssi : state.phoneRssi;

  state.telem = {
    pitch,
    roll,
    temp: tempValid ? temp : -99,
    motion,
    pitchOffset,
    rollOffset,
    jockeyMm,
    rollMm,
    seq,
    rssi,
    sensorOk,
    tempValid,
    pitchLocked,
    rollLocked,
    hasExt,
    hasHumidity: humidity !== null,
    hasBattery: batteryV !== null,
    usbPower,
    charging,
    lowPower,
    tempFromDht,
    humidity,
    batteryV,
    batteryPct,
  };
  state.telemAt = Date.now();
}

async function ensureBleInit() {
  if (state.initialized) return;
  await BleClient.initialize({ androidNeverForLocation: true });
  state.initialized = true;
}

function resetConnectionState() {
  state.connected = false;
  state.telem = null;
  state.telemAt = 0;
  state.phoneRssi = null;
  if (state.cmdReplyWaiter) {
    state.cmdReplyWaiter.reject(new Error('Disconnected'));
    state.cmdReplyWaiter = null;
  }
}

function onDisconnect(deviceId) {
  if (state.switching) return;
  if (state.deviceId && state.deviceId !== deviceId) return;
  const wasReboot = state.otaRebooting;
  state.otaRebooting = false;
  resetConnectionState();
  if (wasReboot) {
    setOverlay(true, 'Firmware updated! Unit is rebooting and reconnecting...', true);
    setTimeout(() => { tryReconnectSaved().catch(() => {}); }, 3200);
    return;
  }
  setOverlay(true, 'Unit disconnected. Switch it on, then tap Scan or choose a saved unit.', false);
}

async function connectToDevice(device) {
  if (!device || !device.deviceId) throw new Error('No device selected');
  if (state.connecting) return;
  state.connecting = true;

  try {
    const label = getUnitLabel(device.deviceId);
    setOverlay(true, `Connecting to ${label || device.name || 'unit'}...`, true);
    await BleClient.connect(device.deviceId, onDisconnect, { timeout: 12000 });

    const services = await BleClient.getServices(device.deviceId);
    const svc = services.find((s) => (s.uuid || '').toLowerCase() === SVC_V2);
    if (!svc) {
      await BleClient.disconnect(device.deviceId).catch(() => {});
      throw new Error('Selected device is not a compatible LVLFORCE V2 unit.');
    }

    const chars = V2_CHARS;

    state.deviceId = device.deviceId;
    state.name = device.name || 'LVLFORCE V2';
    state.fw = null;
    state.hw = null;
    state.kind = 'v2';
    state.svcUuid = svc.uuid;
    state.chars = chars;
    state.hasOta = Array.isArray(svc.characteristics) &&
      svc.characteristics.some((c) => (c.uuid || '').toLowerCase() === chars.ota);

    try {
      const infoDv = await BleClient.read(device.deviceId, state.svcUuid, chars.info);
      applyInfoKv(parseInfoString(decodeText(infoDv)));
    } catch (_) {}

    try {
      const cfgDv = await BleClient.read(device.deviceId, state.svcUuid, chars.config);
      parseConfig(cfgDv);
    } catch (_) {}

    try {
      const telemDv = await BleClient.read(device.deviceId, state.svcUuid, chars.telem);
      parseTelemetry(telemDv);
    } catch (_) {}

    await BleClient.startNotifications(device.deviceId, state.svcUuid, chars.telem, (dv) => {
      parseTelemetry(dv);
    });

    await BleClient.startNotifications(device.deviceId, state.svcUuid, chars.cmd, (dv) => {
      const reply = new Uint8Array(dv.buffer, dv.byteOffset, dv.byteLength);
      if (state.cmdReplyWaiter && reply.length >= 2 && reply[0] === state.cmdReplyWaiter.op) {
        const w = state.cmdReplyWaiter;
        state.cmdReplyWaiter = null;
        w.resolve(reply);
      }
    });


    state.connected = true;
    try {
      localStorage.setItem(LS_BLE_ID, device.deviceId);
      if (state.name) localStorage.setItem(LS_BLE_NAME, state.name);
      upsertSavedUnit({
        id: device.deviceId,
        name: state.name,
        kind: state.kind,
        fw: state.fw,
        hw: state.hw,
      });
    } catch (_) {}

    setOverlay(false);
    window.dispatchEvent(new CustomEvent('lvl-unit-connected', { detail: getInfo() }));
  } catch (err) {
    // Ensure a half-open BLE connection never traps the unit as 'connected'
    await BleClient.disconnect(device.deviceId).catch(() => {});
    resetConnectionState();
    throw err;
  } finally {
    state.connecting = false;
  }
}

async function scanAndConnect() {
  try {
    await ensureBleInit();
    setOverlay(true, 'Scanning for LVLFORCE V2 units...', true);
    const device = await BleClient.requestDevice({
      services: [SVC_V2],
      optionalServices: [SVC_V2],
    });
    await connectToDevice(device);
  } catch (e) {
    const msg = (e && e.message) ? e.message : String(e || '');
    if (/cancel/i.test(msg)) {
      setOverlay(true, 'Switch the unit on, then scan or pick a saved unit.', false);
    } else {
      setOverlay(true, msg || 'Could not connect. Switch the unit on and try again.', false);
    }
  }
}

async function switchToUnit(id) {
  if (!id || state.connecting) return;
  if (state.connected && state.deviceId === id) return;
  await ensureBleInit();
  const list = loadSavedUnits();
  const unit = list.find((u) => u.id === id) || { id, name: 'saved unit' };
  const prevId = state.deviceId;
  state.switching = true;
  try {
    resetConnectionState();
    state.deviceId = null;
    if (prevId && prevId !== id) {
      await BleClient.disconnect(prevId).catch(() => {});
    }
    const disp = unit.label || unit.name || 'unit';
    setOverlay(true, `Connecting to ${disp}...`, true);
    try {
      const devs = await BleClient.getDevices([id]);
      const target = (devs && devs.length) ? devs[0] : { deviceId: id, name: unit.name };
      await connectToDevice(target);
    } catch (_) {
      const found = await new Promise((resolve) => {
        let done = false;
        const timer = setTimeout(async () => {
          if (done) return;
          done = true;
          await BleClient.stopLEScan().catch(() => {});
          resolve(null);
        }, 5000);
        BleClient.requestLEScan({ services: [SVC_V2] }, async (res) => {
          if (done || !res || !res.device || res.device.deviceId !== id) return;
          done = true;
          clearTimeout(timer);
          await BleClient.stopLEScan().catch(() => {});
          resolve(res.device);
        }).catch(() => {
          if (!done) {
            done = true;
            clearTimeout(timer);
            resolve(null);
          }
        });
      });
      if (!found) throw new Error(`Could not reach ${disp}. Make sure it is powered on.`);
      await connectToDevice(found);
    }
  } catch (e) {
    setOverlay(true, (e && e.message) ? e.message : 'Could not switch unit.', false);
    throw e;
  } finally {
    state.switching = false;
  }
}

async function scanNewUnit() {
  if (state.connecting) return;
  await ensureBleInit();
  const prevId = state.deviceId;
  state.switching = true;
  try {
    if (prevId) {
      resetConnectionState();
      state.deviceId = null;
      await BleClient.disconnect(prevId).catch(() => {});
    }
    await scanAndConnect();
  } finally {
    state.switching = false;
  }
}

async function tryReconnectSaved() {
  let savedId = null;
  let savedName = null;
  try {
    savedId = localStorage.getItem(LS_BLE_ID);
    savedName = localStorage.getItem(LS_BLE_NAME);
  } catch (_) {}

  if (!savedId) {
    setOverlay(true, 'Switch the unit on, then scan for it.', false);
    return;
  }

  const label = getUnitLabel(savedId);
  try {
    await ensureBleInit();
    setOverlay(true, `Reconnecting to ${label || savedName || 'saved unit'}...`, true);
    const devices = await BleClient.getDevices([savedId]);
    const target = devices && devices.length ? devices[0] : { deviceId: savedId, name: savedName };
    await connectToDevice(target);
  } catch (_) {
    setOverlay(true, `Could not reach ${label || savedName || 'your unit'}. Switch it on, or choose another unit.`, false);
  }
}

function runCommand(bytes) {
  const arr = Array.from(bytes || []);
  if (!arr.length) return Promise.reject(new Error('Empty command'));
  const op = arr[0];

  const exec = async () => {
    if (!state.connected || !state.deviceId) throw new Error('Not connected');

    const replyPromise = new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        if (state.cmdReplyWaiter && state.cmdReplyWaiter.op === op) {
          state.cmdReplyWaiter = null;
          reject(new Error('Command timed out'));
        }
      }, 5000);

      state.cmdReplyWaiter = {
        op,
        resolve: (val) => {
          clearTimeout(timer);
          resolve(val);
        },
        reject: (err) => {
          clearTimeout(timer);
          reject(err);
        },
      };
    });

    await BleClient.write(
      state.deviceId,
      state.svcUuid,
      state.chars.cmd,
      numbersToDataView(arr)
    );

    const reply = await replyPromise;
    if (op === 0x07 && reply[1] === 0) {
      readConfig().catch(() => {});
    }
    return reply;
  };

  const p = state.cmdChain.then(exec, exec);
  state.cmdChain = p.catch(() => {});
  return p;
}

async function readConfig() {
  if (!state.connected || !state.deviceId) throw new Error('Not connected');
  const dv = await BleClient.read(state.deviceId, state.svcUuid, state.chars.config);
  return parseConfig(dv);
}

async function writeConfig(obj) {
  if (!state.connected || !state.deviceId) throw new Error('Not connected');
  const j = Math.round(Number(obj.jockey));
  const t = Math.round(Number(obj.track));
  const f = Number(obj.f);
  const r = Number(obj.r);
  const u = Number(obj.u);
  const payload = [
    j & 0xff, (j >> 8) & 0xff,
    t & 0xff, (t >> 8) & 0xff,
    f & 0xff, r & 0xff, u & 0xff,
  ];
  await BleClient.write(
    state.deviceId,
    state.svcUuid,
    state.chars.config,
    numbersToDataView(payload)
  );
  state.cfg = { jockey: j, track: t, f, r, u };
}

async function forgetUnit() {
  const prevId = state.deviceId;
  if (prevId) removeSavedUnit(prevId);
  resetConnectionState();
  state.deviceId = null;
  state.name = null;
  state.fw = null;
  state.hw = null;
  if (prevId) {
    await BleClient.disconnect(prevId).catch(() => {});
  }
  setOverlay(true, 'Switch the unit on, then scan for it.', false);
}

function getInfo() {
  const ap = activeSsidPass();
  const label = getUnitLabel(state.deviceId);
  return {
    connected: state.connected,
    id: state.deviceId,
    name: label || state.name,
    rawName: state.name,
    label,
    fw: state.fw,
    hw: state.hw,
    factoryLocked: state.factoryLocked,
    factoryPitch: state.factoryPitch,
    factoryRoll: state.factoryRoll,
    whoAmI: state.whoAmI,
    kind: state.kind,
    hasOta: state.hasOta,
    platform: Capacitor.getPlatform(),
    ssid: ap.ssid,
    pass: ap.pass,
  };
}

function jsonResponse(data, status = 200) {
  return new Response(JSON.stringify(data), {
    status,
    headers: { 'Content-Type': 'application/json' },
  });
}

const CRC_TBL = (() => {
  const t = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
    t[i] = c >>> 0;
  }
  return t;
})();

function crc32(bytes) {
  let c = 0xffffffff;
  for (let i = 0; i < bytes.length; i++) {
    c = CRC_TBL[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  }
  return (c ^ 0xffffffff) >>> 0;
}

const u32le = (n) => [n & 0xff, (n >>> 8) & 0xff, (n >>> 16) & 0xff, (n >>> 24) & 0xff];

async function otaFlash(rawBytes, onProgress) {
  if (!state.connected || !state.deviceId) throw new Error('Connect to your unit first.');
  if (!state.hasOta) {
    throw new Error('This unit is on older firmware without Bluetooth OTA. Do one Wi-Fi update (192.168.4.1) to V2 first.');
  }
  const data = rawBytes instanceof Uint8Array ? rawBytes : new Uint8Array(rawBytes);
  const total = data.length;
  if (total < 65536 || total > 3145728) {
    throw new Error('Invalid firmware file size.');
  }

  const report = (phase, sent) => {
    if (typeof onProgress === 'function') {
      onProgress({ phase, sent, total, pct: Math.min(100, Math.round((sent * 100) / total)) });
    }
  };

  let mtu = 185;
  try {
    const m = await BleClient.getMtu(state.deviceId);
    if (typeof m === 'number' && m >= 23) mtu = m;
  } catch (_) {}
  const chunkSize = Math.min(160, Math.max(20, mtu - 5));
  const crc = crc32(data);

  let ackWaiter = null;
  let lastAcked = 0;
  let otaNotifyErr = null;

  await BleClient.startNotifications(state.deviceId, state.svcUuid, state.chars.ota, (dv) => {
    if (!dv || dv.byteLength < 6) return;
    const op = dv.getUint8(0);
    const st = dv.getUint8(1);
    const written = dv.getUint32(2, true);
    if (op === 0x01) {
      if (st !== 0) {
        otaNotifyErr = new Error('Unit reported flash write error.');
        if (ackWaiter) { const w = ackWaiter; ackWaiter = null; w.reject(otaNotifyErr); }
        return;
      }
      lastAcked = written;
      report('flash', written);
      if (ackWaiter && (written >= ackWaiter.target || written >= total)) {
        const w = ackWaiter; ackWaiter = null; w.resolve(written);
      }
    }
  });

  const waitAck = (target) => {
    if (otaNotifyErr) return Promise.reject(otaNotifyErr);
    if (lastAcked >= target || lastAcked >= total) return Promise.resolve(lastAcked);
    return new Promise((resolve, reject) => {
      const t = setTimeout(() => {
        if (ackWaiter) { ackWaiter = null; reject(new Error('Bluetooth transfer stalled — stay closer to the unit and try again.')); }
      }, 8000);
      ackWaiter = {
        target,
        resolve: (v) => { clearTimeout(t); resolve(v); },
        reject: (e) => { clearTimeout(t); reject(e); },
      };
    });
  };

  let began = false;
  let useWriteNR = true;
  try {
    report('begin', 0);
    const beginReply = await runCommand([0x20, ...u32le(total), ...u32le(crc)]);
    if (!beginReply || beginReply[1] !== 0) {
      throw new Error('Unit refused firmware update.');
    }
    began = true;

    let offset = 0;
    while (offset < total) {
      const windowEnd = Math.min(total, offset + 2048);
      while (offset < windowEnd) {
        const end = Math.min(windowEnd, offset + chunkSize);
        const slice = data.subarray(offset, end);
        const dv = new DataView(slice.buffer, slice.byteOffset, slice.byteLength);
        if (useWriteNR) {
          try {
            await BleClient.writeWithoutResponse(state.deviceId, state.svcUuid, state.chars.ota, dv);
          } catch (_) {
            useWriteNR = false;
            await BleClient.write(state.deviceId, state.svcUuid, state.chars.ota, dv);
          }
        } else {
          await BleClient.write(state.deviceId, state.svcUuid, state.chars.ota, dv);
        }
        offset = end;
        if (useWriteNR) await new Promise((r) => setTimeout(r, 4));
      }
      await waitAck(windowEnd);
    }

    report('verify', total);
    const endReply = await runCommand([0x21]);
    if (!endReply || endReply[1] !== 0) {
      throw new Error('Firmware verification failed on unit — no changes applied.');
    }
    began = false;
    state.otaRebooting = true;
    report('reboot', total);
    return { ok: true };
  } catch (err) {
    if (began && state.connected) {
      await runCommand([0x22]).catch(() => {});
    }
    throw err;
  } finally {
    await BleClient.stopNotifications(state.deviceId, state.svcUuid, state.chars.ota).catch(() => {});
  }
}

function installNativeBridge() {
  window.LVLBridge = {
    command: runCommand,
    readConfig,
    writeConfig,
    readInfo,
    info: getInfo,
    cfg: () => ({ ...state.cfg }),
    telem: () => (state.telem ? { ...state.telem } : null),
    forget: forgetUnit,
    units: () => ({ activeId: state.deviceId, list: loadSavedUnits() }),
    switchTo: switchToUnit,
    scanNew: scanNewUnit,
    renameUnit: renameSavedUnit,
    removeUnit: removeSavedUnit,
    otaFlash,
    crc32,
  };

  window.LVLHaptic = () => {
    Haptics.vibrate({ duration: 450 }).catch(() => {});
  };

  window.LVLGeo = {
    getCurrentPosition(success, error, options) {
      Geolocation.getCurrentPosition(options || {})
        .then((pos) => {
          if (typeof success === 'function') success(pos);
        })
        .catch((err) => {
          if (typeof error === 'function') {
            const m = (err && err.message) ? err.message : '';
            const code = /denied|permission/i.test(m) ? 1 : (/timeout/i.test(m) ? 3 : 2);
            error({ code, message: m });
          }
        });
    },
  };

  window.LVLHttpGet = async (url) => {
    if (Capacitor.isNativePlatform()) {
      const res = await CapacitorHttp.get({ url });
      if (res.status < 200 || res.status >= 300) {
        throw new Error(`HTTP ${res.status}`);
      }
      return typeof res.data === 'string' ? JSON.parse(res.data) : res.data;
    }
    const r = await window.fetch(url);
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    return r.json();
  };

  window.LVLHttpGetBin = async (url) => {
    if (Capacitor.isNativePlatform()) {
      const res = await CapacitorHttp.get({ url, responseType: 'arraybuffer' });
      if (res.status < 200 || res.status >= 300) {
        throw new Error(`HTTP ${res.status}`);
      }
      if (typeof res.data === 'string') {
        const binStr = atob(res.data);
        const out = new Uint8Array(binStr.length);
        for (let i = 0; i < binStr.length; i++) out[i] = binStr.charCodeAt(i);
        return out;
      }
      if (res.data instanceof ArrayBuffer) return new Uint8Array(res.data);
      if (ArrayBuffer.isView(res.data)) return new Uint8Array(res.data.buffer, res.data.byteOffset, res.data.byteLength);
      throw new Error('Unexpected binary response');
    }
    const r = await window.fetch(url);
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    return new Uint8Array(await r.arrayBuffer());
  };

  const origFetch = window.fetch.bind(window);
  window.fetch = async (input, init) => {
    const url = typeof input === 'string' ? input : (input && input.url) || '';

    if (url.startsWith('/data')) {
      if (!state.connected || !state.telem || Date.now() - state.telemAt > 4000) {
        return jsonResponse({ error: 'offline' }, 503);
      }
      return jsonResponse(state.telem, 200);
    }

    if (url.startsWith('/tare')) {
      try {
        const reply = await runCommand([0x01]);
        if (!reply || reply[1] !== 0) {
          return jsonResponse({ error: 'tare_refused', status: reply ? reply[1] : 1 }, 503);
        }
        try {
          const dv = await BleClient.read(state.deviceId, state.svcUuid, state.chars.telem);
          parseTelemetry(dv);
        } catch (_) {}
        return jsonResponse({
          pitchOffset: state.telem ? state.telem.pitchOffset : 0,
          rollOffset: state.telem ? state.telem.rollOffset : 0,
        }, 200);
      } catch (_) {
        return jsonResponse({ error: 'tare_failed' }, 503);
      }
    }

    if (url.startsWith('/tempcal')) {
      try {
        const qIdx = url.indexOf('t=');
        const tempC = qIdx >= 0 ? parseFloat(url.slice(qIdx + 2)) : NaN;
        if (!Number.isFinite(tempC)) return jsonResponse({ error: 'bad_arg' }, 400);
        const v = Math.round(tempC * 10);
        const reply = await runCommand([0x02, v & 0xff, (v >> 8) & 0xff]);
        if (!reply || reply[1] !== 0) {
          return jsonResponse({ error: 'tempcal_refused' }, 503);
        }
        return jsonResponse({ ok: true }, 200);
      } catch (_) {
        return jsonResponse({ error: 'tempcal_failed' }, 503);
      }
    }

    return origFetch(input, init);
  };

  setInterval(() => {
    if (!state.connected || !state.deviceId) return;
    BleClient.readRssi(state.deviceId)
      .then((r) => {
        if (typeof r === 'number' && r < 0 && r > -120) {
          state.phoneRssi = r;
        }
      })
      .catch(() => {});
  }, 1500);
}

function keepScreenAwake() {
  KeepAwake.keepAwake()
    .then(() => {
      window.__nativeAwake = true;
    })
    .catch(() => {});
}

function init() {
  if (!Capacitor.isNativePlatform()) {
    return;
  }

  installNativeBridge();
  keepScreenAwake();

  const btn = $('bleBtn');
  if (btn) {
    btn.addEventListener('click', scanAndConnect);
  }

  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'visible') {
      keepScreenAwake();
      if (!state.connected && !state.connecting && !state.switching) {
        tryReconnectSaved();
      }
    }
  });

  tryReconnectSaved();
}

if (document.readyState === 'loading') {
  document.addEventListener('DOMContentLoaded', init);
} else {
  init();
}
