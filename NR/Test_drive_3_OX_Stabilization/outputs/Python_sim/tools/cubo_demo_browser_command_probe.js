/*
 * Read-only browser-side tap for the colleague Cube demo.
 *
 * Paste this file into DevTools Console while http://192.168.4.1 is open.
 * It wraps WebSocket.send without changing payloads or sending new messages.
 * It captures exact CBC1 command bytes, command ID, sequence, and six float32
 * arguments. Pair its downloaded JSON with cubo_demo_observer.py's server log
 * to correlate transmitted commands with CBA1 acknowledgements and CBTM data.
 *
 * This does not inspect Cube firmware internals or CAN-FD frames.
 */
(() => {
  'use strict';

  const globalName = '__cuboDemoCommandProbe';
  if (window[globalName]?.active) {
    console.info(`${globalName} is already active.`);
    return window[globalName];
  }

  const commandNames = {
    1: 'PING', 2: 'SET_MODE', 5: 'SET_PWM', 6: 'SET_STREAM',
    8: 'STOP', 10: 'SET_BATT_LIMIT', 11: 'SET_BUZZER',
    12: 'SET_FOCUS', 14: 'SET_VISION', 17: 'SET_WHEEL_MODES',
  };
  const records = [];
  const maxRecords = 20000;
  const originalSend = WebSocket.prototype.send;

  function bytesOf(data) {
    if (data instanceof ArrayBuffer) return new Uint8Array(data);
    if (ArrayBuffer.isView(data))
      return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
    return null;
  }

  function hexOf(bytes) {
    return Array.from(bytes, (b) => b.toString(16).padStart(2, '0')).join('');
  }

  function record(data, socket) {
    const bytes = bytesOf(data);
    const row = {
      event: 'browser_websocket_tx',
      utc: new Date().toISOString(),
      performance_ms: Number(performance.now().toFixed(3)),
      url: socket.url,
      ready_state: socket.readyState,
      data_type: data?.constructor?.name || typeof data,
      byte_length: bytes?.byteLength ?? null,
    };

    if (bytes && bytes.byteLength >= 8 &&
        String.fromCharCode(...bytes.subarray(0, 4)) === 'CBC1') {
      const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
      const commandId = view.getUint16(4, true);
      const sequence = view.getUint16(6, true);
      const args = [];
      for (let i = 0; i < 6 && 8 + i * 4 + 4 <= bytes.byteLength; i++)
        args.push(view.getFloat32(8 + i * 4, true));
      Object.assign(row, {
        protocol: 'CBC1',
        command_id: commandId,
        command_name: commandNames[commandId] || 'UNKNOWN',
        sequence,
        arguments_float32_le: args,
        payload_hex: hexOf(bytes),
      });
    } else if (bytes) {
      row.prefix_ascii = String.fromCharCode(...bytes.subarray(0, Math.min(8, bytes.length)))
        .replace(/[^\x20-\x7e]/g, '.');
    }

    records.push(row);
    if (records.length > maxRecords) records.splice(0, records.length - maxRecords);
  }

  function tappedSend(data) {
    try { record(data, this); }
    catch (error) {
      records.push({ event: 'probe_capture_error', utc: new Date().toISOString(),
                     error: String(error) });
    }
    return originalSend.call(this, data);
  }
  tappedSend.__cuboDemoProbe = true;
  WebSocket.prototype.send = tappedSend;

  const api = {
    active: true,
    records,
    export() {
      return JSON.stringify({
        format: 'cubo-demo-browser-command-trace-v1',
        captured_at_utc: new Date().toISOString(),
        note: 'Browser-to-Cube WebSocket send calls only; delivery is established by matching CBA1 ACKs.',
        records,
      }, null, 2);
    },
    download() {
      const blob = new Blob([this.export()], { type: 'application/json' });
      const url = URL.createObjectURL(blob);
      const link = document.createElement('a');
      link.href = url;
      link.download = `cubo-demo-browser-tx-${new Date().toISOString().replace(/[:.]/g, '-')}.json`;
      document.body.appendChild(link);
      link.click();
      link.remove();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    },
    restore() {
      if (WebSocket.prototype.send === tappedSend) WebSocket.prototype.send = originalSend;
      this.active = false;
    },
  };
  Object.defineProperty(window, globalName, { value: api, configurable: true });
  console.info(`${globalName} installed; no commands were sent. ` +
    `Capture currently-open and future WebSocket sends. Run ${globalName}.download() to save the trace.`);
  return api;
})();
