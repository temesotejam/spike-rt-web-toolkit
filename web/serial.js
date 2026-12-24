export const SPIKE_RT_SERIAL_BAUD_RATE = 115200;

export function isWebSerialAvailable() {
  return Boolean(window.isSecureContext && navigator.serial);
}

function messageOf(error) {
  return error instanceof Error ? error.message : String(error);
}

export function formatUsbId(value) {
  if (!Number.isInteger(value)) return "—";
  return `0x${value.toString(16).padStart(4, "0")}`;
}

export class SpikeSerialConnection {
  constructor(port, callbacks = {}) {
    this.port = port;
    this.info = port.getInfo();
    this.onData = callbacks.onData ?? (() => {});
    this.onError = callbacks.onError ?? (() => {});
    this.onDisconnect = callbacks.onDisconnect ?? (() => {});
    this.reader = null;
    this.readTask = null;
    this.decoder = new TextDecoder();
    this.closed = false;
    this.closing = false;
  }

  async open() {
    await this.port.open({ baudRate: SPIKE_RT_SERIAL_BAUD_RATE, bufferSize: 65536 });
    this.readTask = this.readLoop();
    return this;
  }

  async readLoop() {
    // A recoverable Web Serial stream error can replace the readable stream.
    // Release the old reader and keep draining; only close on disconnection or
    // bounded repeated immediate failures. The capture remains in the UI.
    let consecutiveErrors = 0;
    try {
      while (!this.closed && this.port.readable) {
        try {
          this.reader = this.port.readable.getReader();
          while (!this.closed) {
            const { value, done } = await this.reader.read();
            if (done) return;
            if (value?.byteLength) {
              consecutiveErrors = 0;
              const text = this.decoder.decode(value, { stream: true });
              if (text) this.onData(text);
            }
          }
        } catch (error) {
          if (this.closed) break;
          this.onError(error);
          if (++consecutiveErrors >= 3) break;
        } finally {
          if (this.reader) {
            try { this.reader.releaseLock(); } catch {}
            this.reader = null;
          }
        }
      }
    } finally {
      const tail = this.decoder.decode();
      if (tail) this.onData(tail);
      if (!this.closed) {
        this.closed = true;
        // Without closing here the UI may permit a reconnect while the old
        // port remains open after an error.
        try { await this.port.close(); } catch {}
        this.onDisconnect();
      }
    }
  }

  async close() {
    if (this.closing) return;
    this.closing = true;
    this.closed = true;

    try {
      if (this.reader) {
        try {
          await this.reader.cancel();
        } catch {
          // Ignore cancellation errors while a USB device is disappearing.
        }
      }

      if (this.readTask) {
        try {
          await this.readTask;
        } catch {
          // readLoop reports unexpected errors through onError.
        }
      }

      try {
        await this.port.close();
      } catch (error) {
        if (!/disconnected|not open|NetworkError|InvalidStateError/i.test(messageOf(error))) {
          throw error;
        }
      }
    } finally {
      this.closing = false;
    }
  }
}

export async function connectSpikeSerial(callbacks = {}) {
  if (!isWebSerialAvailable()) {
    throw new Error(
      "このブラウザではWeb Serialを利用できません。HTTPS上のChromeまたはEdgeを使用してください。",
    );
  }

  // Do not filter by VID/PID here. The browser shows the serial ports that
  // Windows exposes, and the user chooses the SPIKE-RT COM port explicitly.
  // This avoids coupling the debug console to a particular USB descriptor.
  const port = await navigator.serial.requestPort();

  const connection = new SpikeSerialConnection(port, callbacks);
  try {
    return await connection.open();
  } catch (error) {
    try {
      await port.close();
    } catch {
      // Port may not have opened, or may already be disconnected.
    }
    throw new Error(`USBシリアル接続に失敗しました: ${messageOf(error)}`);
  }
}
