import {
  connectSpikeSerial,
  formatUsbId,
  isWebSerialAvailable,
  SPIKE_RT_SERIAL_BAUD_RATE,
} from "./serial.js";

const elements = {
  browserStatus: document.querySelector("#serial-browser-status"),
  deviceStatus: document.querySelector("#serial-device-status"),
  baudRate: document.querySelector("#serial-baud-rate"),
  connect: document.querySelector("#serial-connect"),
  disconnect: document.querySelector("#serial-disconnect"),
  clear: document.querySelector("#serial-clear"),
  save: document.querySelector("#serial-save"),
  log: document.querySelector("#serial-log"),
};

/* 1,800 rows x ~160 characters plus headers and diagnostics. */
const MAX_CONSOLE_CHARS = 750000;
let connection = null;
let busy = false;
let incomingSerialText = "";
let serialFlushTimer = null;
// Keep USB payload separately from the display; front + post logs may exceed the display cap.
const MAX_CAPTURE_CHARS = 5_000_000;
let captureChunks = [];
let captureChars = 0;
let captureDropped = 0;

function flushSerialDisplay() {
  serialFlushTimer = null;
  if (!incomingSerialText) return;
  if (elements.log.textContent === "デバッグ接続待ち") {
    elements.log.textContent = "";
  }
  elements.log.textContent += incomingSerialText;
  incomingSerialText = "";
  trimConsole();
  elements.log.scrollTop = elements.log.scrollHeight;
}

function timestamp() {
  return new Date().toLocaleTimeString("ja-JP");
}

function trimConsole() {
  if (elements.log.textContent.length <= MAX_CONSOLE_CHARS) return;
  elements.log.textContent =
    "[古いログを省略しました]\n" +
    elements.log.textContent.slice(-Math.floor(MAX_CONSOLE_CHARS * 0.8));
}

function appendNotice(message) {
  flushSerialDisplay();
  if (elements.log.textContent === "デバッグ接続待ち") {
    elements.log.textContent = "";
  }
  if (elements.log.textContent && !elements.log.textContent.endsWith("\n")) {
    elements.log.textContent += "\n";
  }
  elements.log.textContent += `[${timestamp()}] ${message}\n`;
  trimConsole();
  elements.log.scrollTop = elements.log.scrollHeight;
}

function appendSerialData(text) {
  if (!text) return;
  const remaining = MAX_CAPTURE_CHARS - captureChars;
  if (remaining > 0) {
    const chunk = text.slice(0, remaining);
    captureChunks.push(chunk);
    captureChars += chunk.length;
  }
  captureDropped += Math.max(0, text.length - Math.max(0, remaining));
  elements.save.disabled = captureChars === 0;
  incomingSerialText += text.replaceAll("\r\n", "\n").replaceAll("\r", "\n");
  /* Avoid rebuilding a large DOM text node for every short USB packet. */
  if (serialFlushTimer === null) {
    serialFlushTimer = setTimeout(flushSerialDisplay, 250);
  }
}

function updateControls() {
  const available = isWebSerialAvailable();
  elements.connect.disabled = busy || !available || Boolean(connection);
  elements.disconnect.disabled = busy || !connection;
  elements.clear.disabled = busy;
  elements.save.disabled = captureChars === 0;
}

function setBusy(value) {
  busy = value;
  updateControls();
}

function setDisconnected(message = "未接続") {
  connection = null;
  elements.deviceStatus.textContent = message;
  elements.deviceStatus.className = "";
  updateControls();
}

async function connectSerial() {
  setBusy(true);
  elements.deviceStatus.textContent = "接続中";
  elements.deviceStatus.className = "";

  let opened = null;
  try {
    opened = await connectSpikeSerial({
      onData: appendSerialData,
      onError: (error) => {
        appendNotice(
          `シリアル受信エラー: ${error instanceof Error ? error.message : String(error)}`,
        );
      },
      onDisconnect: () => {
        if (connection === opened) {
          appendNotice("SPIKE-RT USBシリアルが切断されました。");
          setDisconnected("切断済み");
        }
      },
    });
    connection = opened;

    const { usbVendorId, usbProductId } = connection.info;
    elements.deviceStatus.textContent =
      `接続済み (VID=${formatUsbId(usbVendorId)}, PID=${formatUsbId(usbProductId)})`;
    elements.deviceStatus.className = "status-good";
    appendNotice(
      `SPIKE-RT USBシリアルへ接続しました (${SPIKE_RT_SERIAL_BAUD_RATE} bps)。`,
    );
  } catch (error) {
    setDisconnected("接続失敗");
    elements.deviceStatus.className = "status-error";
    appendNotice(error instanceof Error ? error.message : String(error));
  } finally {
    setBusy(false);
  }
}

async function disconnectSerial() {
  if (!connection) return;
  setBusy(true);
  const current = connection;
  try {
    await current.close();
    appendNotice("SPIKE-RT USBシリアルとの接続を解除しました。");
  } catch (error) {
    appendNotice(
      `シリアル切断時の警告: ${error instanceof Error ? error.message : String(error)}`,
    );
  } finally {
    if (connection === current) {
      setDisconnected();
    }
    setBusy(false);
  }
}

function clearConsole() {
  incomingSerialText = "";
  captureChunks = [];
  captureChars = captureDropped = 0;
  elements.save.disabled = true;
  elements.log.textContent = "";
}

elements.connect.addEventListener("click", connectSerial);
elements.disconnect.addEventListener("click", disconnectSerial);
elements.clear.addEventListener("click", clearConsole);
elements.save.addEventListener("click", () => {
  if (!captureChars) return;
  const parts = captureDropped
    ? [...captureChunks, "\r\n# WEB_CAPTURE_TRUNCATED,dropped_chars=" + captureDropped + "\r\n"]
    : captureChunks;
  const url = URL.createObjectURL(new Blob(parts, { type: "text/plain;charset=utf-8" }));
  const a = document.createElement("a");
  a.href = url;
  a.download = "spike-rt-usb-" + new Date().toISOString().replaceAll(":", "-") + ".txt";
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});
elements.baudRate.textContent = `${SPIKE_RT_SERIAL_BAUD_RATE} bps`;

if (isWebSerialAvailable()) {
  elements.browserStatus.textContent = "利用可能（Chrome / Edge）";
  elements.browserStatus.className = "status-good";
} else {
  elements.browserStatus.textContent = "利用不可";
  elements.browserStatus.className = "status-error";
  appendNotice(
    "Web Serialを利用できません。HTTPS上のChromeまたはEdgeで開いてください。",
  );
}

updateControls();
