/**
 * Solar Mind — Real-time API Layer (ESP32 Integrated)
 * ══════════════════════════════════════════════════
 */

const ESP32_IP = "172.20.10.10";
const WS_URL = `ws://${ESP32_IP}:81`;

// ─── Weather API (Open-Meteo) ────────────────────────────────────────────────
const WEATHER_API_URL =
  "https://api.open-meteo.com/v1/forecast?latitude=31.0364&longitude=31.3807&current_weather=true";

export async function fetchWeather() {
  const response = await fetch(WEATHER_API_URL);
  if (!response.ok) throw new Error(`Weather API error: ${response.status}`);
  const data = await response.json();
  return data.current_weather;
}

// ─── WebSocket Management (Singleton) ───────────────────────────────────────
let socket = null;
let listeners = new Set(); // كل الـ callbacks اللي مستنية بيانات
let reconnectTimer = null;
let intentionallyClosed = false;

/**
 * التأكد إن الـ WebSocket شغال — لو مش شغال بنفتحه مرة واحدة بس.
 * كل View بتنده addListener / removeListener بدل ما تفتح وتقفل اتصال لوحدها.
 */
function ensureConnection() {
  // لو الـ socket شغال أو لسه بيفتح، مش محتاجين نعمل حاجة
  if (
    socket &&
    (socket.readyState === WebSocket.OPEN ||
      socket.readyState === WebSocket.CONNECTING)
  ) {
    return;
  }

  intentionallyClosed = false;
  socket = new WebSocket(WS_URL);

  socket.onopen = () => {
    console.log("[Solar Mind] Connected to ESP32");
    // لو فيه أوامر كانت مستنية الاتصال يفتح، بنبعتها دلوقتي
    flushPendingCommands();
  };

  socket.onmessage = (event) => {
    const rawData = event.data;
    const parsedData = parseMegaTelemetry(rawData);
    if (parsedData) {
      // بنبعت البيانات لكل الـ listeners المسجلين
      listeners.forEach((cb) => cb(parsedData));
    }
  };

  socket.onerror = (error) =>
    console.error("[Solar Mind] WebSocket Error:", error);

  socket.onclose = () => {
    console.log("[Solar Mind] Connection Closed");
    socket = null;
    // إعادة الاتصال تلقائياً لو لسه فيه listeners مستنيين (ومش إحنا اللي قفلنا الاتصال)
    if (listeners.size > 0 && !intentionallyClosed) {
      reconnectTimer = setTimeout(() => {
        console.log("[Solar Mind] Reconnecting...");
        ensureConnection();
      }, 2000);
    }
  };
}

/**
 * تسجيل callback يستقبل بيانات الـ Telemetry — بيفتح الاتصال تلقائياً لو مش مفتوح.
 * بيرجع دالة لإلغاء التسجيل (زي الـ useEffect cleanup).
 */
export function connectTelemetry(onDataReceived) {
  listeners.add(onDataReceived);
  ensureConnection();

  // بنرجع دالة cleanup بدل ما نرجع الـ socket نفسه
  return function unsubscribe() {
    listeners.delete(onDataReceived);
    // لو مفيش حد بيسمع خلاص، نقفل الاتصال بعد شوية
    if (listeners.size === 0) {
      intentionallyClosed = true;
      clearTimeout(reconnectTimer);
      if (socket) {
        socket.close();
        socket = null;
      }
    }
  };
}

/**
 * تحويل نص الأردوينو (V:12,I:1) إلى Object
 */
function parseMegaTelemetry(str) {
  try {
    const startIndex = str.indexOf("V:");
    if (startIndex === -1) {
      return null;
    }
    const cleanStr = str.substring(startIndex);
    const pairs = cleanStr.split(",");
    const result = {};
    let hasTelemetry = false;
    pairs.forEach((pair) => {
      const parts = pair.split(":");
      if (parts.length < 2) return;
      const key = parts[0].trim();
      const val = parts[1].trim();
      if (key === "V") { result.voltage = parseFloat(val); hasTelemetry = true; }
      if (key === "I") { result.current = parseFloat(val); hasTelemetry = true; }
      if (key === "P") { result.power = parseFloat(val); hasTelemetry = true; }
      if (key === "T") { result.panelTemp = parseFloat(val); hasTelemetry = true; }
      if (key === "AZ") { result.azimuth = parseFloat(val); hasTelemetry = true; }
      if (key === "EL") { result.elevation = parseFloat(val); hasTelemetry = true; }
      if (key === "M") { result.mode = val; hasTelemetry = true; }
    });
    return hasTelemetry ? result : null;
  } catch (e) {
    console.error("Parsing error:", e);
    return null;
  }
}

// ─── Control Commands (إرسال الأوامر للهاردوير) ───────────────────────────────

// قائمة انتظار للأوامر اللي بتتبعت قبل ما الاتصال يفتح
let pendingCommands = [];

function flushPendingCommands() {
  if (socket && socket.readyState === WebSocket.OPEN) {
    pendingCommands.forEach((cmd) => {
      socket.send(cmd);
      console.log(`[Solar Mind] Queued command sent: ${cmd}`);
    });
    pendingCommands = [];
  }
}

export function sendCommand(command) {
  // نتأكد إن الاتصال مفتوح
  ensureConnection();

  if (socket && socket.readyState === WebSocket.OPEN) {
    socket.send(command);
    console.log(`[Solar Mind] Command sent: ${command}`);
  } else {
    // لو الاتصال لسه بيفتح، نحط الأمر في قائمة الانتظار
    console.log(`[Solar Mind] Command queued (socket connecting): ${command}`);
    pendingCommands.push(command);
  }
}

// دوال مساعدة للتحكم اليدوي
export const controls = {
  moveUp: () => sendCommand("DIR:UP"),
  moveDown: () => sendCommand("DIR:DOWN"),
  moveRight: () => sendCommand("DIR:RIGHT"),
  moveLeft: () => sendCommand("DIR:LEFT"),
  stop: () => sendCommand("DIR:STOP"),
  setManual: () => sendCommand("MODE:MANUAL"),
  setRTC: () => sendCommand("MODE:RTC"),
  setLDR: () => sendCommand("MODE:LDR"),
  setSafe: () => sendCommand("MODE:SAFE"),
  setAuto: () => sendCommand("MODE:RTC"),
  startCleaning: () => sendCommand("ACT:CLEAN"),
  cooling: () => sendCommand("ACT:COOLING"),
  wiperUp: () => sendCommand("WIPER:UP"),
  wiperDown: () => sendCommand("WIPER:DOWN"),
};
