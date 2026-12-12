#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

// ================= WIFI SETTINGS =================
const char* WIFI_SSID = "YOUR_HOTSPOT_NAME";
const char* WIFI_PASS = "YOUR_HOTSPOT_PASSWORD";
const char* MDNS_NAME = "robotarm"; // http://robotarm.local

#define HTTP_PORT 80
#define TCP_PORT  8080

// ================= MOTOR PINS =================
#define M1_IN1 17
#define M1_IN2 16

#define M2_IN3 19
#define M2_IN4 18

// ================= ENCODER PINS =================
#define ENC1_A 26
#define ENC1_B 25

#define ENC2_A 33
#define ENC2_B 32

// ================= LCD =================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ================= NETWORK SERVERS =================
WebServer httpServer(HTTP_PORT);
WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;

char tcpBuf[64];
size_t tcpBufIdx = 0;

// ================= SYSTEM MODES =================
enum SystemMode {
  MODE_IDLE,      // قبل Start أو بعد Stop
  MODE_READY,     // بعد Start وقبل اختيار الوضع
  MODE_SWITCHING, // انتظار 3 ثواني للتحويل الآمن بين المودين
  MODE_MANUAL,    // التحكم اليدوي من الصفحة
  MODE_MOTION     // التحكم باليد عبر TCP
};

SystemMode currentMode = MODE_IDLE;
SystemMode pendingMode = MODE_READY;

const unsigned long SWITCH_DELAY_MS = 3000;
unsigned long switchStartTime = 0;

// ================= MOTION DATA (FROM TCP) =================
float handPitch = 0;
float handRoll = 0;
unsigned long lastPacketTime = 0;
bool tcpConnected = false;

// ================= ENCODER COUNTS =================
volatile long count1 = 0;
volatile long count2 = 0;

// ================= PID VARIABLES =================
float Kp1 = 1.55;
float Ki1 = 0.02;
float Kd1 = 0.1;

float Kp2 = 1.55;
float Ki2 = 0.02;
float Kd2 = 0.1;

float integral1 = 0;
float integral2 = 0;

float previousError1 = 0;
float previousError2 = 0;

// ================= TARGET POSITIONS =================
float target1 = 0;
float target2 = 0;

// ================= MANUAL SPEED SETTINGS =================
float manualSpeed1 = 0; // 0 .. MAX_COUNTS_PER_SEC
float manualSpeed2 = 0;

// ================= LIVE TELEMETRY FOR WEB =================
long livePos1 = 0;
long livePos2 = 0;
float liveSpeed1 = 0;
float liveSpeed2 = 0;

// ================= GESTURE SETTINGS =================
const float DEAD_ZONE = 5.0;
const float MAX_TILT = 30.0;
const float MAX_COUNTS_PER_SEC = 60.0;

// Set these after measuring the actual mechanical limits
const long MIN_TARGET1 = 0;
const long MAX_TARGET1 = 1030;

const long MIN_TARGET2 = 0;
const long MAX_TARGET2 = 1030;

// ================= TIMING =================
unsigned long previousTime = 0;
unsigned long lastLCDTime = 0;

// ================= DYNAMICS & TELEMETRY =================
const float COUNTS_PER_REV = 1030.0f; // GA25-370 (11 PPR * 46.8 * 2X)
const float DEG_PER_COUNT  = 360.0f / COUNTS_PER_REV;
const float DEG2RAD_F      = 0.0174532925f;

const float LINK1_LEN   = 0.20f;  // 20 cm (Vertical column)
const float LINK1_MASS  = 0.060f; // 60 g
const float LINK2_LEN   = 0.15f;  // 15 cm (Pitch arm)
const float LINK2_MASS  = 0.040f; // 40 g
const float MOTOR2_MASS = 0.100f; // 100 g (Mounted on top of Link 1)
const float GRAVITY     = 9.81f;

// Self-inertia around vertical Yaw axis (Link 1 column + Motor 2 body)
const float I1_BASE  = 0.000034f; // kg·m²
const float I2_CONST = (1.0f / 3.0f) * LINK2_MASS * LINK2_LEN * LINK2_LEN; // 0.0003 kg·m²

const unsigned long DYN_PERIOD_MS = 50; // 20 Hz clean differentiation
unsigned long lastDynTime = 0;

float pos1Deg = 0, pos2Deg = 0;
float prevPos1Deg = 0, prevPos2Deg = 0;
float vel1Deg = 0, vel2Deg = 0;
float prevVel1Deg = 0, prevVel2Deg = 0;
float acc1Deg = 0, acc2Deg = 0;
float torque1Nm = 0, torque2Nm = 0;

// ================= WEB PAGE (PASTE FINAL HTML HERE) =================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Eslam and Partners | 2-DOF Robotic Arm</title>
  <style>
    :root {
      --bg: #070b14;
      --card: rgba(15, 23, 42, 0.84);
      --card-solid: #111a2e;
      --surface: #0b1220;
      --border: rgba(148, 163, 184, 0.16);
      --text: #f8fafc;
      --muted: #94a3b8;
      --cyan: #00f5d4;
      --blue: #38bdf8;
      --indigo: #818cf8;
      --purple: #c084fc;
      --amber: #ff9f1c;
      --rose: #fb7185;
      --emerald: #10b981;
      --rgb: linear-gradient(90deg, #00f5d4, #6366f1, #ec4899, #ff9f1c, #10b981, #00f5d4);
      --gold-diamond: linear-gradient(90deg, #fef08a, #fbbf24, #ffffff, #bae6fd, #67e8f9, #fde68a, #f59e0b, #ffffff, #fef08a);
      --diamond: linear-gradient(90deg, #e0f2fe, #ffffff, #67e8f9, #c4b5fd, #ffffff, #7dd3fc, #e0f2fe);
    }

    * { box-sizing: border-box; margin: 0; padding: 0; }

    body {
      font-family: 'Segoe UI', system-ui, -apple-system, sans-serif;
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
      padding: 14px;
      position: relative;
      overflow-x: hidden;
    }

    /* Animated RGB Ambient Glow Orbs */
    .bg-orbs {
      position: fixed;
      inset: 0;
      z-index: -1;
      overflow: hidden;
      pointer-events: none;
    }

    .orb {
      position: absolute;
      border-radius: 50%;
      filter: blur(85px);
      opacity: 0.24;
      animation: floatOrb 12s ease-in-out infinite alternate;
    }

    .orb1 { width: 340px; height: 340px; background: #00f5d4; top: -90px; left: -70px; }
    .orb2 { width: 390px; height: 390px; background: #7c3aed; bottom: -110px; right: -80px; animation-delay: -4s; }
    .orb3 { width: 280px; height: 280px; background: #ec4899; top: 42%; left: 54%; opacity: 0.16; animation-delay: -8s; }

    @keyframes floatOrb {
      0% { transform: translate(0, 0) scale(1); }
      100% { transform: translate(35px, 28px) scale(1.14); }
    }

    @keyframes rgbFlow {
      0% { background-position: 0% 50%; }
      100% { background-position: 300% 50%; }
    }

    @keyframes fadeUp {
      from { opacity: 0; transform: translateY(14px); }
      to { opacity: 1; transform: translateY(0); }
    }

    @keyframes diamondFloat {
      0%, 100% { transform: translateY(0) scale(1); filter: drop-shadow(0 0 18px rgba(103, 232, 249, 0.7)); }
      50% { transform: translateY(-8px) scale(1.06); filter: drop-shadow(0 0 30px rgba(255, 255, 255, 0.95)); }
    }

    .container {
      max-width: 1180px;
      margin: 0 auto;
      display: flex;
      flex-direction: column;
      gap: 16px;
    }

    /* Persistent Branded Header */
    .header {
      background: var(--card);
      backdrop-filter: blur(16px);
      border: 1px solid var(--border);
      border-radius: 18px;
      overflow: hidden;
      box-shadow: 0 12px 32px rgba(0, 0, 0, 0.45);
    }

    .rgb-strip {
      height: 4px;
      width: 100%;
      background: var(--rgb);
      background-size: 300% 100%;
      animation: rgbFlow 5.5s linear infinite;
    }

    .header-inner {
      padding: 14px 18px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 12px;
    }

    .brand-icon {
      width: 44px;
      height: 44px;
      border-radius: 12px;
      background: linear-gradient(135deg, #1e293b, #0f172a);
      border: 1px solid rgba(0, 245, 212, 0.3);
      display: flex;
      align-items: center;
      justify-content: center;
      box-shadow: 0 0 16px rgba(0, 245, 212, 0.2);
      flex-shrink: 0;
    }

    .brand-name {
      font-size: 1.18rem;
      font-weight: 800;
      letter-spacing: 0.4px;
      background: var(--rgb);
      background-size: 300% 100%;
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      animation: rgbFlow 6.5s linear infinite;
    }

    .brand-sub {
      font-size: 0.78rem;
      color: var(--muted);
      font-weight: 600;
    }

    .header-right {
      display: flex;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
    }

    .badge {
      display: inline-flex;
      align-items: center;
      gap: 6px;
      padding: 6px 12px;
      border-radius: 999px;
      font-size: 0.78rem;
      font-weight: 700;
      background: rgba(30, 41, 59, 0.8);
      border: 1px solid var(--border);
      color: var(--muted);
    }

    .badge .dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: #64748b;
    }

    .badge.online { color: var(--cyan); background: rgba(0, 245, 212, 0.12); border-color: rgba(0, 245, 212, 0.4); }
    .badge.online .dot { background: var(--cyan); animation: pulseDot 1.5s infinite; }
    .badge.manual { color: var(--blue); background: rgba(56, 189, 248, 0.12); border-color: rgba(56, 189, 248, 0.4); }
    .badge.manual .dot { background: var(--blue); animation: pulseDot 1.5s infinite; }
    .badge.motion { color: var(--purple); background: rgba(192, 132, 252, 0.12); border-color: rgba(192, 132, 252, 0.4); }
    .badge.motion .dot { background: var(--purple); animation: pulseDot 1.5s infinite; }

    @keyframes pulseDot {
      0% { box-shadow: 0 0 0 0 rgba(0, 245, 212, 0.7); }
      70% { box-shadow: 0 0 0 9px rgba(0, 245, 212, 0); }
      100% { box-shadow: 0 0 0 0 rgba(0, 245, 212, 0); }
    }

    .btn-demo {
      padding: 6px 13px;
      font-size: 0.78rem;
      font-weight: 700;
      border-radius: 999px;
      border: 1.5px solid var(--amber);
      background: rgba(255, 159, 28, 0.1);
      color: var(--amber);
      cursor: pointer;
      transition: all 0.2s;
    }

    .btn-demo.on {
      background: var(--amber);
      color: #0b0f19;
      box-shadow: 0 0 16px rgba(255, 159, 28, 0.5);
    }

    /* Welcome / Start Hero Card */
    .hero-wrap {
      position: relative;
      border-radius: 24px;
      padding: 2.5px;
      background: var(--rgb);
      background-size: 300% 100%;
      animation: rgbFlow 5.5s linear infinite, fadeUp 0.45s ease;
      box-shadow: 0 0 42px rgba(99, 102, 241, 0.25);
    }

    .hero-card {
      background: rgba(11, 18, 32, 0.94);
      backdrop-filter: blur(18px);
      border-radius: 22px;
      padding: 34px 24px;
      text-align: center;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 14px;
    }

    .team-pill {
      display: inline-flex;
      align-items: center;
      gap: 10px;
      padding: 11px 28px;
      border-radius: 999px;
      background: rgba(0, 245, 212, 0.1);
      border: 1.5px solid rgba(0, 245, 212, 0.45);
      font-size: clamp(1.36rem, 3.1vw, 1.72rem);
      font-weight: 900;
      letter-spacing: 1px;
      text-transform: uppercase;
      color: var(--cyan);
      box-shadow: 0 0 24px rgba(0, 245, 212, 0.22);
    }

    .hero-title {
      font-size: clamp(1.9rem, 4.2vw, 2.6rem);
      font-weight: 900;
      color: #fff;
      letter-spacing: -0.4px;
      text-shadow: 0 0 24px rgba(0, 245, 212, 0.25);
    }

    .hero-desc {
      max-width: 490px;
      font-size: 0.96rem;
      color: var(--muted);
      line-height: 1.55;
    }

    /* Start Screen Credits Block (Only on Start Screen) */
    .hero-credits {
      margin-top: 8px;
      padding-top: 18px;
      width: 100%;
      max-width: 740px;
      border-top: 1px solid rgba(148, 163, 184, 0.2);
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 12px;
    }

    .hero-eng {
      font-size: clamp(1.32rem, 2.9vw, 1.62rem);
      font-weight: 700;
      color: #cbd5e1;
      letter-spacing: 0.3px;
    }

    .hero-eng span {
      font-weight: 900;
      background: var(--rgb);
      background-size: 300% 100%;
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      animation: rgbFlow 6s linear infinite;
    }

    .hero-supervisor {
      font-family: 'Times New Roman', Times, Georgia, serif;
      font-size: clamp(1.68rem, 4.0vw, 2.35rem);
      font-weight: 700;
      letter-spacing: 0.7px;
      line-height: 1.3;
      background: var(--gold-diamond);
      background-size: 300% 100%;
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      animation: rgbFlow 4.5s linear infinite;
      filter: drop-shadow(0 0 18px rgba(251, 191, 36, 0.35)) drop-shadow(0 0 8px rgba(186, 230, 253, 0.3));
      padding: 4px 10px;
    }

    /* Animated 2-DOF Robotic Arm SVG */
    .arm-svg-box {
      width: 150px;
      height: 150px;
      position: relative;
      display: flex;
      align-items: center;
      justify-content: center;
    }

    .arm-pitch {
      transform-origin: 75px 52px;
      animation: armPitch 3.2s ease-in-out infinite;
    }

    @keyframes armPitch {
      0%, 100% { transform: rotate(-18deg); }
      50% { transform: rotate(22deg); }
    }

    .arm-ring {
      transform-origin: 75px 124px;
      animation: ringPulse 2.4s ease-out infinite;
    }

    @keyframes ringPulse {
      0% { opacity: 0.9; transform: scale(0.85); }
      100% { opacity: 0; transform: scale(1.38); }
    }

    /* Buttons */
    .btn {
      border: none;
      border-radius: 14px;
      padding: 13px 22px;
      font-size: 0.96rem;
      font-weight: 800;
      cursor: pointer;
      color: #fff;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 10px;
      transition: transform 0.2s cubic-bezier(0.22, 1, 0.36, 1), box-shadow 0.2s ease, opacity 0.2s ease, filter 0.2s ease;
    }

    .btn:active { transform: scale(0.96); }

    .btn-start {
      margin-top: 6px;
      width: 100%;
      max-width: 320px;
      padding: 16px 28px;
      font-size: 1.12rem;
      border-radius: 16px;
      background: var(--rgb);
      background-size: 300% 100%;
      animation: rgbFlow 4.5s linear infinite;
      color: #fff;
      text-shadow: 0 1px 6px rgba(0, 0, 0, 0.4);
      box-shadow: 0 0 30px rgba(0, 245, 212, 0.35);
    }

    .btn-start:hover { transform: translateY(-2px); box-shadow: 0 0 42px rgba(99, 102, 241, 0.55); }

    .btn-manual {
      background: linear-gradient(135deg, #0284c7, #00f5d4);
      color: #04131a;
      box-shadow: 0 4px 14px rgba(0, 245, 212, 0.22);
    }

    .btn-motion {
      background: linear-gradient(135deg, #7c3aed, #ec4899);
      box-shadow: 0 4px 14px rgba(192, 132, 252, 0.24);
    }

    .btn-stop {
      background: linear-gradient(135deg, #dc2626, #f43f5e);
      box-shadow: 0 4px 14px rgba(244, 63, 94, 0.28);
    }
    .btn-stop:hover { transform: translateY(-2px); box-shadow: 0 0 28px rgba(244, 63, 94, 0.6); }

    /* 3D Pop-Out Active Mode Button */
    .btn-mode-dim {
      opacity: 0.52;
      filter: saturate(0.75);
      transform: translateY(1px) scale(0.97);
    }
    .btn-mode-dim:hover {
      opacity: 0.85;
      transform: translateY(-1px) scale(0.99);
    }

    .btn-3d-manual {
      opacity: 1 !important;
      filter: none !important;
      transform: translateY(-6px) scale(1.035);
      border: 2px solid #ffffff;
      box-shadow:
        0 6px 0 #0369a1,
        0 12px 26px rgba(0, 245, 212, 0.55),
        0 0 24px rgba(56, 189, 248, 0.65);
    }

    .btn-3d-motion {
      opacity: 1 !important;
      filter: none !important;
      transform: translateY(-6px) scale(1.035);
      border: 2px solid #ffffff;
      box-shadow:
        0 6px 0 #6d28d9,
        0 12px 26px rgba(236, 72, 153, 0.55),
        0 0 24px rgba(192, 132, 252, 0.65);
    }

    .btn-send {
      width: 100%;
      margin-top: 16px;
      padding: 15px;
      background: var(--rgb);
      background-size: 300% 100%;
      animation: rgbFlow 6s linear infinite;
      color: #fff;
      text-shadow: 0 1px 6px rgba(0, 0, 0, 0.4);
      box-shadow: 0 0 24px rgba(56, 189, 248, 0.3);
    }
    .btn-send:hover { transform: translateY(-1px); box-shadow: 0 0 32px rgba(0, 245, 212, 0.45); }

    /* Animated SVG Icons */
    .spin-slow { animation: spin 7s linear infinite; }
    .wave-pulse { animation: waveFade 1.8s ease-in-out infinite; }
    @keyframes spin { to { transform: rotate(360deg); } }
    @keyframes waveFade { 0%,100% { opacity: 0.35; } 50% { opacity: 1; } }

    /* Cards */
    .card {
      background: var(--card);
      backdrop-filter: blur(16px);
      border: 1px solid var(--border);
      border-radius: 18px;
      padding: 18px;
      box-shadow: 0 10px 30px rgba(0, 0, 0, 0.35);
      animation: fadeUp 0.35s ease;
    }

    .mode-bar {
      display: grid;
      grid-template-columns: 1fr 1fr auto;
      gap: 14px;
      padding-top: 4px;
      padding-bottom: 4px;
    }

    @media (max-width: 640px) {
      .mode-bar { grid-template-columns: 1fr 1fr; }
      .mode-bar .btn-stop { grid-column: span 2; }
    }

    /* Sliders Grid */
    .sliders-grid {
      display: grid;
      grid-template-columns: repeat(2, 1fr);
      gap: 16px;
    }

    @media (max-width: 720px) {
      .sliders-grid { grid-template-columns: 1fr; }
    }

    .joint-box {
      background: var(--card-solid);
      border: 1px solid var(--border);
      border-radius: 16px;
      padding: 16px;
      position: relative;
      overflow: hidden;
    }

    .joint-box::before {
      content: "";
      position: absolute;
      top: 0; left: 0; right: 0;
      height: 3.5px;
    }
    .joint-box.j1::before { background: linear-gradient(90deg, #00f5d4, #38bdf8); }
    .joint-box.j2::before { background: linear-gradient(90deg, #ff9f1c, #ec4899); }

    .joint-head {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 14px;
      font-weight: 800;
      font-size: 0.94rem;
    }

    .joint-head.j1 { color: var(--cyan); }
    .joint-head.j2 { color: var(--amber); }

    .slider-row { margin-bottom: 16px; }
    .slider-row:last-child { margin-bottom: 0; }

    .slider-label {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 0.86rem;
      font-weight: 600;
      color: var(--muted);
      margin-bottom: 8px;
    }

    .val-pill {
      font-family: 'Consolas', monospace;
      font-size: 0.96rem;
      font-weight: 800;
      color: #fff;
      background: rgba(255, 255, 255, 0.08);
      padding: 3px 10px;
      border-radius: 8px;
      border: 1px solid var(--border);
    }

    input[type="range"] {
      -webkit-appearance: none;
      appearance: none;
      width: 100%;
      height: 10px;
      border-radius: 999px;
      background: #1e293b;
      outline: none;
      cursor: pointer;
    }

    input[type="range"]::-webkit-slider-thumb {
      -webkit-appearance: none;
      appearance: none;
      width: 24px;
      height: 24px;
      border-radius: 50%;
      background: linear-gradient(135deg, #00f5d4, #38bdf8);
      border: 3px solid #0b1220;
      box-shadow: 0 0 14px rgba(0, 245, 212, 0.85);
      transition: transform 0.15s;
    }

    input[type="range"].j2-slider::-webkit-slider-thumb {
      background: linear-gradient(135deg, #ff9f1c, #ec4899);
      box-shadow: 0 0 14px rgba(255, 159, 28, 0.85);
    }

    input[type="range"]::-webkit-slider-thumb:hover { transform: scale(1.16); }
    input[type="range"]:disabled { opacity: 0.65; cursor: not-allowed; }

    /* Charts Section */
    .charts-header {
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      align-items: center;
      gap: 12px;
      margin-bottom: 16px;
    }

    .charts-title {
      font-size: 1.02rem;
      font-weight: 800;
      color: #fff;
      display: flex;
      align-items: center;
      gap: 8px;
    }

    .joint-tabs {
      display: inline-flex;
      background: var(--surface);
      padding: 4px;
      border-radius: 12px;
      border: 1px solid var(--border);
      gap: 4px;
    }

    .tab-btn {
      border: none;
      background: transparent;
      color: var(--muted);
      padding: 8px 16px;
      border-radius: 9px;
      font-weight: 800;
      font-size: 0.86rem;
      cursor: pointer;
      transition: all 0.2s;
    }

    .tab-btn.active-j1 {
      background: rgba(0, 245, 212, 0.18);
      color: var(--cyan);
      box-shadow: 0 0 14px rgba(0, 245, 212, 0.25);
    }

    .tab-btn.active-j2 {
      background: rgba(255, 159, 28, 0.18);
      color: var(--amber);
      box-shadow: 0 0 14px rgba(255, 159, 28, 0.25);
    }

    .charts-grid {
      display: grid;
      grid-template-columns: repeat(2, 1fr);
      gap: 14px;
    }

    @media (max-width: 780px) {
      .charts-grid { grid-template-columns: 1fr; }
    }

    .chart-card {
      background: var(--card-solid);
      border: 1px solid var(--border);
      border-radius: 16px;
      padding: 14px;
      box-shadow: 0 6px 18px rgba(0, 0, 0, 0.25);
    }

    .chart-top {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 10px;
    }

    .chart-label {
      display: inline-flex;
      align-items: center;
      gap: 7px;
      font-size: 0.88rem;
      font-weight: 700;
      color: #cbd5e1;
    }

    .chart-val {
      font-family: 'Consolas', monospace;
      font-size: 1.02rem;
      font-weight: 800;
      padding: 3px 9px;
      border-radius: 8px;
      background: var(--surface);
      border: 1px solid var(--border);
    }

    canvas {
      width: 100%;
      height: 160px;
      display: block;
      background: var(--surface);
      border-radius: 10px;
    }

    /* Footer */
    .footer {
      text-align: center;
      font-size: 1.05rem;
      color: #cbd5e1;
      font-weight: 700;
      padding: 10px 0 16px;
      letter-spacing: 0.3px;
    }

    .footer span {
      font-size: 1.15rem;
      font-weight: 900;
      background: var(--rgb);
      background-size: 300% 100%;
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      animation: rgbFlow 6s linear infinite;
    }

    /* Overlays (3s Mode Switch & 5s Diamond Thank You) */
    .overlay {
      position: fixed;
      inset: 0;
      background: rgba(7, 11, 20, 0.88);
      backdrop-filter: blur(12px);
      display: flex;
      align-items: center;
      justify-content: center;
      padding: 18px;
      z-index: 999;
      animation: fadeUp 0.25s ease;
    }

    .wait-wrap {
      padding: 3px;
      border-radius: 24px;
      background: var(--rgb);
      background-size: 300% 100%;
      animation: rgbFlow 3s linear infinite;
      box-shadow: 0 0 45px rgba(0, 245, 212, 0.28);
    }

    .wait-box {
      background: #0f172a;
      border-radius: 21px;
      padding: 28px 38px;
      text-align: center;
    }

    .wait-team {
      font-size: 0.78rem;
      font-weight: 800;
      letter-spacing: 1px;
      color: var(--cyan);
      text-transform: uppercase;
      margin-bottom: 6px;
    }

    .spinner-ring {
      width: 88px;
      height: 88px;
      margin: 16px auto 8px;
      border-radius: 50%;
      border: 5px solid rgba(148, 163, 184, 0.16);
      border-top-color: #00f5d4;
      border-right-color: #ec4899;
      display: flex;
      align-items: center;
      justify-content: center;
      position: relative;
      animation: spin 1s linear infinite;
    }

    .spinner-num {
      position: absolute;
      font-size: 2.1rem;
      font-weight: 900;
      color: #fff;
      animation: spinReverse 1s linear infinite;
    }

    @keyframes spinReverse { to { transform: rotate(-360deg); } }

    /* Diamond Thank-You Overlay */
    .diamond-wrap {
      padding: 3px;
      border-radius: 26px;
      background: var(--diamond);
      background-size: 300% 100%;
      animation: rgbFlow 3.5s linear infinite;
      box-shadow: 0 0 55px rgba(103, 232, 249, 0.35), 0 0 25px rgba(255, 255, 255, 0.2);
      max-width: 460px;
      width: 100%;
    }

    .diamond-box {
      background: radial-gradient(circle at top, #16243d 0%, #0b1220 75%);
      border-radius: 23px;
      padding: 34px 28px;
      text-align: center;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 12px;
    }

    .diamond-svg {
      animation: diamondFloat 2.4s ease-in-out infinite;
    }

    .diamond-title {
      font-size: clamp(1.7rem, 4vw, 2.2rem);
      font-weight: 900;
      letter-spacing: 0.6px;
      background: var(--diamond);
      background-size: 300% 100%;
      -webkit-background-clip: text;
      -webkit-text-fill-color: transparent;
      animation: rgbFlow 4s linear infinite;
    }

    .diamond-team {
      font-size: 1.15rem;
      font-weight: 800;
      color: #e0f2fe;
      letter-spacing: 0.4px;
    }

    .diamond-sub {
      font-size: 0.92rem;
      color: #94a3b8;
      line-height: 1.5;
    }

    .diamond-bar {
      width: 100%;
      height: 7px;
      border-radius: 999px;
      background: rgba(148, 163, 184, 0.18);
      overflow: hidden;
      margin-top: 8px;
    }

    .diamond-bar-fill {
      height: 100%;
      width: 100%;
      background: var(--diamond);
      background-size: 200% 100%;
      transition: width 1s linear;
    }

    .diamond-count {
      font-size: 0.85rem;
      font-weight: 700;
      color: #bae6fd;
      margin-top: 2px;
    }

    .hidden { display: none !important; }
  </style>
</head>
<body>
  <!-- Soft RGB Floating Orbs -->
  <div class="bg-orbs">
    <div class="orb orb1"></div>
    <div class="orb orb2"></div>
    <div class="orb orb3"></div>
  </div>

  <div class="container">
    <!-- Persistent Top Brand Bar -->
    <div class="header">
      <div class="rgb-strip"></div>
      <div class="header-inner">
        <div class="brand">
          <div class="brand-icon">
            <svg width="24" height="24" viewBox="0 0 24 24" fill="none">
              <rect x="6" y="18" width="12" height="3.5" rx="1.5" fill="#00f5d4"/>
              <rect x="10.5" y="8" width="3" height="10" rx="1" fill="#f43f5e"/>
              <circle cx="12" cy="8" r="2.6" fill="#fff"/>
              <path d="M12 8L19 5.5" stroke="#ff9f1c" stroke-width="2.8" stroke-linecap="round"/>
            </svg>
          </div>
          <div>
            <div class="brand-name">Eslam and Partners</div>
            <div class="brand-sub">2-DOF Robotic Arm • Control Suite</div>
          </div>
        </div>

        <div class="header-right">
          <span id="statusBadge" class="badge"><span class="dot"></span>IDLE</span>
          <span id="tcpBadge" class="badge hidden"><span class="dot"></span>TCP: WAIT</span>
          <button id="btnDemo" class="btn-demo" onclick="toggleDemo()">Demo Preview</button>
        </div>
      </div>
    </div>

    <!-- Start / Welcome Hero Screen -->
    <div id="startCard" class="hero-wrap">
      <div class="hero-card">
        <div class="team-pill">
          <svg width="20" height="20" viewBox="0 0 24 24" fill="currentColor">
            <path d="M13 2L3 14h7l-1 8 10-12h-7l1-8z"/>
          </svg>
          Eslam and Partners
        </div>

        <!-- Animated 2-DOF Arm Emblem -->
        <div class="arm-svg-box">
          <svg width="150" height="150" viewBox="0 0 150 150" fill="none">
            <defs>
              <linearGradient id="rgbGrad" x1="0" y1="0" x2="150" y2="150" gradientUnits="userSpaceOnUse">
                <stop offset="0%" stop-color="#00f5d4"/>
                <stop offset="50%" stop-color="#818cf8"/>
                <stop offset="100%" stop-color="#ec4899"/>
              </linearGradient>
            </defs>
            <ellipse class="arm-ring" cx="75" cy="124" rx="34" ry="11" stroke="url(#rgbGrad)" stroke-width="2.8"/>
            <ellipse cx="75" cy="124" rx="28" ry="9" fill="#be123c"/>
            <rect x="47" y="109" width="56" height="15" fill="#e11d48"/>
            <ellipse cx="75" cy="109" rx="28" ry="9" fill="#fb7185"/>
            <rect x="66" y="54" width="18" height="56" rx="4" fill="#be123c"/>
            <rect x="70" y="56" width="5" height="50" rx="2" fill="#f43f5e" opacity="0.75"/>
            <g class="arm-pitch">
              <rect x="75" y="45" width="48" height="14" rx="6" fill="#e11d48"/>
              <rect x="82" y="49" width="34" height="4" rx="2" fill="#fda4af"/>
              <circle cx="117" cy="52" r="3.5" fill="#fff"/>
            </g>
            <circle cx="75" cy="52" r="11" fill="#1e293b" stroke="#00f5d4" stroke-width="2.5"/>
            <circle cx="75" cy="52" r="4.5" fill="#00f5d4"/>
          </svg>
        </div>

        <h1 class="hero-title">Ready to Start</h1>
        <p class="hero-desc">
          Wireless 2-DOF Robotic Arm Dashboard with Manual Sliders, Hand Motion Tracking, and Real-Time Dynamics Telemetry.
        </p>

        <button class="btn btn-start" onclick="startSystem()">
          <svg width="20" height="20" viewBox="0 0 24 24" fill="currentColor">
            <path d="M8 5v14l11-7z"/>
          </svg>
          START SYSTEM
        </button>

        <!-- Prominent Credits (Start Screen Only) -->
        <div class="hero-credits">
          <div class="hero-eng">Engineered by <span>Eslam A. Abd El-Razk</span></div>
          <div class="hero-supervisor">Under Supervision of Prof. Ahmed Abdellatif</div>
        </div>
      </div>
    </div>

    <!-- Active Mode Bar -->
    <div id="activeSection" class="card hidden">
      <div class="mode-bar">
        <button id="btnManual" class="btn btn-manual" onclick="selectMode('manual')">
          <svg class="spin-slow" width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2">
            <circle cx="12" cy="12" r="3"/>
            <path d="M19.4 15a1.65 1.65 0 0 0 .33 1.82l.06.06a2 2 0 1 1-2.83 2.83l-.06-.06a1.65 1.65 0 0 0-1.82-.33 1.65 1.65 0 0 0-1 1.51V21a2 2 0 1 1-4 0v-.09A1.65 1.65 0 0 0 9 19.4a1.65 1.65 0 0 0-1.82.33l-.06.06a2 2 0 1 1-2.83-2.83l.06-.06A1.65 1.65 0 0 0 4.68 15a1.65 1.65 0 0 0-1.51-1H3a2 2 0 1 1 0-4h.09A1.65 1.65 0 0 0 4.6 9a1.65 1.65 0 0 0-.33-1.82l-.06-.06a2 2 0 1 1 2.83-2.83l.06.06A1.65 1.65 0 0 0 9 4.68a1.65 1.65 0 0 0 1-1.51V3a2 2 0 1 1 4 0v.09a1.65 1.65 0 0 0 1 1.51 1.65 1.65 0 0 0 1.82-.33l.06-.06a2 2 0 1 1 2.83 2.83l-.06.06A1.65 1.65 0 0 0 19.4 9a1.65 1.65 0 0 0 1.51 1H21a2 2 0 1 1 0 4h-.09a1.65 1.65 0 0 0-1.51 1z"/>
          </svg>
          Manual Control
        </button>

        <button id="btnMotion" class="btn btn-motion" onclick="selectMode('motion')">
          <svg class="wave-pulse" width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round">
            <path d="M5 12.55a11 11 0 0 1 14.08 0"/>
            <path d="M8.53 16.11a6 6 0 0 1 6.95 0"/>
            <circle cx="12" cy="19.5" r="1.5" fill="currentColor"/>
          </svg>
          Motion Tracking
        </button>

        <button id="btnStop" class="btn btn-stop" onclick="stopSystem()">
          <svg width="18" height="18" viewBox="0 0 24 24" fill="currentColor">
            <rect x="5" y="5" width="14" height="14" rx="3"/>
          </svg>
          STOP
        </button>
      </div>
    </div>

    <!-- Sliders / Live Values Panel -->
    <div id="controlPanel" class="card hidden">
      <div class="sliders-grid">
        <div class="joint-box j1">
          <div class="joint-head j1">
            <span>JOINT 1 — YAW (Left / Right)</span>
            <span style="font-size:0.75rem;opacity:0.8;">Base Axis</span>
          </div>
          <div class="slider-row">
            <div class="slider-label">
              <span>Position (θ₁)</span>
              <span class="val-pill"><span id="p1Val">0</span>°</span>
            </div>
            <input type="range" id="p1" min="0" max="360" step="1" value="0" oninput="syncLabels()">
          </div>
          <div class="slider-row">
            <div class="slider-label">
              <span>Speed Limit (θ̇₁)</span>
              <span class="val-pill"><span id="s1Val">30</span> cnt/s</span>
            </div>
            <input type="range" id="s1" min="0" max="60" step="1" value="30" oninput="syncLabels()">
          </div>
        </div>

        <div class="joint-box j2">
          <div class="joint-head j2">
            <span>JOINT 2 — PITCH (Up / Down)</span>
            <span style="font-size:0.75rem;opacity:0.8;">Arm Axis</span>
          </div>
          <div class="slider-row">
            <div class="slider-label">
              <span>Position (θ₂)</span>
              <span class="val-pill"><span id="p2Val">0</span>°</span>
            </div>
            <input type="range" id="p2" class="j2-slider" min="0" max="360" step="1" value="0" oninput="syncLabels()">
          </div>
          <div class="slider-row">
            <div class="slider-label">
              <span>Speed Limit (θ̇₂)</span>
              <span class="val-pill"><span id="s2Val">30</span> cnt/s</span>
            </div>
            <input type="range" id="s2" class="j2-slider" min="0" max="60" step="1" value="30" oninput="syncLabels()">
          </div>
        </div>
      </div>

      <button id="btnSend" class="btn btn-send" onclick="sendManual()">
        <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round">
          <line x1="22" y1="2" x2="11" y2="13"/>
          <polygon points="22 2 15 22 11 13 2 9 22 2"/>
        </svg>
        SEND MANUAL COMMAND
      </button>
    </div>

    <!-- 4 Real-Time Telemetry Charts -->
    <div id="chartsPanel" class="card hidden">
      <div class="charts-header">
        <div class="charts-title">
          <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="#00f5d4" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round">
            <polyline points="22 12 18 12 15 21 9 3 6 12 2 12"/>
          </svg>
          Real-Time Dynamics Telemetry
        </div>
        <div class="joint-tabs">
          <button id="tabJ1" class="tab-btn active-j1" onclick="selectJoint(1)">Joint 1 (Yaw)</button>
          <button id="tabJ2" class="tab-btn" onclick="selectJoint(2)">Joint 2 (Pitch)</button>
        </div>
      </div>

      <div class="charts-grid">
        <div class="chart-card">
          <div class="chart-top">
            <span class="chart-label">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#00f5d4" stroke-width="2.4"><circle cx="12" cy="12" r="9"/><path d="M12 12l5-3"/></svg>
              1. Position θ (°)
            </span>
            <span id="valPos" class="chart-val" style="color:#00f5d4;">0.0°</span>
          </div>
          <canvas id="chartPos"></canvas>
        </div>

        <div class="chart-card">
          <div class="chart-top">
            <span class="chart-label">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#38bdf8" stroke-width="2.4"><path d="M12 2a10 10 0 1 0 10 10"/><path d="M12 12l6-6"/></svg>
              2. Velocity ω = θ̇ (°/s)
            </span>
            <span id="valVel" class="chart-val" style="color:#38bdf8;">0.0 °/s</span>
          </div>
          <canvas id="chartVel"></canvas>
        </div>

        <div class="chart-card">
          <div class="chart-top">
            <span class="chart-label">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#c084fc" stroke-width="2.4"><polygon points="13 2 3 14 12 14 11 22 21 10 12 10 13 2"/></svg>
              3. Acceleration α = θ̈ (°/s²)
            </span>
            <span id="valAcc" class="chart-val" style="color:#c084fc;">0.0 °/s²</span>
          </div>
          <canvas id="chartAcc"></canvas>
        </div>

        <div class="chart-card">
          <div class="chart-top">
            <span class="chart-label">
              <svg width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="#fb7185" stroke-width="2.4"><path d="M14.7 6.3a4 4 0 0 0-5.4 5.4l-6 6a1.5 1.5 0 0 0 2.1 2.1l6-6a4 4 0 0 0 5.4-5.4l-2.3 2.3-2.1-2.1 2.3-2.3z"/></svg>
              4. Estimated Torque τ (N·m)
            </span>
            <span id="valTrq" class="chart-val" style="color:#fb7185;">0.0000 N·m</span>
          </div>
          <canvas id="chartTrq"></canvas>
        </div>
      </div>
    </div>

    <div id="mainFooter" class="footer hidden">
      Engineered by <span>Eslam A. Abd El-Razk</span>
    </div>
  </div>

  <!-- 3-Second Mode Switching Overlay -->
  <div id="waitOverlay" class="overlay hidden">
    <div class="wait-wrap">
      <div class="wait-box">
        <div class="wait-team">Eslam and Partners</div>
        <h3 id="waitTitle" style="font-size:1.1rem;color:#fff;">Switching Mode...</h3>
        <p style="font-size:0.84rem;color:var(--muted);margin-top:4px;">Hold steady while arm settles</p>
        <div class="spinner-ring">
          <span id="countdown" class="spinner-num">3</span>
        </div>
      </div>
    </div>
  </div>

  <!-- 5-Second Diamond Thank-You Overlay on STOP -->
  <div id="thankOverlay" class="overlay hidden">
    <div class="diamond-wrap">
      <div class="diamond-box">
        <svg class="diamond-svg" width="84" height="84" viewBox="0 0 64 64" fill="none">
          <defs>
            <linearGradient id="dGrad" x1="8" y1="8" x2="56" y2="56" gradientUnits="userSpaceOnUse">
              <stop offset="0%" stop-color="#ffffff"/>
              <stop offset="35%" stop-color="#bae6fd"/>
              <stop offset="70%" stop-color="#67e8f9"/>
              <stop offset="100%" stop-color="#c4b5fd"/>
            </linearGradient>
          </defs>
          <polygon points="16,10 48,10 58,24 32,56 6,24" fill="url(#dGrad)" stroke="#ffffff" stroke-width="2"/>
          <polyline points="6,24 58,24" stroke="#ffffff" stroke-width="1.6" opacity="0.85"/>
          <polyline points="16,10 22,24 32,56 42,24 48,10" stroke="#0284c7" stroke-width="1.3" opacity="0.45" fill="none"/>
          <polyline points="22,24 32,10 42,24" stroke="#ffffff" stroke-width="1.5" opacity="0.9" fill="none"/>
        </svg>

        <div class="diamond-title">Thank You!</div>
        <div class="diamond-team">Eslam and Partners Team Thanks You</div>
        <p class="diamond-sub">
          System stopped safely. Returning to Start Screen...
        </p>

        <div class="diamond-bar">
          <div id="thankBar" class="diamond-bar-fill"></div>
        </div>
        <div id="thankCount" class="diamond-count">Returning in 5s</div>
      </div>
    </div>
  </div>

  <script>
    const COUNTS_PER_REV = 1030.0;
    const MAX_POINTS = 60;

    let currentMode = 'idle';
    let activeJoint = 1;
    let pollTimer = null;
    let switchTimer = null;
    let stopTimer = null;
    let demoMode = false;
    let demoT = 0;

    const history = {
      1: { p: [], v: [], a: [], t: [] },
      2: { p: [], v: [], a: [], t: [] }
    };

    function syncLabels() {
      document.getElementById('p1Val').innerText = document.getElementById('p1').value;
      document.getElementById('s1Val').innerText = document.getElementById('s1').value;
      document.getElementById('p2Val').innerText = document.getElementById('p2').value;
      document.getElementById('s2Val').innerText = document.getElementById('s2').value;
    }

    function setBadge(id, text, cls) {
      const el = document.getElementById(id);
      el.className = 'badge ' + cls;
      el.innerHTML = '<span class="dot"></span>' + text;
    }

    function updateModeButtons3D(mode) {
      const btnM = document.getElementById('btnManual');
      const btnT = document.getElementById('btnMotion');
      btnM.classList.remove('btn-3d-manual', 'btn-mode-dim');
      btnT.classList.remove('btn-3d-motion', 'btn-mode-dim');

      if (mode === 'manual') {
        btnM.classList.add('btn-3d-manual');
        btnT.classList.add('btn-mode-dim');
      } else if (mode === 'motion') {
        btnT.classList.add('btn-3d-motion');
        btnM.classList.add('btn-mode-dim');
      }
    }

    function startSystem() {
      if (stopTimer) { clearInterval(stopTimer); stopTimer = null; }
      document.getElementById('thankOverlay').classList.add('hidden');
      fetch('/start').catch(() => {});
      currentMode = 'ready';
      updateModeButtons3D('ready');
      document.getElementById('startCard').classList.add('hidden');
      document.getElementById('activeSection').classList.remove('hidden');
      document.getElementById('mainFooter').classList.remove('hidden');
      setBadge('statusBadge', 'READY', 'online');
    }

    function stopSystem() {
      fetch('/stop').catch(() => {});
      if (pollTimer) { clearInterval(pollTimer); pollTimer = null; }
      if (switchTimer) { clearInterval(switchTimer); switchTimer = null; }
      if (stopTimer) { clearInterval(stopTimer); stopTimer = null; }

      currentMode = 'idle';
      updateModeButtons3D('idle');
      document.getElementById('waitOverlay').classList.add('hidden');
      setBadge('statusBadge', 'STOPPED', '');

      // Show 5-second Diamond Thank-You screen before returning to Start
      const overlay = document.getElementById('thankOverlay');
      const bar = document.getElementById('thankBar');
      const cnt = document.getElementById('thankCount');

      let sec = 5;
      bar.style.transition = 'none';
      bar.style.width = '100%';
      cnt.innerText = 'Returning in ' + sec + 's';
      overlay.classList.remove('hidden');

      requestAnimationFrame(() => {
        bar.style.transition = 'width 1s linear';
        bar.style.width = '80%';
      });

      stopTimer = setInterval(() => {
        sec--;
        if (sec > 0) {
          cnt.innerText = 'Returning in ' + sec + 's';
          bar.style.width = ((sec - 1) * 20) + '%';
        } else {
          clearInterval(stopTimer);
          stopTimer = null;
          overlay.classList.add('hidden');
          document.getElementById('activeSection').classList.add('hidden');
          document.getElementById('controlPanel').classList.add('hidden');
          document.getElementById('chartsPanel').classList.add('hidden');
          document.getElementById('tcpBadge').classList.add('hidden');
          document.getElementById('mainFooter').classList.add('hidden');
          document.getElementById('startCard').classList.remove('hidden');
          setBadge('statusBadge', 'IDLE', '');
        }
      }, 1000);
    }

    function selectMode(mode) {
      if (currentMode === mode) return;
      if (pollTimer) { clearInterval(pollTimer); pollTimer = null; }
      if (switchTimer) { clearInterval(switchTimer); switchTimer = null; }

      fetch('/mode?m=' + mode).catch(() => {});

      const overlay = document.getElementById('waitOverlay');
      const countEl = document.getElementById('countdown');
      document.getElementById('waitTitle').innerText =
        mode === 'manual' ? 'Switching to Manual Control' : 'Switching to Motion Tracking';

      let sec = 3;
      countEl.innerText = sec;
      overlay.classList.remove('hidden');

      switchTimer = setInterval(() => {
        sec--;
        if (sec > 0) {
          countEl.innerText = sec;
        } else {
          clearInterval(switchTimer);
          switchTimer = null;
          overlay.classList.add('hidden');
          activateModeUI(mode);
        }
      }, 1000);
    }

    function activateModeUI(mode) {
      currentMode = mode;
      updateModeButtons3D(mode);
      document.getElementById('controlPanel').classList.remove('hidden');
      document.getElementById('chartsPanel').classList.remove('hidden');

      const sliders = ['p1', 's1', 'p2', 's2'].map(id => document.getElementById(id));
      const btnSend = document.getElementById('btnSend');
      const tcpBadge = document.getElementById('tcpBadge');

      if (mode === 'manual') {
        sliders.forEach(s => s.disabled = false);
        btnSend.classList.remove('hidden');
        tcpBadge.classList.add('hidden');
        setBadge('statusBadge', 'MANUAL', 'manual');
      } else {
        sliders.forEach(s => s.disabled = true);
        btnSend.classList.add('hidden');
        tcpBadge.classList.remove('hidden');
        setBadge('statusBadge', 'MOTION', 'motion');
      }

      drawAllCharts();
      pollTimer = setInterval(pollTelemetry, 180);
    }

    function sendManual() {
      const p1Deg = parseFloat(document.getElementById('p1').value);
      const s1 = document.getElementById('s1').value;
      const p2Deg = parseFloat(document.getElementById('p2').value);
      const s2 = document.getElementById('s2').value;

      const p1Cnt = Math.round(p1Deg * (COUNTS_PER_REV / 360.0));
      const p2Cnt = Math.round(p2Deg * (COUNTS_PER_REV / 360.0));

      fetch(`/manual?p1=${p1Cnt}&s1=${s1}&p2=${p2Cnt}&s2=${s2}`)
        .then(() => setBadge('statusBadge', 'MANUAL • SENT', 'manual'))
        .catch(() => {});
    }

    function selectJoint(j) {
      activeJoint = j;
      document.getElementById('tabJ1').className = 'tab-btn' + (j === 1 ? ' active-j1' : '');
      document.getElementById('tabJ2').className = 'tab-btn' + (j === 2 ? ' active-j2' : '');
      drawAllCharts();
    }

    function toggleDemo() {
      demoMode = !demoMode;
      const btn = document.getElementById('btnDemo');
      btn.classList.toggle('on', demoMode);
      btn.innerText = demoMode ? 'Demo: ON' : 'Demo Preview';
      if (demoMode && currentMode === 'idle') {
        startSystem();
        activateModeUI('motion');
      }
    }

    function pushPoint(j, d) {
      const h = history[j];
      h.p.push(d.p); h.v.push(d.v); h.a.push(d.a); h.t.push(d.t);
      if (h.p.length > MAX_POINTS) {
        h.p.shift(); h.v.shift(); h.a.shift(); h.t.shift();
      }
    }

    function pollTelemetry() {
      if (demoMode) {
        demoT += 0.18;
        const p1 = 90 + 60 * Math.sin(demoT * 0.9);
        const v1 = 54 * Math.cos(demoT * 0.9);
        const a1 = -48.6 * Math.sin(demoT * 0.9);
        const p2 = 45 + 35 * Math.sin(demoT * 0.6);
        const v2 = 21 * Math.cos(demoT * 0.6);
        const a2 = -12.6 * Math.sin(demoT * 0.6);
        const th2 = p2 * Math.PI / 180;
        const t1 = (0.000034 + 0.0003 * Math.cos(th2) ** 2) * (a1 * Math.PI / 180);
        const t2 = 0.0003 * (a2 * Math.PI / 180) + 0.04 * 9.81 * 0.075 * Math.cos(th2);
        applyTelemetry({
          p1: p1.toFixed(1), s1: Math.abs(v1 * 0.5).toFixed(1),
          p2: p2.toFixed(1), s2: Math.abs(v2 * 0.5).toFixed(1),
          j1: { p: p1, v: v1, a: a1, t: t1 },
          j2: { p: p2, v: v2, a: a2, t: t2 },
          tcp: true
        });
        return;
      }

      fetch('/status')
        .then(r => r.json())
        .then(data => applyTelemetry(data))
        .catch(() => {});
    }

    function applyTelemetry(data) {
      if (currentMode === 'motion') {
        document.getElementById('p1').value = Math.round(data.p1);
        document.getElementById('s1').value = Math.min(60, Math.abs(Math.round(data.s1)));
        document.getElementById('p2').value = Math.round(data.p2);
        document.getElementById('s2').value = Math.min(60, Math.abs(Math.round(data.s2)));
        syncLabels();
        setBadge('tcpBadge', data.tcp ? 'TCP: ON' : 'TCP: OFF', data.tcp ? 'online' : '');
      }

      if (data.j1) pushPoint(1, data.j1);
      if (data.j2) pushPoint(2, data.j2);
      drawAllCharts();
    }

    function drawChart(canvasId, values, color, decimals) {
      const canvas = document.getElementById(canvasId);
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      if (rect.width === 0) return;

      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      const ctx = canvas.getContext('2d');
      ctx.scale(dpr, dpr);

      const w = rect.width, h = rect.height;
      const padL = 46, padR = 12, padT = 12, padB = 16;
      const cw = w - padL - padR, ch = h - padT - padB;

      ctx.clearRect(0, 0, w, h);

      let minV = values.length ? Math.min(...values) : -1;
      let maxV = values.length ? Math.max(...values) : 1;
      if (Math.abs(maxV - minV) < 0.001) { minV -= 1; maxV += 1; }
      const margin = (maxV - minV) * 0.15;
      minV -= margin; maxV += margin;

      ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
      ctx.fillStyle = '#94a3b8';
      ctx.font = '600 10px Consolas, monospace';
      ctx.lineWidth = 1;

      for (let i = 0; i <= 4; i++) {
        const y = padT + (ch * i) / 4;
        const val = maxV - ((maxV - minV) * i) / 4;
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(w - padR, y);
        ctx.stroke();
        ctx.fillText(val.toFixed(decimals > 2 ? 3 : 1), 4, y + 3);
      }

      if (values.length < 2) return;

      const pts = values.map((v, idx) => ({
        x: padL + (idx / (MAX_POINTS - 1)) * cw,
        y: padT + (1 - (v - minV) / (maxV - minV)) * ch
      }));

      const grad = ctx.createLinearGradient(0, padT, 0, h - padB);
      grad.addColorStop(0, color + '48');
      grad.addColorStop(1, color + '00');
      ctx.beginPath();
      ctx.moveTo(pts[0].x, h - padB);
      pts.forEach(p => ctx.lineTo(p.x, p.y));
      ctx.lineTo(pts[pts.length - 1].x, h - padB);
      ctx.closePath();
      ctx.fillStyle = grad;
      ctx.fill();

      ctx.beginPath();
      pts.forEach((p, idx) => idx === 0 ? ctx.moveTo(p.x, p.y) : ctx.lineTo(p.x, p.y));
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.6;
      ctx.lineJoin = 'round';
      ctx.shadowColor = color;
      ctx.shadowBlur = 10;
      ctx.stroke();
      ctx.shadowBlur = 0;

      const last = pts[pts.length - 1];
      ctx.beginPath();
      ctx.arc(last.x, last.y, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = '#fff';
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    function drawAllCharts() {
      const h = history[activeJoint];
      const posColor = activeJoint === 1 ? '#00f5d4' : '#ff9f1c';
      document.getElementById('valPos').style.color = posColor;

      const last = arr => arr.length ? arr[arr.length - 1] : 0;
      document.getElementById('valPos').innerText = last(h.p).toFixed(1) + '°';
      document.getElementById('valVel').innerText = last(h.v).toFixed(1) + ' °/s';
      document.getElementById('valAcc').innerText = last(h.a).toFixed(1) + ' °/s²';
      document.getElementById('valTrq').innerText = last(h.t).toFixed(4) + ' N·m';

      drawChart('chartPos', h.p, posColor, 1);
      drawChart('chartVel', h.v, '#38bdf8', 1);
      drawChart('chartAcc', h.a, '#c084fc', 1);
      drawChart('chartTrq', h.t, '#fb7185', 4);
    }

    window.addEventListener('resize', drawAllCharts);
  </script>
</body>
</html>
)rawliteral";

// ================= LCD HELPER (EXACT 16 CHARS, NO GHOST DIGITS) =================
void printLCDLine(uint8_t row, String text) {
  while (text.length() < 16) text += ' ';
  if (text.length() > 16) text = text.substring(0, 16);
  lcd.setCursor(0, row);
  lcd.print(text);
}

// ================= ENCODER ISR =================
void IRAM_ATTR encoder1ISR() {
  if (digitalRead(ENC1_A) != digitalRead(ENC1_B))
    count1++;
  else
    count1--;
}

void IRAM_ATTR encoder2ISR() {
  if (digitalRead(ENC2_A) != digitalRead(ENC2_B))
    count2++;
  else
    count2--;
}

// ================= DYNAMICS UPDATE =================
void updateDynamics(long pos1, long pos2, unsigned long now) {
  if (now - lastDynTime < DYN_PERIOD_MS) return;
  float dtDyn = (now - lastDynTime) / 1000.0f;
  lastDynTime = now;
  if (dtDyn <= 0 || dtDyn > 0.5f) return;

  // 1. Position (deg)
  float p1 = pos1 * DEG_PER_COUNT;
  float p2 = pos2 * DEG_PER_COUNT;

  // 2. Velocity (deg/s) with light LPF
  float rawV1 = (p1 - prevPos1Deg) / dtDyn;
  float rawV2 = (p2 - prevPos2Deg) / dtDyn;
  vel1Deg = 0.65f * vel1Deg + 0.35f * rawV1;
  vel2Deg = 0.65f * vel2Deg + 0.35f * rawV2;

  // 3. Acceleration (deg/s²) with light LPF
  float rawA1 = (vel1Deg - prevVel1Deg) / dtDyn;
  float rawA2 = (vel2Deg - prevVel2Deg) / dtDyn;
  acc1Deg = 0.70f * acc1Deg + 0.30f * rawA1;
  acc2Deg = 0.70f * acc2Deg + 0.30f * rawA2;

  prevPos1Deg = p1; prevPos2Deg = p2;
  prevVel1Deg = vel1Deg; prevVel2Deg = vel2Deg;
  pos1Deg = p1; pos2Deg = p2;

  // 4. Estimated Torque (N·m) - Euler-Lagrange (Yaw + Pitch)
  float th2 = p2 * DEG2RAD_F;
  float w1  = vel1Deg * DEG2RAD_F;
  float w2  = vel2Deg * DEG2RAD_F;
  float a1  = acc1Deg * DEG2RAD_F;
  float a2  = acc2Deg * DEG2RAD_F;

  float c2 = cosf(th2);
  float s2 = sinf(th2);

  float I1_eff = I1_BASE + I2_CONST * c2 * c2;
  torque1Nm = I1_eff * a1 - 2.0f * I2_CONST * s2 * c2 * w1 * w2;

  float tau_g2 = LINK2_MASS * GRAVITY * (LINK2_LEN * 0.5f) * c2;
  torque2Nm = I2_CONST * a2 + I2_CONST * s2 * c2 * w1 * w1 + tau_g2;
}

// ================= PID FUNCTION =================
int computePID(
  float setpoint,
  float measured,
  float &integral,
  float &previousError,
  float Kp,
  float Ki,
  float Kd,
  float dt
) {
  if (dt <= 0)
    return 0;

  float error = setpoint - measured;

  integral += error * dt;
  integral = constrain(integral, -5000.0, 5000.0);

  float derivative = (error - previousError) / dt;
  previousError = error;

  float output =
    Kp * error +
    Ki * integral +
    Kd * derivative;

  return (int)constrain(output, -255.0, 255.0);
}

// ================= MOTOR CONTROL =================
void driveMotor(uint8_t in1, uint8_t in2, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    analogWrite(in1, pwm);
    analogWrite(in2, 0);
  }
  else if (pwm < 0) {
    analogWrite(in1, 0);
    analogWrite(in2, abs(pwm));
  }
  else {
    analogWrite(in1, 0);
    analogWrite(in2, 0);
  }
}

// ================= GESTURE TO SPEED =================
float gestureRate(float angle) {
  float magnitude = abs(angle);

  if (magnitude < DEAD_ZONE)
    return 0;

  float normalized = (magnitude - DEAD_ZONE) / (MAX_TILT - DEAD_ZONE);
  normalized = constrain(normalized, 0.0, 1.0);

  return normalized * MAX_COUNTS_PER_SEC;
}

// ================= SAFE STOP HELPER =================
void stopAndResetPID(long pos1, long pos2) {
  target1 = pos1;
  target2 = pos2;

  integral1 = 0;
  integral2 = 0;

  previousError1 = 0;
  previousError2 = 0;

  liveSpeed1 = 0;
  liveSpeed2 = 0;

  driveMotor(M1_IN1, M1_IN2, 0);
  driveMotor(M2_IN3, M2_IN4, 0);
}

// ================= TCP HANDLER (NON-BLOCKING) =================
// Expected line format from Hand ESP32: "pitch,roll\n"
void handleTCP() {
  if (tcpServer.hasClient()) {
    if (tcpClient && tcpClient.connected()) {
      tcpClient.stop();
    }
    tcpClient = tcpServer.available();
    tcpClient.setNoDelay(true);
    tcpBufIdx = 0;
    Serial.println("Hand ESP32 connected via TCP!");
  }

  if (tcpClient && tcpClient.connected()) {
    while (tcpClient.available()) {
      char c = tcpClient.read();
      if (c == '\n') {
        tcpBuf[tcpBufIdx] = '\0';
        char *comma = strchr(tcpBuf, ',');
        if (comma != NULL) {
          *comma = '\0';
          float p = atof(tcpBuf);
          float r = atof(comma + 1);
          if (isfinite(p) && isfinite(r)) {
            handPitch = p;
            handRoll = r;
            lastPacketTime = millis();
          }
        }
        tcpBufIdx = 0;
      } else if (c != '\r') {
        if (tcpBufIdx < sizeof(tcpBuf) - 1) {
          tcpBuf[tcpBufIdx++] = c;
        } else {
          tcpBufIdx = 0;
        }
      }
    }
  }
}

// ================= HTTP HANDLERS =================
void handleRoot() {
  httpServer.send_P(200, "text/html", INDEX_HTML);
}

void handleStart() {
  if (currentMode == MODE_IDLE) {
    noInterrupts();
    long p1 = count1;
    long p2 = count2;
    interrupts();
    stopAndResetPID(p1, p2);
    currentMode = MODE_READY;
  }
  httpServer.send(200, "text/plain", "STARTED");
}

void handleStop() {
  noInterrupts();
  long p1 = count1;
  long p2 = count2;
  interrupts();

  stopAndResetPID(p1, p2);
  manualSpeed1 = 0;
  manualSpeed2 = 0;
  currentMode = MODE_IDLE;
  pendingMode = MODE_READY;

  httpServer.send(200, "text/plain", "STOPPED");
}

void handleMode() {
  if (currentMode == MODE_IDLE) {
    httpServer.send(400, "text/plain", "NOT STARTED");
    return;
  }

  String m = httpServer.arg("m");
  SystemMode requestedMode;

  if (m == "manual") {
    requestedMode = MODE_MANUAL;
  } else if (m == "motion") {
    requestedMode = MODE_MOTION;
  } else {
    httpServer.send(400, "text/plain", "INVALID MODE");
    return;
  }

  if (currentMode == requestedMode) {
    httpServer.send(200, "text/plain", "ALREADY ACTIVE");
    return;
  }

  noInterrupts();
  long p1 = count1;
  long p2 = count2;
  interrupts();

  stopAndResetPID(p1, p2);
  manualSpeed1 = 0;
  manualSpeed2 = 0;

  pendingMode = requestedMode;
  switchStartTime = millis();
  currentMode = MODE_SWITCHING;

  httpServer.send(200, "text/plain", "SWITCHING");
}

void handleManual() {
  if (currentMode != MODE_MANUAL) {
    httpServer.send(400, "text/plain", "NOT IN MANUAL MODE");
    return;
  }

  if (httpServer.hasArg("p1"))
    target1 = constrain(httpServer.arg("p1").toFloat(), (float)MIN_TARGET1, (float)MAX_TARGET1);
  if (httpServer.hasArg("s1"))
    manualSpeed1 = constrain(httpServer.arg("s1").toFloat(), 0.0, MAX_COUNTS_PER_SEC);
  if (httpServer.hasArg("p2"))
    target2 = constrain(httpServer.arg("p2").toFloat(), (float)MIN_TARGET2, (float)MAX_TARGET2);
  if (httpServer.hasArg("s2"))
    manualSpeed2 = constrain(httpServer.arg("s2").toFloat(), 0.0, MAX_COUNTS_PER_SEC);

  httpServer.send(200, "text/plain", "OK");
}

void handleStatus() {
  String json = "{";
  json += "\"p1\":" + String(pos1Deg, 1) + ",";
  json += "\"s1\":" + String(liveSpeed1, 1) + ",";
  json += "\"p2\":" + String(pos2Deg, 1) + ",";
  json += "\"s2\":" + String(liveSpeed2, 1) + ",";
  json += "\"j1\":{\"p\":" + String(pos1Deg, 1) + ",\"v\":" + String(vel1Deg, 1) + ",\"a\":" + String(acc1Deg, 1) + ",\"t\":" + String(torque1Nm, 4) + "},";
  json += "\"j2\":{\"p\":" + String(pos2Deg, 1) + ",\"v\":" + String(vel2Deg, 1) + ",\"a\":" + String(acc2Deg, 1) + ",\"t\":" + String(torque2Nm, 4) + "},";
  json += "\"tcp\":" + String(tcpConnected ? "true" : "false");
  json += "}";
  httpServer.send(200, "application/json", json);
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);

  // Motor outputs
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN3, OUTPUT);
  pinMode(M2_IN4, OUTPUT);

  // Stop motors at startup
  driveMotor(M1_IN1, M1_IN2, 0);
  driveMotor(M2_IN3, M2_IN4, 0);

  // Encoder inputs
  pinMode(ENC1_A, INPUT);
  pinMode(ENC1_B, INPUT);
  pinMode(ENC2_A, INPUT);
  pinMode(ENC2_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), encoder2ISR, CHANGE);

  // LCD initialization
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();

  printLCDLine(0, "ROBOT ARM");
  printLCDLine(1, "1nc,2nc WiFi...");

  // WiFi connection (DHCP + AutoReconnect)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi Connected!");
  Serial.print("Central IP: ");
  Serial.println(WiFi.localIP());

  // mDNS initialization
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", HTTP_PORT);
    MDNS.addService("tcp", "tcp", TCP_PORT);
    Serial.println("mDNS started: http://robotarm.local");
  }

  // HTTP Routes
  httpServer.on("/", handleRoot);
  httpServer.on("/start", handleStart);
  httpServer.on("/stop", handleStop);
  httpServer.on("/mode", handleMode);
  httpServer.on("/manual", handleManual);
  httpServer.on("/status", handleStatus);
  httpServer.begin();

  // TCP Server for Hand ESP32
  tcpServer.begin();
  tcpServer.setNoDelay(true);

  // Initial encoder positions
  noInterrupts();
  target1 = count1;
  target2 = count2;
  interrupts();

  printLCDLine(0, WiFi.localIP().toString());
  printLCDLine(1, "1c,2nc  START?");

  previousTime = millis();
  lastDynTime = previousTime;
}

// ================= MAIN LOOP =================
void loop() {
  // Always service HTTP and TCP first (non-blocking)
  httpServer.handleClient();
  handleTCP();

  unsigned long now = millis();
  float dt = (now - previousTime) / 1000.0;

  if (dt <= 0 || dt > 0.1) {
    previousTime = now;
    return;
  }

  previousTime = now;

  // Read encoder counts safely
  long position1, position2;
  noInterrupts();
  position1 = count1;
  position2 = count2;
  interrupts();

  livePos1 = position1;
  livePos2 = position2;

  // Update Kinematics & Estimated Torque (20 Hz)
  updateDynamics(position1, position2, now);

  // Connection status flags
  bool esp1Connected = (WiFi.status() == WL_CONNECTED);
  tcpConnected = esp1Connected && (lastPacketTime != 0) && (now - lastPacketTime < 500);

  // ================= MODE EXECUTION =================
  if (currentMode == MODE_IDLE || currentMode == MODE_READY) {
    stopAndResetPID(position1, position2);
  }
  else if (currentMode == MODE_SWITCHING) {
    stopAndResetPID(position1, position2);

    if (now - switchStartTime >= SWITCH_DELAY_MS) {
      currentMode = pendingMode;
      stopAndResetPID(position1, position2);
    }
  }
  else if (currentMode == MODE_MANUAL) {
    int pwm1 = computePID(target1, position1, integral1, previousError1, Kp1, Ki1, Kd1, dt);
    int pwm2 = computePID(target2, position2, integral2, previousError2, Kp2, Ki2, Kd2, dt);

    int maxPWM1 = map((int)manualSpeed1, 0, (int)MAX_COUNTS_PER_SEC, 80, 255);
    int maxPWM2 = map((int)manualSpeed2, 0, (int)MAX_COUNTS_PER_SEC, 80, 255);

    if (manualSpeed1 == 0) maxPWM1 = 0;
    if (manualSpeed2 == 0) maxPWM2 = 0;

    pwm1 = constrain(pwm1, -maxPWM1, maxPWM1);
    pwm2 = constrain(pwm2, -maxPWM2, maxPWM2);

    liveSpeed1 = manualSpeed1;
    liveSpeed2 = manualSpeed2;

    driveMotor(M1_IN1, M1_IN2, pwm1);
    driveMotor(M2_IN3, M2_IN4, pwm2);
  }
  else if (currentMode == MODE_MOTION) {
    if (!tcpConnected) {
      stopAndResetPID(position1, position2);
    } else {
      // Convert hand movement into speed (same original logic)
      float rate1 = gestureRate(handPitch);
      float rate2 = gestureRate(handRoll);

      if (handPitch < -DEAD_ZONE) rate1 = -rate1;
      if (handRoll  < -DEAD_ZONE) rate2 = -rate2;

      liveSpeed1 = rate1;
      liveSpeed2 = rate2;

      // Update target positions
      target1 += rate1 * dt;
      target2 += rate2 * dt;

      // Apply mechanical position limits
      target1 = constrain(target1, (float)MIN_TARGET1, (float)MAX_TARGET1);
      target2 = constrain(target2, (float)MIN_TARGET2, (float)MAX_TARGET2);

      // PID motor 1 & 2
      int pwm1 = computePID(target1, position1, integral1, previousError1, Kp1, Ki1, Kd1, dt);
      int pwm2 = computePID(target2, position2, integral2, previousError2, Kp2, Ki2, Kd2, dt);

      // Motor speed limitation (same original logic)
      float speedLimit1 = gestureRate(handPitch);
      float speedLimit2 = gestureRate(handRoll);

      int maxPWM1 = map((int)speedLimit1, 0, (int)MAX_COUNTS_PER_SEC, 80, 255);
      int maxPWM2 = map((int)speedLimit2, 0, (int)MAX_COUNTS_PER_SEC, 80, 255);

      if (speedLimit1 == 0) maxPWM1 = 0;
      if (speedLimit2 == 0) maxPWM2 = 0;

      pwm1 = constrain(pwm1, -maxPWM1, maxPWM1);
      pwm2 = constrain(pwm2, -maxPWM2, maxPWM2);

      driveMotor(M1_IN1, M1_IN2, pwm1);
      driveMotor(M2_IN3, M2_IN4, pwm2);
    }
  }

  // ================= LCD UPDATE (EVERY 200ms) =================
  if (now - lastLCDTime >= 200) {
    lastLCDTime = now;

    // Status tag: "1c,2c" | "1c,2nc" | "1nc,2nc"
    String connTag = String(esp1Connected ? "1c," : "1nc,") + String(tcpConnected ? "2c" : "2nc");

    if (currentMode == MODE_IDLE) {
      if (esp1Connected) {
        printLCDLine(0, WiFi.localIP().toString());
        printLCDLine(1, connTag + "  START?");
      } else {
        printLCDLine(0, "WiFi: LOST!");
        printLCDLine(1, connTag + " Reconn.");
      }
    } else {
      String line0 = "";
      if (currentMode == MODE_READY) {
        line0 = "READY   " + connTag;
      } else if (currentMode == MODE_SWITCHING) {
        unsigned long elapsed = now - switchStartTime;
        int remSec = (elapsed < SWITCH_DELAY_MS) ? ((SWITCH_DELAY_MS - elapsed + 999) / 1000) : 0;
        line0 = "SW " + String(remSec) + "s   " + connTag;
      } else if (currentMode == MODE_MANUAL) {
        line0 = "MANUAL  " + connTag;
      } else if (currentMode == MODE_MOTION) {
        line0 = "MOTION  " + connTag;
      }

      String line1 = "M1:" + String(position1) + " M2:" + String(position2);
      printLCDLine(0, line0);
      printLCDLine(1, line1);
    }
  }
}