#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include "driver/i2s_std.h"

constexpr const char* AP_SSID = "Telemetry_Edge";
constexpr const char* AP_PASS = "aviation_safe";

constexpr int        I2C_SDA_PIN   = 9;
constexpr int        I2C_SCL_PIN   = 8;
constexpr uint8_t    MPU_ADDR      = 0x68;

constexpr gpio_num_t I2S_SCK_PIN   = GPIO_NUM_4;
constexpr gpio_num_t I2S_WS_PIN    = GPIO_NUM_5;
constexpr gpio_num_t I2S_SD_PIN    = GPIO_NUM_6;

constexpr uint32_t   SAMPLE_RATE   = 16000;
constexpr uint32_t   DSP_INTERVAL  = 40;
constexpr size_t     WIN_SAMPLES   = (SAMPLE_RATE * DSP_INTERVAL) / 1000; // 640 samples per 40 ms
constexpr size_t     DMA_CHUNK     = 160;                                  // 10 ms chunks (4 x 160 = 640)
constexpr size_t     VIB_BURST_N   = 20;

WebServer server(80);
i2s_chan_handle_t rx_chan = nullptr;
int32_t i2s_chunk[DMA_CHUNK];

struct DiagSnapshot {
  bool     mpu_ok        = false;
  bool     audio_ok      = false;
  uint32_t sample_ms     = 0;
  uint32_t sample_seq    = 0;
  float    vib_rms_g     = 0.0f;
  float    vib_peak_g    = 0.0f;
  float    acous_rms     = 0.0f;
  float    diag_exp      = 0.0f;
};

DiagSnapshot latest;
uint32_t last_dsp_ms = 0;

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Telemetry_Edge</title>
<style>
  body { font-family: system-ui, sans-serif; margin: 18px; background: #f8fafc; color: #0f172a; font-size: 13px; }
  header { display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; margin-bottom: 14px; }
  h3 { font-size: 15px; font-weight: 600; }
  .bar { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  .pill { font-family: monospace; font-size: 11px; padding: 4px 8px; border-radius: 999px; border: 1px solid #cbd5e1; background: #fff; }
  .ok { color: #15803d; border-color: #bbf7d0; background: #f0fdf4; }
  .err { color: #b91c1c; border-color: #fecaca; background: #fef2f2; }
  button { font-family: inherit; font-size: 12px; font-weight: 500; padding: 5px 11px; border-radius: 6px; border: 1px solid #cbd5e1; background: #fff; cursor: pointer; }
  button:hover { background: #f1f5f9; }
  .cards { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 10px; margin-bottom: 14px; }
  .card { background: #fff; border: 1px solid #e2e8f0; border-radius: 8px; padding: 11px 13px; }
  .k { font-size: 10px; text-transform: uppercase; letter-spacing: 0.04em; color: #64748b; }
  .v { font-family: monospace; font-size: 17px; font-weight: 600; margin-top: 4px; }
  .s { font-family: monospace; font-size: 11px; color: #64748b; margin-top: 2px; }
  .plots { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  @media (max-width: 820px) { .plots { grid-template-columns: 1fr; } }
  canvas { width: 100%; height: 190px; background: #fff; border: 1px solid #e2e8f0; border-radius: 6px; display: block; margin-top: 6px; }
</style>
</head>
<body>
<header>
  <h3>ESP32-S3 Propulsion Node</h3>
  <div class="bar">
    <span id="mpuPill" class="pill">MPU6050: --</span>
    <span id="i2sPill" class="pill">INMP441: --</span>
    <span id="agePill" class="pill">Age: -- ms</span>
    <button id="csvBtn">Export CSV</button>
  </div>
</header>

<div class="cards">
  <div class="card">
    <div class="k">Dyn Vib RMS</div>
    <div class="v" id="vRms">--</div>
    <div class="s" id="vPeak">Peak: --</div>
  </div>
  <div class="card">
    <div class="k">Acoustic RMS</div>
    <div class="v" id="aRms">--</div>
    <div class="s">640 smp / 40 ms</div>
  </div>
  <div class="card">
    <div class="k">Experimental Diag Index</div>
    <div class="v" id="dIdx">--</div>
    <div class="s">Uncalibrated bench metric</div>
  </div>
  <div class="card">
    <div class="k">Sample Seq / Time</div>
    <div class="v" id="seqVal">--</div>
    <div class="s" id="tsVal">t = -- ms</div>
  </div>
</div>

<div class="plots">
  <div class="card">
    <div class="k">Dynamic Vibration RMS Trend (g)</div>
    <canvas id="vibCanvas" width="520" height="190"></canvas>
  </div>
  <div class="card">
    <div class="k">Acoustic RMS Trend</div>
    <canvas id="acousCanvas" width="520" height="190"></canvas>
  </div>
</div>

<script>
const vibHist = [];
const acousHist = [];
const rows = ["rx_ms,mcu_ms,seq,mpu_ok,audio_ok,vib_rms_g,vib_peak_g,acous_rms,diag_exp"];

function drawLine(canvasId, arr, color) {
  const c = document.getElementById(canvasId);
  const ctx = c.getContext("2d");
  ctx.clearRect(0, 0, c.width, c.height);
  if (arr.length < 2) return;
  const maxV = Math.max(0.05, ...arr);
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.beginPath();
  arr.forEach((val, idx) => {
    const x = (idx / (arr.length - 1)) * c.width;
    const y = c.height - 14 - (Math.min(val, maxV) / maxV) * (c.height - 28);
    idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
  });
  ctx.stroke();
}

function setPill(id, label, ok) {
  const el = document.getElementById(id);
  el.textContent = label;
  el.className = "pill " + (ok ? "ok" : "err");
}

document.getElementById("csvBtn").onclick = () => {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([rows.join("\n")], { type: "text/csv" }));
  a.download = `propulsion_diag_${Date.now()}.csv`;
  a.click();
};

async function poll() {
  try {
    const res = await fetch("/telemetry", { cache: "no-store" });
    const d = await res.json();
    const now = Date.now();

    setPill("mpuPill", "MPU6050: " + (d.mpu_ok ? "OK" : "ERR"), !!d.mpu_ok);
    setPill("i2sPill", "INMP441: " + (d.audio_ok ? "OK" : "ERR"), !!d.audio_ok);

    const age = Math.max(0, (d.mcu_ms || 0) - (d.sample_ms || 0));
    const ageEl = document.getElementById("agePill");
    ageEl.textContent = `Age: ${age} ms`;
    ageEl.className = "pill " + (age <= 120 ? "ok" : "err");

    document.getElementById("vRms").textContent = d.mpu_ok ? Number(d.vib_rms_g).toFixed(3) + " g" : "ERR";
    document.getElementById("vPeak").textContent = d.mpu_ok ? "Peak: " + Number(d.vib_peak_g).toFixed(3) + " g" : "Peak: ERR";
    document.getElementById("aRms").textContent = d.audio_ok ? Number(d.acous_rms).toFixed(4) : "ERR";
    document.getElementById("dIdx").textContent = (d.mpu_ok && d.audio_ok) ? Number(d.diag_exp).toFixed(3) : "ERR";
    document.getElementById("seqVal").textContent = "#" + (d.seq || 0);
    document.getElementById("tsVal").textContent = `t = ${d.sample_ms || 0} ms`;

    if (d.mpu_ok) vibHist.push(Number(d.vib_rms_g) || 0);
    if (d.audio_ok) acousHist.push(Number(d.acous_rms) || 0);
    if (vibHist.length > 100) vibHist.shift();
    if (acousHist.length > 100) acousHist.shift();

    drawLine("vibCanvas", vibHist, "#2563eb");
    drawLine("acousCanvas", acousHist, "#dc2626");

    rows.push(`${now},${d.mcu_ms},${d.seq},${d.mpu_ok ? 1 : 0},${d.audio_ok ? 1 : 0},${d.vib_rms_g},${d.vib_peak_g},${d.acous_rms},${d.diag_exp}`);
  } catch (_) {}
}

setInterval(poll, 120);
poll();
</script>
</body>
</html>
)rawliteral";

void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void initI2S() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 8;
  chan_cfg.dma_frame_num = DMA_CHUNK;
  ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &rx_chan));

  i2s_std_config_t std_cfg = {};
  std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
  std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
  std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
  std_cfg.gpio_cfg = {
    I2S_GPIO_UNUSED,
    I2S_SCK_PIN,
    I2S_WS_PIN,
    I2S_GPIO_UNUSED,
    I2S_SD_PIN,
    {false, false, false}
  };
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &std_cfg));
  ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
}

bool sampleVibrationBurst(float &out_rms_g, float &out_peak_g) {
  constexpr float LSB_PER_G = 2048.0f; // +/-16g scale
  double sum_sq = 0.0;
  float peak = 0.0f;
  size_t valid_n = 0;

  for (size_t k = 0; k < VIB_BURST_N; ++k) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) continue;
    if (Wire.requestFrom((int)MPU_ADDR, 6, (int)true) < 6) continue;

    int16_t ax = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t ay = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t az = (int16_t)((Wire.read() << 8) | Wire.read());

    float gx = ax / LSB_PER_G;
    float gy = ay / LSB_PER_G;
    float gz = az / LSB_PER_G;
    float mag = sqrtf(gx * gx + gy * gy + gz * gz);
    float dyn = fabsf(mag - 1.0f);

    if (!isfinite(dyn)) continue;
    sum_sq += (double)dyn * (double)dyn;
    if (dyn > peak) peak = dyn;
    valid_n++;
  }

  if (valid_n == 0) {
    out_rms_g = 0.0f;
    out_peak_g = 0.0f;
    return false;
  }

  out_rms_g = (float)sqrt(sum_sq / (double)valid_n);
  out_peak_g = peak;
  return isfinite(out_rms_g) && isfinite(out_peak_g);
}

bool readFullAudioWindow(float &out_rms) {
  double sum_sq = 0.0;
  size_t total_samples = 0;
  constexpr double NORM = 1.0 / 8388608.0;

  while (total_samples < WIN_SAMPLES) {
    size_t want_samples = WIN_SAMPLES - total_samples;
    if (want_samples > DMA_CHUNK) want_samples = DMA_CHUNK;

    size_t bytes_read = 0;
    esp_err_t err = i2s_channel_read(
      rx_chan,
      i2s_chunk,
      want_samples * sizeof(int32_t),
      &bytes_read,
      pdMS_TO_TICKS(50)
    );
    if (err != ESP_OK || bytes_read == 0) {
      out_rms = 0.0f;
      return false;
    }

    size_t got = bytes_read / sizeof(int32_t);
    for (size_t i = 0; i < got; ++i) {
      double s = (double)(i2s_chunk[i] >> 8) * NORM;
      sum_sq += s * s;
    }
    total_samples += got;
  }

  out_rms = (float)sqrt(sum_sq / (double)total_samples);
  return isfinite(out_rms);
}

void setup() {
  Serial.begin(115200);
  delay(400);

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, AP_PASS);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  delay(100);
  writeMPU(0x6B, 0x00);
  delay(10);
  writeMPU(0x1C, 0x18);
  writeMPU(0x1A, 0x03); // ~44 Hz DLPF on MPU6050

  initI2S();

  server.on("/", []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/telemetry", []() {
    String json = "{";
    json += "\"mcu_ms\":" + String(millis()) + ",";
    json += "\"sample_ms\":" + String(latest.sample_ms) + ",";
    json += "\"seq\":" + String(latest.sample_seq) + ",";
    json += "\"mpu_ok\":" + String(latest.mpu_ok ? "true" : "false") + ",";
    json += "\"audio_ok\":" + String(latest.audio_ok ? "true" : "false") + ",";
    json += "\"vib_rms_g\":" + String(latest.vib_rms_g, 3) + ",";
    json += "\"vib_peak_g\":" + String(latest.vib_peak_g, 3) + ",";
    json += "\"acous_rms\":" + String(latest.acous_rms, 4) + ",";
    json += "\"diag_exp\":" + String(latest.diag_exp, 3) + "}";
    server.send(200, "application/json", json);
  });

  server.begin();
}

void loop() {
  server.handleClient();

  uint32_t now = millis();
  if (now - last_dsp_ms >= DSP_INTERVAL) {
    last_dsp_ms = now;

    float v_rms = 0.0f, v_peak = 0.0f, a_rms = 0.0f;
    bool m_ok = sampleVibrationBurst(v_rms, v_peak);
    bool i_ok = readFullAudioWindow(a_rms);

    DiagSnapshot snap;
    snap.mpu_ok = m_ok;
    snap.audio_ok = i_ok;
    snap.sample_ms = now;
    snap.sample_seq = latest.sample_seq + 1;
    snap.vib_rms_g = m_ok ? v_rms : 0.0f;
    snap.vib_peak_g = m_ok ? v_peak : 0.0f;
    snap.acous_rms = i_ok ? a_rms : 0.0f;
    snap.diag_exp = (m_ok && i_ok) ? (0.7f * v_rms + 0.3f * a_rms) : 0.0f;
    latest = snap;
  }
}
