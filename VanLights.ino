#include "FaBoPWM_PCA9685.h"
#include <WiFi.h>
#include <WebServer.h>
#include <esp_task_wdt.h>

// ── WiFi config ───────────────────────────────────────────────────
const char* AP_SSID     = "Rufus";
const char* AP_PASSWORD = "mowgliehayduke";

// ── Pin & channel config ──────────────────────────────────────────
#define NUM_CHANNELS   7
#define NUM_BUTTONS    8
#define WDT_TIMEOUT    3
#define RAMP_UP_MS     5
#define DIM_INTERVAL   5
#define SHORT_MIN      2
#define SHORT_MAX      45
#define DIM_STEP       2.55

const int buttonPins[NUM_BUTTONS] = {0, 2, 4, 5, 17, 18, 19, 32};

// ── State arrays ──────────────────────────────────────────────────
int   pwm[NUM_CHANNELS]         = {100,100,100,100,100,100,100};
bool  light[NUM_CHANNELS]       = {false};
bool  rampReady[NUM_CHANNELS]   = {false};
bool  pwmDir[NUM_CHANNELS]      = {false};
int   rampCounter[NUM_CHANNELS] = {0};

// ── Timer state ───────────────────────────────────────────────────
unsigned long dimMillis  = 0;
unsigned long rampMillis = 0;
int  timerCounter  = 0;
int  channelSelect = 10;
bool hold    = false;
bool counterRun = false;
int  pressed = 0;

// ── Mutex for shared state (dual core) ───────────────────────────
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

FaBoPWM faboPWM;
WebServer server(80);

// ── HTML UI (stored in flash) ─────────────────────────────────────
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0">
<title>Van Lights</title>
<style>
  @import url('https://fonts.googleapis.com/css2?family=DM+Mono:wght@300;400;500&family=Bebas+Neue&display=swap');

  :root {
    --bg:        #0d0d0d;
    --surface:   #161616;
    --border:    #2a2a2a;
    --on:        #f5c842;
    --on-glow:   rgba(245,200,66,0.25);
    --off:       #1e1e1e;
    --text:      #e8e8e8;
    --muted:     #555;
    --danger:    #e05a3a;
  }

  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: 'DM Mono', monospace;
    min-height: 100vh;
    padding: 0 0 40px 0;
    overflow-x: hidden;
  }

  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 24px 24px 16px;
    border-bottom: 1px solid var(--border);
  }

  .logo {
    font-family: 'Bebas Neue', sans-serif;
    font-size: 2rem;
    letter-spacing: 0.08em;
    color: var(--on);
    text-shadow: 0 0 20px var(--on-glow);
  }

  .status-dot {
    width: 8px; height: 8px;
    border-radius: 50%;
    background: #3a3a3a;
    transition: background 0.3s, box-shadow 0.3s;
  }
  .status-dot.live {
    background: #4caf7d;
    box-shadow: 0 0 8px #4caf7d;
    animation: pulse 2s infinite;
  }

  @keyframes pulse {
    0%,100% { opacity: 1; }
    50%      { opacity: 0.5; }
  }

  .master-row {
    display: flex;
    gap: 12px;
    padding: 20px 24px;
    border-bottom: 1px solid var(--border);
  }

  .btn-master {
    flex: 1;
    padding: 14px;
    border: 1px solid var(--border);
    border-radius: 4px;
    background: var(--surface);
    color: var(--text);
    font-family: 'DM Mono', monospace;
    font-size: 0.7rem;
    letter-spacing: 0.12em;
    text-transform: uppercase;
    cursor: pointer;
    transition: all 0.15s;
  }

  .btn-master:active { transform: scale(0.97); }

  .btn-master.all-on {
    border-color: var(--on);
    color: var(--on);
    background: rgba(245,200,66,0.06);
  }

  .btn-master.all-off {
    border-color: var(--danger);
    color: var(--danger);
    background: rgba(224,90,58,0.06);
  }

  .channels {
    display: flex;
    flex-direction: column;
    gap: 2px;
    padding: 20px 24px 0;
  }

  .channel-card {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 4px;
    padding: 16px;
    display: grid;
    grid-template-columns: 48px 1fr 64px;
    align-items: center;
    gap: 16px;
    transition: border-color 0.2s, background 0.2s;
    cursor: pointer;
    user-select: none;
  }

  .channel-card.active {
    border-color: var(--on);
    background: rgba(245,200,66,0.04);
    box-shadow: 0 0 20px rgba(245,200,66,0.08);
  }

  .ch-toggle {
    width: 48px; height: 48px;
    border-radius: 3px;
    border: 1px solid var(--border);
    background: var(--off);
    display: flex;
    align-items: center;
    justify-content: center;
    transition: all 0.2s;
    flex-shrink: 0;
  }

  .channel-card.active .ch-toggle {
    background: var(--on);
    border-color: var(--on);
    box-shadow: 0 0 16px var(--on-glow);
  }

  .ch-toggle svg {
    width: 20px; height: 20px;
    fill: var(--muted);
    transition: fill 0.2s;
  }
  .channel-card.active .ch-toggle svg { fill: var(--bg); }

  .ch-info {
    display: flex;
    flex-direction: column;
    gap: 8px;
    min-width: 0;
  }

  .ch-label {
    font-size: 0.65rem;
    letter-spacing: 0.14em;
    text-transform: uppercase;
    color: var(--muted);
  }
  .channel-card.active .ch-label { color: var(--on); }

  .ch-slider {
    -webkit-appearance: none;
    appearance: none;
    width: 100%;
    height: 3px;
    background: var(--border);
    border-radius: 2px;
    outline: none;
    cursor: pointer;
  }

  .ch-slider::-webkit-slider-thumb {
    -webkit-appearance: none;
    width: 16px; height: 16px;
    border-radius: 50%;
    background: var(--muted);
    cursor: pointer;
    transition: background 0.2s, box-shadow 0.2s;
  }

  .channel-card.active .ch-slider { background: rgba(245,200,66,0.2); }
  .channel-card.active .ch-slider::-webkit-slider-thumb {
    background: var(--on);
    box-shadow: 0 0 8px var(--on-glow);
  }

  .ch-pct {
    font-size: 0.85rem;
    font-weight: 500;
    color: var(--muted);
    text-align: right;
    letter-spacing: 0.05em;
    min-width: 48px;
  }
  .channel-card.active .ch-pct { color: var(--on); }

  .footer {
    padding: 28px 24px 0;
    font-size: 0.6rem;
    color: #333;
    letter-spacing: 0.1em;
    text-transform: uppercase;
  }
</style>
</head>
<body>

<header>
  <div class="logo">Rufus</div>
  <div class="status-dot" id="dot"></div>
</header>

<div class="master-row">
  <button class="btn-master all-on" onclick="allOn()">All On</button>
  <button class="btn-master all-off" onclick="allOff()">All Off</button>
</div>

<div class="channels" id="channels"></div>

<div class="footer">Connected &bull; VanLights AP</div>

<script>
const NAMES = ['Channel 1','Channel 2','Channel 3','Cabinet 0','Cabinet 1','Cabinet 2','Ceiling'];

// Build channel cards
const container = document.getElementById('channels');
NAMES.forEach((name, i) => {
  container.innerHTML += `
  <div class="channel-card" id="card-${i}">
    <div class="ch-toggle" onclick="toggle(${i})">
      <svg viewBox="0 0 24 24" xmlns="http://www.w3.org/2000/svg">
        <path d="M12 2a7 7 0 0 1 7 7c0 2.6-1.4 4.9-3.5 6.2V17a1 1 0 0 1-1 1h-5a1 1 0 0 1-1-1v-1.8A7 7 0 0 1 12 2zm-1.5 18h3v1.5a.5.5 0 0 1-.5.5h-2a.5.5 0 0 1-.5-.5V20z"/>
      </svg>
    </div>
    <div class="ch-info">
      <div class="ch-label">${name}</div>
      <input class="ch-slider" type="range" min="1" max="100" value="39"
        id="slider-${i}"
        oninput="onSlider(${i}, this.value)"
        onchange="setBrightness(${i}, this.value)"
        onclick="e => e.stopPropagation()">
    </div>
    <div class="ch-pct" id="pct-${i}">–</div>
  </div>`;
});

// Stop slider click from triggering card toggle
document.querySelectorAll('.ch-slider').forEach(s => {
  s.addEventListener('click', e => e.stopPropagation());
});

function onSlider(ch, val) {
  document.getElementById('pct-'+ch).textContent = val + '%';
}

function applyState(data) {
  document.getElementById('dot').classList.add('live');
  data.channels.forEach((ch, i) => {
    const card    = document.getElementById('card-'+i);
    const slider  = document.getElementById('slider-'+i);
    const pct     = document.getElementById('pct-'+i);
    const bright  = Math.round(ch.pwm / 255 * 100);
    if (ch.on) card.classList.add('active');
    else        card.classList.remove('active');
    slider.value = bright;
    pct.textContent = bright + '%';
  });
}

async function fetchState() {
  try {
    const r = await fetch('/state');
    const d = await r.json();
    applyState(d);
  } catch(e) {
    document.getElementById('dot').classList.remove('live');
  }
}

async function toggle(ch) {
  try {
    const r = await fetch('/toggle/' + ch);
    const d = await r.json();
    applyState(d);
  } catch(e) {}
}

async function setBrightness(ch, val) {
  const raw = Math.round(val / 100 * 255);
  try {
    const r = await fetch('/brightness/' + ch + '/' + raw);
    const d = await r.json();
    applyState(d);
  } catch(e) {}
}

async function allOn() {
  try {
    const r = await fetch('/all/on');
    const d = await r.json();
    applyState(d);
  } catch(e) {}
}

async function allOff() {
  try {
    const r = await fetch('/all/off');
    const d = await r.json();
    applyState(d);
  } catch(e) {}
}

// Poll state every 2 seconds to stay in sync with physical buttons
fetchState();
setInterval(fetchState, 2000);
</script>
</body>
</html>
)rawliteral";

// ── JSON state helper ─────────────────────────────────────────────
String getStateJSON() {
    String json = "{\"channels\":[";
    portENTER_CRITICAL(&stateMux);
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        json += "{\"on\":";
        json += light[ch] ? "true" : "false";
        json += ",\"pwm\":";
        json += String(pwm[ch]);
        json += "}";
        if (ch < NUM_CHANNELS - 1) json += ",";
    }
    portEXIT_CRITICAL(&stateMux);
    json += "]}";
    return json;
}

// ── Light control helpers ─────────────────────────────────────────
void toggleChannel(int ch) {
    portENTER_CRITICAL(&stateMux);
    if (light[ch]) {
        pwmDir[ch]    = true;
        light[ch]     = false;
        rampReady[ch] = false;
    } else {
        if (pwm[ch] < 128) pwmDir[ch] = false;
        light[ch]     = true;
        rampReady[ch] = false;
    }
    portEXIT_CRITICAL(&stateMux);
}

void setAllLights(bool state) {
    portENTER_CRITICAL(&stateMux);
    for (int ch = 0; ch < NUM_CHANNELS; ch++) {
        light[ch]     = state;
        rampReady[ch] = false;
        rampCounter[ch] = 0;
        if (!state) faboPWM.set_channel_value(ch, 0);
    }
    portEXIT_CRITICAL(&stateMux);
}

// ── Web server routes ─────────────────────────────────────────────
void setupRoutes() {
    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/state", HTTP_GET, []() {
        server.send(200, "application/json", getStateJSON());
    });

    // Toggle a channel: /toggle/0 .. /toggle/6
    server.on("/toggle/0", HTTP_GET, []() { toggleChannel(0); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/1", HTTP_GET, []() { toggleChannel(1); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/2", HTTP_GET, []() { toggleChannel(2); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/3", HTTP_GET, []() { toggleChannel(3); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/4", HTTP_GET, []() { toggleChannel(4); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/5", HTTP_GET, []() { toggleChannel(5); server.send(200, "application/json", getStateJSON()); });
    server.on("/toggle/6", HTTP_GET, []() { toggleChannel(6); server.send(200, "application/json", getStateJSON()); });

    // Set brightness: /brightness/0/200 (channel / raw 0-255)
    server.on("/brightness/0", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[0] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/1", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[1] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/2", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[2] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/3", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[3] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/4", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[4] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/5", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[5] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });
    server.on("/brightness/6", HTTP_GET, []() { portENTER_CRITICAL(&stateMux); pwm[6] = server.pathArg(0).toInt(); portEXIT_CRITICAL(&stateMux); server.send(200, "application/json", getStateJSON()); });

    // Handle /brightness/ch/value pattern
    server.onNotFound([]() {
        String uri = server.uri();
        // /brightness/CH/VAL
        if (uri.startsWith("/brightness/")) {
            int slash2 = uri.indexOf('/', 12);
            if (slash2 > 0) {
                int ch  = uri.substring(12, slash2).toInt();
                int val = uri.substring(slash2 + 1).toInt();
                if (ch >= 0 && ch < NUM_CHANNELS && val >= 0 && val <= 255) {
                    portENTER_CRITICAL(&stateMux);
                    pwm[ch] = val;
                    portEXIT_CRITICAL(&stateMux);
                    server.send(200, "application/json", getStateJSON());
                    return;
                }
            }
        }
        server.send(404, "text/plain", "Not found");
    });

    server.on("/all/on",  HTTP_GET, []() { setAllLights(true);  server.send(200, "application/json", getStateJSON()); });
    server.on("/all/off", HTTP_GET, []() { setAllLights(false); server.send(200, "application/json", getStateJSON()); });
}

// ── Web task (Core 0) ─────────────────────────────────────────────
void webTask(void* param) {
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());

    setupRoutes();
    server.begin();
    Serial.println("Web server started");

    while (true) {
        server.handleClient();
        delay(2);
    }
}

// ── I2C bus unstick ───────────────────────────────────────────────
void clearI2CBus() {
    pinMode(21, OUTPUT);
    pinMode(22, OUTPUT);
    for (int i = 0; i < 9; i++) {
        digitalWrite(22, HIGH); delayMicroseconds(5);
        digitalWrite(22, LOW);  delayMicroseconds(5);
    }
    digitalWrite(21, LOW);  delayMicroseconds(5);
    digitalWrite(22, HIGH); delayMicroseconds(5);
    digitalWrite(21, HIGH);
}

// ── Setup ─────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Serial.println("START");

    clearI2CBus();

    for (int i = 0; i < NUM_BUTTONS; i++) {
        pinMode(buttonPins[i], INPUT_PULLUP);
    }

    if (faboPWM.begin()) {
        Serial.println("PCA9685 found");
        for (int ch = 0; ch < NUM_CHANNELS; ch++) faboPWM.init(ch);
    }
    faboPWM.set_hz(300);

    // Startup flash
    for (int ch = 0; ch < NUM_CHANNELS; ch++) faboPWM.set_channel_value(ch, 48);
    delay(200);
    for (int ch = 0; ch < NUM_CHANNELS; ch++) faboPWM.set_channel_value(ch, 0);

    // Start web server on Core 0
    xTaskCreatePinnedToCore(webTask, "WebTask", 8192, NULL, 1, NULL, 0);

    // Watchdog on Core 1 (loop)
    esp_task_wdt_init(WDT_TIMEOUT, true);
    esp_task_wdt_add(NULL);
}

// ── Main loop (Core 1) ────────────────────────────────────────────
void loop() {
    esp_task_wdt_reset();
    unsigned long now = millis();

    // Read buttons
    pressed = 0;
    for (int i = 0; i < NUM_BUTTONS; i++) {
        if (digitalRead(buttonPins[i]) == LOW) {
            channelSelect = (i == 0) ? 7 : i - 1;
            pressed = 1;
            break;
        }
    }

    counterRun = (pressed == 1);

    // Dim timer
    if (now - dimMillis >= DIM_INTERVAL) {
        dimMillis = now;
        if (counterRun) timerCounter++;

        if (hold && channelSelect < NUM_CHANNELS) {
            int ch = channelSelect;
            portENTER_CRITICAL(&stateMux);
            if (rampReady[ch] && light[ch]) {
                if (!pwmDir[ch] && pwm[ch] <= 253) pwm[ch] += DIM_STEP;
                else if (pwmDir[ch] && pwm[ch] >= 6) pwm[ch] -= DIM_STEP;
            }
            portEXIT_CRITICAL(&stateMux);
        }
    }

    // Ramp timer
    if (now - rampMillis >= RAMP_UP_MS) {
        rampMillis = now;
        portENTER_CRITICAL(&stateMux);
        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            if (light[ch] && !rampReady[ch]) {
                if (rampCounter[ch] < pwm[ch]) {
                    faboPWM.set_channel_value(ch, rampCounter[ch] * 16);
                    rampCounter[ch]++;
                } else {
                    rampReady[ch]   = true;
                    rampCounter[ch] = 0;
                }
            }
            if (!light[ch] && !rampReady[ch]) {
                if (rampCounter[ch] < pwm[ch]) {
                    faboPWM.set_channel_value(ch, (pwm[ch] - rampCounter[ch]) * 16);
                    rampCounter[ch]++;
                } else {
                    faboPWM.set_channel_value(ch, 0);
                    rampReady[ch]   = true;
                    rampCounter[ch] = 0;
                }
            }
            if (light[ch] && rampReady[ch] && hold && ch == channelSelect) {
                faboPWM.set_channel_value(ch, pwm[ch] * 16);
            }
        }
        portEXIT_CRITICAL(&stateMux);
    }

    // Short press
    if (pressed == 0 && timerCounter > SHORT_MIN && timerCounter < SHORT_MAX) {
        if (channelSelect == 7) {
            bool anyOn = false;
            for (int ch = 0; ch < NUM_CHANNELS; ch++) if (light[ch]) { anyOn = true; break; }
            setAllLights(!anyOn);
        } else {
            toggleChannel(channelSelect);
        }
        timerCounter = 0;
    }

    // Hold detect / release
    hold = (pressed == 1 && timerCounter > SHORT_MAX);

    if (pressed == 0 && timerCounter > SHORT_MAX) {
        portENTER_CRITICAL(&stateMux);
        for (int ch = 0; ch < NUM_CHANNELS; ch++) {
            pwmDir[ch] = (pwm[ch] >= 128);
        }
        portEXIT_CRITICAL(&stateMux);
        timerCounter = 0;
    }
}
