/*
 * Robotic Tourist Guide — WiFi Manual Controller
 * Hardware: ESP32-WROOM-32, L298N, SG90, HC-SR04, PAM8403, INMP441, HW-201
 * Access Point: "Robot-Guide" / "12345678"
 * Control Page:  http://192.168.4.1
 *
 * --- FULL PIN MAP (matches working.md exactly) ---
 * L298N  : ENA=27, IN1=26, IN2=4, IN3=16, IN4=17, ENB=33
 * HC-SR04: TRIG=13, ECHO=34 (input-only, via 1kΩ/2kΩ voltage divider)
 * Servo  : GPIO 14
 * PAM8403: GPIO 25 (DAC1)
 * INMP441: SCK=18, WS=19, SD=23
 * HW-201 : IR_LEFT=35 (input-only), IR_RIGHT=32
 *
 * PWM CHANNEL STRATEGY (avoids all conflicts):
 *   Motors ENA/ENB → ledcAttach at 1kHz  → auto-assigned to Timer A
 *   Servo GPIO 14  → ledcAttach at 50Hz  → auto-assigned to Timer B (different freq = different timer)
 *   Audio GPIO 25  → ledcAttach/ledcDetach per beep (temporary channel, freed after use)
 *
 * AVOID on WROOM-32:
 *   GPIO 6–11  → Internal flash (NEVER use)
 *   GPIO 0,2,5,12,15 → Strapping pins
 *   GPIO 34–39 → Input-only (no OUTPUT)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// High-frequency PWM Audio (LEDC)
#include "LittleFS.h"


// Disable brownout detector — prevents ESP32 reset during motor current spikes
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ========================== WiFi ==========================
const char* ssid     = "Robot-Guide";
const char* password = "12345678";
WebServer server(80);

// ========================== L298N Motor Driver ==========================
const int ENA = 27;
const int IN1 = 26;  // Restored to original
const int IN2 = 4;
const int IN3 = 16;
const int IN4 = 17;
const int ENB = 33;

// ========================== HC-SR04 Ultrasonic ==========================
const int TRIG_PIN = 13;
const int ECHO_PIN = 34;   // Input-only GPIO, via voltage divider

// ========================== SG90 Servo (direct LEDC, no library) ==========================
const int SERVO_PIN = 14;
const int SERVO_FREQ = 50;       // 50Hz for servo
const int SERVO_RES  = 16;       // 16-bit resolution
const int SERVO_MIN_US = 500;    // 0° pulse width
const int SERVO_MAX_US = 2500;   // 180° pulse width

// ========================== PAM8403 Audio ==========================
const int AUDIO_PIN = 25;  // DAC1

// WAV Playback State
volatile bool wavPlaying = false;
unsigned long wavSampleRate = 8000;  // Default 8kHz

// Beep State (non-blocking square wave via DAC)
volatile bool beepPlaying = false;
unsigned long beepEndTime = 0;


// ========================== HW-201 IR Line Sensors ==========================
const int IR_LEFT  = 35;   // Input-only GPIO
const int IR_RIGHT = 32;

// ========================== Runtime State ==========================
int driveSpeed      = 200;  // PWM 0-255
int servoAngle      = 90;   // degrees
String robotStatus  = "Stopped";
bool lineFollowOn   = false; // Line-follow mode toggle

// IR Calibration: Hardcoded based on user feedback
// The user confirmed the robot stopped on black and moved on white.
// Therefore, the HW-201 sensors output LOW(0) for BLACK and HIGH(1) for WHITE.

// Sensor cache (updated in loop — non-blocking)
float cachedDistance   = 100.0;
int   cachedMicLevel  = 0;
bool  cachedIRLeft    = false;
bool  cachedIRRight   = false;
unsigned long lastSensorUpdate = 0;
unsigned long lastLineFollow   = 0;
unsigned long lastDebugPrint   = 0;
unsigned long lastDistRead     = 0;
// unsigned long lastMicRead      = 0; // Removed


// Servo sweeping state
int servoStep = 2; // Slower, smoother sweeping (was 10)
unsigned long lastServoSweep = 0;
unsigned long lastObstacleBeep = 0; // Prevent spamming playTone()
unsigned long toneEndTime = 0;
bool tonePlaying = false;

// --- Multitasking for Audio (dedicated core for smooth playback) ---
TaskHandle_t AudioTaskHandle = NULL;
void audioTask(void *parameter);
String wavFilename = "";  // File to play, set before launching task

// Autonomous Tour Guide State
int currentAttraction = 0;      // 0 = none, 1 = Taj Mahal, etc.
bool atAttraction = false;      // True if robot is waiting for 'Continue'
unsigned long blindDriveEndTime = 0; // Timer to cross white gaps
unsigned long lastAttractionTime = 0; // Debounce to prevent double-triggering
String tourLanguage = "en";





// ========================== Web UI HTML ==========================
const char INDEX_HTML[] PROGMEM = R"=====(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Guide</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',system-ui,sans-serif;background:#0a0e1a;color:#e2e8f0;padding:12px}
.c{max-width:400px;margin:auto}
.hd{text-align:center;margin-bottom:16px}
.hd .lg{font-size:2.5em}
.hd h1{font-size:1.3em;font-weight:300;letter-spacing:3px;color:#38bdf8;margin-top:2px}
.st{text-align:center;font-size:1.3em;padding:15px;border-radius:8px;background:#000;color:#22c55e;margin-bottom:15px;font-family:monospace;border:2px solid #1e293b;box-shadow:inset 0 0 12px rgba(34,197,94,0.2);text-transform:uppercase;letter-spacing:1px;font-weight:700}
.cd{background:#1e293b;border-radius:14px;padding:14px;margin-bottom:10px;border:1px solid #334155}
.ct{font-size:.7em;text-transform:uppercase;letter-spacing:2px;color:#64748b;margin-bottom:10px}
.dp{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;max-width:220px;margin:0 auto 10px}
.dp .b{padding:16px 0;font-size:1.4em;border:none;border-radius:10px;cursor:pointer;color:#fff;font-weight:700;transition:.15s}
.dp .b:active{transform:scale(.93)}
.bf{background:linear-gradient(135deg,#22c55e,#16a34a);grid-column:2}
.bl{background:linear-gradient(135deg,#3b82f6,#2563eb);grid-column:1;grid-row:2}
.bs{background:linear-gradient(135deg,#ef4444,#dc2626);grid-column:2;grid-row:2}
.br{background:linear-gradient(135deg,#3b82f6,#2563eb);grid-column:3;grid-row:2}
.bb{background:linear-gradient(135deg,#f59e0b,#d97706);grid-column:2;grid-row:3}
.sg{margin:8px 0}
.sg label{display:flex;justify-content:space-between;font-size:.82em;color:#94a3b8;margin-bottom:4px}
input[type=range]{width:100%;accent-color:#38bdf8}
.ss{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.sn{background:#0f172a;border-radius:8px;padding:10px;text-align:center}
.sn .v{font-size:1.4em;font-weight:700;color:#38bdf8}
.sn .l{font-size:.65em;color:#64748b;text-transform:uppercase;letter-spacing:1px;margin-top:3px}
.sn.w .v{color:#ef4444}
.sn.k .v{color:#22c55e}
.mb{background:#0f172a;border-radius:5px;height:10px;overflow:hidden;margin-top:6px}
.mf{height:100%;background:linear-gradient(90deg,#22c55e,#f59e0b,#ef4444);border-radius:5px;transition:width .3s}
.bk{width:100%;padding:10px;background:linear-gradient(135deg,#a855f7,#7c3aed);color:#fff;border:none;border-radius:10px;font-size:.95em;font-weight:700;cursor:pointer;margin-top:6px;transition:.15s}
.bk:active{transform:scale(.97)}
.lf{width:100%;padding:16px;color:#fff;border:none;border-radius:10px;font-size:1.1em;font-weight:700;cursor:pointer;margin-bottom:6px;transition:.15s}
.lf.off{background:linear-gradient(135deg,#06b6d4,#0891b2)}
.lf.on{background:linear-gradient(135deg,#f97316,#ea580c);animation:pulse 1.5s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.7}}
.modes{display:flex;gap:10px;margin-bottom:12px}
.md-btn{flex:1;padding:12px;border:none;border-radius:10px;font-weight:700;color:#64748b;background:#1e293b;cursor:pointer;transition:.2s}
.md-btn.act{background:#38bdf8;color:#0a0e1a}
.pnl{display:none}
.pnl.act{display:block}
</style></head><body>
<div class="c">
<div class="hd"><div class="lg">&#x1F916;</div><h1>ROBOT GUIDE</h1></div>
<div class="st" id="st">STOPPED</div>

<div class="modes">
  <button class="md-btn act" id="btn-man" onclick="setMode('man')">MANUAL</button>
  <button class="md-btn" id="btn-auto" onclick="setMode('auto')">AUTONOMOUS</button>
</div>

<div id="pnl-man" class="pnl act cd">
  <div class="ct">Manual Control</div>
  <div class="dp">
    <button class="b bf" onclick="cmd('forward')">&#9650;</button>
    <button class="b bl" onclick="cmd('left')">&#9664;</button>
    <button class="b bs" onclick="cmd('stop')">&#9632;</button>
    <button class="b br" onclick="cmd('right')">&#9654;</button>
    <button class="b bb" onclick="cmd('backward')">&#9660;</button>
  </div>
  <div class="sg"><label><span>Speed</span><span id="sp">200</span></label>
  <input type="range" min="80" max="255" value="200" oninput="ss(this.value)"></div>
  <div class="sg" style="margin-top:15px"><label><span>Servo Angle</span><span id="ag">90&deg;</span></label>
  <input type="range" min="0" max="180" value="90" oninput="sv(this.value)"></div>
</div>

<div id="pnl-auto" class="pnl cd">
  <div class="ct">Autonomous Control</div>
  <div style="display:flex; justify-content:center; gap:10px; margin-bottom:15px;">
    <button id="lang-en" onclick="setLang('en')" style="padding:8px 15px; border-radius:20px; border:1px solid #38bdf8; background:#38bdf8; color:#0a0e1a; font-weight:bold; cursor:pointer;">English Language Mode</button>
  </div>
  <button class="lf off" id="lfb" onclick="lft()">&#x1F6E4; START LINE FOLLOW</button>
  <p style="font-size:0.85em;color:#94a3b8;margin-top:10px;text-align:center;">Robot will automatically follow black lines and stop for obstacles.</p>
  
  <div id="tour-card" style="display:none;margin-top:15px;background:#0f172a;padding:15px;border-radius:10px;border:1px solid #38bdf8;">
    <h3 id="tour-title" style="color:#38bdf8;margin-bottom:5px;">Attraction Name</h3>
    <p id="tour-desc" style="font-size:0.85em;color:#cbd5e1;margin-bottom:12px;">Description goes here...</p>
    <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;">
        <button class="bk" id="tour-speak" onclick="cmd('speak')" style="margin-top:0;background:linear-gradient(135deg,#3b82f6,#2563eb);">&#x1F50A; Speak</button>
        <button class="bk" id="tour-stop-audio" onclick="cmd('stopaudio')" style="margin-top:0;background:linear-gradient(135deg,#ef4444,#dc2626);">&#x23F9; Stop Audio</button>
        <button class="bk" id="tour-cont" onclick="cmd('continue')" style="margin-top:0;grid-column: span 2;background:linear-gradient(135deg,#22c55e,#16a34a);">Continue &#9654;</button>
    </div>
  </div>
</div>

<div class="cd">
<div class="ct">Sensors Live</div>
<div class="ss">
<div class="sn" id="dc"><div class="v" id="di">--</div><div class="l">Distance cm</div></div>
<div class="sn"><div class="v" id="sa">90&deg;</div><div class="l">Servo</div></div>
<div class="sn" id="lc"><div class="v" id="il">--</div><div class="l">IR Left</div></div>
<div class="sn" id="rc"><div class="v" id="ir">--</div><div class="l">IR Right</div></div>
</div>
<div class="sg" style="margin-top:10px"><label><span>&#x1F3A4; Mic Level</span><span id="mv">0</span></label>
<div class="mb"><div class="mf" id="mb" style="width:0%"></div></div></div>
</div>

<button class="bk" onclick="cmd('beep')">&#x1F50A; HONK HORN</button>

</div>
<script>
var lfOn=false;
const attractions = [
  {t: "", d: ""},
  {t: "Taj Mahal", d: "Experience the breathtaking beauty of the Taj Mahal, an ivory-white marble mausoleum."},
  {t: "Great Wall of China", d: "Walk along the historic and magnificent Great Wall of China."}
];
function setMode(m){
  document.getElementById('btn-man').className='md-btn'+(m=='man'?' act':'');
  document.getElementById('btn-auto').className='md-btn'+(m=='auto'?' act':'');
  document.getElementById('pnl-man').className='pnl cd'+(m=='man'?' act':'');
  document.getElementById('pnl-auto').className='pnl cd'+(m=='auto'?' act':'');
  if(m=='man' && lfOn){ lft(); }
  if(m=='auto'){ cmd('stop'); }
}
var tourLanguage = 'en';
function setLang(l) {
  tourLanguage = l;
  document.getElementById('lang-en').style.background = '#38bdf8';
  document.getElementById('lang-en').style.color = '#0a0e1a';
  fetch('/language?lang='+l);
}
function cmd(c){fetch('/'+c).then(r=>r.text()).then(t=>{document.getElementById('st').textContent=t.toUpperCase();if(c!='beep'&&c!='stop'&&c!='continue'&&c!='speak'){lfOn=false;ulb()}})}
function ss(v){document.getElementById('sp').textContent=v;fetch('/speed?v='+v)}
function sv(v){document.getElementById('ag').textContent=v+'\u00B0';fetch('/servo?v='+v)}
function lft(){lfOn=!lfOn;fetch('/linefollow?v='+(lfOn?1:0)).then(r=>r.text()).then(t=>{document.getElementById('st').textContent=t.toUpperCase();ulb()})}
function ulb(){
  var b=document.getElementById('lfb');
  b.className=lfOn?'lf on':'lf off';
  b.innerHTML=lfOn?'&#x1F6E4; STOP LINE FOLLOW':'&#x1F6E4; START LINE FOLLOW';
}
function up(){fetch('/sensors').then(r=>r.json()).then(d=>{
if(d.st) document.getElementById('st').textContent=d.st;
document.getElementById('di').textContent=d.d>=400?'Clear':d.d;
document.getElementById('sa').textContent=d.s+'\u00B0';
document.getElementById('il').textContent=d.l?'BLACK':'WHITE';
document.getElementById('ir').textContent=d.r?'BLACK':'WHITE';
document.getElementById('mv').textContent=d.m;
document.getElementById('mb').style.width=d.m+'%';
document.getElementById('dc').className='sn '+(d.d>2.0&&d.d<15.0?'w':d.d>=400?'':'k');
document.getElementById('lc').className='sn '+(d.l?'w':'k');
document.getElementById('rc').className='sn '+(d.r?'w':'k');
if(d.lf!=undefined){
  if(d.lf==1 && !lfOn) { lfOn=true; setMode('auto'); ulb(); }
  else if(d.lf==0 && lfOn) { lfOn=false; ulb(); }
}
if(d.atAttraction) {
   document.getElementById('tour-card').style.display = 'block';
   if(d.attrId >= 1 && d.attrId <= 3) {
       document.getElementById('tour-title').innerText = attractions[d.attrId].t;
       document.getElementById('tour-desc').innerText = attractions[d.attrId].d;
   }
} else {
   document.getElementById('tour-card').style.display = 'none';
}
}).catch(()=>{})}
setInterval(up,800);up();
</script></body></html>
)=====";

// ========================== FUNCTION PROTOTYPES ==========================
void handleRoot();
void handleForward();
void handleBackward();
void handleLeft();
void handleRight();
void handleStop();
void handleSpeed();
void handleServoCmd();
void handleSensors();
void handleBeep();
void handleLineFollow();
void handleStatusCmd();
void handleContinue();
void handleLanguage();
void handleSpeak();
void handleTestAudio();
void handleFixAudio();
void handleManage();
void handleFileUpload();
void handleDeleteFile();
void handleFormat();
void playTone(int freq, int duration);
void playToneNonBlocking(int freq, int duration);
float getDistance();
int getMicLevel();
void moveForward();
void moveBackward();
void turnLeft();
void turnRight();
void stopMotors();

// ========================== SERVO HELPER (direct LEDC) ==========================
void writeServo(int angle) {
    // Convert angle (0-180) to pulse width in µs, then to LEDC duty
    int pulseUs = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
    // duty = pulseUs / periodUs * maxDuty  (period = 20000µs at 50Hz)
    uint32_t duty = (uint32_t)((float)pulseUs / 20000.0f * (float)((1 << SERVO_RES) - 1));
    ledcWrite(SERVO_PIN, duty);
}

// ========================== SETUP ==========================
void setup() {
    // *** IMMEDIATE MOTOR KILL — must be the VERY FIRST thing ***
    // Use raw GPIO to force all motor pins LOW before ANY initialization.
    // This prevents the "boot jump" caused by floating pins during ESP32 startup.
    pinMode(ENA, OUTPUT); digitalWrite(ENA, LOW);
    pinMode(ENB, OUTPUT); digitalWrite(ENB, LOW);
    pinMode(IN1, OUTPUT); digitalWrite(IN1, LOW);
    pinMode(IN2, OUTPUT); digitalWrite(IN2, LOW);
    pinMode(IN3, OUTPUT); digitalWrite(IN3, LOW);
    pinMode(IN4, OUTPUT); digitalWrite(IN4, LOW);

    // Disable brownout detector — motor current spikes cause false resets on USB power
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    Serial.begin(115200);
    Serial.println("\n=== Robot Guide Starting ===");

    // --- Audio (Ultra-high-frequency PWM on 25) ---
    // 122kHz is the highest possible frequency for 8-bit resolution
    ledcAttach(AUDIO_PIN, 122070, 8); 
    ledcWrite(AUDIO_PIN, 128); 
    Serial.println("[OK] Audio ready (GPIO 25 at 122kHz)");

    // --- Filesystem (LittleFS) ---
    if(!LittleFS.begin(true)){
        Serial.println("[ERROR] LittleFS Mount Failed");
    } else {
        Serial.println("[OK] LittleFS Mounted");
        
        // List files to verify upload (Debug)
        Serial.println("--- Files on Flash ---");
        File root = LittleFS.open("/");
        File file = root.openNextFile();
        while(file){
            Serial.print("  FILE: "); Serial.print(file.name());
            Serial.print("  SIZE: "); Serial.println(file.size());
            file = root.openNextFile();
        }
        Serial.println("----------------------");
    }

    // --- Motor direction pins (LEDC hardware PWM for speed control) ---
    // Pins are already LOW from the kill block above, so ledcAttach won't cause a jump.
    ledcAttach(IN1, 1000, 8);
    ledcAttach(IN2, 1000, 8);
    ledcAttach(IN3, 1000, 8);
    ledcAttach(IN4, 1000, 8);
    ledcWrite(IN1, 0); ledcWrite(IN2, 0);
    ledcWrite(IN3, 0); ledcWrite(IN4, 0);

    // --- Motor PWM pins (LEDC at 1kHz, 8-bit) ---
    ledcAttach(ENA, 1000, 8);
    ledcAttach(ENB, 1000, 8);
    ledcWrite(ENA, 0);
    ledcWrite(ENB, 0);
    Serial.println("[OK] Motors initialized (ENA=27, IN1=26, IN2=4, IN3=16, IN4=17, ENB=33)");

    // --- HC-SR04 ---
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    Serial.println("[OK] HC-SR04 initialized (TRIG=13, ECHO=34)");

    // --- HW-201 IR Sensors ---
    pinMode(IR_LEFT, INPUT);
    pinMode(IR_RIGHT, INPUT);
    Serial.println("[OK] IR sensors initialized (LEFT=35, RIGHT=32)");

    // --- Servo (LEDC at 50Hz, 16-bit — different freq forces different timer) ---
    ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES);  // 50Hz → auto-assigned Timer B
    writeServo(servoAngle);

    // (Audio DAC already initialized at top of setup)

    // --- WiFi Access Point (High Stability Mode) ---
    WiFi.disconnect(true);
    delay(100);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, password);
    WiFi.setSleep(false);
    
    // Set WiFi TX power to max for better connectivity
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    
    Serial.println("[OK] WiFi AP started: " + String(ssid));
    Serial.print("[OK] Control URL: http://");
    Serial.println(WiFi.softAPIP());

    // --- Web Server Routes ---
    server.on("/",          HTTP_GET, handleRoot);
    server.on("/forward",   HTTP_GET, handleForward);
    server.on("/backward",  HTTP_GET, handleBackward);
    server.on("/left",      HTTP_GET, handleLeft);
    server.on("/right",     HTTP_GET, handleRight);
    server.on("/stop",      HTTP_GET, handleStop);
    server.on("/speed",     HTTP_GET, handleSpeed);
    server.on("/servo",     HTTP_GET, handleServoCmd);
    server.on("/sensors",   HTTP_GET, handleSensors);
    server.on("/beep",      HTTP_GET, handleBeep);
    server.on("/linefollow",HTTP_GET, handleLineFollow);
    server.on("/status",    HTTP_GET, handleStatusCmd);
    server.on("/continue",  HTTP_GET, handleContinue);
    server.on("/language",  HTTP_GET, handleLanguage);
    server.on("/speak",     HTTP_GET, handleSpeak);
    server.on("/stopaudio", HTTP_GET, handleStopAudio);
    server.on("/testaudio", HTTP_GET, handleTestAudio);
    server.on("/fix-audio", HTTP_GET, handleFixAudio);


    
    // --- File Management (The "No-Plugin" Fix) ---
    server.on("/manage",    HTTP_GET, handleManage);
    server.on("/upload",    HTTP_POST, [](){ server.send(200, "text/plain", "Upload started..."); }, handleFileUpload);
    server.on("/delete",    HTTP_GET, handleDeleteFile);
    server.on("/format",    HTTP_GET, handleFormat);


    server.begin();
    Serial.println("[OK] Web server started");
    delay(100); // Stability delay

    // --- Audio Note ---
    Serial.println("[OK] Audio system: WAV via native DAC (no library deps)");


    // --- IR Sensors ---
    delay(100);  // Let sensors stabilize
    int leftVal  = digitalRead(IR_LEFT);
    int rightVal = digitalRead(IR_RIGHT);
    Serial.println("=== IR SENSORS ===");
    Serial.println("  Hardware set: LOW = BLACK, HIGH = WHITE");
    Serial.print("  Current Left sensor raw: ");  Serial.println(leftVal);
    Serial.print("  Current Right sensor raw: "); Serial.println(rightVal);
    Serial.println("======================");

    // --- Startup Tone (short beeps) ---
    playTone(1000, 80);
    delay(40);
    playTone(1500, 80);
    Serial.println("[OK] Audio output ready (DAC tone on GPIO 25)");

    Serial.println("=== All systems ready! ===\n");
}

// ========================== LOOP ==========================
void loop() {
    server.handleClient();

    unsigned long now = millis();

    // --- Handle Non-Blocking Beep (PWM, FULL volume) ---
    // --- Handle Non-Blocking Beep (PWM, FULL volume) ---
    // --- Handle Non-Blocking Beep (PWM, FULL volume) ---
    if (beepPlaying) {
        if (now >= beepEndTime) {
            beepPlaying = false;
            ledcWrite(AUDIO_PIN, 128);
        } else {
            unsigned long t = micros();
            uint8_t vol = ((t / 500) % 2 == 0) ? 255 : 0;
            ledcWrite(AUDIO_PIN, vol);
        }
    }

    // WAV audio loop is handled by a dedicated Task on Core 0.




    // --- IR Sensors: always update (instant, non-blocking) ---
    cachedIRLeft  = digitalRead(IR_LEFT);
    cachedIRRight = digitalRead(IR_RIGHT);

    // --- Servo Sweep: continuously sweep (ONLY when NOT line following) ---
    // If line following, we MUST look forward (90 deg) or we will crash into things when looking away!
    if (!lineFollowOn && (now - lastServoSweep >= 50)) {
        lastServoSweep = now;
        servoAngle += servoStep;
        if (servoAngle >= 180) {
            servoAngle = 180;
            servoStep = -2; // reverse direction
        } else if (servoAngle <= 0) {
            servoAngle = 0;
            servoStep = 2;  // forward direction
        }
        writeServo(servoAngle);
    } else if (lineFollowOn) {
        servoAngle = 90; // Lock forward to detect obstacles in path
        writeServo(servoAngle);
    }

    // --- Ultrasonic Distance: every 150ms ---
    if (now - lastDistRead >= 150) {
        lastDistRead = now;
        cachedDistance = getDistance();
    }

    // (Microphone reading removed to fix WiFi stability)
    cachedMicLevel = 0;


    // === GLOBAL OBSTACLE DETECTION (Safety First) ===
    // Filter out distances less than 2.0 cm (false noise)
    if (cachedDistance > 2.0 && cachedDistance < 15.0) { 
        // Force stop all motors immediately
        ledcWrite(ENA, 0);
        ledcWrite(ENB, 0);
        ledcWrite(IN1, 0); ledcWrite(IN2, 0);
        ledcWrite(IN3, 0); ledcWrite(IN4, 0);
        robotStatus = "OBSTACLE DETECTED";
        
        // Continuous alert beep while blocked
        if (now - lastObstacleBeep >= 400) {
            lastObstacleBeep = now;
            playTone(2000, 200); // LOUD Hardware Tone
        }
        return; // Prevent any other movement logic from running
    }

    // === LINE-FOLLOW LOGIC === runs every 20ms for fast response
    if (lineFollowOn && (now - lastLineFollow >= 20)) {
        lastLineFollow = now;

        // Read sensors FRESH (not cached)
        int rawL = digitalRead(IR_LEFT);
        int rawR = digitalRead(IR_RIGHT);

        // Hardcoded: HIGH(1) means line/black, LOW(0) means background/white
        bool onBlackL = (rawL == HIGH);
        bool onBlackR = (rawR == HIGH);



        // --- BLIND DRIVE OVERRIDE (for crossing white gaps after Continue) ---
        if (now < blindDriveEndTime) {
            if (onBlackL || onBlackR) {
                blindDriveEndTime = 0; // Found line again, stop blind drive
            } else {
                int lfSpeed = constrain(driveSpeed, 80, 255);
                int reducedSpeed = constrain(lfSpeed * 0.7, 80, 255);
                ledcWrite(IN1, reducedSpeed); ledcWrite(IN2, 0);
                ledcWrite(IN3, reducedSpeed); ledcWrite(IN4, 0);
                robotStatus = "CROSSING GAP...";
                return;
            }
        }

        // --- WAIT AT ATTRACTION ---
        if (atAttraction) {
            stopMotors();
            
            // --- AUTO-SPEAK AT ATTRACTION (DISABLED: Manual Speak Only) ---
            if (!wavPlaying && currentAttraction > 0) {
                Serial.println("[Auto] Waiting at Attraction " + String(currentAttraction));
                // handleSpeak(); // REMOVED: User must click "Speak" button manually
            }
            return;
        }

        // Speed from slider
        int lfSpeed = constrain(driveSpeed, 80, 255);
        int turnSpeed = constrain(lfSpeed * 0.7, 80, 255);

        // --- DEBUG ---
        if (now - lastDebugPrint >= 500) {
            lastDebugPrint = now;
            Serial.print("[LF] rawL="); Serial.print(rawL);
            Serial.print(" rawR="); Serial.print(rawR);
            Serial.print(" | onBlackL="); Serial.print(onBlackL);
            Serial.print(" onBlackR="); Serial.print(onBlackR);
            Serial.print(" | state="); Serial.println(robotStatus);
        }

        if (onBlackL && onBlackR) {
            ledcWrite(IN1, lfSpeed); ledcWrite(IN2, 0);
            ledcWrite(IN3, lfSpeed); ledcWrite(IN4, 0);
            robotStatus = "MOVING FORWARD";
        } else if (onBlackL && !onBlackR) {
            ledcWrite(IN1, 0);         ledcWrite(IN2, 0);
            ledcWrite(IN3, turnSpeed); ledcWrite(IN4, 0);
            robotStatus = "TURNING LEFT";
        } else if (!onBlackL && onBlackR) {
            ledcWrite(IN1, turnSpeed); ledcWrite(IN2, 0);
            ledcWrite(IN3, 0);         ledcWrite(IN4, 0);
            robotStatus = "TURNING RIGHT";
        } else {
            // Both off BLACK → lost line → check if attraction trigger
            ledcWrite(IN1, 0); ledcWrite(IN2, 0);
            ledcWrite(IN3, 0); ledcWrite(IN4, 0);
            if (now - lastAttractionTime > 3000) {
                currentAttraction++;
                if (currentAttraction > 2) currentAttraction = 1; // 2 Stops Only
                atAttraction = true;
                lastAttractionTime = now;
                robotStatus = "AT ATTRACTION";
            } else {
                robotStatus = "LINE LOST (STOPPED)";
            }
        }
    }
}

// ========================== WEB HANDLERS ==========================
void handleRoot() {
    server.send_P(200, "text/html", INDEX_HTML);
}

void handleForward() {
    lineFollowOn = false;  // Manual command disables line follow
    moveForward();
    robotStatus = "Forward";
    server.send(200, "text/plain", robotStatus);
}

void handleBackward() {
    lineFollowOn = false;
    moveBackward();
    robotStatus = "Backward";
    server.send(200, "text/plain", robotStatus);
}

void handleLeft() {
    lineFollowOn = false;
    turnLeft();
    robotStatus = "Turning Left";
    server.send(200, "text/plain", robotStatus);
}

void handleRight() {
    lineFollowOn = false;
    turnRight();
    robotStatus = "Turning Right";
    server.send(200, "text/plain", robotStatus);
}

void handleStop() {
    lineFollowOn = false;
    stopMotors();
    robotStatus = "Stopped";
    server.send(200, "text/plain", robotStatus);
}

void handleContinue() {
    if (atAttraction) {
        // AUDIO GUARD: Prevent movement if speaking
        if (wavPlaying) {
            robotStatus = "Wait: Audio Playing";
            server.send(200, "text/plain", robotStatus);
            return;
        }
        atAttraction = false;
        blindDriveEndTime = millis() + 500; // 500ms blind drive, auto-cancels when line found
        robotStatus = "CONTINUING...";
    }
    server.send(200, "text/plain", robotStatus);
}

void handleLanguage() {
    if (server.hasArg("lang")) {
        String l = server.arg("lang");
        if (l == "en") {
            tourLanguage = l;
            Serial.println("[Lang] Set to: English");
        }
    }
    server.send(200, "text/plain", tourLanguage);
}

void handleSpeak() {
    if (wavPlaying) {
        server.send(200, "text/plain", "Already playing");
        return;
    }

    // 1. Map to Filename (WAV format: /en_1.wav, /bn_2.wav, etc.)
    String filename = server.arg("file");
    if (filename == "") {
        // Use the tourLanguage directly (en or bn)
        filename = "/" + tourLanguage + "_" + String(currentAttraction) + ".wav";
    }
    if (!filename.startsWith("/")) filename = "/" + filename;

    if (!LittleFS.exists(filename)) {
        server.send(200, "text/plain", "Error: File " + filename + " not found. Please upload it via /manage.");
        Serial.println("[Audio] File not found: " + filename);
        return;
    }

    Serial.println("[Audio] Playing Attraction WAV: " + filename);
    stopMotors(); // Always stop moving when talking

    // Set filename and launch the audio task on Core 0 (Wi-Fi core)
    // This leaves Core 1 free for line following and motor control
    wavFilename = filename;
    wavPlaying = true;
    robotStatus = "Speaking: " + filename;
    xTaskCreatePinnedToCore(audioTask, "AudioTask", 10000, NULL, 20, &AudioTaskHandle, 0);

    server.send(200, "text/plain", "Playing " + filename);
}

void handleStopAudio() {
    wavPlaying = false;
    stopMotors(); // Just in case
    robotStatus = "Audio Stopped";
    server.send(200, "text/plain", "Stopped");
}


void handleSpeed() {
    if (server.hasArg("v")) {
        driveSpeed = constrain(server.arg("v").toInt(), 0, 255);
        // Apply new speed immediately to running motors
        // (only if robot is currently moving, not stopped)
        if (robotStatus != "Stopped") {
            ledcWrite(ENA, driveSpeed);
            ledcWrite(ENB, driveSpeed);
        }
    }
    server.send(200, "text/plain", String(driveSpeed));
}

void handleServoCmd() {
    if (server.hasArg("v")) {
        servoAngle = constrain(server.arg("v").toInt(), 0, 180);
        writeServo(servoAngle);   // Direct LEDC — no library conflict
    }
    server.send(200, "text/plain", String(servoAngle));
}

void handleSensors() {
    String json = "{\"d\":" + String(cachedDistance, 1)
                + ",\"s\":" + String(servoAngle)
                + ",\"l\":" + String(cachedIRLeft ? 1 : 0)
                + ",\"r\":" + String(cachedIRRight ? 1 : 0)
                + ",\"m\":" + String(cachedMicLevel)
                + ",\"st\":\"" + robotStatus + "\""
                + ",\"lf\":" + String(lineFollowOn ? 1 : 0)
                + ",\"attrId\":" + String(currentAttraction)
                + ",\"atAttraction\":" + (atAttraction ? "true" : "false") + "}";
    server.send(200, "application/json", json);
}

void handleBeep() {
    playTone(1000, 500); // LOUD Hardware Tone
    robotStatus = "Beep!";
    server.send(200, "text/plain", robotStatus);
}

void handleLineFollow() {
    if (server.hasArg("v")) {
        lineFollowOn = (server.arg("v").toInt() == 1);
    }
    if (lineFollowOn) {
        robotStatus = "Line Follow ON";
    } else {
        stopMotors();
        robotStatus = "Stopped";
    }
    server.send(200, "text/plain", robotStatus);
}

void handleStatusCmd() {
    server.send(200, "text/plain", robotStatus);
}

// ========================== MOTOR FUNCTIONS ==========================
// Uses ledcWrite on IN pins directly to force speed control

void moveForward() {
    ledcWrite(IN1, driveSpeed); ledcWrite(IN2, 0);
    ledcWrite(IN3, driveSpeed); ledcWrite(IN4, 0);
}

void moveBackward() {
    ledcWrite(IN1, 0); ledcWrite(IN2, driveSpeed);
    ledcWrite(IN3, 0); ledcWrite(IN4, driveSpeed);
}

void turnLeft() {
    ledcWrite(IN1, 0); ledcWrite(IN2, driveSpeed);
    ledcWrite(IN3, driveSpeed); ledcWrite(IN4, 0);
}

void turnRight() {
    ledcWrite(IN1, driveSpeed); ledcWrite(IN2, 0);
    ledcWrite(IN3, 0); ledcWrite(IN4, driveSpeed);
}

void stopMotors() {
    ledcWrite(ENA, 0);
    ledcWrite(ENB, 0);
    ledcWrite(IN1, 0); ledcWrite(IN2, 0);
    ledcWrite(IN3, 0); ledcWrite(IN4, 0);
}

// ========================== HC-SR04 DISTANCE ==========================
float getDistance() {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // Reduced timeout from 25ms to 5ms so it doesn't block line following
    long duration = pulseIn(ECHO_PIN, HIGH, 5000);  // 5ms timeout (~85cm max)
    if (duration == 0) return 400.0;                  // No echo = beyond 85cm (safe)
    float dist = duration * 0.0343 / 2.0;
    return (dist > 400.0) ? 400.0 : dist;            // Cap at 400cm
}

// ========================== AUDIO TESTING & FIXES ==========================
void handleTestAudio() {
    if (wavPlaying) { server.send(200, "text/plain", "Busy"); return; }
    Serial.println("[Test] Starting Playback Test...");
    handleSpeak(); 
}

void handleFixAudio() {
    // Generate a 3-second 8kHz 8-bit mono WAV — LOUD square wave at 500Hz
    Serial.println("[Fix] Generating LOUD test WAV file...");
    File f = LittleFS.open("/test.wav", "w");
    if (f) {
        uint32_t sampleRate = 8000;
        uint32_t numSamples = sampleRate * 3; // 3 seconds
        uint32_t dataSize = numSamples;
        uint32_t fileSize = 36 + dataSize;

        // WAV header (44 bytes)
        f.write((const uint8_t*)"RIFF", 4);
        f.write((uint8_t*)&fileSize, 4);
        f.write((const uint8_t*)"WAVE", 4);
        f.write((const uint8_t*)"fmt ", 4);
        uint32_t fmtSize = 16; f.write((uint8_t*)&fmtSize, 4);
        uint16_t audioFmt = 1; f.write((uint8_t*)&audioFmt, 2);
        uint16_t channels = 1; f.write((uint8_t*)&channels, 2);
        f.write((uint8_t*)&sampleRate, 4);
        uint32_t byteRate = sampleRate; f.write((uint8_t*)&byteRate, 4);
        uint16_t blockAlign = 1; f.write((uint8_t*)&blockAlign, 2);
        uint16_t bitsPerSample = 8; f.write((uint8_t*)&bitsPerSample, 2);
        f.write((const uint8_t*)"data", 4);
        f.write((uint8_t*)&dataSize, 4);

        // Write LOUD 500Hz square wave (full 0-255 swing for maximum volume)
        uint8_t buf[256];
        int samplesPerHalfCycle = sampleRate / 500 / 2; // = 8 samples per half-cycle
        for (uint32_t i = 0; i < numSamples; i += 256) {
            int chunk = min((uint32_t)256, numSamples - i);
            for (int j = 0; j < chunk; j++) {
                // Square wave: alternates between 0 and 255 (MAX volume)
                buf[j] = (((i + j) / samplesPerHalfCycle) % 2 == 0) ? 255 : 0;
            }
            f.write(buf, chunk);
        }
        f.close();
        server.send(200, "text/html", "<b>LOUD Test WAV Created!</b> (3 sec, 500Hz square wave)<br><br>"
                                     "<a href='/speak?file=/test.wav' style='display:inline-block;padding:15px 30px;background:#e67e22;color:white;text-decoration:none;border-radius:10px;font-weight:bold;'>1. Play Buzz Test (/test.wav)</a><br><br>"
                                     "<a href='/manage' style='color:#3498db;'>Go to File Manager to Upload Files</a>");
    } else {
        server.send(200, "text/plain", "Failed to create file");
    }
}

// ========================== WEB FILE MANAGEMENT ==========================
void handleManage() {
    String html = "<html><head><title>Audio Manager</title>";
    html += "<style>body{font-family:sans-serif;padding:20px;background:#f0f2f5;} .card{background:white;padding:20px;border-radius:10px;box-shadow:0 2px 5px rgba(0,0,0,0.1);}</style></head><body>";
    html += "<div class='card'><h2>Manage Audio Files (WAV)</h2>";
    html += "<p>Upload <b>8kHz, 8-bit, mono WAV</b> files for best results.</p>";
    html += "<form method='POST' action='/upload' enctype='multipart/form-data'><input type='file' name='u' accept='.wav'><input type='submit' value='Upload'></form><hr>";
    html += "<ul>";
    
    File root = LittleFS.open("/");
    File fl = root.openNextFile();
    while(fl){
        String n = "/" + String(fl.name());
        if (n.startsWith("//")) n = n.substring(1);
        html += "<li>" + n + " (" + String(fl.size()) + " bytes) ";
        html += "<a href='/speak?file=" + n + "'>[Play]</a> ";
        html += "<a href='/delete?name=" + n + "' style='color:red;'>[Delete]</a></li>";
        fl = root.openNextFile();
    }
    html += "</ul><br><a href='/format' onclick='return confirm(\"Format?\")' style='color:orange;'>[Wipe All]</a>";
    html += "<br><br><a href='/'>Back to Control</a></div></body></html>";
    server.send(200, "text/html", html);
}

File uploadFile; 

void handleFileUpload() {
    HTTPUpload& upload = server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        String n = "/" + upload.filename;
        if (n.startsWith("//")) n = n.substring(1);
        uploadFile = LittleFS.open(n, "w");
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (uploadFile) uploadFile.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
        if (uploadFile) uploadFile.close();
        server.sendHeader("Location", "/manage");
        server.send(303);
    }
}

void handleDeleteFile() {
    String n = server.arg("name");
    if (n != "") LittleFS.remove(n);
    server.sendHeader("Location", "/manage");
    server.send(303);
}

void handleFormat() {
    LittleFS.format();
    server.sendHeader("Location", "/manage");
    server.send(303);
}

// ========================== BACKGROUND AUDIO TASK (WAV via DAC) ==========================
void audioTask(void *parameter) {
    Serial.printf("[Audio] Task started for: %s\n", wavFilename.c_str());
    File wavFile = LittleFS.open(wavFilename, "r");
    if (!wavFile) {
        Serial.printf("[Audio] ERROR: Could not open %s\n", wavFilename.c_str());
        wavPlaying = false;
        AudioTaskHandle = NULL;
        vTaskDelete(NULL);
        return;
    }

    // Parse WAV header
    uint8_t header[44];
    if (wavFile.read(header, 44) < 44) {
        Serial.println("[Audio] ERROR: Short header");
        wavFile.close();
        wavPlaying = false;
        AudioTaskHandle = NULL;
        vTaskDelete(NULL);
        return;
    }

    uint32_t sRate = header[24] | (header[25] << 8) | (header[26] << 16) | (header[27] << 24);
    uint16_t bitsPS = header[34] | (header[35] << 8);
    uint16_t chans = header[22] | (header[23] << 8);

    Serial.printf("[Audio] Format: %d Hz, %d-bit, %d ch\n", sRate, bitsPS, chans);

    if (sRate < 4000 || sRate > 48000) {
        Serial.println("[Audio] ERROR: Invalid sample rate");
        wavFile.close();
        wavPlaying = false;
        AudioTaskHandle = NULL;
        vTaskDelete(NULL);
        return;
    }

    unsigned long sampleDelayUs = 1000000 / sRate;
    uint8_t buf[512];
    unsigned long nextSampleTime = micros();
    long totalBytes = 0;

    while (wavPlaying && wavFile.available()) {
        int bytesRead = wavFile.read(buf, sizeof(buf));
        for (int i = 0; i < bytesRead && wavPlaying; i++) {
            // JITTER-FREE TIMING: Wait for the exact microsecond
            if (micros() > nextSampleTime + 1000) {
                nextSampleTime = micros(); // Reset if we fall too far behind
            }
            while (micros() < nextSampleTime) { /* wait */ }
            nextSampleTime += sampleDelayUs;

            uint8_t sample = buf[i];
            
            // 16-bit to 8-bit conversion
            if (bitsPS == 16) {
                if (i + 1 < bytesRead) {
                    int16_t s16 = (int16_t)(buf[i] | (buf[i+1] << 8));
                    sample = (uint8_t)((s16 + 32768) >> 8);
                    i++; 
                }
            }

            // --- SOFT DIGITAL BOOST: 1.2x gain ---
            // Safer multiplier to prevent distortion on loud source files
            if (sample > 128) {
                int diff = sample - 128;
                sample = min(255, 128 + (int)(diff * 1.2)); 
            } else if (sample < 128) {
                int diff = 128 - sample;
                sample = max(0, 128 - (int)(diff * 1.2));   
            }

            ledcWrite(AUDIO_PIN, sample);
            totalBytes++;
            
            // Yield more frequently to prevent Watchdog resets
            if (totalBytes % 64 == 0) vTaskDelay(1); 
        }
    }

    ledcWrite(AUDIO_PIN, 128);
    wavFile.close();
    wavPlaying = false;
    robotStatus = "READY";
    Serial.printf("\n[Audio] Finished. Played %ld bytes.\n", totalBytes);

    AudioTaskHandle = NULL;
    vTaskDelete(NULL);
}

// ========================== AUDIO BEEP HELPERS (LEDC square wave) ==========================
void playToneNonBlocking(int freq, int durationMs) {
    if (wavPlaying) return;
    beepEndTime = millis() + durationMs;
    beepPlaying = true;
}

void playTone(int freq, int durationMs) {
    if (wavPlaying) return;
    
    // Hardware PWM Tone: Much louder than software toggling
    ledcDetach(AUDIO_PIN);
    ledcAttach(AUDIO_PIN, freq, 8);
    ledcWrite(AUDIO_PIN, 127); // 50% duty = Perfect Square Wave
    delay(durationMs);
    ledcWrite(AUDIO_PIN, 0);
    ledcDetach(AUDIO_PIN);
    
    // Restore High-Frequency Audio PWM settings
    ledcAttach(AUDIO_PIN, 122070, 8); 
    ledcWrite(AUDIO_PIN, 128); 
}