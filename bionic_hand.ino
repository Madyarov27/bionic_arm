/*
  Bionic Arm firmware v2 - custom ESP32-S3 board (ESP32-S3-WROOM-1-N8)
  Arduino IDE: board "ESP32S3 Dev Module", USB CDC On Boot: Enabled, Flash 8MB
  Libraries:   ESP32Servo, Adafruit NeoPixel

  Hardware (matches the CAD and the PCB netlist):
    SERVO1..5 (J3..J7)  5x MG995 in the forearm, each on a double-groove pulley
                        pulling a flexor + extensor tendon pair
                        SERVO1 thumb curl, SERVO2 index, SERVO3 middle, SERVO4 ring, SERVO5 little
    SERVO6 (J8)         SG90 that swings the thumb across the palm (tendon pair on the thumb axle pulley)
    EMG1 (J12)          MyoWare 2.0 ENV output - or a CJMCU-8232 (AD8232) as a stand-in
    BAT_SENSE           battery through the 100k/33k divider
    J17                 3 buttons to GND
    Servo power comes from the XL4015 set to 6.0 V on J18, the board runs from the battery on J2.

  Control:
    EMG mode  - squeeze = grip, relax = open. Hold a squeeze for 1.5 s to step to the next grip.
    DEMO mode - cycles through the grips on its own (for the stand at the Faire).
    BTN1 = next mode, BTN2 = calibrate EMG (relax 2 s, then squeeze 2 s), BTN3 = open hand / stop
    Serial (115200): o open, c close, n next grip, d demo, e emg, k calibrate, p print EMG stream

  Untested on hardware - written for the design submission. Tune OPEN_US / CLOSE_US per finger
  after stringing the tendons (with the tendons slack, find where each finger is straight / curled).
*/
#include <ESP32Servo.h>
#include <Adafruit_NeoPixel.h>

// ---------------- pin map (from the PCB netlist) ----------------
enum { THUMB = 0, INDEX, MIDDLE, RING, LITTLE, SWING, N_SERVO };
const int SERVO_PINS[N_SERVO] = {11, 12, 13, 14, 21, 38};   // J3..J8
const int EMG_PIN   = 1;     // J12 (ADC1)
const int FSR_PIN   = 10;    // J15, optional fingertip force sensor
const int BAT_PIN   = 9;     // 100k / 33k divider
const int BTN_PINS[3] = {15, 16, 17};
const int LED_PIN   = 18;
const int RGB_PIN   = 41;
const int RGB_COUNT = 8;

// ---------------- tuning ----------------
// MG995 on the 17 mm pulley: 180 deg = ~27 mm of tendon. 500..2500 us is the full 180 deg.
int OPEN_US[N_SERVO]  = { 600,  600,  600,  600,  600, 1100};   // SWING: thumb out, flat beside the hand
int CLOSE_US[N_SERVO] = {2400, 2400, 2400, 2400, 2400, 1750};   // SWING: thumb facing the fingers (~60 deg)
const int   BACKOFF_US      = 60;     // after gripping, relax this much so the servos hold without stalling
const int   GRIP_SETTLE_MS  = 700;    // time to reach the object before backing off
const int   STAGGER_MS      = 40;     // start the fingers a little apart (lower current peak on the XL4015)
const float SLEW_US_PER_MS  = 3.0;    // max servo speed (us per ms) - smooth, avoids current spikes
const bool  FSR_FITTED      = false;  // set true if a force sensor is plugged into J15
const int   FSR_STOP        = 2500;   // ADC counts: stop squeezing harder above this

// battery: 2S LiPo = 7.4 V. Set CELLS to 3 for a 3S pack (then add a 5 V buck in front of J2!)
const int   CELLS    = 2;
const float BAT_DIV  = (100.0f + 33.0f) / 33.0f;
const float CELL_LOW = 3.5f;          // warn
const float CELL_CUT = 3.3f;          // open the hand and stop driving the servos

// EMG processing: 1 kHz sampling -> remove DC -> rectify -> 100 ms average -> envelope
const int   EMG_HZ        = 1000;
const float EMG_HP_ALPHA  = 0.88f;    // ~20 Hz high-pass at 1 kHz (removes drift / DC offset)
const int   ENV_WIN       = 100;      // samples in the moving average (100 ms)
const float CLOSE_FRAC    = 0.60f;    // grip when the envelope passes 60% between relax and squeeze
const float OPEN_FRAC     = 0.35f;    // open again below 35% (hysteresis, no chattering)
const int   HOLD_NEXT_MS  = 1500;     // keep squeezing this long to step to the next grip

// ---------------- grips ----------------
// curl per servo, 0 = open, 1000 = fully closed. SWING 0 = thumb out, 1000 = thumb across.
struct Grip { const char* name; int pos[N_SERVO]; };
const Grip GRIPS[] = {
  //           thumb index middle ring little swing
  {"power",  { 900, 1000, 1000, 1000, 1000, 1000}},   // cup, bottle
  {"pinch",  { 800,  750,    0,    0,    0, 1000}},   // small objects between thumb and index
  {"tripod", { 800,  700,  700,    0,    0, 1000}},
  {"point",  {1000,    0, 1000, 1000, 1000, 1000}},
  {"key",    { 700, 1000, 1000, 1000, 1000,    0}},   // thumb presses on the side of the index
  {"peace",  {1000,    0,    0, 1000, 1000, 1000}},
};
const int N_GRIPS = sizeof(GRIPS) / sizeof(GRIPS[0]);

// ---------------- state ----------------
Servo servo[N_SERVO];
Adafruit_NeoPixel rgb(RGB_COUNT, RGB_PIN, NEO_GRB + NEO_KHZ800);
enum Mode { MODE_EMG, MODE_DEMO, N_MODES };
Mode  mode = MODE_EMG;
int   grip = 0;
float cur_us[N_SERVO], target_us[N_SERVO];
uint32_t start_at[N_SERVO];
bool  closed = false, stopped = false, battery_cut = false, stream_emg = false;
uint32_t closed_at = 0, squeeze_since = 0;
bool  backed_off = false;

float emg_relax = 200, emg_squeeze = 1200;   // envelope levels, set by calibration
float hp_prev_in = 0, hp_prev_out = 0;
float ring_buf[ENV_WIN]; int ring_i = 0; float ring_sum = 0; float envelope = 0;

// ---------------- helpers ----------------
int curlToUs(int s, int curl) {
  curl = constrain(curl, 0, 1000);
  return OPEN_US[s] + (long)(CLOSE_US[s] - OPEN_US[s]) * curl / 1000;
}

void setRgb(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < RGB_COUNT; i++) rgb.setPixelColor(i, rgb.Color(r, g, b));
  rgb.show();
}

void showStatus() {
  if (battery_cut)            setRgb(40, 0, 0);
  else if (mode == MODE_DEMO) setRgb(0, 0, 40);
  else if (closed)            setRgb(0, 40, 0);
  else                        setRgb(10, 10, 10);
}

// Close in the right order: thumb swings across first, then the fingers curl, a little staggered.
void gripClose(int g) {
  uint32_t now = millis();
  target_us[SWING] = curlToUs(SWING, GRIPS[g].pos[SWING]); start_at[SWING] = now;
  int order[] = {INDEX, MIDDLE, RING, LITTLE, THUMB};
  for (int k = 0; k < 5; k++) {
    int s = order[k];
    target_us[s] = curlToUs(s, GRIPS[g].pos[s]);
    start_at[s]  = now + 150 + k * STAGGER_MS;   // 150 ms for the thumb to swing in
  }
  closed = true; closed_at = now; backed_off = false;
  Serial.printf("grip: %s\n", GRIPS[g].name);
  showStatus();
}

// Open in reverse: fingers first, thumb swings out last so it doesn't hit them.
void gripOpen() {
  uint32_t now = millis();
  int order[] = {THUMB, INDEX, MIDDLE, RING, LITTLE};
  for (int k = 0; k < 5; k++) { target_us[order[k]] = OPEN_US[order[k]]; start_at[order[k]] = now + k * STAGGER_MS; }
  target_us[SWING] = OPEN_US[SWING]; start_at[SWING] = now + 300;
  closed = false; backed_off = false;
  showStatus();
}

// Once the hand has closed on something, ease off a little so the MG995s hold without stalling.
void backOffIfHolding() {
  if (!closed || backed_off || millis() - closed_at < GRIP_SETTLE_MS) return;
  for (int s = THUMB; s <= LITTLE; s++) {
    if (target_us[s] == OPEN_US[s]) continue;
    int dir = (CLOSE_US[s] > OPEN_US[s]) ? -1 : 1;
    target_us[s] += dir * BACKOFF_US;
  }
  backed_off = true;
}

void updateServos(float dt_ms) {
  uint32_t now = millis();
  bool fsr_stop = FSR_FITTED && analogRead(FSR_PIN) > FSR_STOP;   // an unconnected pin floats, so only read it if fitted
  for (int s = 0; s < N_SERVO; s++) {
    if ((int32_t)(now - start_at[s]) < 0) continue;
    float d = target_us[s] - cur_us[s];
    if (fsr_stop && closed && s != SWING && d * (CLOSE_US[s] - OPEN_US[s]) > 0) continue;   // don't squeeze harder
    float step = SLEW_US_PER_MS * dt_ms;
    cur_us[s] += constrain(d, -step, step);
    servo[s].writeMicroseconds((int)cur_us[s]);
  }
}

// ---------------- EMG ----------------
void sampleEmg() {
  float x  = analogRead(EMG_PIN);
  float hp = EMG_HP_ALPHA * (hp_prev_out + x - hp_prev_in);   // DC / drift removal
  hp_prev_in = x; hp_prev_out = hp;
  float r = fabsf(hp);                                          // rectify
  ring_sum += r - ring_buf[ring_i]; ring_buf[ring_i] = r; ring_i = (ring_i + 1) % ENV_WIN;
  envelope = ring_sum / ENV_WIN;                                // 100 ms average
}

float averageEnvelope(uint32_t ms) {
  float acc = 0; int n = 0; uint32_t t0 = millis(), next = micros();
  while (millis() - t0 < ms) {
    if ((int32_t)(micros() - next) >= 0) { next += 1000000 / EMG_HZ; sampleEmg(); acc += envelope; n++; }
  }
  return n ? acc / n : 0;
}

void calibrate() {
  gripOpen();
  Serial.println("calibrate: RELAX for 2 s");
  setRgb(40, 30, 0); averageEnvelope(500); emg_relax = averageEnvelope(2000);
  Serial.println("calibrate: SQUEEZE for 2 s");
  setRgb(40, 0, 40); averageEnvelope(300); emg_squeeze = averageEnvelope(2000);
  if (emg_squeeze < emg_relax * 1.5f) {
    Serial.println("calibrate: squeeze barely differs from relax - check electrode placement / skin prep");
    emg_squeeze = emg_relax * 1.5f + 20;
  }
  Serial.printf("calibrate: relax %.0f  squeeze %.0f\n", emg_relax, emg_squeeze);
  showStatus();
}

void emgControl() {
  float level = (envelope - emg_relax) / (emg_squeeze - emg_relax);   // 0 relaxed .. 1 squeeze
  uint32_t now = millis();
  if (level > CLOSE_FRAC) {
    if (!squeeze_since) squeeze_since = now;
    if (!closed) gripClose(grip);
    else if (now - squeeze_since > HOLD_NEXT_MS) {           // long squeeze: next grip
      grip = (grip + 1) % N_GRIPS; gripClose(grip); squeeze_since = now;
    }
  } else {
    squeeze_since = 0;
    if (closed && level < OPEN_FRAC) gripOpen();
  }
}

// ---------------- demo ----------------
void demoControl() {
  static uint32_t t = 0; static int step = 0;
  if (millis() - t < 2500) return;
  t = millis();
  if (step % 2 == 0) gripClose((step / 2) % N_GRIPS); else gripOpen();
  step++;
}

// ---------------- battery ----------------
void checkBattery() {
  static uint32_t t = 0; static float v_avg = 0;
  if (millis() - t < 500) return;
  t = millis();
  float v = analogReadMilliVolts(BAT_PIN) / 1000.0f * BAT_DIV;
  v_avg = v_avg ? v_avg * 0.8f + v * 0.2f : v;
  float cell = v_avg / CELLS;
  if (v_avg < 3.0f) return;                       // no battery (USB only): ignore
  if (!battery_cut && cell < CELL_CUT) {
    battery_cut = true; gripOpen();
    Serial.printf("battery %.2f V - too low, servos stopped. Charge it.\n", v_avg);
  } else if (cell < CELL_LOW) {
    static uint32_t warned = 0;
    if (millis() - warned > 30000) { Serial.printf("battery low: %.2f V\n", v_avg); warned = millis(); }
  }
  showStatus();
}

// ---------------- buttons / serial ----------------
bool pressed(int i) {
  static bool last[3] = {true, true, true}; static uint32_t t[3];
  bool now = digitalRead(BTN_PINS[i]);
  if (now != last[i] && millis() - t[i] > 40) { t[i] = millis(); last[i] = now; return !now; }
  return false;
}

void handleInput() {
  if (pressed(0)) { mode = (Mode)((mode + 1) % N_MODES); stopped = false; gripOpen(); Serial.printf("mode %d\n", mode); }
  if (pressed(1)) calibrate();
  if (pressed(2)) { stopped = !stopped; gripOpen(); Serial.println(stopped ? "stopped" : "running"); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'o') gripOpen();
    if (c == 'c') gripClose(grip);
    if (c == 'n') { grip = (grip + 1) % N_GRIPS; gripClose(grip); }
    if (c == 'd') { mode = MODE_DEMO; stopped = false; }
    if (c == 'e') { mode = MODE_EMG;  stopped = false; gripOpen(); }
    if (c == 'k') calibrate();
    if (c == 'p') stream_emg = !stream_emg;
  }
}

// ---------------- main ----------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(EMG_PIN, ADC_11db);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);
  analogSetPinAttenuation(FSR_PIN, ADC_11db);
  rgb.begin(); setRgb(10, 10, 10);

  for (int s = 0; s < N_SERVO; s++) {
    servo[s].setPeriodHertz(50);
    servo[s].attach(SERVO_PINS[s], 500, 2500);
    cur_us[s] = target_us[s] = OPEN_US[s];
    start_at[s] = 0;
    servo[s].writeMicroseconds(OPEN_US[s]);
    delay(150);                                    // power the servos up one at a time
  }
  for (int i = 0; i < ENV_WIN; i++) ring_buf[i] = 0;
  Serial.println("bionic arm ready - BTN2 or 'k' to calibrate the muscle sensor");
}

void loop() {
  static uint32_t next_sample = micros(), last_ms = millis();

  if ((int32_t)(micros() - next_sample) >= 0) {   // 1 kHz EMG sampling
    next_sample += 1000000 / EMG_HZ;
    sampleEmg();
    if (stream_emg) { static int k = 0; if (++k % 10 == 0) Serial.printf("%.0f\n", envelope); }
  }

  uint32_t now = millis();
  if (now == last_ms) return;
  float dt = now - last_ms; last_ms = now;

  handleInput();
  checkBattery();
  digitalWrite(LED_PIN, (now / (closed ? 150 : 600)) % 2);   // heartbeat

  if (!stopped && !battery_cut) {
    if (mode == MODE_EMG)  emgControl();
    if (mode == MODE_DEMO) demoControl();
    backOffIfHolding();
  }
  updateServos(dt);
}
