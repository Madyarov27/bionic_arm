#include <ESP32Servo.h>

const int N = 6;
const int SWING = 5;
const int SERVO_PINS[N] = {11, 12, 13, 14, 21, 38};
const int EMG_PIN = 1;
const int BAT_PIN = 9;
const int BTN_PINS[3] = {15, 16, 17};

int OPEN_US[N]  = { 600,  600,  600,  600,  600, 1100};
int CLOSE_US[N] = {2400, 2400, 2400, 2400, 2400, 1750};

const int GRIPS[][N] = {
  { 900, 1000, 1000, 1000, 1000, 1000},
  { 800,  750,    0,    0,    0, 1000},
  { 800,  700,  700,    0,    0, 1000},
  {1000,    0, 1000, 1000, 1000, 1000},
  { 700, 1000, 1000, 1000, 1000,    0},
  {1000,    0,    0, 1000, 1000, 1000},
};
const int N_GRIPS = sizeof(GRIPS) / sizeof(GRIPS[0]);

Servo servo[N];
float cur[N], target[N];
bool demo = false, stopped = false, closed = false, lowBat = false;
int grip = 0;
float envelope = 0, relaxLvl = 200, squeezeLvl = 1200;
uint32_t squeezeSince = 0;

void setTargets(const int *pos) {
  for (int s = 0; s < N; s++)
    target[s] = OPEN_US[s] + (CLOSE_US[s] - OPEN_US[s]) * pos[s] / 1000.0;
}

void closeHand() {
  setTargets(GRIPS[grip]);
  closed = true;
  Serial.printf("grip %d\n", grip);
}

void openHand() {
  for (int s = 0; s < N; s++) target[s] = OPEN_US[s];
  closed = false;
}

void moveServos() {
  for (int s = 0; s < N; s++) {
    cur[s] += constrain(target[s] - cur[s], -3, 3);
    servo[s].writeMicroseconds(cur[s]);
  }
}

void readEmg() {
  static float last = 0, hp = 0;
  float x = analogRead(EMG_PIN);
  hp = 0.88 * (hp + x - last);
  last = x;
  envelope += (fabs(hp) - envelope) * 0.01;
}

float measure(int ms) {
  float sum = 0; int n = 0;
  uint32_t t = millis();
  while (millis() - t < ms) { readEmg(); sum += envelope; n++; delay(1); }
  return sum / n;
}

void calibrate() {
  openHand();
  Serial.println("relax");
  measure(500); relaxLvl = measure(2000);
  Serial.println("squeeze");
  measure(300); squeezeLvl = measure(2000);
  if (squeezeLvl < relaxLvl * 1.5) squeezeLvl = relaxLvl * 1.5 + 20;
  Serial.printf("relax %.0f squeeze %.0f\n", relaxLvl, squeezeLvl);
}

void emgControl() {
  float level = (envelope - relaxLvl) / (squeezeLvl - relaxLvl);
  if (level > 0.6) {
    if (!squeezeSince) squeezeSince = millis();
    if (!closed) closeHand();
    else if (millis() - squeezeSince > 1500) {
      grip = (grip + 1) % N_GRIPS;
      closeHand();
      squeezeSince = millis();
    }
  } else {
    squeezeSince = 0;
    if (closed && level < 0.35) openHand();
  }
}

void demoControl() {
  static uint32_t t = 0;
  if (millis() - t < 2500) return;
  t = millis();
  if (closed) { openHand(); grip = (grip + 1) % N_GRIPS; }
  else closeHand();
}

void checkBattery() {
  static uint32_t t = 0;
  if (millis() - t < 500) return;
  t = millis();
  float v = analogReadMilliVolts(BAT_PIN) / 1000.0 * 133.0 / 33.0;
  if (v > 3.0 && v < 6.6 && !lowBat) {
    lowBat = true;
    openHand();
    Serial.println("battery low");
  }
}

bool pressed(int i) {
  static bool last[3] = {1, 1, 1};
  bool now = digitalRead(BTN_PINS[i]);
  bool hit = last[i] && !now;
  last[i] = now;
  return hit;
}

void handleInput() {
  if (pressed(0)) { demo = !demo; stopped = false; openHand(); }
  if (pressed(1)) calibrate();
  if (pressed(2)) { stopped = !stopped; openHand(); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'o') openHand();
    if (c == 'c') closeHand();
    if (c == 'n') { grip = (grip + 1) % N_GRIPS; closeHand(); }
    if (c == 'd') { demo = true; stopped = false; }
    if (c == 'e') { demo = false; stopped = false; openHand(); }
    if (c == 'k') calibrate();
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  analogReadResolution(12);
  for (int s = 0; s < N; s++) {
    servo[s].setPeriodHertz(50);
    servo[s].attach(SERVO_PINS[s], 500, 2500);
    cur[s] = target[s] = OPEN_US[s];
    servo[s].writeMicroseconds(OPEN_US[s]);
    delay(150);
  }
}

void loop() {
  static uint32_t last = 0;
  readEmg();
  if (millis() == last) return;
  last = millis();

  handleInput();
  checkBattery();
  if (!stopped && !lowBat) {
    if (demo) demoControl();
    else emgControl();
  }
  moveServos();
  delay(1);
}
