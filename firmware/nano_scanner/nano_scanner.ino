/*
  Hospital Corridor Cleaning Robot - Arduino Nano "navigation brain" (scanner + VFH)
  ---------------------------------------------------------------------------------
  - Turns an HC-SR04 on a 28BYJ-48 stepper (ULN2003) through 360 degrees.
  - Takes one reading every 5 degrees = 72 readings per turn (60 ms between pings).
  - Sends every reading to the ESP32, then runs a Vector Field Histogram (VFH)
    and sends one navigation command from the project's command table:
        8 = forward, 0 = stop, 6 = right strafe, 4 = left strafe,
        9 = rotate right, 7 = rotate left
  - Between scans the sensor looks straight ahead ("front watch") and streams
    the front distance so the ESP32 safety task can stop the robot.

  Serial link to the ESP32 (SoftwareSerial, 38400 baud):
    ESP32 -> Nano : "S" = scan from a new place, "A" = scan again from the same place
                    (averaged with the last scan, EMA alpha = 0.3)
    Nano -> ESP32 : "B"            scan begins
                    "D,<bin>,<cm>" reading (bin 0..71, angle = bin * 5 deg CCW from the front, 0 = no echo)
                    "C,<cmd>"      VFH command (8/0/6/4/9/7)
                    "E"            scan ends
                    "F,<cm>"       front distance (front watch)
  Nano TX is 5 V: use a 1k / 2k divider into the ESP32 RX pin.
*/
#include <SoftwareSerial.h>

// ---------------- Pins ----------------
const uint8_t COIL_PIN[4] = {8, 9, 10, 11};  // ULN2003 IN1..IN4
const uint8_t TRIG_PIN = 3;
const uint8_t ECHO_PIN = 2;
const uint8_t HOME_PIN = 4;                  // hall sensor / optical interrupter, LOW at 0 deg (front)
#define USE_HOME_SWITCH 1                    // set 0 if no home sensor is fitted
SoftwareSerial esp(6, 7);                    // RX, TX

// ---------------- Scanner settings ----------------
const int STEPS_PER_REV = 2048;              // 28BYJ-48: 0.176 deg per step
const uint8_t BINS = 72;                     // every 5 degrees
const uint16_t MAX_RANGE_CM = 400;
const uint16_t PING_GAP_MS = 60;             // avoid echo cross-talk
const float EMA_ALPHA = 0.3f;
const uint8_t STEP_DELAY_MS = 3;

// ---------------- VFH settings ----------------
const float VFH_RANGE_CM = 200.0f;           // obstacles further than this do not count
const float VFH_THRESHOLD = 0.4f;            // tune on the real robot
const uint8_t MIN_VALLEY_BINS = 4;           // 20 deg: the robot must fit through the gap

// two-phase full-step sequence (strong torque)
const uint8_t SEQ[4] = {0b0011, 0b0110, 0b1100, 0b1001};
uint8_t phase = 0;
int stepPos = 0;                             // steps from home, CCW positive

uint16_t scanCm[BINS];                       // last (filtered) scan, 0 = no echo
float filt[BINS];
bool filtValid[BINS];
unsigned long lastPing = 0;

void writeCoils(uint8_t bits) {
  for (uint8_t k = 0; k < 4; k++) digitalWrite(COIL_PIN[k], (bits >> k) & 1);
}

void stepOnce(int dir) {
  phase = (phase + (dir > 0 ? 1 : 3)) & 3;
  writeCoils(SEQ[phase]);
  stepPos += dir;
  delay(STEP_DELAY_MS);
}

void moveTo(int target) {
  while (stepPos < target) stepOnce(+1);
  while (stepPos > target) stepOnce(-1);
}

void coilsOff() { writeCoils(0); }

// Always reach home turning CCW, so stepper backlash is the same every time.
void homeSensor() {
#if USE_HOME_SWITCH
  moveTo(stepPos - 60);                      // back off a little (CW)
  int guard = 0;
  while (digitalRead(HOME_PIN) == HIGH && guard++ < STEPS_PER_REV + 100) stepOnce(+1);
  stepPos = 0;
#else
  moveTo(-60);                               // no switch: come back past 0 and approach CCW
  moveTo(0);
#endif
  coilsOff();
}

uint16_t readCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 25000UL);   // 25 ms = about 4 m
  if (us == 0) return 0;
  uint16_t cm = us / 58;
  return (cm < 2 || cm > MAX_RANGE_CM) ? 0 : cm;
}

void fullScan(bool samePlace) {
  esp.println(F("B"));
  for (uint8_t i = 0; i < BINS; i++) {
    moveTo((long)i * STEPS_PER_REV / BINS);
    delay(PING_GAP_MS);
    uint16_t d = readCm();
    if (d > 0) {
      // d_filtered = alpha * d_new + (1 - alpha) * d_prev (only when the robot did not move)
      filt[i] = (samePlace && filtValid[i]) ? EMA_ALPHA * d + (1 - EMA_ALPHA) * filt[i] : d;
      filtValid[i] = true;
      scanCm[i] = (uint16_t)(filt[i] + 0.5f);
    } else {
      if (!samePlace) filtValid[i] = false;
      scanCm[i] = filtValid[i] ? (uint16_t)(filt[i] + 0.5f) : 0;
    }
    esp.print(F("D,")); esp.print(i); esp.print(','); esp.println(scanCm[i]);
  }
  homeSensor();                              // look forward again for the front watch
  char cmd = vfhCommand();
  esp.print(F("C,")); esp.println(cmd);
  esp.println(F("E"));
}

// Vector Field Histogram: target heading = straight ahead (bin 0).
char vfhCommand() {
  float hist[BINS], smooth[BINS];
  for (uint8_t i = 0; i < BINS; i++) {
    float density;
    if (scanCm[i] == 0) density = 0.2f;      // no echo: maybe glass, maybe far - small penalty
    else if (scanCm[i] >= VFH_RANGE_CM) density = 0;
    else density = (VFH_RANGE_CM - scanCm[i]) / VFH_RANGE_CM;  // closer = higher
    hist[i] = density * density;             // squared weighting
  }
  const float w[5] = {0.61f, 0.88f, 1.0f, 0.88f, 0.61f};       // gaussian, sigma = 2 bins
  bool anyBlocked = false;
  for (uint8_t i = 0; i < BINS; i++) {
    float s = 0, ws = 0;
    for (int8_t k = -2; k <= 2; k++) {
      s += w[k + 2] * hist[(i + k + BINS) % BINS];
      ws += w[k + 2];
    }
    smooth[i] = s / ws;
    if (smooth[i] >= VFH_THRESHOLD) anyBlocked = true;
  }
  if (!anyBlocked) return '8';

  // start just after a blocked bin so every valley is seen in one piece
  uint8_t start = 0;
  while (smooth[start] < VFH_THRESHOLD) start++;
  int bestCenter = -1, bestDist = 999;
  int runStart = -1, runLen = 0;
  for (uint8_t n = 1; n <= BINS; n++) {
    uint8_t i = (start + n) % BINS;
    bool free = smooth[i] < VFH_THRESHOLD;
    if (free) {
      if (runLen == 0) runStart = i;
      runLen++;
    }
    if ((!free || n == BINS) && runLen > 0) {
      if (runLen >= MIN_VALLEY_BINS) {
        int center = (runStart + runLen / 2) % BINS;
        int deg = center * 5;
        int dist = min(deg, 360 - deg);      // angular distance to the target (front)
        if (dist < bestDist) { bestDist = dist; bestCenter = center; }
      }
      runLen = 0;
    }
  }
  if (bestCenter < 0) return '0';            // no way out: stop

  int a = bestCenter * 5;                    // CCW from the front
  if (a <= 20 || a >= 340) return '8';
  if (a >= 60 && a <= 120) return '4';       // free space on the left: strafe left
  if (a >= 240 && a <= 300) return '6';      // free space on the right: strafe right
  return (a < 180) ? '7' : '9';
}

void setup() {
  for (uint8_t k = 0; k < 4; k++) pinMode(COIL_PIN[k], OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(HOME_PIN, INPUT_PULLUP);
  Serial.begin(115200);                      // USB debug
  esp.begin(38400);
  homeSensor();
  Serial.println(F("Nano scanner ready"));
}

void loop() {
  if (esp.available()) {
    char c = esp.read();
    if (c == 'S' || c == 'A') {
      fullScan(c == 'A');
      Serial.println(F("scan sent"));
    }
  }
  // front watch: sensor is at home (pointing forward)
  if (millis() - lastPing >= PING_GAP_MS) {
    lastPing = millis();
    uint16_t d = readCm();
    esp.print(F("F,")); esp.println(d);
  }
}
