/*
  Hospital Corridor Cleaning Robot - ESP32 main controller
  --------------------------------------------------------
  Mecanum drive with per-wheel PI speed control and PID heading hold (MPU-6050),
  occupancy-grid mapping from the Nano's 360 degree ultrasonic scan,
  boustrophedon (back-and-forth) coverage path with A* detours,
  side brushes + vacuum while cleaning, and a stationary mist sanitising cycle.
  Everything runs as FreeRTOS tasks around one finite state machine (FSM).

  Board : ESP32 Dev Module, Arduino-ESP32 core 3.x (ledcAttach / ledcWrite by pin)
  Nano  : firmware/nano_scanner (scanner + VFH), on Serial2 at 38400 baud

  Start : press the BOOT button (GPIO0) or send 'a' in the Serial Monitor (115200).
  Manual: send 8 forward, 0 stop, 6 right strafe, 4 left strafe, 9 rotate right, 7 rotate left.
*/
#include <Wire.h>
#include <math.h>

// ======================= Pins =======================
// Motors: 2x L298N with ENA/ENB jumpers on, PWM on the IN pins.  Order: FL, FR, RL, RR
const uint8_t MOTOR_IN[4][2] = {{25, 26}, {27, 14}, {2, 15}, {18, 19}};  // {forward, reverse}
const uint8_t ENC_PIN[4] = {34, 35, 36, 39};   // IR encoder modules (input-only pins, module drives the line)
#define BRUSH_L_CH 13        // L9110S A-IA (A-IB to GND), left brush CW
#define BRUSH_R_CH 4         // L9110S B-IA (B-IB to GND), right brush CCW (motor wired the other way)
#define VACUUM_CH 23         // IRLZ44N gate: 1k series, 10k pull-down, flyback diode on the blower
#define MIST_RELAY_PIN 5     // relay for the 1.7 MHz mist maker driver
#define BATTERY_PIN 32       // 100k / 33k divider from battery +
#define BIN_FULL_PIN 33      // IR proximity sensor inside the dust bin, LOW = full
#define START_PIN 0          // BOOT button
#define NANO_RX_PIN 16       // from Nano TX (through 1k / 2k divider)
#define NANO_TX_PIN 17       // to Nano RX
// MPU-6050 on I2C: SDA 21, SCL 22

// ======================= Robot constants =======================
#define DEG2RAD DEG_TO_RAD
const float WHEEL_DIAM_CM = 6.0f;
const int TICKS_PER_REV = 160;
const float CM_PER_TICK = PI * WHEEL_DIAM_CM / TICKS_PER_REV;
const float HALF_TRACK_CM = 9.0f;            // centre to wheel, sideways
const float HALF_BASE_CM = 8.0f;             // centre to wheel, front-back
const float MAX_WHEEL_CMS = 30.0f;
const float CLEAN_SPEED_CMS = 15.0f;
const float MANUAL_SPEED_CMS = 15.0f;
const float TURN_DPS = 45.0f;
const float ARRIVE_CM = 4.0f;
const float STOP_DIST_CM = 15.0f;
const uint32_t AVOID_MS = 800;
const float BATTERY_LOW_V = 6.8f, BATTERY_OK_V = 7.2f;   // 2S Li-ion
const float BATTERY_DIVIDER = (100.0f + 33.0f) / 33.0f;

// wheel speed PI and heading PID (tune on the real robot)
const float WHEEL_FF = 6.0f, WHEEL_KP = 4.0f, WHEEL_KI = 8.0f;
const float YAW_KP = 2.5f, YAW_KI = 0.3f, YAW_KD = 0.15f;

// ======================= FSM =======================
typedef enum {
  STATE_INIT,           // Power-on self-test
  STATE_SCAN_ROOM,      // Initial 360 degree scan to build room map
  STATE_PLAN_PATH,      // Generate boustrophedon coverage path
  STATE_CLEANING,       // Following path, brushes+vacuum active
  STATE_OBSTACLE_STOP,  // Hard stop -- obstacle too close
  STATE_AVOID,          // VFH avoidance maneuver in progress
  STATE_REPLAN,         // New obstacle found -- replan path
  STATE_SANITIZE,       // Mist cycle active -- robot stopped
  STATE_RETURN_DOCK,    // Battery low -- returning to charger
  STATE_DOCKED,         // At charging station
  STATE_ERROR           // Fault condition
} RobotState;
const char *STATE_NAME[] = {"INIT", "SCAN_ROOM", "PLAN_PATH", "CLEANING", "OBSTACLE_STOP", "AVOID",
                            "REPLAN", "SANITIZE", "RETURN_DOCK", "DOCKED", "ERROR"};

volatile RobotState robotState = STATE_INIT;
volatile uint32_t stateSince = 0;
RobotState lastState = STATE_ERROR;
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

void setState(RobotState s) {
  portENTER_CRITICAL(&stateMux);
  if (robotState != s) { robotState = s; stateSince = millis(); }
  portEXIT_CRITICAL(&stateMux);
}

volatile bool selfTestPassed = false, scanComplete = false, pathComplete = false;
volatile bool batteryLow = false, binFull = false, obstacleNear = false;
volatile bool manualMode = false, startRequested = false, returning = false, inDetour = false;
volatile float batteryV = 0;

// ======================= Drive command =======================
volatile float cmdVx = 0, cmdVy = 0, cmdOmega = 0;   // cm/s (vy = left), deg/s (CCW)
volatile bool holdHeadingOn = false;
volatile float holdHeadingDeg = 0, travelHeading = 0;

void mecanumDrive(float vx, float vy, float omega) {
  holdHeadingOn = false;
  cmdVx = vx; cmdVy = vy; cmdOmega = omega;
}

void driveHolding(float vx, float vy, float headingDeg) {
  holdHeadingDeg = headingDeg;
  cmdVx = vx; cmdVy = vy; cmdOmega = 0;
  holdHeadingOn = true;
}

// Command table from the proposal (used by manual control and by the Nano's VFH)
void executeNavCommand(char c) {
  switch (c) {
    case '8': mecanumDrive(MANUAL_SPEED_CMS, 0, 0); break;   // forward
    case '0': mecanumDrive(0, 0, 0); break;                  // stop
    case '6': mecanumDrive(0, -MANUAL_SPEED_CMS, 0); break;  // right strafe
    case '4': mecanumDrive(0, MANUAL_SPEED_CMS, 0); break;   // left strafe
    case '9': mecanumDrive(0, 0, -TURN_DPS); break;          // rotate right
    case '7': mecanumDrive(0, 0, TURN_DPS); break;           // rotate left
  }
}

float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// ======================= Encoders =======================
volatile long encTicks[4] = {0, 0, 0, 0};
volatile int8_t wheelDir[4] = {1, 1, 1, 1};   // single-channel encoders: sign comes from the drive direction
void IRAM_ATTR enc0() { encTicks[0] += wheelDir[0]; }
void IRAM_ATTR enc1() { encTicks[1] += wheelDir[1]; }
void IRAM_ATTR enc2() { encTicks[2] += wheelDir[2]; }
void IRAM_ATTR enc3() { encTicks[3] += wheelDir[3]; }

void setMotor(int i, int pwm) {
  pwm = constrain(pwm, -255, 255);
  ledcWrite(MOTOR_IN[i][0], pwm > 0 ? pwm : 0);
  ledcWrite(MOTOR_IN[i][1], pwm < 0 ? -pwm : 0);
}

// ======================= MPU-6050 =======================
const uint8_t MPU_ADDR = 0x68;
bool mpuOk = false;
float gyroBiasZ = 0;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t mpuRawGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  Wire.endTransmission(false);
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2) != 2) return 0;
  return (int16_t)((Wire.read() << 8) | Wire.read());
}

bool mpuInit() {
  Wire.begin(21, 22);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);                     // wake up
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x1B, 0x00);              // gyro +-250 dps (131 LSB per dps)
  mpuWrite(0x1A, 0x03);              // 44 Hz low-pass filter
  delay(100);
  long sum = 0;
  for (int i = 0; i < 200; i++) { sum += mpuRawGyroZ(); delay(3); }   // keep the robot still
  gyroBiasZ = sum / 200.0f;
  return true;
}

float readGyroZ() {                  // deg/s, CCW positive
  if (!mpuOk) return 0;
  return (mpuRawGyroZ() - gyroBiasZ) / 131.0f;
}

// ======================= Pose + sensor fusion =======================
volatile float poseX = 0, poseY = 0;          // cm, start point = (0, 0)
float alpha = 0.98f;
float heading = 0;                            // deg, CCW positive
float encHeading = 0;

// Complementary filter: 98% gyro integration, 2% slow reference.
// (An accelerometer cannot measure yaw on a flat floor, so the wheel-odometry heading is the slow reference.)
void updateHeading(float gyroZ_dps, float ref_heading, float dt) {
  float gyro_angle = heading + gyroZ_dps * dt;
  if (!mpuOk) { heading = ref_heading; return; }
  heading = alpha * gyro_angle + (1.0f - alpha) * ref_heading;
}

// ======================= Motion control task =======================
void Task_MotionControl(void *param) {
  const float dt = 0.05f;
  const float k = HALF_TRACK_CM + HALF_BASE_CM;
  long prevTicks[4] = {0, 0, 0, 0};
  float integ[4] = {0, 0, 0, 0};
  float yawInteg = 0, yawPrevErr = 0;
  TickType_t last = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50));

    // 1. odometry (dead reckoning)
    float d[4];
    for (int i = 0; i < 4; i++) {
      long t = encTicks[i];
      d[i] = (t - prevTicks[i]) * CM_PER_TICK;
      prevTicks[i] = t;
    }
    float dxr = (d[0] + d[1] + d[2] + d[3]) / 4.0f;
    float dyr = (-d[0] + d[1] + d[2] - d[3]) / 4.0f;
    encHeading += ((-d[0] + d[1] - d[2] + d[3]) / (4.0f * k)) * RAD_TO_DEG;
    updateHeading(readGyroZ(), encHeading, dt);
    float h = heading * DEG2RAD;
    poseX += dxr * cos(h) - dyr * sin(h);
    poseY += dxr * sin(h) + dyr * cos(h);

    // 2. heading hold (PID on yaw)
    float omega = cmdOmega;
    if (holdHeadingOn) {
      float e = wrap180(holdHeadingDeg - heading);
      yawInteg = constrain(yawInteg + e * dt, -30, 30);
      omega = YAW_KP * e + YAW_KI * yawInteg + YAW_KD * (e - yawPrevErr) / dt;
      omega = constrain(omega, -60, 60);
      yawPrevErr = e;
    } else {
      yawInteg = 0; yawPrevErr = 0;
    }

    // 3. mecanum inverse kinematics (vx forward, vy left, w CCW)
    float vx = cmdVx, vy = cmdVy, w = omega * DEG2RAD;
    float tgt[4] = {vx - vy - k * w, vx + vy + k * w, vx + vy - k * w, vx - vy + k * w};
    float peak = 0;
    for (int i = 0; i < 4; i++) peak = max(peak, fabsf(tgt[i]));
    if (peak > MAX_WHEEL_CMS) for (int i = 0; i < 4; i++) tgt[i] *= MAX_WHEEL_CMS / peak;

    // 4. per-wheel PI speed control
    for (int i = 0; i < 4; i++) {
      if (fabsf(tgt[i]) < 0.5f) { integ[i] = 0; setMotor(i, 0); continue; }
      wheelDir[i] = tgt[i] > 0 ? 1 : -1;
      float err = tgt[i] - d[i] / dt;
      integ[i] = constrain(integ[i] + err * dt, -50, 50);
      float pwm = tgt[i] * WHEEL_FF + WHEEL_KP * err + WHEEL_KI * integ[i];
      if ((pwm > 0) != (tgt[i] > 0)) pwm = 0;   // never drive against the wanted direction
      setMotor(i, (int)pwm);
    }
  }
}

// ======================= Occupancy grid =======================
// Grid: 100x100 cells, each cell = 5 cm -> 5m x 5m area, robot starts in the middle
#define GRID_SIZE 100
#define CELL_CM 5
uint8_t grid[GRID_SIZE][GRID_SIZE];   // 0=free, 255=obstacle, 128=unknown
SemaphoreHandle_t navMutex;

inline int toCell(float cm) { return (int)floorf(cm / CELL_CM) + GRID_SIZE / 2; }
inline float cellCenterCm(int c) { return (c - GRID_SIZE / 2 + 0.5f) * CELL_CM; }
inline bool inGrid(int x, int y) { return x >= 0 && x < GRID_SIZE && y >= 0 && y < GRID_SIZE; }

// Bresenham ray-cast: cells from (x0,y0) up to (not including) (x1,y1) are free
void bresenhamMarkFree(int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (!(x0 == x1 && y0 == y1)) {
    if (inGrid(x0, y0)) grid[x0][y0] = 0;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

void updateGridFromScan(float scanDist[], float scanAngle[], int numReadings,
                        float robotX, float robotY, float robotHeading) {
  int rx = toCell(robotX), ry = toCell(robotY);
  if (inGrid(rx, ry)) grid[rx][ry] = 0;
  for (int i = 0; i < numReadings; i++) {
    if (scanDist[i] < 5 || scanDist[i] > 400) continue;   // cm, ignore invalid
    // the echo is the nearest thing in the 5 degree bin, so the whole bin is free up to it
    for (float off = -2.5f; off <= 2.5f; off += 0.5f) {
      float a = (robotHeading + scanAngle[i] + off) * DEG2RAD;
      float fd = scanDist[i] - CELL_CM;
      bresenhamMarkFree(rx, ry, toCell(robotX + fd * cos(a)), toCell(robotY + fd * sin(a)));
    }
    float absAngle = robotHeading + scanAngle[i];         // world frame angle
    float wx = robotX + scanDist[i] * cos(absAngle * DEG2RAD);
    float wy = robotY + scanDist[i] * sin(absAngle * DEG2RAD);
    int gx = toCell(wx), gy = toCell(wy);
    if (inGrid(gx, gy)) grid[gx][gy] = 255;               // Mark obstacle
  }
}

const int ROBOT_R_CELLS = 3;   // 15 cm safety radius
bool navigable(int x, int y) {
  if (x < ROBOT_R_CELLS || y < ROBOT_R_CELLS || x >= GRID_SIZE - ROBOT_R_CELLS || y >= GRID_SIZE - ROBOT_R_CELLS) return false;
  if (grid[x][y] != 0) return false;
  for (int dx = -ROBOT_R_CELLS; dx <= ROBOT_R_CELLS; dx++)
    for (int dy = -ROBOT_R_CELLS; dy <= ROBOT_R_CELLS; dy++)
      if (grid[x + dx][y + dy] == 255) return false;
  return true;
}

bool lineClear(int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  bool first = true;
  while (true) {
    if (!first && !navigable(x0, y0)) return false;   // the robot's own cell may be tight
    first = false;
    if (x0 == x1 && y0 == y1) return true;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// ======================= Coverage path (boustrophedon) =======================
#define MAX_WP 600
#define MAX_DETOUR 200
int16_t pathX[MAX_WP], pathY[MAX_WP];
int pathLen = 0;
volatile int wpIdx = 0;
int wpChecked = -1;
int16_t detX[MAX_DETOUR], detY[MAX_DETOUR];
int detLen = 0, detIdx = 0;
int dockX, dockY;
const int SWEEP_CELLS = 4;     // 20 cm strips: brush span + vacuum inlet, with overlap

void addWaypoint(int x, int y) {
  if (pathLen < MAX_WP) { pathX[pathLen] = x; pathY[pathLen] = y; pathLen++; }
}

void generateBoustrophedonPath() {
  pathLen = 0;
  bool right = true;
  for (int row = ROBOT_R_CELLS; row < GRID_SIZE - ROBOT_R_CELLS; row += SWEEP_CELLS) {
    int segS[50], segE[50], n = 0, x = 0;
    while (x < GRID_SIZE && n < 50) {                       // free stretches in this row
      while (x < GRID_SIZE && !navigable(x, row)) x++;
      if (x >= GRID_SIZE) break;
      int s = x;
      while (x < GRID_SIZE && navigable(x, row)) x++;
      if (x - 1 > s) { segS[n] = s; segE[n] = x - 1; n++; }
    }
    if (n == 0) continue;
    if (right) for (int i = 0; i < n; i++) { addWaypoint(segS[i], row); addWaypoint(segE[i], row); }
    else for (int i = n - 1; i >= 0; i--) { addWaypoint(segE[i], row); addWaypoint(segS[i], row); }
    right = !right;
  }
  // blocked cells found later are handled at run time (REPLAN + A* detours)
}

// ======================= A* (4-connected, Manhattan) =======================
// Fills detX/detY with the turning points of the path. Returns the number of points, 0 = no path.
const int HEAP_MAX = 12000;
static uint32_t *heapBuf;
static int heapSize;

void heapPush(uint32_t v) {
  if (heapSize >= HEAP_MAX) return;
  int i = heapSize++;
  heapBuf[i] = v;
  while (i > 0) {
    int p = (i - 1) / 2;
    if (heapBuf[p] <= heapBuf[i]) break;
    uint32_t t = heapBuf[p]; heapBuf[p] = heapBuf[i]; heapBuf[i] = t; i = p;
  }
}

uint32_t heapPop() {
  uint32_t top = heapBuf[0];
  heapBuf[0] = heapBuf[--heapSize];
  int i = 0;
  while (true) {
    int l = 2 * i + 1, r = l + 1, m = i;
    if (l < heapSize && heapBuf[l] < heapBuf[m]) m = l;
    if (r < heapSize && heapBuf[r] < heapBuf[m]) m = r;
    if (m == i) break;
    uint32_t t = heapBuf[m]; heapBuf[m] = heapBuf[i]; heapBuf[i] = t; i = m;
  }
  return top;
}

int aStar(int sx, int sy, int gx, int gy) {
  const int N = GRID_SIZE * GRID_SIZE;
  detLen = 0; detIdx = 0;
  if (!inGrid(sx, sy) || !navigable(gx, gy)) return 0;
  uint16_t *g = (uint16_t *)malloc(N * sizeof(uint16_t));
  int16_t *parent = (int16_t *)malloc(N * sizeof(int16_t));
  uint8_t *closed = (uint8_t *)calloc(N, 1);
  heapBuf = (uint32_t *)malloc(HEAP_MAX * sizeof(uint32_t));
  if (!g || !parent || !closed || !heapBuf) { free(g); free(parent); free(closed); free(heapBuf); return 0; }
  for (int i = 0; i < N; i++) g[i] = 0xFFFF;
  heapSize = 0;
  int start = sx * GRID_SIZE + sy, goal = gx * GRID_SIZE + gy;
  g[start] = 0; parent[start] = -1;
  heapPush(((uint32_t)(abs(sx - gx) + abs(sy - gy)) << 16) | start);
  bool found = false;
  const int8_t NX[4] = {1, -1, 0, 0}, NY[4] = {0, 0, 1, -1};
  while (heapSize > 0) {
    int cur = heapPop() & 0xFFFF;
    if (closed[cur]) continue;
    closed[cur] = 1;
    if (cur == goal) { found = true; break; }
    int cx = cur / GRID_SIZE, cy = cur % GRID_SIZE;
    for (int k = 0; k < 4; k++) {
      int nx = cx + NX[k], ny = cy + NY[k];
      if (!navigable(nx, ny)) continue;
      int n = nx * GRID_SIZE + ny;
      uint16_t ng = g[cur] + 1;
      if (ng < g[n]) {
        g[n] = ng; parent[n] = cur;
        uint32_t f = ng + abs(nx - gx) + abs(ny - gy);
        heapPush((f << 16) | n);
      }
    }
  }
  if (found) {
    // walk back from the goal, then keep only the points where the direction changes
    int len = 0;
    for (int c = goal; c != -1 && len < HEAP_MAX; c = parent[c]) heapBuf[len++] = c;
    int pdx = 0, pdy = 0;
    for (int i = len - 1; i > 0; i--) {
      int ax = heapBuf[i] / GRID_SIZE, ay = heapBuf[i] % GRID_SIZE;
      int bx = heapBuf[i - 1] / GRID_SIZE, by = heapBuf[i - 1] % GRID_SIZE;
      int ddx = bx - ax, ddy = by - ay;
      if (i < len - 1 && (ddx != pdx || ddy != pdy) && detLen < MAX_DETOUR) {
        detX[detLen] = ax; detY[detLen] = ay; detLen++;
      }
      pdx = ddx; pdy = ddy;
    }
    if (detLen < MAX_DETOUR) { detX[detLen] = gx; detY[detLen] = gy; detLen++; }
  }
  free(g); free(parent); free(closed); free(heapBuf);
  return detLen;
}

// ======================= Scanner link (Nano) =======================
#define SCAN_BINS 72
volatile int16_t scanBuf[SCAN_BINS];
float latestScan[SCAN_BINS];
float scanAngle[SCAN_BINS];
volatile uint32_t scanStamp = 0, frontStamp = 0;
volatile int frontDist = 0;
volatile bool scanPending = false;
volatile char navCmd = '0';

void requestScan(char mode) {      // 'S' new place, 'A' same place (averaged)
  scanComplete = false;
  Serial2.write(mode);
  Serial2.write('\n');
}

void handleNanoLine(char *s) {
  switch (s[0]) {
    case 'D': {
      int i, cm;
      if (sscanf(s + 2, "%d,%d", &i, &cm) == 2 && i >= 0 && i < SCAN_BINS) scanBuf[i] = cm;
      break;
    }
    case 'C': navCmd = s[2]; break;
    case 'E':
      for (int i = 0; i < SCAN_BINS; i++) latestScan[i] = scanBuf[i];
      scanStamp = millis();
      scanPending = true;
      break;
    case 'F': frontDist = atoi(s + 2); frontStamp = millis(); break;
  }
}

void Task_Scan(void *param) {      // reads the Nano's lines
  char line[24];
  uint8_t n = 0;
  while (true) {
    while (Serial2.available()) {
      char c = Serial2.read();
      if (c == '\n') { line[n] = 0; handleNanoLine(line); n = 0; }
      else if (c != '\r' && n < sizeof(line) - 1) line[n++] = c;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void Task_MapUpdate(void *param) {
  while (true) {
    if (scanPending) {
      scanPending = false;
      xSemaphoreTake(navMutex, portMAX_DELAY);
      updateGridFromScan(latestScan, scanAngle, SCAN_BINS, poseX, poseY, heading);
      xSemaphoreGive(navMutex);
      scanComplete = true;
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// ======================= Safety =======================
// Always-on emergency stop -- highest-priority task, 50 Hz
void Task_SafetyMonitor(void *param) {
  while (true) {
    RobotState s = robotState;
    bool moving = fabsf(cmdVx) > 0.1f || fabsf(cmdVy) > 0.1f;
    bool watch = moving && (manualMode || s == STATE_CLEANING || s == STATE_RETURN_DOCK);
    if (watch) {
      bool hit = false;
      // front sensor (live) when driving forward
      if (cmdVx > 0.1f && millis() - frontStamp < 300 && frontDist > 0 && frontDist < STOP_DIST_CM) hit = true;
      // recent 360 scan: bins within 30 deg of the travel direction
      if (!hit && millis() - scanStamp < 2000) {
        float dir = atan2f(cmdVy, cmdVx) * RAD_TO_DEG;
        for (int i = 0; i < SCAN_BINS; i++) {
          if (latestScan[i] > 0 && latestScan[i] < STOP_DIST_CM && fabsf(wrap180(scanAngle[i] - dir)) <= 30) { hit = true; break; }
        }
      }
      if (hit) {
        mecanumDrive(0, 0, 0);   // Hard stop
        obstacleNear = true;
        if (!manualMode) setState(STATE_OBSTACLE_STOP);
        vTaskDelay(pdMS_TO_TICKS(200));
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================= Navigation =======================
void Task_Navigate(void *param) {
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(100));
    RobotState s = robotState;
    if (manualMode || (s != STATE_CLEANING && s != STATE_RETURN_DOCK)) continue;

    int tx = 0, ty = 0;
    bool have = false;
    xSemaphoreTake(navMutex, portMAX_DELAY);
    int cx = toCell(poseX), cy = toCell(poseY);
    while (!have) {
      if (detIdx < detLen) { tx = detX[detIdx]; ty = detY[detIdx]; inDetour = true; have = true; break; }
      if (wpIdx >= pathLen) break;
      tx = pathX[wpIdx]; ty = pathY[wpIdx]; inDetour = false;
      if (wpChecked != wpIdx) {           // new waypoint: straight line, or an A* detour
        wpChecked = wpIdx;
        if (!lineClear(cx, cy, tx, ty)) {
          if (aStar(cx, cy, tx, ty) == 0) { wpIdx++; continue; }   // unreachable: skip it
          continue;                                                  // follow the detour first
        }
      }
      have = true;
    }
    pathComplete = !have;
    xSemaphoreGive(navMutex);
    if (!have) { mecanumDrive(0, 0, 0); continue; }

    float ex = cellCenterCm(tx) - poseX, ey = cellCenterCm(ty) - poseY;
    float dist = sqrtf(ex * ex + ey * ey);
    if (dist < ARRIVE_CM) {
      if (inDetour) detIdx++; else wpIdx++;
      continue;
    }
    float speed = constrain(dist * 1.5f, 5.0f, CLEAN_SPEED_CMS);   // slow down near the point
    float vxw = ex / dist * speed, vyw = ey / dist * speed;          // world frame
    float h = heading * DEG2RAD;
    driveHolding(vxw * cos(h) + vyw * sin(h), -vxw * sin(h) + vyw * cos(h), travelHeading);
  }
}

// ======================= Cleaning =======================
// L9110S driver for side brush motors.  Left brush: CW rotation | Right brush: CCW rotation
void setBrushes(bool enable) {
  if (enable) {
    ledcWrite(BRUSH_L_CH, 180);   // ~70% duty -- reduce for less noise
    ledcWrite(BRUSH_R_CH, 180);
  } else {
    ledcWrite(BRUSH_L_CH, 0);
    ledcWrite(BRUSH_R_CH, 0);
  }
}

// MOSFET (IRLZ44N) gate -> blower motor
void setVacuum(uint8_t power_pct) {
  int duty = map(power_pct, 0, 100, 0, 255);
  ledcWrite(VACUUM_CH, duty);
}

void Task_Cleaning(void *param) {
  while (true) {
    bool active = !manualMode && robotState == STATE_CLEANING;
    setBrushes(active);
    setVacuum(active ? (inDetour ? 60 : 100) : 0);   // cleaning: full power | transit: 60% (quieter)
    binFull = digitalRead(BIN_FULL_PIN) == LOW;
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

// Mist system: activate only when robot is stationary in SANITIZE state
void Task_Sanitize(void *param) {
  while (true) {
    if (robotState == STATE_SANITIZE) {
      mecanumDrive(0, 0, 0);                // Stop robot
      setBrushes(false);                    // Stop brushes
      setVacuum(0);                         // Stop vacuum
      digitalWrite(MIST_RELAY_PIN, HIGH);   // Activate mist
      vTaskDelay(pdMS_TO_TICKS(30000));     // 30-second mist cycle
      digitalWrite(MIST_RELAY_PIN, LOW);    // Stop mist
      vTaskDelay(pdMS_TO_TICKS(60000));     // 60 s settle/dry time (wet floor, droplets on sensors)
      if (robotState == STATE_SANITIZE) setState(STATE_RETURN_DOCK);   // area done: go back
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ======================= Power + telemetry =======================
void readBattery() {
  batteryV = analogReadMilliVolts(BATTERY_PIN) / 1000.0f * BATTERY_DIVIDER;
  if (batteryV < BATTERY_LOW_V) batteryLow = true;
  else if (batteryV > BATTERY_OK_V) batteryLow = false;
}

void Task_PowerMonitor(void *param) {
  while (true) { readBattery(); vTaskDelay(pdMS_TO_TICKS(5000)); }
}

void Task_Telemetry(void *param) {
  while (true) {
    Serial.printf("[%s%s] x=%.0f y=%.0f hdg=%.0f bat=%.2fV wp=%d/%d front=%d\n",
                  manualMode ? "MANUAL " : "", STATE_NAME[robotState], poseX, poseY, heading,
                  batteryV, wpIdx, pathLen, frontDist);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// ======================= FSM =======================
int roomScans = 0;
bool scanAsked = false;

void onEnter(RobotState s) {
  switch (s) {
    case STATE_SCAN_ROOM:
      mecanumDrive(0, 0, 0);
      roomScans = 0;
      requestScan('S');
      break;
    case STATE_PLAN_PATH:
      xSemaphoreTake(navMutex, portMAX_DELAY);
      generateBoustrophedonPath();
      wpIdx = 0; wpChecked = -1; detLen = detIdx = 0;
      pathComplete = false; returning = false;
      xSemaphoreGive(navMutex);
      Serial.printf("Coverage path: %d waypoints\n", pathLen);
      break;
    case STATE_OBSTACLE_STOP:
      mecanumDrive(0, 0, 0);
      scanAsked = false;
      navCmd = '0';
      break;
    case STATE_AVOID:
      executeNavCommand(navCmd);
      break;
    case STATE_REPLAN:
      mecanumDrive(0, 0, 0);
      xSemaphoreTake(navMutex, portMAX_DELAY);
      detLen = detIdx = 0; wpChecked = -1;     // Navigate re-checks the line and plans a new A* detour
      xSemaphoreGive(navMutex);
      break;
    case STATE_RETURN_DOCK:
      returning = true;
      xSemaphoreTake(navMutex, portMAX_DELAY);
      pathX[0] = dockX; pathY[0] = dockY; pathLen = 1;
      wpIdx = 0; wpChecked = -1; detLen = detIdx = 0; pathComplete = false;
      xSemaphoreGive(navMutex);
      break;
    case STATE_DOCKED:
    case STATE_ERROR:
      mecanumDrive(0, 0, 0);
      setBrushes(false);
      setVacuum(0);
      digitalWrite(MIST_RELAY_PIN, LOW);
      break;
    default: break;
  }
}

void fsm_update() {
  RobotState s = robotState;
  if (s != lastState) {
    lastState = s;
    Serial.printf("State -> %s\n", STATE_NAME[s]);
    onEnter(s);
  }
  uint32_t t = millis() - stateSince;
  switch (robotState) {
    case STATE_INIT:
      if (!selfTestPassed) setState(STATE_ERROR);
      else if (startRequested) { startRequested = false; setState(STATE_SCAN_ROOM); }
      break;
    case STATE_SCAN_ROOM:
      if (scanComplete) {
        if (++roomScans < 2) requestScan('A');   // second sweep from the same place = cleaner map
        else setState(STATE_PLAN_PATH);
      } else if (t > 30000) setState(STATE_ERROR);   // Nano not answering
      break;
    case STATE_PLAN_PATH:
      setState(pathLen > 0 ? STATE_CLEANING : STATE_ERROR);
      break;
    case STATE_CLEANING:
      if (batteryLow || binFull) setState(STATE_RETURN_DOCK);
      else if (obstacleNear) setState(STATE_OBSTACLE_STOP);
      else if (pathComplete) setState(STATE_SANITIZE);
      break;
    case STATE_OBSTACLE_STOP:
      if (!scanAsked && t > 300) { requestScan('S'); scanAsked = true; }
      else if (scanAsked && scanComplete) setState(STATE_AVOID);
      else if (t > 15000) setState(STATE_ERROR);
      break;
    case STATE_AVOID:
      if (navCmd == '0' || t > AVOID_MS) {
        mecanumDrive(0, 0, 0);
        obstacleNear = false;
        travelHeading = heading;   // keep the new heading after a rotation
        setState(STATE_REPLAN);
      }
      break;
    case STATE_REPLAN:
      setState(returning ? STATE_RETURN_DOCK : STATE_CLEANING);
      break;
    case STATE_RETURN_DOCK:
      if (obstacleNear) setState(STATE_OBSTACLE_STOP);
      else if (pathComplete && t > 500) setState(STATE_DOCKED);
      break;
    case STATE_DOCKED:
      if (startRequested && !batteryLow) { startRequested = false; returning = false; setState(STATE_SCAN_ROOM); }
      break;
    default: break;   // SANITIZE is run by Task_Sanitize, ERROR waits for a reset
  }
}

// ======================= Setup / loop =======================
void setup() {
  Serial.begin(115200);
  Serial2.begin(38400, SERIAL_8N1, NANO_RX_PIN, NANO_TX_PIN);

  for (int i = 0; i < 4; i++) {
    ledcAttach(MOTOR_IN[i][0], 1000, 8);
    ledcAttach(MOTOR_IN[i][1], 1000, 8);
    setMotor(i, 0);
  }
  ledcAttach(BRUSH_L_CH, 1000, 8);
  ledcAttach(BRUSH_R_CH, 1000, 8);
  ledcAttach(VACUUM_CH, 20000, 8);
  setBrushes(false);
  setVacuum(0);
  pinMode(MIST_RELAY_PIN, OUTPUT);
  digitalWrite(MIST_RELAY_PIN, LOW);
  pinMode(BIN_FULL_PIN, INPUT_PULLUP);
  pinMode(START_PIN, INPUT_PULLUP);
  analogReadResolution(12);

  void (*isr[4])() = {enc0, enc1, enc2, enc3};
  for (int i = 0; i < 4; i++) {
    pinMode(ENC_PIN[i], INPUT);
    attachInterrupt(digitalPinToInterrupt(ENC_PIN[i]), isr[i], RISING);
  }

  // self-test
  mpuOk = mpuInit();
  readBattery();
  Serial.printf("MPU-6050: %s, battery %.2f V\n", mpuOk ? "OK" : "not found (odometry heading only)", batteryV);
  selfTestPassed = batteryV > BATTERY_LOW_V;

  memset(grid, 128, sizeof(grid));
  for (int i = 0; i < SCAN_BINS; i++) { scanAngle[i] = i * 5.0f; latestScan[i] = 0; }
  dockX = toCell(0); dockY = toCell(0);
  navMutex = xSemaphoreCreateMutex();

  //                       function            name         stack  param prio  handle core
  xTaskCreatePinnedToCore(Task_SafetyMonitor, "safety",    4096, NULL, 10, NULL, 1);
  xTaskCreatePinnedToCore(Task_MotionControl, "motion",    4096, NULL, 8,  NULL, 1);
  xTaskCreatePinnedToCore(Task_Navigate,      "navigate",  6144, NULL, 6,  NULL, 1);
  xTaskCreatePinnedToCore(Task_Scan,          "scan",      4096, NULL, 6,  NULL, 0);
  xTaskCreatePinnedToCore(Task_MapUpdate,     "map",       4096, NULL, 4,  NULL, 0);
  xTaskCreatePinnedToCore(Task_Cleaning,      "cleaning",  2048, NULL, 3,  NULL, 0);
  xTaskCreatePinnedToCore(Task_Sanitize,      "sanitize",  2048, NULL, 2,  NULL, 0);
  xTaskCreatePinnedToCore(Task_PowerMonitor,  "power",     2048, NULL, 2,  NULL, 0);
  xTaskCreatePinnedToCore(Task_Telemetry,     "telemetry", 4096, NULL, 1,  NULL, 0);

  Serial.println("Ready. Press BOOT or send 'a' to start, 8/0/6/4/9/7 for manual drive.");
}

void loop() {
  if (digitalRead(START_PIN) == LOW) { manualMode = false; startRequested = true; }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') { manualMode = false; startRequested = true; }
    else if (strchr("806497", c)) {
      if (!manualMode) { manualMode = true; setState(STATE_DOCKED); }
      executeNavCommand(c);
    }
  }
  if (!manualMode) fsm_update();
  vTaskDelay(pdMS_TO_TICKS(50));
}
