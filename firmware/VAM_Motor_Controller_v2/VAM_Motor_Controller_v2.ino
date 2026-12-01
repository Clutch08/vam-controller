/*
 * VAM Motor Controller v2: ESP32 firmware (Zhang Lab VAM printer)
 * --------------------------------------------------------------
 * Hardware: ESP32-WROOM-32UE dev board on the "PhoneVAM PCB",
 *           BigTreeTech TMC2209 V1.3 (STEP/DIR only), NEMA 17 rotating the vial.
 *
 * v2 keeps the v1 Bluetooth interface EXACTLY as it was, so the old web page
 * (vamprinting.shrikezhang.com, Web Bluetooth, device "phoneVam") still works.
 * It ADDS a USB-serial text protocol for the new vam-controller page (Web Serial):
 * the page can start/stop rotation and receives the step count ~100x per second,
 * so it can show the frame for the *actual* vial angle (closed loop) instead of
 * running frames on a timer.
 *
 * ---- USB serial protocol (115200 baud, one command per line, '\n') ----------
 *   INFO                 -> INFO fw=VAMCTL-2.1 deg_per_step=0.225000 steps_per_rev=1600.0 ...
 *   RUN <deg_per_s>      continuous rotation (negative = reverse)      -> OK RUN ...
 *   MOVE <deg> <deg_per_s>  rotate a fixed angle, then DONE <pos>      -> OK MOVE ...
 *   STOP                 stop now                                       -> OK STOP <pos>
 *   ZERO                 set step counter to 0                          -> OK ZERO
 *   POS                  -> P <pos_steps> <esp_time_us>
 *   STREAM <hz>          send "P <pos> <t_us>" lines at <hz> (0 = off, max 500)
 *   PING                 keep-alive                                     -> PONG
 *   SET DEG_PER_STEP <x> store vial degrees per microstep (saved in flash)
 *   WATCHDOG <s>         stop a serial RUN if no line arrives for <s> s (0 = off; default 3)
 *   Replies to bad input: ERR <reason>. Lines starting with '#' are log text.
 *
 * Position = signed microstep count since boot / ZERO; angle = pos * deg_per_step.
 *
 * Board: "ESP32 Dev Module" (Espressif ESP32 Arduino core 2.0.x or 3.x).
 * No external libraries.
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include "esp_timer.h"

#define FW_VERSION "VAMCTL-2.1"

// ======================= PIN CONFIGURATION (same as v1) ======================
const int STEP_PIN = 14;   // TMC2209 STEP
const int DIR_PIN  = 27;   // TMC2209 DIR
const int EN_PIN   = -1;   // TMC2209 EN (active LOW). -1 = tied to GND on the PCB

// ======================= MOTION CALIBRATION ==================================
// Degrees of VIAL rotation per motor microstep.
// MEASURED 2026-11-30 on the rebuilt PhoneVAM PCB: MOVE 360 gave two full turns,
// so the TMC2209 runs 1/8 microstepping (MS1/MS2 low): 1.8 / 8 = 0.225 deg/step,
// 1600 steps per vial revolution (gears are 1:1).
// A value stored with  SET DEG_PER_STEP <x>  overrides this default.
const float DEFAULT_DEG_PER_STEP = 0.225f;
// The old web page (Web Bluetooth) computes its step delay assuming 0.1125 deg/step.
const float OLD_PAGE_DEG_PER_STEP = 0.1125f;
float degPerStep = DEFAULT_DEG_PER_STEP;

const bool     INVERT_DIR           = false;  // flip if the vial turns the wrong way
const uint32_t STEP_PULSE_US        = 3;      // STEP high time
const double   MIN_STEP_INTERVAL_US = 150.0;  // speed safety floor (~750 deg/s at 0.1125)
const bool     HOLD_AFTER_MOVE      = true;   // keep the driver energized after a move

// ======================= BLE IDENTIFIERS (unchanged) =========================
#define DEVICE_NAME      "phoneVam"
#define SERVICE_UUID     "1e8d1feb-8ee1-49c7-88f2-d2e8d5fc210d"
#define WRITE_CHAR_UUID  "383beeb8-0543-4f0d-b71c-3de982151224"
#define NOTIFY_CHAR_UUID "5e4e1b96-5291-419a-af1b-d8034e2e1492"

// ======================= STATE ===============================================
BLECharacteristic* notifyChar = nullptr;
bool deviceConnected = false;
Preferences prefs;

portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool haveNewCommand = false;
float stagedCmd[6];

enum Source { SRC_NONE, SRC_BLE, SRC_SERIAL };

// Motion state (touched only from loop()).
bool     running      = false;
bool     continuous   = false;
Source   moveSource   = SRC_NONE;
int      dirSign      = 1;
int32_t  stepsLeft    = 0;
double   intervalUs   = 1000.0;
int64_t  t0Us         = 0;      // time base of the current move
int64_t  kSteps       = 0;      // steps issued since t0
int32_t  position     = 0;      // signed microstep count
uint32_t slips        = 0;      // times the loop fell >5 steps behind and re-anchored

bool     pausing      = false;
int64_t  pauseUntilUs = 0;
float    pendingPauseSec = 0.0f;

// Serial
String   lineBuf;
uint32_t streamHz      = 0;
int64_t  lastStreamUs  = 0;
int64_t  lastSerialRxUs = 0;
float    watchdogSec   = 3.0f;

// ======================= HELPERS =============================================
static inline int64_t nowUs() { return esp_timer_get_time(); }

void enableDriver(bool on) {
  if (EN_PIN >= 0) digitalWrite(EN_PIN, on ? LOW : HIGH);
}

void sendDoneNotification() {
  if (deviceConnected && notifyChar != nullptr) {
    uint8_t value = 1;
    notifyChar->setValue(&value, 1);
    notifyChar->notify();
  }
}

void printPos() {
  Serial.printf("P %ld %lld\n", (long)position, (long long)nowUs());
}

void stopMotor(const char* why) {
  bool was = running || pausing;
  running = false;
  continuous = false;
  stepsLeft = 0;
  pausing = false;
  digitalWrite(STEP_PIN, LOW);
  if (was) Serial.printf("# stop (%s)\n", why);
  printPos();
}

void finishMotion() {
  if (!HOLD_AFTER_MOVE) enableDriver(false);
  sendDoneNotification();
  Serial.printf("DONE %ld\n", (long)position);
  moveSource = SRC_NONE;
}

// Start a move. deg: signed angle (ignored except for sign when cont = true).
// interval: microseconds per microstep.
bool startMotion(double deg, double interval, bool cont, Source src) {
  if (!(interval > 0.0)) return false;
  if (interval < MIN_STEP_INTERVAL_US) interval = MIN_STEP_INTERVAL_US;
  int32_t steps = 0;
  if (!cont) {
    steps = (int32_t) llround(fabs(deg) / degPerStep);
    if (steps <= 0) return false;
  }
  dirSign = (deg >= 0.0) ? 1 : -1;
  bool forward = (dirSign > 0);
  if (INVERT_DIR) forward = !forward;
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  enableDriver(true);
  delayMicroseconds(5);                       // DIR setup time before the first STEP

  intervalUs = interval;
  stepsLeft  = steps;
  continuous = cont;
  moveSource = src;
  pausing    = false;
  t0Us       = nowUs();
  kSteps     = 0;
  running    = true;
  return true;
}

// Non-blocking stepping. Step k is due at t0 + k*interval, so timing errors do
// not accumulate (v1 re-anchored on every step, which made long runs slow down).
void runMotion() {
  if (!running) {
    if (pausing && nowUs() >= pauseUntilUs) {
      pausing = false;
      finishMotion();
    }
    return;
  }
  int64_t now = nowUs();
  int64_t due = t0Us + (int64_t) llround((double)(kSteps + 1) * intervalUs);
  if (now < due) return;

  if (now - due > (int64_t)(5.0 * intervalUs)) {   // loop was blocked: don't burst-catch-up
    t0Us = now - (int64_t) llround((double)(kSteps + 1) * intervalUs);
    slips++;
  }

  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  kSteps++;
  position += dirSign;

  if (!continuous && --stepsLeft <= 0) {
    running = false;
    printPos();
    if (moveSource == SRC_BLE && pendingPauseSec > 0.0f) {
      pausing = true;
      pauseUntilUs = nowUs() + (int64_t)(pendingPauseSec * 1e6f);
    } else {
      finishMotion();
    }
  }
}

// ======================= BLE COMMANDS (v1 semantics) =========================
void handleBleCommand(const float c[6]) {
  bool allZero = true;
  for (int i = 0; i < 6; i++) if (c[i] != 0.0f) { allZero = false; break; }
  if (allZero) { stopMotor("ble stop"); moveSource = SRC_NONE; return; }

  float totalRotation = c[0];
  float stepDelayMs   = c[1];
  pendingPauseSec     = c[2];
  // c[3..5]: second axis, not present on this printer.
  // The old page's delay is per 0.1125-deg step; rescale so the vial turns at the
  // angular speed the old page intends, whatever the real deg/step is.
  double interval = (double)stepDelayMs * 1000.0 * (degPerStep / OLD_PAGE_DEG_PER_STEP);
  if (startMotion(totalRotation, interval, false, SRC_BLE)) {
    Serial.printf("# ble rotate %.2f deg, %.1f us/step\n", totalRotation, intervalUs);
  } else {
    stopMotor("ble zero move");
  }
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    deviceConnected = true;
    Serial.println("# ble client connected");
  }
  void onDisconnect(BLEServer* server) override {
    deviceConnected = false;
    Serial.println("# ble client disconnected, re-advertising");
    // Like v1: losing the BLE client stops a BLE-started move (not a serial one).
    portENTER_CRITICAL(&cmdMux);
    for (int i = 0; i < 6; i++) stagedCmd[i] = 0.0f;
    haveNewCommand = true;      // processed in loop() as "BLE stop" if a BLE move is active
    portEXIT_CRITICAL(&cmdMux);
    BLEDevice::startAdvertising();
  }
};

class WriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    uint8_t* data = characteristic->getData();
    size_t   len  = characteristic->getLength();
    if (len >= sizeof(float) * 6 && data != nullptr) {
      portENTER_CRITICAL(&cmdMux);
      memcpy((void*)stagedCmd, data, sizeof(float) * 6);
      haveNewCommand = true;
      portEXIT_CRITICAL(&cmdMux);
    }
  }
};

// ======================= SERIAL COMMANDS =====================================
void printInfo() {
  Serial.printf("INFO fw=%s deg_per_step=%.6f steps_per_rev=%.1f dir_inv=%d step_pin=%d dir_pin=%d "
                "running=%d pos=%ld slips=%lu watchdog_s=%.1f ble_connected=%d\n",
                FW_VERSION, degPerStep, 360.0 / degPerStep, INVERT_DIR ? 1 : 0, STEP_PIN, DIR_PIN,
                running ? 1 : 0, (long)position, (unsigned long)slips, watchdogSec, deviceConnected ? 1 : 0);
}

double degpsToInterval(double degps) { return (double)degPerStep / fabs(degps) * 1e6; }

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  String u = s; u.toUpperCase();
  int sp = u.indexOf(' ');
  String cmd  = sp < 0 ? u : u.substring(0, sp);
  String args = sp < 0 ? "" : s.substring(sp + 1);
  args.trim();

  if (cmd == "INFO" || cmd == "HELLO" || cmd == "?") { printInfo(); }
  else if (cmd == "PING") { Serial.println("PONG"); }
  else if (cmd == "POS") { printPos(); }
  else if (cmd == "STOP") { stopMotor("serial stop"); moveSource = SRC_NONE; Serial.printf("OK STOP %ld\n", (long)position); }
  else if (cmd == "ZERO") {
    if (running) { Serial.println("ERR stop first"); return; }
    position = 0; Serial.println("OK ZERO");
  }
  else if (cmd == "RUN") {
    double v = args.toDouble();
    if (v == 0.0) { Serial.println("ERR RUN needs a non-zero speed in deg/s"); return; }
    startMotion(v, degpsToInterval(v), true, SRC_SERIAL);
    Serial.printf("OK RUN %.4f deg/s interval_us=%.3f\n", v, intervalUs);
  }
  else if (cmd == "MOVE") {
    int sp2 = args.indexOf(' ');
    if (sp2 < 0) { Serial.println("ERR MOVE <deg> <deg_per_s>"); return; }
    double deg = args.substring(0, sp2).toDouble();
    double v   = args.substring(sp2 + 1).toDouble();
    if (v == 0.0 || deg == 0.0) { Serial.println("ERR MOVE needs non-zero angle and speed"); return; }
    pendingPauseSec = 0.0f;
    if (!startMotion(deg, degpsToInterval(v), false, SRC_SERIAL)) { Serial.println("ERR angle smaller than one step"); return; }
    Serial.printf("OK MOVE %.4f deg %.4f deg/s steps=%ld\n", deg, fabs(v), (long)stepsLeft);
  }
  else if (cmd == "STREAM") {
    long hz = args.toInt();
    if (hz < 0) hz = 0;
    if (hz > 500) hz = 500;
    streamHz = (uint32_t)hz;
    Serial.printf("OK STREAM %lu\n", (unsigned long)streamHz);
  }
  else if (cmd == "WATCHDOG") {
    float w = args.toFloat();
    if (w < 0) w = 0;
    watchdogSec = w;
    Serial.printf("OK WATCHDOG %.1f\n", watchdogSec);
  }
  else if (cmd == "SET") {
    String a = args; a.toUpperCase();
    if (a.startsWith("DEG_PER_STEP ")) {
      float x = args.substring(13).toFloat();
      if (!(x > 0.0005f && x < 10.0f)) { Serial.println("ERR deg_per_step out of range"); return; }
      if (running) { Serial.println("ERR stop first"); return; }
      degPerStep = x;
      prefs.putFloat("dps", degPerStep);
      Serial.printf("OK DEG_PER_STEP %.6f (saved)\n", degPerStep);
    } else {
      Serial.println("ERR SET DEG_PER_STEP <x>");
    }
  }
  else { Serial.printf("ERR unknown command: %s\n", cmd.c_str()); }
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    lastSerialRxUs = nowUs();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length()) { handleLine(lineBuf); lineBuf = ""; }
    } else if (lineBuf.length() < 120) {
      lineBuf += c;
    }
  }
}

// ======================= SETUP / LOOP ========================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n# VAM motor controller " FW_VERSION " starting");

  prefs.begin("vamctl", false);
  degPerStep = prefs.getFloat("dps", DEFAULT_DEG_PER_STEP);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  if (EN_PIN >= 0) { pinMode(EN_PIN, OUTPUT); enableDriver(false); }

  BLEDevice::init(DEVICE_NAME);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  BLEService* service = server->createService(SERVICE_UUID);

  BLECharacteristic* writeChar = service->createCharacteristic(
      WRITE_CHAR_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  writeChar->setCallbacks(new WriteCallbacks());

  // READ is needed: the old page calls readValue() right after startNotifications().
  notifyChar = service->createCharacteristic(
      NOTIFY_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  notifyChar->addDescriptor(new BLE2902());
  notifyChar->setValue("0");
  service->start();

  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("# ble advertising as \"" DEVICE_NAME "\"");
  lastSerialRxUs = nowUs();
  printInfo();
}

void loop() {
  if (haveNewCommand) {
    float local[6];
    portENTER_CRITICAL(&cmdMux);
    memcpy(local, (const void*)stagedCmd, sizeof(local));
    haveNewCommand = false;
    portEXIT_CRITICAL(&cmdMux);
    bool allZero = true;
    for (int i = 0; i < 6; i++) if (local[i] != 0.0f) { allZero = false; break; }
    // A BLE stop (or BLE disconnect) must not cancel a move the serial page started.
    if (!(allZero && moveSource == SRC_SERIAL)) handleBleCommand(local);
  }

  pollSerial();
  runMotion();

  int64_t now = nowUs();
  if (running && continuous && moveSource == SRC_SERIAL && watchdogSec > 0.0f &&
      now - lastSerialRxUs > (int64_t)(watchdogSec * 1e6f)) {
    stopMotor("serial watchdog: no data from the page");
    moveSource = SRC_NONE;
    Serial.println("ERR watchdog stop");
  }

  if (streamHz > 0 && now - lastStreamUs >= (int64_t)(1000000UL / streamHz)) {
    lastStreamUs = now;
    printPos();
  }
}
