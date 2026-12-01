/*
 * VAM Motor Controller — ESP32 firmware
 * -------------------------------------
 * Bridges the VAM web controller (Web Bluetooth) to a TMC2209 stepper driver
 * that rotates the resin vial during tomographic printing.
 *
 * The web UI ("Projecting" tab -> "Pair Device") connects over BLE, then sends a
 * single motion command at the start of each print. This firmware rotates the
 * NEMA 17 by the requested angle at the requested speed using only STEP + DIR.
 *
 * BLE contract (must match the web app — see frontend/services/bleService.ts):
 *   Device name : "phoneVam"
 *   Service     : 1e8d1feb-8ee1-49c7-88f2-d2e8d5fc210d
 *   Write char  : 383beeb8-0543-4f0d-b71c-3de982151224  (app -> ESP32, motion command)
 *   Notify char : 5e4e1b96-5291-419a-af1b-d8034e2e1492  (ESP32 -> app, "done" trigger)
 *
 * Motion command = 6 little-endian float32 (24 bytes):
 *   [0] totalRotation  degrees to rotate
 *   [1] stepDelayMs    milliseconds between steps (sets the speed)
 *   [2] pauseSec       pause to hold after the rotation finishes
 *   [3] verticalSteps  optional 2nd axis  (not wired on this board — ignored)
 *   [4] verticalDelay  optional 2nd axis  (ignored)
 *   [5] verticalDir    optional 2nd axis  (ignored)
 *   All six values 0  =  STOP immediately.
 *
 * Board: "ESP32 Dev Module" (Espressif ESP32 Arduino core 2.0.x).
 * No external libraries needed — uses the core's built-in BLE stack.
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ======================= PIN CONFIGURATION ===============================
// !! Set these to the actual GPIOs your PCB routes to the TMC2209 !!
// Only STEP and DIR are required. EN is optional: if the driver's EN pin is
// tied to GND on the board (always enabled), leave EN_PIN = -1.
const int STEP_PIN = 14;   // TMC2209 STEP
const int DIR_PIN  = 27;   // TMC2209 DIR
const int EN_PIN   = -1;   // TMC2209 EN (active LOW). -1 = tied to GND on the PCB

// ======================= MOTION CALIBRATION ==============================
// Degrees of VIAL rotation per motor microstep:
//     DEG_PER_STEP = (motor_step_angle / microsteps) / gear_ratio
// A 1.8° NEMA 17 at 1/16 microstepping with no gearing = 1.8/16 = 0.1125°.
// This MUST match the value the web app assumes (0.1125) OR the vial will
// under/over-rotate. If your TMC2209 MS1/MS2 select a different microstep
// setting, or your input/output gears add a ratio, update this number.
const float DEG_PER_STEP = 0.1125f;

const bool          INVERT_DIR           = false;  // flip if the vial turns the wrong way
const unsigned int  STEP_PULSE_US        = 3;      // STEP high-time (TMC2209 min is ~0.1us)
const unsigned long MIN_STEP_INTERVAL_US = 150;    // speed safety floor
const bool          HOLD_AFTER_MOVE      = true;   // keep the driver energized after a move

// ======================= BLE IDENTIFIERS =================================
#define DEVICE_NAME      "phoneVam"
#define SERVICE_UUID     "1e8d1feb-8ee1-49c7-88f2-d2e8d5fc210d"
#define WRITE_CHAR_UUID  "383beeb8-0543-4f0d-b71c-3de982151224"
#define NOTIFY_CHAR_UUID "5e4e1b96-5291-419a-af1b-d8034e2e1492"

// ======================= STATE ===========================================
BLECharacteristic* notifyChar = nullptr;
bool deviceConnected = false;

// Command staged by the BLE callback, consumed in loop(). Guarded by a mux so
// the BLE task and the main loop never read/write the buffer at the same time.
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool haveNewCommand = false;
float stagedCmd[6];

// Motion state machine.
bool          motorRunning   = false;
long          stepsRemaining = 0;
unsigned long stepIntervalUs = 1000;
unsigned long lastStepMicros = 0;

// Optional hold/pause after a move completes.
bool          pausing          = false;
unsigned long pauseUntilMicros = 0;
float         pendingPauseSec  = 0.0f;

// ======================= HELPERS =========================================
void enableDriver(bool on) {
  if (EN_PIN >= 0) {
    digitalWrite(EN_PIN, on ? LOW : HIGH);  // EN is active LOW
  }
}

void sendDoneNotification() {
  if (deviceConnected && notifyChar != nullptr) {
    uint8_t value = 1;
    notifyChar->setValue(&value, 1);
    notifyChar->notify();
  }
}

void stopMotor() {
  motorRunning   = false;
  stepsRemaining = 0;
  pausing        = false;
  digitalWrite(STEP_PIN, LOW);
  Serial.println("[motor] STOP");
}

void finishMotion() {
  if (!HOLD_AFTER_MOVE) enableDriver(false);
  sendDoneNotification();
  Serial.println("[motor] move complete");
}

// Translate a parsed command into motion state.
void handleCommand(const float c[6]) {
  bool allZero = true;
  for (int i = 0; i < 6; i++) {
    if (c[i] != 0.0f) { allZero = false; break; }
  }
  if (allZero) { stopMotor(); return; }

  float totalRotation = c[0];
  float stepDelayMs    = c[1];
  pendingPauseSec      = c[2];
  // c[3..5] = optional vertical axis, not wired on this board.

  long steps = lround(fabs(totalRotation) / DEG_PER_STEP);
  if (steps <= 0) { stopMotor(); return; }

  bool forward = (totalRotation >= 0.0f);
  if (INVERT_DIR) forward = !forward;
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);

  unsigned long interval = (unsigned long)(stepDelayMs * 1000.0f);
  if (interval < MIN_STEP_INTERVAL_US) interval = MIN_STEP_INTERVAL_US;

  stepIntervalUs = interval;
  stepsRemaining = steps;
  enableDriver(true);
  lastStepMicros = micros();
  motorRunning   = true;

  Serial.printf("[motor] rotate %.2f deg -> %ld steps, %lu us/step, dir %s\n",
                totalRotation, steps, stepIntervalUs, forward ? "FWD" : "REV");
}

// Non-blocking stepping so BLE stays responsive (a STOP can interrupt mid-move).
void runMotion() {
  if (!motorRunning) {
    if (pausing && (long)(micros() - pauseUntilMicros) >= 0) {
      pausing = false;
      finishMotion();
    }
    return;
  }

  unsigned long now = micros();
  if (now - lastStepMicros >= stepIntervalUs) {
    lastStepMicros = now;

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_PULSE_US);
    digitalWrite(STEP_PIN, LOW);

    if (--stepsRemaining <= 0) {
      motorRunning = false;
      if (pendingPauseSec > 0.0f) {
        pausing = true;
        pauseUntilMicros = micros() + (unsigned long)(pendingPauseSec * 1000000.0f);
      } else {
        finishMotion();
      }
    }
  }
}

// ======================= BLE CALLBACKS ===================================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    deviceConnected = true;
    Serial.println("[ble] client connected");
  }
  void onDisconnect(BLEServer* server) override {
    deviceConnected = false;
    Serial.println("[ble] client disconnected — re-advertising");
    stopMotor();
    BLEDevice::startAdvertising();  // allow the app to reconnect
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
    } else {
      Serial.printf("[ble] ignored write of %u bytes (need 24)\n", (unsigned)len);
    }
  }
};

// ======================= SETUP / LOOP ====================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n[VAM] Motor controller starting...");

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  if (EN_PIN >= 0) {
    pinMode(EN_PIN, OUTPUT);
    enableDriver(false);  // start disabled; energize on first move
  }

  BLEDevice::init(DEVICE_NAME);

  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService* service = server->createService(SERVICE_UUID);

  // App -> ESP32 (motion commands)
  BLECharacteristic* writeChar = service->createCharacteristic(
      WRITE_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  writeChar->setCallbacks(new WriteCallbacks());

  // ESP32 -> App (move-complete trigger; used by the UI's "hops" mode)
  // NOTE: the web app calls characteristic.readValue() right after
  // startNotifications() during pairing (see bluetooth.click handler in the
  // deployed page's JS). That requires PROPERTY_READ in addition to
  // PROPERTY_NOTIFY, otherwise the pairing promise chain throws, the web's
  // .catch() resets bluetoothDevice = false, and the UI keeps asking to pair
  // even though the ESP32 already shows "client connected" on serial.
  notifyChar = service->createCharacteristic(
      NOTIFY_CHAR_UUID,
      BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  notifyChar->addDescriptor(new BLE2902());
  notifyChar->setValue("0");  // initial value so the first readValue() has something to return

  service->start();

  // Advertise the name so the web app's name filter ("phoneVam") finds us.
  // The 128-bit service UUID is left out of the advertisement to keep it within
  // the 31-byte limit; the app lists it under optionalServices and discovers it
  // after connecting.
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("[ble] advertising as \"" DEVICE_NAME "\" — ready to pair");
}

void loop() {
  if (haveNewCommand) {
    float local[6];
    portENTER_CRITICAL(&cmdMux);
    memcpy(local, (const void*)stagedCmd, sizeof(local));
    haveNewCommand = false;
    portEXIT_CRITICAL(&cmdMux);
    handleCommand(local);
  }

  runMotion();
}
