#include <SoftwareSerial.h>

// ===================== RECEIVER (Arduino Uno) =====================
// DX-LR22: pin 7 = Arduino RX (module TXD, direct)
//          pin 8 = Arduino TX (module RXD, through the 1k + 2k divider)
SoftwareSerial loraSerial(7, 8);  // RX, TX

// --- Stepper (TB6600) ---
const int stepPin = 2;   // PUL-
const int dirPin  = 4;   // DIR-
const int enaPin  = A2;  // ENA-

// --- Actuator 1 (BTS7960) ---
const int a1RPWM = 3;
const int a1LPWM = 5;

// --- Actuator 2 (BTS7960) ---
const int a2RPWM = 6;
const int a2LPWM = 9;

// ---------------- Tunables ----------------
const bool STEER_RIGHT_IS_HIGH = true;    // flip if left/right are swapped
const int  STEP_DELAY_SLOW_US  = 1500;    // level 1
const int  STEP_DELAY_FAST_US  = 300;     // level 7
const int  ACT_MIN_PWM         = 80;      // level 1
const int  ACT_MAX_PWM         = 255;     // level 7
const int  FULL_SPEED          = 255;

// Speed of each pedal as a percentage of the speed the transmitter asks for.
// Actuator 1 = fuel, actuator 2 = brake. Applies to the live commands from the controller only
// (the Back sequence, undo and protection still run at full speed).
const int  FUEL_SPEED_PERCENT  = 50;
const int  BRAKE_SPEED_PERCENT = 100;

const unsigned long CONFIRM_WINDOW_MS    = 1000;  // Back/Start: 2 valid packets inside this
const unsigned long LINK_FAILSAFE_MS     = 1500;  // no valid packet -> stop steering + actuators
const unsigned long CONNECTION_TIMEOUT_MS = 5000; // no valid packet -> protection (once)
const unsigned long STATS_EVERY_MS       = 5000;

const bool DEBUG_PACKETS = true;  // prints a line when the command changes (only while idle)

// ---------------- Sequence / undo / protection ----------------
const unsigned long PHASE0_MS = 27000;
const int UNDO_SPEED = FULL_SPEED;   // going back (undo / protection) runs at full speed
// Undo / protection retract BOTH actuators all the way back to the start of the stroke (home end).
const unsigned long HOME_RETRACT_MS = PHASE0_MS;  // time for a full retract when the position is not known
const unsigned long HOME_MARGIN_MS  = 1000;       // extra time pushing into the end stop to be sure
const unsigned long PROTECTION_EXTRA_MS = 3000;

// ---------------- State ----------------
bool everConnected = false;
bool timeoutFired = false;
bool failsafeDone = false;
unsigned long lastPacketMs = 0;

// Packet decoder
uint8_t pktBuf[3];
uint8_t pktIdx = 0;
unsigned long statBytes = 0, statOk = 0, statBadChk = 0, statBadOrder = 0;
unsigned long lastStats = 0;

// Back / Start confirmation (2 valid packets)
uint8_t backCount = 0, startCount = 0;
unsigned long backFirstAt = 0, startFirstAt = 0;
bool backFired = false, startFired = false;

// Steering command (set by packets, executed in loop)
int  steerCmdDir = 0;        // 1 = right, 0 = left (only meaningful when level > 0)
int  steerCmdLevel = 0;      // 0 = stop
int  prevSteerDir = -1;      // direction seen in the previous valid packet (-1 = none/stopped)
unsigned long lastStepUs = 0;

// Actuators + recording
long a1Position = 0, a2Position = 0;
int a1CurDir = 0, a1CurSpeed = 0;
int a2CurDir = 0, a2CurSpeed = 0;
unsigned long a1SegStart = 0, a2SegStart = 0;
bool recordingActive = false;
bool homeKnown = false;              // true once the sequence has retracted both actuators fully
long a1HomePos = 0, a2HomePos = 0;   // recorded position at that fully-retracted point

bool sequenceActive = false;
int sequencePhase = 0;
unsigned long sequencePhaseStart = 0;

bool undoActive = false;
bool undoFromProtection = false;
int a1UndoDir = 0, a2UndoDir = 0;
unsigned long a1UndoDuration = 0, a2UndoDuration = 0;
unsigned long a1UndoStart = 0, a2UndoStart = 0;
bool a1UndoDone = true, a2UndoDone = true;

bool protectionExtraActive = false;
unsigned long protectionExtraStart = 0;

// For DEBUG_PACKETS
uint16_t lastDebugKey = 0xFFFF;

// ====================================================================
void setup() {
  Serial.begin(115200);
  loraSerial.begin(9600);

  pinMode(a1RPWM, OUTPUT); pinMode(a1LPWM, OUTPUT);
  pinMode(a2RPWM, OUTPUT); pinMode(a2LPWM, OUTPUT);
  analogWrite(a1RPWM, 0); analogWrite(a1LPWM, 0);
  analogWrite(a2RPWM, 0); analogWrite(a2LPWM, 0);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(enaPin, OUTPUT);
  digitalWrite(stepPin, LOW);
  digitalWrite(enaPin, HIGH);  // same as the tested sketch

  lastStats = millis();
  Serial.println(F("Receiver ready (3-byte packets). Serial monitor: 115200 baud."));
}

void loop() {
  while (loraSerial.available() > 0) {
    feedByte((uint8_t)loraSerial.read());
  }

  runSteering();
  checkFailsafe();
  checkConnectionTimeout();
  updateSequence();
  updateUndo();
  updateProtectionExtra();
  printLinkStats();
}

bool isBusy() {
  return sequenceActive || undoActive || protectionExtraActive;
}

// ====================================================================
// Packet decoding
// b0: 00 D LLL B S      b1: 01 D LLL c c      b2: 10 D LLL c c
uint8_t check4(uint8_t b0, uint8_t b1, uint8_t b2) {
  uint8_t x = b0 ^ (b1 & 0xFC) ^ (b2 & 0xFC);
  return ((x ^ (x >> 4)) ^ 0x0A) & 0x0F;
}

void feedByte(uint8_t c) {
  statBytes++;
  uint8_t tag = c >> 6;

  if (tag == 0) {                          // start of a packet (also resyncs)
    pktBuf[0] = c;
    pktIdx = 1;
    return;
  }
  if (pktIdx > 0 && tag == pktIdx) {       // expected next byte
    pktBuf[pktIdx++] = c;
  } else {                                 // out of order / stray byte
    pktIdx = 0;
    statBadOrder++;
    return;
  }

  if (pktIdx == 3) {
    pktIdx = 0;
    uint8_t chk = ((pktBuf[1] & 3) << 2) | (pktBuf[2] & 3);
    if (chk != check4(pktBuf[0], pktBuf[1], pktBuf[2])) {
      statBadChk++;
      return;
    }
    statOk++;
    handlePacket(pktBuf[0], pktBuf[1], pktBuf[2]);
  }
}

// Returns true once when the press has been seen in 2 valid packets.
bool confirmPress(bool pressed, uint8_t &count, unsigned long &firstAt, bool &fired) {
  unsigned long now = millis();
  if (!pressed) {
    count = 0;
    fired = false;
    return false;
  }
  if (count == 0 || now - firstAt > CONFIRM_WINDOW_MS) {
    count = 1;
    firstAt = now;
  } else if (count < 255) {
    count++;
  }
  if (count >= 2 && !fired) {
    fired = true;
    return true;
  }
  return false;
}

void handlePacket(uint8_t b0, uint8_t b1, uint8_t b2) {
  int stDir    = (b0 >> 5) & 1;
  int stLevel  = (b0 >> 2) & 7;
  bool back    = (b0 >> 1) & 1;
  bool start   = b0 & 1;
  int a1Dir    = (b1 >> 5) & 1;
  int a1Level  = (b1 >> 2) & 7;
  int a2Dir    = (b2 >> 5) & 1;
  int a2Level  = (b2 >> 2) & 7;

  lastPacketMs = millis();
  everConnected = true;
  timeoutFired = false;
  failsafeDone = false;

  // Buttons first (need 2 valid packets)
  if (confirmPress(start, startCount, startFirstAt, startFired)) triggerProtection();
  if (confirmPress(back, backCount, backFirstAt, backFired)) handleButton6Press();

  if (isBusy()) {
    steerCmdLevel = 0;
    prevSteerDir = -1;
    return;
  }

  // ---- Actuators ----
  int n1Dir = a1Level > 0 ? (a1Dir ? 1 : -1) : 0;
  int n1Spd = a1Level > 0 ? scaledPwm(a1Level, FUEL_SPEED_PERCENT) : 0;
  if (n1Dir != a1CurDir || n1Spd != a1CurSpeed) {
    setActuatorState(a1CurDir, a1CurSpeed, a1SegStart, a1Position, n1Dir, n1Spd, a1RPWM, a1LPWM);
  }
  int n2Dir = a2Level > 0 ? (a2Dir ? 1 : -1) : 0;
  int n2Spd = a2Level > 0 ? scaledPwm(a2Level, BRAKE_SPEED_PERCENT) : 0;
  if (n2Dir != a2CurDir || n2Spd != a2CurSpeed) {
    setActuatorState(a2CurDir, a2CurSpeed, a2SegStart, a2Position, n2Dir, n2Spd, a2RPWM, a2LPWM);
  }

  // ---- Steering ----
  // Level 0 = stop. Direction 0 with level > 0 = LEFT (this is NOT "stop").
  // Starting (or changing direction) needs the same direction in two valid
  // packets in a row, so one stray/noise packet can't move the motor.
  if (stLevel == 0) {
    steerCmdLevel = 0;
    prevSteerDir = -1;
  } else {
    if (prevSteerDir == stDir) {
      steerCmdDir = stDir;
      steerCmdLevel = stLevel;
    } else {
      steerCmdLevel = 0;  // first sighting of this direction: wait for confirmation
    }
    prevSteerDir = stDir;
  }

  if (DEBUG_PACKETS && steerCmdLevel == 0) {
    uint16_t key = (uint16_t)b0 | ((uint16_t)b1 << 8) ^ ((uint16_t)b2 << 4);
    if (key != lastDebugKey) {
      lastDebugKey = key;
      Serial.print(F("PKT st="));
      Serial.print(stLevel == 0 ? '0' : (stDir ? 'R' : 'L'));
      Serial.print(stLevel);
      Serial.print(F(" a1="));
      Serial.print(a1Level == 0 ? ' ' : (a1Dir ? '+' : '-'));
      Serial.print(a1Level);
      Serial.print(F(" a2="));
      Serial.print(a2Level == 0 ? ' ' : (a2Dir ? '+' : '-'));
      Serial.print(a2Level);
      Serial.print(F(" back="));
      Serial.print(back);
      Serial.print(F(" start="));
      Serial.println(start);
    }
  }
}

int levelToPwm(int level) {
  level = constrain(level, 1, 7);
  return map(level, 1, 7, ACT_MIN_PWM, ACT_MAX_PWM);
}

// PWM for a speed level, scaled by a percentage (50 = half speed). Never goes above 255.
int scaledPwm(int level, int percent) {
  return constrain((long)levelToPwm(level) * percent / 100, 0, 255);
}

int stepDelayForLevel(int level) {
  level = constrain(level, 1, 7);
  return map(level, 1, 7, STEP_DELAY_SLOW_US, STEP_DELAY_FAST_US);
}

// ====================================================================
// Steering: non-blocking, runs every loop pass while a level is commanded
void runSteering() {
  if (steerCmdLevel == 0 || isBusy()) return;

  bool right = (steerCmdDir == 1);
  digitalWrite(dirPin, (right == STEER_RIGHT_IS_HIGH) ? HIGH : LOW);

  unsigned long now = micros();
  if (now - lastStepUs >= (unsigned long)stepDelayForLevel(steerCmdLevel)) {
    lastStepUs = now;
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(5);
    digitalWrite(stepPin, LOW);
  }
}

// ====================================================================
// Actuator helpers
// Adds the travel of the segment that is ending to the pedal position (always tracked).
// The fully-back point (home) is an end stop: the position can never go below it.
void addTravel(int curDir, int curSpeed, unsigned long segStart, long &position, long homePosition) {
  position += (long)curDir * (long)curSpeed * (long)(millis() - segStart);
  if (homeKnown && position < homePosition) position = homePosition;
}

void setActuatorState(int &curDir, int &curSpeed, unsigned long &segStart, long &position,
                      int newDir, int newSpeed, int rpwmPin, int lpwmPin) {
  unsigned long now = millis();
  addTravel(curDir, curSpeed, segStart, position, (&position == &a1Position) ? a1HomePos : a2HomePos);
  curDir = newDir;
  curSpeed = newSpeed;
  segStart = now;
  driveMotor(rpwmPin, lpwmPin, newDir, newSpeed);
}

void driveMotor(int rpwmPin, int lpwmPin, int direction, int speed) {
  speed = constrain(speed, 0, 255);
  if (direction > 0)      { analogWrite(rpwmPin, speed); analogWrite(lpwmPin, 0); }
  else if (direction < 0) { analogWrite(rpwmPin, 0);     analogWrite(lpwmPin, speed); }
  else                    { analogWrite(rpwmPin, 0);     analogWrite(lpwmPin, 0); }
}

// ====================================================================
// Back button: first press = start recording + fixed sequence, second = undo
void handleButton6Press() {
  if (isBusy()) return;

  if (!recordingActive) {
    recordingActive = true;
    a1Position = 0; a2Position = 0;
    unsigned long now = millis();
    a1SegStart = now; a2SegStart = now;
    a1CurDir = 0; a1CurSpeed = 0;
    a2CurDir = 0; a2CurSpeed = 0;
    homeKnown = false;
    startFixedSequence();
    Serial.println(F("RECORDING STARTED + SEQUENCE STARTED"));
  } else {
    addTravel(a1CurDir, a1CurSpeed, a1SegStart, a1Position, a1HomePos);
    addTravel(a2CurDir, a2CurSpeed, a2SegStart, a2Position, a2HomePos);
    recordingActive = false;
    Serial.print(F("RECORDING STOPPED. net a1=")); Serial.print(a1Position);
    Serial.print(F(" a2=")); Serial.println(a2Position);
    startUndo(false);
  }
}

void startFixedSequence() {
  sequenceActive = true;
  sequencePhase = 0;
  sequencePhaseStart = millis();
  steerCmdLevel = 0;

  setActuatorState(a1CurDir, a1CurSpeed, a1SegStart, a1Position, -1, FULL_SPEED, a1RPWM, a1LPWM);
  setActuatorState(a2CurDir, a2CurSpeed, a2SegStart, a2Position, -1, FULL_SPEED, a2RPWM, a2LPWM);
  Serial.println(F("SEQUENCE: phase 0 (both back, 27s)"));
}

void updateSequence() {
  if (!sequenceActive) return;
  unsigned long elapsed = millis() - sequencePhaseStart;

  // The sequence only ever goes BACK: both actuators retract fully at full speed, then stop.
  if (elapsed >= PHASE0_MS) {
    setActuatorState(a1CurDir, a1CurSpeed, a1SegStart, a1Position, 0, 0, a1RPWM, a1LPWM);
    setActuatorState(a2CurDir, a2CurSpeed, a2SegStart, a2Position, 0, 0, a2RPWM, a2LPWM);
    homeKnown = true;                       // both are at the start (fully back)
    a1HomePos = a1Position; a2HomePos = a2Position;
    sequenceActive = false;
    Serial.println(F("SEQUENCE COMPLETE -- both fully back (start); recording continues for manual moves"));
  }
}

// How long to run an actuator backwards at full speed to reach the home end of its stroke.
unsigned long undoDurationMs(long position, long homePosition) {
  if (!homeKnown) return HOME_RETRACT_MS;           // position unknown: run a full retract
  long travelled = position - homePosition;         // how far it has moved forward since home
  if (travelled < 0) travelled = 0;
  return (unsigned long)(travelled / UNDO_SPEED) + HOME_MARGIN_MS;
}

void startUndo(bool fromProtection) {
  undoActive = true;
  undoFromProtection = fromProtection;
  steerCmdLevel = 0;
  unsigned long now = millis();

  // Always go BACK (retract) to the start of the stroke, both actuators, at full speed.
  a1UndoDir = -1;
  a2UndoDir = -1;
  a1UndoDuration = undoDurationMs(a1Position, a1HomePos);
  a2UndoDuration = undoDurationMs(a2Position, a2HomePos);
  a1UndoStart = now;
  a2UndoStart = now;
  a1UndoDone = false;
  a2UndoDone = false;
  driveMotor(a1RPWM, a1LPWM, a1UndoDir, UNDO_SPEED);
  driveMotor(a2RPWM, a2LPWM, a2UndoDir, UNDO_SPEED);

  a1CurDir = 0; a1CurSpeed = 0;
  a2CurDir = 0; a2CurSpeed = 0;

  Serial.print(F("UNDO STARTED (back to start). a1 dir=")); Serial.print(a1UndoDir);
  Serial.print(F(" dur=")); Serial.print(a1UndoDuration);
  Serial.print(F("ms | a2 dir=")); Serial.print(a2UndoDir);
  Serial.print(F(" dur=")); Serial.print(a2UndoDuration); Serial.println(F("ms"));
}

void updateUndo() {
  if (!undoActive) return;
  unsigned long now = millis();

  if (!a1UndoDone && (now - a1UndoStart >= a1UndoDuration)) {
    driveMotor(a1RPWM, a1LPWM, 0, 0);
    a1UndoDone = true;
  }
  if (!a2UndoDone && (now - a2UndoStart >= a2UndoDuration)) {
    driveMotor(a2RPWM, a2LPWM, 0, 0);
    a2UndoDone = true;
  }

  if (a1UndoDone && a2UndoDone) {
    undoActive = false;
    homeKnown = true;                       // both pedals are now at the fully-back end
    a1Position = a2Position = 0;
    a1HomePos = a2HomePos = 0;
    Serial.println(F("UNDO COMPLETE"));
    if (undoFromProtection) startProtectionExtra();
  }
}

void startProtectionExtra() {
  protectionExtraActive = true;
  protectionExtraStart = millis();
  driveMotor(a2RPWM, a2LPWM, 1, FULL_SPEED);
  Serial.println(F("PROTECTION EXTRA: a2 forward, 3s"));
}

void updateProtectionExtra() {
  if (!protectionExtraActive) return;
  if (millis() - protectionExtraStart >= PROTECTION_EXTRA_MS) {
    driveMotor(a2RPWM, a2LPWM, 0, 0);
    protectionExtraActive = false;
    a2Position += (long)FULL_SPEED * (long)PROTECTION_EXTRA_MS;   // brake is now pushed forward
    Serial.println(F("PROTECTION SEQUENCE COMPLETE"));
  }
}

void triggerProtection() {
  if (isBusy()) return;

  sequenceActive = false;
  steerCmdLevel = 0;

  addTravel(a1CurDir, a1CurSpeed, a1SegStart, a1Position, a1HomePos);
  addTravel(a2CurDir, a2CurSpeed, a2SegStart, a2Position, a2HomePos);
  recordingActive = false;
  Serial.println(F("PROTECTION TRIGGERED"));
  startUndo(true);
}

// ====================================================================
// Link supervision
// Short silence: just stop everything that is moving.
void checkFailsafe() {
  if (!everConnected || failsafeDone || isBusy()) return;
  if (millis() - lastPacketMs < LINK_FAILSAFE_MS) return;

  failsafeDone = true;
  steerCmdLevel = 0;
  prevSteerDir = -1;
  if (a1CurDir != 0 || a1CurSpeed != 0)
    setActuatorState(a1CurDir, a1CurSpeed, a1SegStart, a1Position, 0, 0, a1RPWM, a1LPWM);
  if (a2CurDir != 0 || a2CurSpeed != 0)
    setActuatorState(a2CurDir, a2CurSpeed, a2SegStart, a2Position, 0, 0, a2RPWM, a2LPWM);
  Serial.println(F("LINK QUIET: stopped"));
}

// Long silence: protection mode (once)
void checkConnectionTimeout() {
  if (everConnected && !isBusy() && !timeoutFired &&
      (millis() - lastPacketMs >= CONNECTION_TIMEOUT_MS)) {
    timeoutFired = true;
    triggerProtection();
  }
}

// Printing blocks briefly, so only do it while the stepper is not running.
void printLinkStats() {
  if (millis() - lastStats < STATS_EVERY_MS) return;
  if (steerCmdLevel != 0 || isBusy()) return;
  lastStats = millis();
  Serial.print(F("LINK bytes=")); Serial.print(statBytes);
  Serial.print(F(" ok=")); Serial.print(statOk);
  Serial.print(F(" badChecksum=")); Serial.print(statBadChk);
  Serial.print(F(" badOrder=")); Serial.println(statBadOrder);
}
