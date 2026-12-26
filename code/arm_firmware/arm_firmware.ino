// Robot hand: ESP32 + PCA9685 servo board, five servos.
//
// The PC decides where every motor should be; this program moves them there smoothly.
// It needs no extra libraries. In the Arduino IDE choose the board "ESP32 Dev Module".
//
// Wiring:  GPIO 27 -> SDA,  GPIO 26 -> SCL,  3V3 -> VCC,  GND -> GND,  6 V supply -> V+ and GND
// Outputs: 0 thumb, 1 index, 2 middle, 3 ring, 4 pinky
//
// Messages from the PC, one per line at 115200 baud:
//   M,<p0>,<p1>,<p2>,<p3>,<p4>   pulse length for each motor in microseconds
//   OFF                          let go of all motors
//   ?                            asks for a status line
//
// If the PC goes quiet for 2 seconds the motors let go, and the elastic opens the hand.

#include <Wire.h>

const int SDA_PIN = 27;
const int SCL_PIN = 26;
const uint8_t BOARD = 0x40;            // I2C address of the PCA9685

const int MOTORS = 5;
const int PULSE_MIN = 500;             // never send a servo outside these limits (microseconds)
const int PULSE_MAX = 2500;
const int STEP = 80;                   // most a pulse may change every 20 ms; smaller = slower hand
const unsigned long QUIET_MS = 2000;

int target[MOTORS] = {0};              // 0 = motor off
int current[MOTORS] = {0};
bool boardOk = false;
unsigned long lastMessage = 0;
unsigned long lastTick = 0;
unsigned long lastRetry = 0;

char line[64];
size_t lineLength = 0;
bool lineTooLong = false;

// ---------------------------------------------------------------- PCA9685
bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(BOARD);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool sendPulse(int motor, int microseconds) {
  // One servo frame is 20000 us, split into 4096 steps. 0x1000 is the board's "fully off" bit.
  uint16_t off = microseconds > 0 ? (uint16_t)((long)microseconds * 4096L / 20000L) : 0x1000;
  Wire.beginTransmission(BOARD);
  Wire.write((uint8_t)(0x06 + 4 * motor));
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)(off & 0xFF));
  Wire.write((uint8_t)(off >> 8));
  return Wire.endTransmission() == 0;
}

bool startBoard() {
  if (!writeRegister(0x00, 0x10)) return false;    // sleep: the frequency can only be set while asleep
  writeRegister(0xFE, 121);                        // 25 MHz / 4096 / 50 Hz - 1
  writeRegister(0x01, 0x04);                       // normal push-pull outputs
  writeRegister(0x00, 0x20);                       // wake up, accept several bytes in a row
  delay(1);
  bool ok = true;
  for (int m = 0; m < MOTORS; m++) ok = sendPulse(m, 0) && ok;
  return ok;
}

// ---------------------------------------------------------------- motors
void releaseAll() {
  for (int m = 0; m < MOTORS; m++) {
    target[m] = 0;
    current[m] = 0;
    if (boardOk) boardOk = sendPulse(m, 0);
  }
}

void moveMotors() {
  for (int m = 0; m < MOTORS && boardOk; m++) {
    if (target[m] == 0) continue;
    if (current[m] == 0) {
      current[m] = target[m];                      // position unknown after "off": go straight there
    } else {
      current[m] += constrain(target[m] - current[m], -STEP, STEP);
    }
    boardOk = sendPulse(m, current[m]);
  }
}

// ---------------------------------------------------------------- messages
void printStatus() {
  Serial.print("HAND,1,");
  Serial.println(boardOk ? "OK" : "NO_SERVO_BOARD");
}

bool readPulses(const char *text) {
  int values[MOTORS];
  for (int m = 0; m < MOTORS; m++) {
    if (*text != ',') return false;
    text++;
    char *end;
    long v = strtol(text, &end, 10);
    if (end == text || v < PULSE_MIN || v > PULSE_MAX) return false;
    values[m] = (int)v;
    text = end;
  }
  if (*text != '\0') return false;
  for (int m = 0; m < MOTORS; m++) target[m] = values[m];
  return true;
}

void handleLine() {
  if (strcmp(line, "?") == 0) {
    printStatus();
  } else if (strcmp(line, "OFF") == 0) {
    releaseAll();
  } else if (line[0] == 'M' && readPulses(line + 1)) {
    lastMessage = millis();
  } else {
    Serial.println("ERR");                         // a damaged message is ignored, never half used
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      line[lineLength] = '\0';
      if (lineTooLong) Serial.println("ERR");
      else if (lineLength > 0) handleLine();
      lineLength = 0;
      lineTooLong = false;
    } else if (lineLength < sizeof(line) - 1) {
      line[lineLength++] = c;
    } else {
      lineTooLong = true;
    }
  }
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  boardOk = startBoard();
  printStatus();
}

void loop() {
  readSerial();
  unsigned long now = millis();

  if (!boardOk && now - lastRetry >= 500) {        // servo board unplugged or reset: keep trying
    lastRetry = now;
    boardOk = startBoard();
    if (boardOk) {
      for (int m = 0; m < MOTORS; m++) current[m] = 0;
      printStatus();
    }
  }
  if (target[0] != 0 && now - lastMessage > QUIET_MS) releaseAll();
  if (now - lastTick >= 20) {
    lastTick = now;
    moveMotors();
  }
}
