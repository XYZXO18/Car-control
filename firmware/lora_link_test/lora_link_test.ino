// lora_link_test.ino
// Radio / wiring test for two DX-LR22 modules -- no AT commands needed.
//
// Upload this to the Arduino whose module is wired as before (module TXD -> pin 7,
// module RXD -> pin 8 through the divider). Open its Serial Monitor at 115200.
//
//   * Everything the module receives over the air is printed in the Serial Monitor.
//   * Everything you type in the Serial Monitor (with "No line ending" or "Newline")
//     is sent out over the air.
//   * Every 2 s it also sends "ARDUINO n" by itself, so the other side sees traffic
//     without anyone typing (set AUTO_PING to false to turn that off).
//
// The other module is on the USB-TTL adapter, opened in a second serial terminal
// at 9600 baud. Both modules must have the same settings (they do, as long as you
// have not changed either one).

#include <SoftwareSerial.h>

SoftwareSerial loraSerial(7, 8);  // RX, TX  (same pins as transmitter.ino / receiver.ino)

const bool AUTO_PING = true;
const unsigned long PING_EVERY_MS = 2000;

unsigned long lastPing = 0;
unsigned long pingCount = 0;

void setup() {
  Serial.begin(115200);
  loraSerial.begin(9600);
  Serial.println(F("LoRa link test ready. Typing here -> over the air. Received data shows as [RX] ..."));
}

void loop() {
  // module -> Serial Monitor
  static bool lineOpen = false;
  while (loraSerial.available() > 0) {
    uint8_t c = loraSerial.read();
    if (!lineOpen) {
      Serial.print(F("[RX] "));
      lineOpen = true;
    }
    if (c == '\n') {
      Serial.println();
      lineOpen = false;
    } else if (c == '\r') {
      // ignore
    } else if (c >= 32 && c < 127) {
      Serial.write(c);
    } else {
      Serial.print(F("<0x"));
      if (c < 16) Serial.print('0');
      Serial.print(c, HEX);
      Serial.print('>');
    }
  }

  // Serial Monitor -> module (sent exactly as typed)
  while (Serial.available() > 0) {
    loraSerial.write((uint8_t)Serial.read());
  }

  // automatic ping so you can see the link without typing
  if (AUTO_PING && millis() - lastPing >= PING_EVERY_MS) {
    lastPing = millis();
    pingCount++;
    loraSerial.print(F("ARDUINO "));
    loraSerial.println(pingCount);
    Serial.print(F("[TX] ARDUINO "));
    Serial.println(pingCount);
  }
}
