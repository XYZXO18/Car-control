#include <SoftwareSerial.h>

// DX-LR22: pin 7 = Arduino RX (module TXD), pin 8 = Arduino TX (module RXD via divider)
SoftwareSerial loraSerial(7, 8); // RX, TX

uint8_t pkt[3];
uint8_t idx = 0;

void setup() {
  Serial.begin(115200);    // from the PC
  loraSerial.begin(9600);  // to the DX-LR22 (must match the module's baud)
}

void loop() {
  while (Serial.available() > 0) {
    uint8_t c = Serial.read();
    uint8_t tag = c >> 6;

    if (idx > 0 && tag == idx) {
      pkt[idx++] = c;           // next expected byte (tag 01, then 10)
    } else if (tag == 0) {
      pkt[0] = c;               // start of a packet (also resyncs)
      idx = 1;
    } else {
      idx = 0;                  // stray byte, wait for a tag-00 byte
      continue;
    }

    if (idx == 3) {
      loraSerial.write(pkt, 3); // all 3 bytes in one burst
      idx = 0;
    }
  }
}
