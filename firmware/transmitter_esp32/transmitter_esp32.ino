// ===================== TRANSMITTER (ESP32 DevKit, 30-pin) =====================
// PC (USB, 115200)  ->  ESP32  ->  DX-LR22 LoRa module (UART2, 9600)
//
// Wiring (all logic is 3.3 V, so NO voltage divider is needed any more):
//   ESP32 RX2 (GPIO16)  <-  module TXD
//   ESP32 TX2 (GPIO17)  ->  module RXD   (direct)
//   ESP32 VIN           ->  module VCC   (5 V from USB)
//   ESP32 GND           ->  module GND
//
// Arduino IDE: board "ESP32 Dev Module". Works with ESP32 core 2.x and 3.x.
// Packets are forwarded exactly as before (3 bytes, tags 00 / 01 / 10), so the
// Python code (xbox_sender_gui.py, battery_test.py) does not change.

const int LORA_RX_PIN = 16;   // RX2
const int LORA_TX_PIN = 17;   // TX2
const long PC_BAUD    = 115200;
const long LORA_BAUD  = 9600;  // must match the module's baud

HardwareSerial loraSerial(2);  // UART2

uint8_t pkt[3];
uint8_t idx = 0;

void setup() {
  Serial.begin(PC_BAUD);                                        // from the PC (USB)
  loraSerial.begin(LORA_BAUD, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);  // to the DX-LR22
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
