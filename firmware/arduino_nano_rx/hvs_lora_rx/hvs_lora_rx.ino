// =====================================================================
// HVS-Bot operator-station receiver — Arduino Nano (BOM items 12, 50)
//
// Transparent bidirectional bridge between the 433 MHz LoRa module
// (UART type, e.g. EBYTE E32-433T20D in transparent mode) and the
// operator laptop over USB. The laptop runs scripts/operator_console.py,
// which speaks the framed HVS LoRa protocol (docs/PROTOCOL.md §LoRa).
//
// Wiring (E32-433T, transparent mode):
//   E32 VCC -> 5V      E32 GND -> GND
//   E32 TXD -> D10     E32 RXD -> D11 (through 1k series resistor)
//   E32 M0  -> GND     E32 M1  -> GND   (mode 0 = transparent UART)
//   E32 AUX -> D12 (optional busy monitoring, not required)
// If your LoRa module is an SPI SX1278 breakout instead, it cannot be
// bridged this way — see docs/HARDWARE_SETUP.md §LoRa for the
// documented alternative (RadioLib on both ends).
// =====================================================================
#include <SoftwareSerial.h>

#define LORA_RX_PIN 10   // Nano receives from E32 TXD
#define LORA_TX_PIN 11   // Nano transmits to E32 RXD
#define LORA_BAUD 9600   // E32 factory default UART rate
#define USB_BAUD 115200
#define LED_PIN 13

SoftwareSerial lora(LORA_RX_PIN, LORA_TX_PIN);
uint32_t last_rx_ms = 0;

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(USB_BAUD);
  lora.begin(LORA_BAUD);
}

void loop() {
  // LoRa -> laptop
  while (lora.available()) {
    Serial.write((uint8_t)lora.read());
    last_rx_ms = millis();
  }
  // laptop -> LoRa
  while (Serial.available()) {
    lora.write((uint8_t)Serial.read());
  }
  // LED: on when frames arrived within the last second
  digitalWrite(LED_PIN, (millis() - last_rx_ms < 1000) ? HIGH : LOW);
}
