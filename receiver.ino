/*
 * WIRELESS WELDING REMOTE - RECEIVER
 * Mounts on welder or nearby. Drives MCP41010 digital potentiometer.
 *
 * Wiring:
 * NRF24L01  -> Arduino Nano
 *   VCC     -> 3.3V
 *   GND     -> GND
 *   CE      -> D9
 *   CSN     -> D10
 *   SCK     -> D13
 *   MOSI    -> D11
 *   MISO    -> D12
 *   (Add 100µF cap between VCC and GND close to module)
 *
 * MCP41010 (SPI digital pot) -> Arduino Nano
 *   VCC (pin 8) -> 5V
 *   GND (pin 4) -> GND
 *   CS  (pin 1) -> D8
 *   SCK (pin 2) -> D13  (shared SPI bus)
 *   SI  (pin 3) -> D11  (shared SPI bus)
 *   PB  (pin 5) -> 4-pin XLR Pin 3 (pot low / GND side)
 *   PW  (pin 6) -> 4-pin XLR Pin 2 (wiper / signal to machine)
 *   PA  (pin 7) -> 4-pin XLR Pin 1 (pot high / +10V from machine)
 *   (Add 10µF cap between VCC and GND close to MCP41010)
 *
 * 4-pin XLR output to adapter pigtails:
 *   Pin 1 -> Machine +10V (pot high, passes through from machine connector)
 *   Pin 2 -> Wiper signal (from MCP41010 PW)
 *   Pin 3 -> GND / pot low (from MCP41010 PB)
 *   Pin 4 -> Spare / contactor (optional, leave open for now)
 *
 * Power LED -> D4 -> 330Ω -> GND
 * Status LED (signal OK) -> D5 -> 330Ω -> GND
 *
 * Power: 9V battery -> 7805 regulator -> 5V
 *        3.3V for NRF24L01 via AMS1117-3.3 from 5V rail
 */

#include <SPI.h>
#include <RF24.h>

// ── Pin definitions ──────────────────────────────────────────────
#define PIN_CE          9
#define PIN_CSN         10
#define PIN_MCP_CS      8
#define PIN_LED_POWER   4
#define PIN_LED_SIGNAL  5

// ── RF24 ─────────────────────────────────────────────────────────
RF24 radio(PIN_CE, PIN_CSN);
const byte address[6] = "WELD1";   // Must match transmitter

// ── Safety timeout ───────────────────────────────────────────────
// If no valid packet received within this time, hold last known value
// (do NOT snap to zero mid-weld — that's dangerous)
const unsigned long SIGNAL_TIMEOUT_MS = 2000;
unsigned long lastValidPacket = 0;
bool signalLost = false;

// ── Amperage state ────────────────────────────────────────────────
int currentAmperage = 100;
int ampMin = 5;
int ampMax = 300;

// Packet structure — must match transmitter exactly
struct WeldPacket {
  int  amperage;
  byte checksum;
};

// ── MCP41010 ──────────────────────────────────────────────────────
// The MCP41010 is a 10kΩ pot with 256 steps = ~39Ω per step
// Map amperage (5–300A) to wiper position (0–255)
void setWiper(byte value) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_MCP_CS, LOW);
  SPI.transfer(0x11);   // Write to wiper register
  SPI.transfer(value);
  digitalWrite(PIN_MCP_CS, HIGH);
  SPI.endTransaction();
}

byte amperageToWiper(int amps) {
  // Linear map: ampMin -> 0, ampMax -> 255
  amps = constrain(amps, ampMin, ampMax);
  return (byte)map(amps, ampMin, ampMax, 0, 255);
}

// ── Setup ─────────────────────────────────────────────────────────
void setup() {
  pinMode(PIN_MCP_CS,      OUTPUT);
  pinMode(PIN_LED_POWER,   OUTPUT);
  pinMode(PIN_LED_SIGNAL,  OUTPUT);

  digitalWrite(PIN_MCP_CS,     HIGH);
  digitalWrite(PIN_LED_POWER,  HIGH);
  digitalWrite(PIN_LED_SIGNAL, LOW);

  Serial.begin(9600);
  SPI.begin();

  // Set safe starting wiper position
  setWiper(amperageToWiper(currentAmperage));

  // Init radio
  if (!radio.begin()) {
    Serial.println(F("NRF24 init failed"));
    // Blink power LED to indicate fault
    while (true) {
      digitalWrite(PIN_LED_POWER, !digitalRead(PIN_LED_POWER));
      delay(200);
    }
  }

  radio.openReadingPipe(0, address);
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_250KBPS);
  radio.setChannel(108);
  radio.startListening();

  Serial.println(F("Receiver ready"));
  lastValidPacket = millis();
}

// ── Loop ──────────────────────────────────────────────────────────
void loop() {
  checkSignalTimeout();
  receivePacket();
}

// ── Receive ───────────────────────────────────────────────────────
void receivePacket() {
  if (!radio.available()) return;

  WeldPacket pkt;
  radio.read(&pkt, sizeof(pkt));

  // Validate checksum
  byte expected = (byte)(pkt.amperage & 0xFF) ^ 0xA5;
  if (pkt.checksum != expected) {
    Serial.println(F("Bad checksum, discarding"));
    return;
  }

  // Validate range
  if (pkt.amperage < ampMin || pkt.amperage > ampMax) {
    Serial.println(F("Out of range, discarding"));
    return;
  }

  // Good packet
  currentAmperage = pkt.amperage;
  setWiper(amperageToWiper(currentAmperage));
  lastValidPacket = millis();

  if (signalLost) {
    signalLost = false;
    Serial.println(F("Signal restored"));
  }

  digitalWrite(PIN_LED_SIGNAL, HIGH);

  Serial.print(F("Amps: "));
  Serial.println(currentAmperage);
}

// ── Signal timeout check ──────────────────────────────────────────
void checkSignalTimeout() {
  if (millis() - lastValidPacket > SIGNAL_TIMEOUT_MS) {
    if (!signalLost) {
      signalLost = true;
      Serial.println(F("Signal lost — holding last value"));
      // Blink signal LED to indicate lost signal
    }
    // Flash signal LED
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink > 500) {
      digitalWrite(PIN_LED_SIGNAL, !digitalRead(PIN_LED_SIGNAL));
      lastBlink = millis();
    }
  }
}
