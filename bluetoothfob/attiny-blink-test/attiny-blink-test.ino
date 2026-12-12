/*
 * attiny-blink-test — the "hello world" for a freshly programmed ATtiny85.
 *
 * It blinks an LED on PB4 (physical pin 3) at 1 Hz:
 * 0.5 s on, 0.5 s off, so one blink per second.
 *
 * Wiring:
 *   ATtiny85 pin 3 (PB4) -> 1 kOhm resistor -> LED long leg (+)
 *   LED short leg (-)    -> GND (ATtiny pin 4)
 *
 * Board settings (Arduino IDE, ATTinyCore by Spence Konde):
 *   Board:      ATtiny25/45/85 (No bootloader)
 *   Chip:       ATtiny85
 *   Clock:      8 MHz (internal)
 *   B.O.D.:     disabled
 *   Programmer: Arduino as ISP
 *
 * Upload with Sketch > Upload Using Programmer (Ctrl+Shift+U), NOT the
 * normal Upload button.
 *
 * Clock check: the compiler is told the chip runs at 8 MHz. A brand new
 * ATtiny85 runs at 1 MHz until you do Tools > Burn Bootloader once. If you
 * skip that step, this sketch still runs, but 8 times too slowly: the LED
 * then blinks once every 8 seconds instead of once per second. That is the
 * classic sign of a clock/fuse mismatch.
 */

#include <Arduino.h>

// ATTinyCore names its pins after the port bits, so PB4 is PIN_PB4 (= 4).
#ifdef PIN_PB4
const uint8_t LED_PIN = PIN_PB4;
#else
const uint8_t LED_PIN = 4;  // PB4, physical pin 3
#endif

void setup() {
  pinMode(LED_PIN, OUTPUT);
}

void loop() {
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(500);
}
