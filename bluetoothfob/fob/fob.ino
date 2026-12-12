/*
 * fob — coin-cell Bluetooth "event button" firmware for the ATtiny85.
 *
 * ---------------------------------------------------------------------------
 * WHAT IT DOES
 * ---------------------------------------------------------------------------
 * The ATtiny85 spends almost all its life in its deepest sleep (well under
 * 1 µA). When you press the button it wakes, works out whether that was a
 * short press (event 1) or a long hold (event 2), and switches on the Reyax
 * RYB2340_Lite Bluetooth module. It waits for a phone or hub to connect,
 * then sends one short text line three times:
 *
 *     B,<event>,<seq>,<battery mV>\n        for example:  B,1,42,2987
 *
 * Then it switches the module off completely and goes back to sleep.
 *
 *   event       1 = short press (under 1 s), 2 = long hold (1 s or more)
 *   seq         counts up by one per button event. The receiver can use it to
 *               ignore the 2nd and 3rd copies, and to spot missed events.
 *   battery mV  coin cell voltage, measured while the module is running
 *
 * ---------------------------------------------------------------------------
 * PINS (ATtiny85 DIP-8; ATTinyCore pin number = PBn)
 * ---------------------------------------------------------------------------
 *   pin 7  PB2  -> BC327 base via 4.7k (100k base to battery +).
 *                  LOW = module ON, input = module OFF
 *   pin 6  PB1  -> module pin 3 RXD  (our UART transmit, 9600 8N1)
 *   pin 5  PB0  <- module pin 5 STATUS (HIGH = something is connected),
 *                  with 100k to GND (the line can float otherwise)
 *   pin 2  PB3  <- button to GND (internal pull-up, wakes the chip)
 *   pin 3  PB4  -> LED via 1k to GND (optional, but it's your only feedback)
 *   pin 1  PB5     RESET, 10k to pin 8 (needed for programming, keep it)
 *   pins 8/4       battery + / -, with a small ceramic capacitor across them
 *
 * The optional 47 µF electrolytic goes across the BATTERY (emitter side of the
 * transistor), not across the module. See README.md for the full circuit.
 *
 * Board settings (ATTinyCore): ATtiny25/45/85 (No bootloader), ATtiny85,
 * 8 MHz (internal), B.O.D. disabled, millis()/micros() enabled.
 * A new chip must have its fuses set first (Burn Bootloader, or
 * pio run -t fuses). A brand-new ATtiny85 runs at 1 MHz, and then everything,
 * including the serial output, is 8x too slow.
 * Upload with Sketch > Upload Using Programmer.
 */

#include <Arduino.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include <stdlib.h>

// ===========================================================================
// SETTINGS YOU MIGHT WANT TO CHANGE
// ===========================================================================

// Timings, all in milliseconds. They are the ones from the design brief.
const uint16_t DEBOUNCE_MS        = 20;     // ignore contact bounce after a press
const uint16_t LONG_PRESS_MS      = 1000;   // held this long = event 2
const uint16_t CONNECT_TIMEOUT_MS = 15000;  // max wait for a phone/hub to connect
const uint16_t SUBSCRIBE_WAIT_MS  = 1500;   // give the receiver time to subscribe
const uint8_t  SEND_REPEATS       = 3;      // send the line this many times
const uint16_t SEND_GAP_MS        = 200;    // pause between the copies
const uint16_t FLUSH_WAIT_MS      = 300;    // let the module send before power-off
const uint16_t STATUS_STABLE_MS   = 50;     // STATUS must stay HIGH this long to count

// Acknowledge flash: as soon as a press is recognised, the LED blips once
// (short press) or twice (long hold). Then you know at once that the press
// was seen, before the up-to-15 s wait for a connection. Set to false to
// save the (tiny) extra power.
const bool ACK_FLASH = true;

// Hard safety limit. The firmware never stays awake longer than this after a
// press. A hardware watchdog (1 s) backs this up, see startSafetyWatchdog(),
// so the absolute maximum is about 19.5 s.
const uint32_t AWAKE_LIMIT_MS = 18500;

// Time needed after a connection to finish the job: subscribe wait, three
// copies with gaps (~0.45 s), flush, power-off (0.1 s) and one LED flash
// (0.3 s), plus a little spare. The connection wait stops early enough to
// leave this much time before AWAKE_LIMIT_MS, so a late connection still gets
// its message sent. A short press still gets the full 15 s connection wait;
// a long hold (which starts the module ~1 s later) gets slightly less.
const uint32_t SEND_BUDGET_MS = SUBSCRIBE_WAIT_MS + 450 + 300 + 100 + 300 + 250;

// Soft start: pulse the transistor on and off for this long before switching
// it fully on. Keep it at 0 (switch on at once). On the prototype, with the
// 47 µF across the module, the pulsed ramp left the RYB2340_Lite not starting
// at all. With the 47 µF moved to the battery side there is only the
// module's own small capacitance to charge, so no soft start is needed.
// (If the ATtiny resets at switch-on: ack blip, then neither 1 nor 3
// flashes, first try a fresh coin cell; a worn one couldn't cope.)
const uint16_t SOFT_START_MS = 0;

// Battery measurement calibration. The ATtiny's internal "1.1 V" reference is
// really somewhere between 1.0 and 1.2 V on each chip. Measure the cell with
// a multimeter, compare it with what the fob reports, then fix this value:
//   BANDGAP_MV_new = BANDGAP_MV_old * (multimeter mV) / (reported mV)
const uint32_t BANDGAP_MV = 1100;

// Clock trim. The internal 8 MHz oscillator is factory calibrated at 3 V and
// 25 °C, but it can still be a few percent off, which garbles the serial
// text. If the text is garbled even though the fuses are right, try small
// values here, for example +2, -2, +4, -4. Each step is roughly 0.5 % to 1 %.
const int8_t OSCCAL_TRIM = 0;

// ===========================================================================
// PINS (do not change: they match the built hardware)
// ===========================================================================

#define PIN_MODULE_PWR  2   // PB2, physical pin 7
#define PIN_UART_TX     1   // PB1, physical pin 6
#define PIN_STATUS      0   // PB0, physical pin 5
#define PIN_BUTTON      3   // PB3, physical pin 2
#define PIN_LED         4   // PB4, physical pin 3

// ===========================================================================
// UART TIMING (9600 baud, bit-banged)
// ===========================================================================
//
// One bit at 9600 baud lasts 1/9600 s = 104.17 µs. At 8 MHz that is
// 8 000 000 / 9600 = 833.33 CPU cycles. We use 833 cycles, which gives
// 8 000 000 / 833 = 9603.8 baud: only 0.04 % fast. Serial receivers cope
// with a few percent, so the real limit is how accurate the RC oscillator is.
//
// Each bit costs some cycles for the loop itself (the "if", setting the pin,
// shifting, counting). We subtract that from the delay. Counted from the
// compiled code (avr-objdump): the overhead is 9 to 12 cycles, depending on
// whether this bit and the next are 0 or 1. Using 10 makes every bit
// 832 to 835 cycles long: between -0.2 % and +0.2 % of the ideal 833.33.
#define UART_BAUD           9600UL
#define UART_CYCLES_PER_BIT ((F_CPU + UART_BAUD / 2) / UART_BAUD)  // 833 at 8 MHz
#define UART_LOOP_OVERHEAD  10                                      // cycles per bit, measured
#define UART_DELAY_CYCLES   (UART_CYCLES_PER_BIT - UART_LOOP_OVERHEAD)

// ===========================================================================
// STATE THAT SURVIVES SLEEP
// ===========================================================================
//
// RAM keeps its contents in sleep, because the ATtiny stays powered. We put
// the counter in the ".noinit" section, so it even survives a watchdog reset.
// The second copy (stored inverted) tells us whether the value is real or just
// random RAM contents after the battery was inserted.
uint16_t seqCounter __attribute__((section(".noinit")));
uint16_t seqCheck   __attribute__((section(".noinit")));

static uint32_t wakeMs;  // millis() when the button woke us

// ===========================================================================
// EARLY START-UP
// ===========================================================================
//
// After a watchdog reset, the watchdog stays switched on with its shortest
// timeout (16 ms), and the chip would reset again and again. This tiny
// function runs before everything else (even before setup()) and turns it off.
void earlyInit(void) __attribute__((naked, used, section(".init3")));
void earlyInit(void) {
  MCUSR = 0;
  wdt_disable();
}

// The pin-change and watchdog interrupts only wake us up, so they need no code.
EMPTY_INTERRUPT(PCINT0_vect);
EMPTY_INTERRUPT(WDT_vect);

// ===========================================================================
// SAFETY: never stay awake too long
// ===========================================================================

// The watchdog is a separate timer that resets the chip unless we "pet" it
// (wdt_reset) at least once a second. We pet it only while the time limit
// has not run out. So even if some bug kept us in a loop, the chip would
// reset (which also switches the module off) within about 1 s of the limit.
static void startSafetyWatchdog() {
  wdt_enable(WDTO_1S);
}

static void stopWatchdog() {
  wdt_disable();
}

// true = the awake time limit has been reached. Every wait loop calls this.
static bool timeIsUp() {
  if (millis() - wakeMs >= AWAKE_LIMIT_MS) return true;
  wdt_reset();  // still within the limit: pet the watchdog
  return false;
}

// Wait for ms milliseconds. Returns false if the awake limit hit first.
static bool waitMs(uint16_t ms) {
  const uint32_t start = millis();
  while (millis() - start < ms) {
    if (timeIsUp()) return false;
  }
  return true;
}

// ===========================================================================
// PIN STATES
// ===========================================================================

// The state for sleeping: every pin is driven or pulled, nothing floats, and
// nothing pushes current into the switched-off module.
static void pinsForSleep() {
  // Module power OFF: make PB2 an input with no internal pull-up. The 100k
  // resistor pulls the transistor base up to battery +, so it turns off.
  digitalWrite(PIN_MODULE_PWR, LOW);
  pinMode(PIN_MODULE_PWR, INPUT);

  // UART TX LOW. A HIGH line would feed current into the unpowered module
  // through its RXD input ("back-powering").
  digitalWrite(PIN_UART_TX, LOW);
  pinMode(PIN_UART_TX, OUTPUT);

  // STATUS: driven LOW so it can't float while the module is off. The
  // external 100k pull-down does the same while it's an input.
  digitalWrite(PIN_STATUS, LOW);
  pinMode(PIN_STATUS, OUTPUT);

  // Button: input with the internal pull-up. No current flows unless pressed.
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // LED off. Driven LOW is fine even when no LED is fitted.
  digitalWrite(PIN_LED, LOW);
  pinMode(PIN_LED, OUTPUT);
}

static bool buttonPressed() {
  return digitalRead(PIN_BUTTON) == LOW;  // pressed connects the pin to GND
}

// ===========================================================================
// MODULE POWER
// ===========================================================================

static void moduleOn() {
  // Optional soft start (off by default, see SOFT_START_MS): short "on"
  // pulses, 20 µs on and 80 µs off, before switching fully on.
  pinMode(PIN_MODULE_PWR, OUTPUT);
  for (uint16_t i = 0; i < SOFT_START_MS * 10U; i++) {
    digitalWrite(PIN_MODULE_PWR, LOW);   // transistor on
    delayMicroseconds(20);
    digitalWrite(PIN_MODULE_PWR, HIGH);  // transistor off
    delayMicroseconds(80);
  }
  digitalWrite(PIN_MODULE_PWR, LOW);     // fully on

  // The module is powered now, so the UART line can sit at its idle level
  // (HIGH), and STATUS can become an input for the module to drive.
  digitalWrite(PIN_UART_TX, HIGH);
  pinMode(PIN_STATUS, INPUT);
}

static void moduleOff() {
  // 1. TX LOW first, so we never hold a HIGH line on an unpowered module.
  digitalWrite(PIN_UART_TX, LOW);
  // 2. Cut the power: PB2 becomes an input and the 100k pulls the base up.
  pinMode(PIN_MODULE_PWR, INPUT);
  digitalWrite(PIN_MODULE_PWR, LOW);  // make sure the internal pull-up is off
  // 3. Give the module's supply a moment to collapse, then hold STATUS LOW.
  //    (Plain delay: the watchdog's 1 s is plenty for this.)
  delay(100);
  digitalWrite(PIN_STATUS, LOW);
  pinMode(PIN_STATUS, OUTPUT);
}

// Wait until STATUS has been HIGH for STATUS_STABLE_MS in a row, or give up
// after CONNECT_TIMEOUT_MS. Returns true if something connected.
static bool waitForConnection() {
  const uint32_t start = millis();
  uint32_t highSince = 0;
  bool wasHigh = false;

  while (millis() - start < CONNECT_TIMEOUT_MS) {
    if (timeIsUp()) return false;
    // Stop waiting in time to still send everything within the awake limit.
    if (millis() - wakeMs >= AWAKE_LIMIT_MS - SEND_BUDGET_MS) return false;
    if (digitalRead(PIN_STATUS) == HIGH) {
      if (!wasHigh) {
        wasHigh = true;
        highSince = millis();
      } else if (millis() - highSince >= STATUS_STABLE_MS) {
        return true;
      }
    } else {
      wasHigh = false;
    }
  }
  return false;
}

// ===========================================================================
// BIT-BANGED UART TRANSMIT (PB1, 9600 8N1)
// ===========================================================================
//
// One byte on the wire = 10 bits:
//   1 start bit (LOW), 8 data bits (lowest bit first), 1 stop bit (HIGH).
// We build those 10 bits into one number and shift them out one by one.
// Interrupts are paused for the byte (about 1 ms) so nothing can stretch a bit.
static void uartWriteByte(uint8_t b) {
  uint16_t frame = ((uint16_t)b << 1) | 0x200;  // bit 0 = start (0), bit 9 = stop (1)
  const uint8_t oldSREG = SREG;
  cli();
  for (uint8_t i = 0; i < 10; i++) {
    if (frame & 1) {
      PORTB |= _BV(PIN_UART_TX);
    } else {
      PORTB &= ~_BV(PIN_UART_TX);
    }
    frame >>= 1;
    __builtin_avr_delay_cycles(UART_DELAY_CYCLES);
  }
  SREG = oldSREG;  // interrupts back on (millis() keeps counting)
}

static void uartWrite(const char *s) {
  while (*s) uartWriteByte((uint8_t)*s++);
}

// ===========================================================================
// BATTERY VOLTAGE
// ===========================================================================
//
// Trick: there is no voltage divider. We tell the ADC to use the supply
// (VCC) as its reference and to measure the internal 1.1 V "bandgap".
//   ADC reading = 1.1 V / VCC * 1024    so    VCC = 1.1 V * 1024 / reading
// A lower battery gives a HIGHER reading.
static uint16_t readBatteryMv() {
  PRR &= ~_BV(PRADC);                         // power the ADC
  ADMUX = _BV(MUX3) | _BV(MUX2);              // reference = VCC, input = bandgap (MUX 1100)
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1);  // ADC on, clock 8 MHz / 64 = 125 kHz
  delay(2);                                   // let the bandgap settle

  uint16_t sum = 0;
  for (uint8_t i = 0; i < 5; i++) {
    ADCSRA |= _BV(ADSC);                      // start a conversion
    while (ADCSRA & _BV(ADSC)) {}             // wait (about 100 µs)
    if (i > 0) sum += ADC;                    // throw away the first reading
  }

  ADCSRA = 0;                                 // ADC off again
  PRR |= _BV(PRADC);

  const uint16_t reading = sum / 4;
  if (reading == 0) return 0;
  return (uint16_t)((BANDGAP_MV * 1024UL) / reading);
}

// ===========================================================================
// LED
// ===========================================================================

static void flashLed(uint8_t times, uint16_t onMs = 100, uint16_t offMs = 200) {
  for (uint8_t i = 0; i < times; i++) {
    digitalWrite(PIN_LED, HIGH);
    if (!waitMs(onMs)) break;
    digitalWrite(PIN_LED, LOW);
    if (!waitMs(offMs)) break;
  }
  digitalWrite(PIN_LED, LOW);
}

// ===========================================================================
// SLEEP
// ===========================================================================

// Deep sleep until the button changes state. Draws well under 1 µA.
static void sleepUntilButton() {
  stopWatchdog();
  pinsForSleep();

  ADCSRA = 0;                    // ADC off (it would draw about 300 µA)
  ACSR = _BV(ACD);               // analog comparator off
  PRR = _BV(PRTIM1) | _BV(PRTIM0) | _BV(PRUSI) | _BV(PRADC);  // all timers etc. off

  GIFR = _BV(PCIF);              // forget any old button changes
  PCMSK = _BV(PIN_BUTTON);       // only the button pin (PCINT3) may wake us
  GIMSK |= _BV(PCIE);            // enable the pin-change interrupt

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  cli();
  sleep_enable();
  sei();                         // the instruction after sei() still runs first,
  sleep_cpu();                   // so no wake-up can be missed between them
  sleep_disable();               // ... zzz ... we continue here after a press

  GIMSK &= ~_BV(PCIE);           // ignore the button while we are awake
  PRR = _BV(PRTIM1) | _BV(PRUSI) | _BV(PRADC);  // Timer0 back on for millis()
}

// After an event: sleep for about 2 s with the button ignored. The watchdog
// timer (in "interrupt" mode, not "reset" mode) wakes us up again.
static void lockoutSleep() {
  stopWatchdog();
  PRR = _BV(PRTIM1) | _BV(PRTIM0) | _BV(PRUSI) | _BV(PRADC);

  cli();
  wdt_reset();
  WDTCR = _BV(WDCE) | _BV(WDE);                          // unlock the watchdog settings
  WDTCR = _BV(WDIE) | _BV(WDP2) | _BV(WDP1) | _BV(WDP0); // interrupt only, ~2 s
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sei();
  sleep_cpu();
  sleep_disable();

  stopWatchdog();
  PRR = _BV(PRTIM1) | _BV(PRUSI) | _BV(PRADC);
}

// ===========================================================================
// ONE BUTTON EVENT, START TO FINISH
// ===========================================================================

static void handleButtonEvent() {
  wakeMs = millis();
  startSafetyWatchdog();

  // --- 1. Debounce: is the button really still pressed after 20 ms? ---
  waitMs(DEBOUNCE_MS);
  if (!buttonPressed()) {
    return;  // a glitch or a release: go straight back to sleep
  }

  // --- 2. Short press or long hold? ---
  // Released (HIGH for 20 ms in a row) before 1 s = event 1.
  // Still held at 1 s = event 2 (we don't wait for the release).
  uint8_t event = 2;
  uint32_t releasedSince = 0;
  bool released = false;
  while (millis() - wakeMs < LONG_PRESS_MS) {
    timeIsUp();  // pets the watchdog
    if (!buttonPressed()) {
      if (!released) {
        released = true;
        releasedSince = millis();
      } else if (millis() - releasedSince >= DEBOUNCE_MS) {
        event = 1;
        break;
      }
    } else {
      released = false;
    }
  }

  // Quick blips so you see at once that the press counted:
  // 1 blip = short press, 2 blips = long hold.
  if (ACK_FLASH) {
    flashLed(event, 50, 100);
  }

  // --- 3. Count the event (the 3 copies all share one number) ---
  if (seqCheck != (uint16_t)~seqCounter) seqCounter = 0;  // first run after a new battery
  seqCounter++;
  seqCheck = ~seqCounter;
  const uint16_t seq = seqCounter;

  // --- 4. Module on, wait for a connection ---
  moduleOn();
  const bool connected = waitForConnection();

  // --- 5. Send ---
  if (connected && waitMs(SUBSCRIBE_WAIT_MS)) {
    // Measure the battery now, while the module is drawing current. That is
    // the voltage that matters: a weak cell sags most under load.
    const uint16_t mv = readBatteryMv();

    // Build "B,<event>,<seq>,<mV>\n". utoa() turns a number into text.
    char line[24];
    char num[6];
    char *p = line;
    *p++ = 'B';
    *p++ = ',';
    *p++ = '0' + event;
    *p++ = ',';
    utoa(seq, num, 10);
    for (char *q = num; *q; ) *p++ = *q++;
    *p++ = ',';
    utoa(mv, num, 10);
    for (char *q = num; *q; ) *p++ = *q++;
    *p++ = '\n';
    *p = '\0';

    for (uint8_t i = 0; i < SEND_REPEATS; i++) {
      if (i > 0 && !waitMs(SEND_GAP_MS)) break;
      uartWrite(line);
    }
    waitMs(FLUSH_WAIT_MS);  // let the module push the data out over the air
  }

  // --- 6. Module off, show the result ---
  moduleOff();
  if (!timeIsUp()) {
    flashLed(connected ? 1 : 3);  // 1 flash = sent, 3 flashes = nobody connected
  }

  // --- 7. Ignore the button for 2 s (asleep), then back to the main sleep ---
  lockoutSleep();
}

// ===========================================================================
// setup() and loop()
// ===========================================================================

void setup() {
  OSCCAL += OSCCAL_TRIM;  // optional clock trim, see the settings above
  pinsForSleep();
  ADCSRA = 0;             // ATTinyCore switches the ADC on at start-up; we don't need it
}

void loop() {
  sleepUntilButton();     // most of the battery's life is spent in here
  handleButtonEvent();
}
