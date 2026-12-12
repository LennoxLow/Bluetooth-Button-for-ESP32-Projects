/*
 * esp32-isp — turn an ESP32 DevKit V1 (ESP32-WROOM-32) into an
 * "Arduino as ISP" programmer for the ATtiny85.
 *
 * ---------------------------------------------------------------------------
 * WHAT IS THIS?
 * ---------------------------------------------------------------------------
 * A normal Arduino board has a bootloader, so you can upload over USB. A bare
 * ATtiny85 has no USB and no bootloader. It is programmed through its SPI pins
 * (MOSI, MISO, SCK) while its RESET pin is held LOW. This is called In-System
 * Programming, or ISP.
 *
 * This sketch makes the ESP32 sit in the middle:
 *
 *   Arduino IDE / avrdude  --USB serial, 19200 baud-->  ESP32  --ISP pins-->  ATtiny85
 *
 * The PC talks to the ESP32 with the same "STK500 version 1" protocol as the
 * official ArduinoISP example sketch. The Arduino IDE calls this programmer
 * "Arduino as ISP" (avrdude calls it "stk500v1"). The ESP32 turns each command
 * into ISP bit patterns on its GPIO pins.
 *
 * This is a port of the official ArduinoISP example
 * (Copyright (c) 2008-2011 Randall Bohn, BSD license; later contributions from
 * the Arduino project) to the ESP32 Arduino core 3.x. The protocol handling is
 * unchanged. The changes are:
 *   - Bit-banged SPI on fixed ESP32 pins, with one constant for the speed.
 *   - All three status LEDs merged into the single onboard LED (GPIO2).
 *   - The startup LED animation removed, so the ESP32 is ready for avrdude as
 *     soon as possible after the auto-reset that happens when the port opens.
 *   - Pins set to a known state before use (core 3.x ignores digitalWrite()
 *     on a pin that pinMode() has not set up yet).
 *   - RESET, MOSI and SCK released (made inputs) whenever we are not
 *     programming, so the ATtiny can run its new program while still wired up.
 *   - The "programming enable" echo is checked and retried, and a
 *     non-responding target is shown on the status LED.
 *
 * ---------------------------------------------------------------------------
 * WIRING (ESP32 DevKit V1  ->  ATtiny85 DIP-8)
 * ---------------------------------------------------------------------------
 *   GPIO23 -> pin 5 (PB0, MOSI)
 *   GPIO19 <- pin 6 (PB1, MISO)
 *   GPIO18 -> pin 7 (PB2, SCK)
 *   GPIO4  -> pin 1 (RESET)
 *   3V3    -> pin 8 (VCC)      plus a 100 nF capacitor between pins 8 and 4
 *   GND    -> pin 4 (GND)
 * Everything runs at 3.3 V. Never connect the ATtiny to 5 V while it is wired
 * to the ESP32: ESP32 pins are NOT 5 V tolerant.
 *
 * Status LED (onboard blue LED, GPIO2):
 *   slow double blink ("heartbeat")  = idle, waiting for the PC
 *   solid on                         = programming the ATtiny right now
 *   fast blink                       = something went wrong (see README)
 */

#include <Arduino.h>

// ===========================================================================
// SETTINGS YOU MIGHT WANT TO CHANGE
// ===========================================================================

// ISP clock speed. This is the ONE constant that sets the SPI speed.
//
// It is half of one SCK clock period, in microseconds. The SCK line stays HIGH
// for this long, then LOW for this long.
//
// Rule from the AVR datasheet: the ISP clock must be at most 1/6 of the
// target's CPU clock. A fresh ATtiny85 runs at 1 MHz (8 MHz internal
// oscillator divided by 8, the factory setting), so the ISP clock must be
// at most 166 kHz.
//
//   5 us -> 10 us period -> at most 100 kHz (a little less in practice,
//           because digitalWrite() itself takes time). Safe for 1 MHz targets.
//  50 us -> about 10 kHz. Try this if a chip only answers sometimes.
//  Targets on the 128 kHz watchdog clock need an ISP clock of 21 kHz or less,
//  so use 25 us or more for those.
const uint32_t ISP_SCK_HALF_PERIOD_US = 5;

// ESP32 pins. These match the wiring above.
const uint8_t PIN_ISP_MOSI   = 23;  // to ATtiny pin 5 (PB0)
const uint8_t PIN_ISP_MISO   = 19;  // to ATtiny pin 6 (PB1)
const uint8_t PIN_ISP_SCK    = 18;  // to ATtiny pin 7 (PB2)
const uint8_t PIN_ISP_RESET  = 4;   // to ATtiny pin 1 (RESET). Not GPIO5: that is a strapping pin.
const uint8_t PIN_STATUS_LED = 2;   // onboard LED on DevKit V1 boards (HIGH = on)

// Serial speed. It must match what the Arduino IDE uses for "Arduino as ISP"
// (avrdude -b 19200). Do not change it unless you also change avrdude's -b.
const uint32_t BAUDRATE = 19200;

// ===========================================================================
// STK500v1 protocol constants (unchanged from ArduinoISP)
// ===========================================================================

#define HWVER 2
#define SWMAJ 1
#define SWMIN 18

#define STK_OK      0x10
#define STK_FAILED  0x11
#define STK_UNKNOWN 0x12
#define STK_INSYNC  0x14
#define STK_NOSYNC  0x15
#define CRC_EOP     0x20  // "end of packet" marker sent by avrdude (an ASCII space)

// After a flash page is written, the AVR needs time to burn it in
// (4.5 ms on the ATtiny85). ArduinoISP waits 30 ms. We keep that.
#define PAGE_WRITE_DELAY_MS   30
// Each EEPROM byte takes up to 4 ms (ATtiny85). ArduinoISP waits 45 ms. We keep that.
#define EEPROM_WRITE_DELAY_MS 45

// ===========================================================================
// Bit-banged SPI
// ===========================================================================
//
// We "wiggle" the pins in software instead of using the ESP32's hardware SPI
// peripheral. That keeps the timing simple and slow, and lets us release the
// pins completely between programming sessions.
//
// SPI mode 0, most significant bit first. This is what the AVR expects.
class BitBangedSPI {
 public:
  void begin() {
    // Set the level first, then switch to output, so there is no glitch.
    digitalWrite(PIN_ISP_SCK, LOW);
    digitalWrite(PIN_ISP_MOSI, LOW);
    pinMode(PIN_ISP_SCK, OUTPUT);
    pinMode(PIN_ISP_MOSI, OUTPUT);
    pinMode(PIN_ISP_MISO, INPUT);
  }

  uint8_t transfer(uint8_t b) {
    for (uint8_t i = 0; i < 8; ++i) {
      digitalWrite(PIN_ISP_MOSI, (b & 0x80) ? HIGH : LOW);  // put our bit on MOSI
      digitalWrite(PIN_ISP_SCK, HIGH);                      // target reads it on this rising edge
      delayMicroseconds(ISP_SCK_HALF_PERIOD_US);
      b = (b << 1) | (digitalRead(PIN_ISP_MISO) ? 1 : 0);  // read the target's bit
      digitalWrite(PIN_ISP_SCK, LOW);
      delayMicroseconds(ISP_SCK_HALF_PERIOD_US);
    }
    return b;
  }
};

// Named "isp" rather than "SPI" so it cannot clash with the ESP32 SPI library.
static BitBangedSPI isp;

// ===========================================================================
// Programmer state (unchanged from ArduinoISP, except where noted)
// ===========================================================================

int ISPError = 0;            // protocol errors since the last sync
bool pmode = false;          // true while the target is held in programming mode
bool targetNoAnswer = false; // NEW: last "programming enable" got no echo from the target
unsigned int here;           // current address (in 16-bit words), set by the 'U' command
uint8_t buff[256];           // one block of data from avrdude

#define beget16(addr) (*(addr) * 256 + *((addr) + 1))

typedef struct param {
  uint8_t devicecode;
  uint8_t revision;
  uint8_t progtype;
  uint8_t parmode;
  uint8_t polling;
  uint8_t selftimed;
  uint8_t lockbytes;
  uint8_t fusebytes;
  uint8_t flashpoll;
  uint16_t eeprompoll;
  uint16_t pagesize;
  uint16_t eepromsize;
  uint32_t flashsize;
} parameter;

parameter param;
static bool rst_active_high = false;  // AVRs use active-LOW reset. Only AT89S chips differ.

// ===========================================================================
// Status LED (replaces ArduinoISP's three LEDs)
// ===========================================================================
//
// It does not use delay(), so it never slows down the serial protocol.
void updateStatusLed() {
  const uint32_t now = millis();
  bool on;

  if (pmode) {
    on = true;                                 // programming: solid on
  } else if (ISPError || targetNoAnswer) {
    on = (now / 50) % 2;                       // error: 10 Hz blink
  } else {
    // Idle heartbeat: two short blinks every 1.5 s ("lub-dub").
    const uint32_t t = now % 1500;
    on = (t < 60) || (t >= 200 && t < 260);
  }
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
}

// ===========================================================================
// Target reset and programming mode
// ===========================================================================

// reset == true  -> hold the target in reset (RESET pin LOW for AVRs)
// reset == false -> RESET pin HIGH
void reset_target(bool reset) {
  digitalWrite(PIN_ISP_RESET,
               ((reset && rst_active_high) || (!reset && !rst_active_high)) ? HIGH : LOW);
}

// Let go of every line to the target. The pins become inputs (high impedance),
// so the ATtiny's own internal pull-up keeps RESET high and its program runs.
// Its PB0/PB2 pins are free to use as normal I/O.
void release_target() {
  pinMode(PIN_ISP_MOSI, INPUT);
  pinMode(PIN_ISP_SCK, INPUT);
  pinMode(PIN_ISP_MISO, INPUT);
  pinMode(PIN_ISP_RESET, INPUT);
}

uint8_t spi_transaction(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
  isp.transfer(a);
  isp.transfer(b);
  isp.transfer(c);
  return isp.transfer(d);
}

void start_pmode() {
  // See the AVR datasheet, chapter "Serial Programming Algorithm".

  // Hold the target in reset *before* driving SCK and MOSI.
  reset_target(true);
  pinMode(PIN_ISP_RESET, OUTPUT);
  isp.begin();

  // SCK must be LOW while reset is applied.
  digitalWrite(PIN_ISP_SCK, LOW);
  delay(20);

  // Try up to 3 times. The datasheet says: if the target does not echo the
  // second byte (0x53) back, give RESET a positive pulse and try again.
  targetNoAnswer = true;
  for (uint8_t attempt = 0; attempt < 3 && targetNoAnswer; ++attempt) {
    // Pulse RESET: at least 2 target clock cycles. 100 us is plenty.
    reset_target(false);
    delayMicroseconds(100);
    reset_target(true);

    delay(50);  // datasheet: wait at least 20 ms before "programming enable"

    // "Programming Enable" = 0xAC 0x53 0x00 0x00.
    // A target that is listening sends 0x53 back during the third byte.
    isp.transfer(0xAC);
    isp.transfer(0x53);
    const uint8_t echo = isp.transfer(0x00);
    isp.transfer(0x00);
    targetNoAnswer = (echo != 0x53);
  }

  // Like ArduinoISP, we enter programming mode even if the target did not
  // answer. avrdude then reads the signature and prints a clear error
  // (0x000000 or 0xffffff). The fast-blinking LED tells you the same thing.
  pmode = true;
}

void end_pmode() {
  // We are about to let the target run, so stop driving its pins first.
  pinMode(PIN_ISP_MOSI, INPUT);
  pinMode(PIN_ISP_SCK, INPUT);
  reset_target(false);
  pinMode(PIN_ISP_RESET, INPUT);  // release RESET completely
  pmode = false;
}

// ===========================================================================
// Serial helpers (unchanged from ArduinoISP)
// ===========================================================================

uint8_t getch() {
  // Wait for the next byte from avrdude. Keep the LED animating meanwhile.
  while (!Serial.available()) {
    updateStatusLed();
    yield();
  }
  return Serial.read();
}

void fill(int n) {
  for (int x = 0; x < n; x++) {
    buff[x] = getch();
  }
}

void empty_reply() {
  if (CRC_EOP == getch()) {
    Serial.write(STK_INSYNC);
    Serial.write(STK_OK);
  } else {
    ISPError++;
    Serial.write(STK_NOSYNC);
  }
}

void breply(uint8_t b) {
  if (CRC_EOP == getch()) {
    Serial.write(STK_INSYNC);
    Serial.write(b);
    Serial.write(STK_OK);
  } else {
    ISPError++;
    Serial.write(STK_NOSYNC);
  }
}

// ===========================================================================
// STK500v1 commands (unchanged from ArduinoISP)
// ===========================================================================

void get_version(uint8_t c) {
  switch (c) {
    case 0x80: breply(HWVER); break;
    case 0x81: breply(SWMAJ); break;
    case 0x82: breply(SWMIN); break;
    case 0x93: breply('S'); break;  // serial programmer
    default:   breply(0);
  }
}

void set_parameters() {
  // Called after the 20-byte parameter packet has been read into buff[].
  param.devicecode = buff[0];
  param.revision   = buff[1];
  param.progtype   = buff[2];
  param.parmode    = buff[3];
  param.polling    = buff[4];
  param.selftimed  = buff[5];
  param.lockbytes  = buff[6];
  param.fusebytes  = buff[7];
  param.flashpoll  = buff[8];
  // buff[9] is ignored (same as buff[8])
  // The next values are 16 bits, big endian.
  param.eeprompoll = beget16(&buff[10]);
  param.pagesize   = beget16(&buff[12]);
  param.eepromsize = beget16(&buff[14]);
  // 32-bit flash size, big endian.
  param.flashsize = ((uint32_t)buff[16] << 24) | ((uint32_t)buff[17] << 16) |
                    ((uint32_t)buff[18] << 8) | (uint32_t)buff[19];

  // AVR devices have active-low reset. AT89Sx chips are active high.
  rst_active_high = (param.devicecode >= 0xe0);
}

// The "universal" command sends 4 raw ISP bytes. avrdude uses it for chip
// erase, reading and writing fuses and lock bits, and reading calibration.
void universal() {
  fill(4);
  const uint8_t ch = spi_transaction(buff[0], buff[1], buff[2], buff[3]);
  breply(ch);
}

// Load one byte into the target's page buffer.
// hilo: 0 = low byte of the word, 1 = high byte.
void flash(uint8_t hilo, unsigned int addr, uint8_t data) {
  spi_transaction(0x40 + 8 * hilo, (addr >> 8) & 0xFF, addr & 0xFF, data);
}

// Tell the target to burn the loaded page buffer into flash.
void commit(unsigned int addr) {
  spi_transaction(0x4C, (addr >> 8) & 0xFF, addr & 0xFF, 0);
  // ArduinoISP gets this delay from its LED flicker. We keep it on purpose:
  // it is also the wait while the target finishes writing the page.
  delay(PAGE_WRITE_DELAY_MS);
}

// Page start address (in words) for the current address "here".
// pagesize is in bytes, and "here" counts words (2 bytes).
unsigned int current_page() {
  if (param.pagesize == 32)  return here & 0xFFFFFFF0;
  if (param.pagesize == 64)  return here & 0xFFFFFFE0;  // ATtiny85
  if (param.pagesize == 128) return here & 0xFFFFFFC0;
  if (param.pagesize == 256) return here & 0xFFFFFF80;
  return here;
}

uint8_t write_flash_pages(int length) {
  int x = 0;
  unsigned int page = current_page();
  while (x < length) {
    if (page != current_page()) {
      commit(page);
      page = current_page();
    }
    flash(LOW, here, buff[x++]);
    flash(HIGH, here, buff[x++]);
    here++;
  }
  commit(page);
  return STK_OK;
}

void write_flash(int length) {
  fill(length);
  if (CRC_EOP == getch()) {
    Serial.write(STK_INSYNC);
    Serial.write(write_flash_pages(length));
  } else {
    ISPError++;
    Serial.write(STK_NOSYNC);
  }
}

// Write (length) EEPROM bytes. (start) is a byte address.
uint8_t write_eeprom_chunk(unsigned int start, unsigned int length) {
  // Byte by byte. Slow, but simple and the same as ArduinoISP.
  fill(length);
  for (unsigned int x = 0; x < length; x++) {
    const unsigned int addr = start + x;
    spi_transaction(0xC0, (addr >> 8) & 0xFF, addr & 0xFF, buff[x]);
    delay(EEPROM_WRITE_DELAY_MS);
  }
  return STK_OK;
}

#define EECHUNK (32)
uint8_t write_eeprom(unsigned int length) {
  // "here" is a word address. EEPROM uses byte addresses.
  unsigned int start = here * 2;
  unsigned int remaining = length;
  if (length > param.eepromsize) {
    ISPError++;
    return STK_FAILED;
  }
  while (remaining > EECHUNK) {
    write_eeprom_chunk(start, EECHUNK);
    start += EECHUNK;
    remaining -= EECHUNK;
  }
  write_eeprom_chunk(start, remaining);
  return STK_OK;
}

void program_page() {
  uint8_t result = STK_FAILED;
  unsigned int length = 256 * getch();
  length += getch();
  const uint8_t memtype = getch();

  if (memtype == 'F') {  // flash memory at "here", (length) bytes
    write_flash(length);
    return;
  }
  if (memtype == 'E') {  // EEPROM
    result = write_eeprom(length);
    if (CRC_EOP == getch()) {
      Serial.write(STK_INSYNC);
      Serial.write(result);
    } else {
      ISPError++;
      Serial.write(STK_NOSYNC);
    }
    return;
  }
  Serial.write(STK_FAILED);
}

uint8_t flash_read(uint8_t hilo, unsigned int addr) {
  return spi_transaction(0x20 + hilo * 8, (addr >> 8) & 0xFF, addr & 0xFF, 0);
}

uint8_t flash_read_page(int length) {
  for (int x = 0; x < length; x += 2) {
    Serial.write(flash_read(LOW, here));
    Serial.write(flash_read(HIGH, here));
    here++;
  }
  return STK_OK;
}

uint8_t eeprom_read_page(int length) {
  // "here" is a word address again.
  const int start = here * 2;
  for (int x = 0; x < length; x++) {
    const int addr = start + x;
    Serial.write(spi_transaction(0xA0, (addr >> 8) & 0xFF, addr & 0xFF, 0xFF));
  }
  return STK_OK;
}

void read_page() {
  uint8_t result = STK_FAILED;
  int length = 256 * getch();
  length += getch();
  const uint8_t memtype = getch();
  if (CRC_EOP != getch()) {
    ISPError++;
    Serial.write(STK_NOSYNC);
    return;
  }
  Serial.write(STK_INSYNC);
  if (memtype == 'F') result = flash_read_page(length);
  if (memtype == 'E') result = eeprom_read_page(length);
  Serial.write(result);
}

// The signature is 3 bytes that identify the chip. ATtiny85 = 0x1E 0x93 0x0B.
void read_signature() {
  if (CRC_EOP != getch()) {
    ISPError++;
    Serial.write(STK_NOSYNC);
    return;
  }
  Serial.write(STK_INSYNC);
  Serial.write(spi_transaction(0x30, 0x00, 0x00, 0x00));
  Serial.write(spi_transaction(0x30, 0x00, 0x01, 0x00));
  Serial.write(spi_transaction(0x30, 0x00, 0x02, 0x00));
  Serial.write(STK_OK);
}

// Read one command from avrdude and carry it out.
void avrisp() {
  const uint8_t ch = getch();
  switch (ch) {
    case '0':  // get sync / sign on. avrdude sends this first.
      ISPError = 0;
      targetNoAnswer = false;  // new session: forget the old error
      empty_reply();
      break;
    case '1':
      if (getch() == CRC_EOP) {
        Serial.write(STK_INSYNC);
        Serial.print("AVR ISP");
        Serial.write(STK_OK);
      } else {
        ISPError++;
        Serial.write(STK_NOSYNC);
      }
      break;
    case 'A':  // get parameter (version numbers)
      get_version(getch());
      break;
    case 'B':  // set device parameters
      fill(20);
      set_parameters();
      empty_reply();
      break;
    case 'E':  // extended parameters, ignored
      fill(5);
      empty_reply();
      break;
    case 'P':  // enter programming mode
      if (!pmode) start_pmode();
      empty_reply();
      break;
    case 'U':  // set address (in words)
      here = getch();
      here += 256 * getch();
      empty_reply();
      break;

    case 0x60:  // STK_PROG_FLASH
      getch();  // low addr
      getch();  // high addr
      empty_reply();
      break;
    case 0x61:  // STK_PROG_DATA
      getch();  // data
      empty_reply();
      break;

    case 0x64:  // STK_PROG_PAGE ('d')
      program_page();
      break;

    case 0x74:  // STK_READ_PAGE ('t')
      read_page();
      break;

    case 'V':  // 0x56, universal command (chip erase, fuses, lock bits)
      universal();
      break;
    case 'Q':  // 0x51, leave programming mode: the target starts running
      ISPError = 0;
      end_pmode();
      empty_reply();
      break;

    case 0x75:  // STK_READ_SIGN ('u')
      read_signature();
      break;

    // We expected a command, not CRC_EOP.
    // This is how we get back in sync.
    case CRC_EOP:
      ISPError++;
      Serial.write(STK_NOSYNC);
      break;

    // Anything else: return STK_UNKNOWN.
    default:
      ISPError++;
      if (CRC_EOP == getch()) {
        Serial.write(STK_UNKNOWN);
      } else {
        Serial.write(STK_NOSYNC);
      }
  }
}

// ===========================================================================
// setup() and loop()
// ===========================================================================

void setup() {
  // Speed matters here. Opening the serial port resets the ESP32 (DevKit
  // auto-reset circuit), and avrdude starts sending sync requests at once.
  // So there are no delays and no startup animation, just the bare minimum.

  // Release the target right away. pinMode() also registers the pins with
  // the ESP32 core, so later digitalWrite() calls (before OUTPUT) take effect.
  release_target();

  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  // A bigger receive buffer than the default 256 bytes, so a full page plus
  // its command header always fits. Must be set before Serial.begin().
  Serial.setRxBufferSize(1024);
  Serial.begin(BAUDRATE);
}

void loop() {
  updateStatusLed();
  if (Serial.available()) {
    avrisp();
  }
}
