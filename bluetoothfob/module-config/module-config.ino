/*
 * module-config — set up and watch a Reyax RYB2340_Lite Bluetooth module
 * with an ESP32 DevKit V1 (Arduino core 3.x).
 *
 * ---------------------------------------------------------------------------
 * WHAT IT DOES
 * ---------------------------------------------------------------------------
 * At every boot it:
 *   1. finds the module's baud rate (tries 115200, 9600, 19200, 38400, 57600),
 *   2. prints a report: firmware version, name, Bluetooth address, baud rate,
 *   3. sets the name and baud rate to the targets below if they differ,
 *      resets the module, checks the new settings, and prints PASS/FAIL.
 *
 * Then it becomes a "logging bridge" between the Serial Monitor and the module:
 *   - whatever you type goes to the module,
 *   - whatever the module sends is printed as  [module] ...  with
 *     invisible bytes shown as hex, e.g. <0D><0A> for CR LF,
 *   - every change on the STATUS pin is printed with a timestamp.
 * Lines starting with "!" are commands for the bridge itself: type !help.
 *
 * Serial Monitor: 115200 baud, line ending "Both NL & CR".
 *
 * ---------------------------------------------------------------------------
 * WIRING
 * ---------------------------------------------------------------------------
 *   RYB2340_Lite        ESP32 DevKit V1
 *   1 VDD       ------  3V3
 *   2 RESET_N   ------  3V3
 *   3 RXD       ------  GPIO17  (Serial2 TX)
 *   4 TXD       ------  GPIO16  (Serial2 RX)
 *   5 STATUS    ------  GPIO4   (HIGH while connected, per datasheet)
 *   6 GND       ------  GND
 */

#include <Arduino.h>

// ===========================================================================
// SETTINGS YOU MIGHT WANT TO CHANGE
// ===========================================================================

// What the module should be set to. The fob firmware expects these.
constexpr char     TARGET_NAME[] = "LLSEND-01";  // max 20 ASCII characters
constexpr uint32_t TARGET_BAUD   = 9600;         // 9600/19200/38400/57600/115200

static_assert(sizeof(TARGET_NAME) - 1 <= 20, "TARGET_NAME: max 20 characters");
static_assert(TARGET_BAUD == 9600 || TARGET_BAUD == 19200 || TARGET_BAUD == 38400 ||
              TARGET_BAUD == 57600 || TARGET_BAUD == 115200,
              "TARGET_BAUD must be 9600, 19200, 38400, 57600 or 115200");

// ===========================================================================
// PINS AND TIMINGS
// ===========================================================================

constexpr int      PIN_MODULE_RX = 16;   // ESP32 receives here  <- module TXD
constexpr int      PIN_MODULE_TX = 17;   // ESP32 sends here     -> module RXD
constexpr int      PIN_STATUS    = 4;    // module STATUS
constexpr uint32_t USB_BAUD      = 115200;

constexpr uint32_t DETECT_TIMEOUT_MS     = 500;   // per baud rate, waiting for +VER
constexpr uint32_t CMD_TIMEOUT_MS        = 1000;  // waiting for a reply to a command
constexpr uint32_t RESET_TIMEOUT_MS      = 1000;  // waiting for +RESET
constexpr uint32_t READY_TIMEOUT_MS      = 3000;  // waiting for +READY after a reset
constexpr uint32_t BOOT_LISTEN_MS        = 1500;  // listen at power-up before talking
constexpr uint32_t PARTIAL_LINE_FLUSH_MS = 50;    // print unfinished module lines after this
constexpr uint32_t USB_LINE_FLUSH_MS     = 50;    // send typed text without newline after this
constexpr uint32_t STATUS_DEBOUNCE_MS    = 5;     // ignore STATUS glitches shorter than this

// Baud rates to try, in this order (115200 is the module's factory default).
constexpr uint32_t BAUD_RATES[] = {115200, 9600, 19200, 38400, 57600};

HardwareSerial &Module = Serial2;

// ===========================================================================
// WHAT WE KNOW ABOUT THE MODULE
// ===========================================================================

uint32_t moduleBaud   = 0;  // the baud Serial2 is set to right now
uint32_t detectedBaud = 0;  // the baud the module answered at (0 = not found)
String   modVersion, modName, modAddr;
uint32_t modIpr = 0;        // what AT+IPR? says

// ===========================================================================
// SMALL HELPERS
// ===========================================================================

// Format a millis() value as "12.345 s".
String timeStr(uint32_t ms) {
  char buf[20];
  snprintf(buf, sizeof(buf), "%lu.%03lu s", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
  return String(buf);
}

// Print bytes so you can see exactly what they are: normal characters as
// they are, everything else as hex in angle brackets, e.g. <0D> for CR.
void printVisible(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    const uint8_t c = data[i];
    if (c >= 0x20 && c < 0x7F) {
      Serial.write(c);
    } else {
      Serial.printf("<%02X>", c);
    }
  }
}

// ===========================================================================
// STATUS PIN MONITOR
// ===========================================================================

int      statusStable = -1;        // last confirmed level (-1 = not read yet)
bool     statusPending = false;    // a change is being debounced
int      statusPendingVal = 0;
uint32_t statusPendingSince = 0;

void printStatusLine(int level, uint32_t atMs) {
  Serial.printf("[status] %s at %s\n",
                level == HIGH ? "HIGH (connected)" : "LOW (not connected)",
                timeStr(atMs).c_str());
}

// Called very often from every loop. Logs each STATUS change once it has
// been stable for STATUS_DEBOUNCE_MS (the time printed is the first edge).
void pollStatus() {
  const int v = digitalRead(PIN_STATUS);
  if (statusStable < 0) {
    statusStable = v;
    printStatusLine(v, millis());
    return;
  }
  if (v == statusStable) {
    statusPending = false;
    return;
  }
  if (!statusPending || v != statusPendingVal) {
    statusPending = true;
    statusPendingVal = v;
    statusPendingSince = millis();
  } else if (millis() - statusPendingSince >= STATUS_DEBOUNCE_MS) {
    statusStable = v;
    statusPending = false;
    printStatusLine(v, statusPendingSince);
  }
}

// ===========================================================================
// READING FROM THE MODULE
// ===========================================================================
//
// Bytes from the module are collected into a line. A line is printed when a
// newline arrives, or when nothing new has come for 50 ms (so text from a
// phone that has no newline still shows up). Every byte is printed: nothing
// the module sends is hidden, even during configuration.

uint8_t  rawLine[256];
size_t   rawLen = 0;
uint32_t lastByteMs = 0;

// Print the collected line. Returns true and fills "clean" with the line's
// readable text (trimmed, without CR/LF) if there is any.
bool emitModuleLine(String &clean) {
  if (rawLen == 0) return false;
  Serial.print("[module] ");
  printVisible(rawLine, rawLen);
  Serial.printf("   (%s)\n", timeStr(lastByteMs).c_str());

  clean = "";
  for (size_t i = 0; i < rawLen; i++) {
    if (rawLine[i] >= 0x20 && rawLine[i] < 0x7F) clean += (char)rawLine[i];
  }
  rawLen = 0;
  clean.trim();
  return clean.length() > 0;
}

// Read what the module has sent. Returns true when a complete line is ready
// (in "line"). Call it again to get the next one.
bool pollModule(String &line) {
  while (Module.available()) {
    const uint8_t c = Module.read();
    lastByteMs = millis();
    rawLine[rawLen++] = c;
    if (c == '\n' || rawLen >= sizeof(rawLine)) {
      if (emitModuleLine(line)) return true;
    }
  }
  if (rawLen > 0 && millis() - lastByteMs >= PARTIAL_LINE_FLUSH_MS) {
    return emitModuleLine(line);
  }
  return false;
}

// Print any half-finished line straight away (used before we send something,
// so the log stays in the right order).
void flushModuleLine() {
  String ignored;
  emitModuleLine(ignored);
}

// ===========================================================================
// TALKING TO THE MODULE
// ===========================================================================

void setModuleBaud(uint32_t baud) {
  Module.flush();             // finish sending at the old speed first
  flushModuleLine();
  Module.updateBaudRate(baud);
  moduleBaud = baud;
}

// Send one AT command, ending with CR LF as the manual requires.
void sendAT(const String &cmd) {
  flushModuleLine();
  Serial.printf("[to module @%lu] %s<0D><0A>\n", (unsigned long)moduleBaud, cmd.c_str());
  Module.print(cmd);
  Module.print("\r\n");
}

// Wait up to timeoutMs for a line starting with "prefix". If "value" is
// given, it gets the rest of the line after the prefix, trimmed (the manual
// shows a space after "=" in some replies). Stops early on an error reply.
bool waitForLine(const char *prefix, uint32_t timeoutMs, String *value = nullptr) {
  const uint32_t start = millis();
  String line;
  while (millis() - start < timeoutMs) {
    pollStatus();
    if (pollModule(line)) {
      if (line.startsWith(prefix)) {
        if (value) {
          *value = line.substring(strlen(prefix));
          value->trim();
        }
        return true;
      }
      if (line.indexOf("ERR") >= 0) return false;  // module said no
      // Anything else was already printed; keep waiting.
    }
    delay(1);
  }
  return false;
}

// Send a command and wait for the reply that starts with "prefix".
bool command(const String &cmd, const char *prefix, String *value = nullptr,
             uint32_t timeoutMs = CMD_TIMEOUT_MS) {
  sendAT(cmd);
  const bool ok = waitForLine(prefix, timeoutMs, value);
  if (!ok) Serial.printf("[bridge] no '%s' reply to %s\n", prefix, cmd.c_str());
  return ok;
}

// AT commands sent while a phone is connected would go to the phone as data.
// So we refuse unless STATUS is LOW, or the user added "force".
bool okToConfigure(bool force) {
  pollStatus();
  if (digitalRead(PIN_STATUS) == HIGH && !force) {
    Serial.println("[bridge] STATUS is HIGH: something seems to be connected.");
    Serial.println("[bridge] AT commands now would be sent to it as data, so I'm skipping this.");
    Serial.println("[bridge] Disconnect first, or add 'force' (e.g. !report force, !config force).");
    return false;
  }
  return true;
}

// ===========================================================================
// STEP 1: FIND THE BAUD RATE
// ===========================================================================

// Try each baud rate: send AT+VER? and wait 500 ms for +VER=. "preferred" is
// tried first (0 = none). Returns the baud that worked, or 0.
uint32_t detectBaud(uint32_t preferred = 0) {
  Serial.println();
  Serial.println("===== Step 1: finding the module's baud rate =====");

  uint32_t order[1 + sizeof(BAUD_RATES) / sizeof(BAUD_RATES[0])];
  size_t n = 0;
  if (preferred) order[n++] = preferred;
  for (uint32_t b : BAUD_RATES) {
    if (b != preferred) order[n++] = b;
  }

  for (size_t i = 0; i < n; i++) {
    setModuleBaud(order[i]);
    delay(20);
    while (Module.available()) Module.read();  // drop leftovers from the old speed
    rawLen = 0;
    sendAT("AT+VER?");
    String ver;
    if (waitForLine("+VER=", DETECT_TIMEOUT_MS, &ver)) {
      modVersion = ver;
      detectedBaud = order[i];
      Serial.printf("[bridge] module answers at %lu baud\n", (unsigned long)detectedBaud);
      return detectedBaud;
    }
    Serial.printf("[bridge] no answer at %lu baud\n", (unsigned long)order[i]);
  }

  detectedBaud = 0;
  Serial.println("[bridge] FAIL: the module did not answer at any baud rate.");
  Serial.println("[bridge] Check: VDD and RESET_N to 3V3, GND, module TXD->GPIO16,");
  Serial.println("[bridge] module RXD->GPIO17 (TX and RX crossed over), and that no phone is connected.");
  setModuleBaud(115200);  // factory default, for typing commands by hand
  return 0;
}

// ===========================================================================
// STEP 2: REPORT
// ===========================================================================

void queryNameAndBaud() {
  modName = "";
  modIpr = 0;
  String v;
  if (command("AT+NAME?", "+NAME=", &v)) modName = v;
  if (command("AT+IPR?", "+IPR=", &v)) modIpr = v.toInt();
}

bool runReport(bool force) {
  if (!okToConfigure(force)) return false;
  if (!detectBaud(detectedBaud)) return false;

  Serial.println();
  Serial.println("===== Step 2: module report =====");
  queryNameAndBaud();
  modAddr = "";
  String v;
  if (command("AT+ADDR?", "+ADDR=", &v)) modAddr = v;

  Serial.println();
  Serial.println("  ------------------------------------------");
  Serial.printf("  Version  : %s\n", modVersion.c_str());
  Serial.printf("  Name     : %s\n", modName.length() ? modName.c_str() : "(no reply)");
  Serial.printf("  Address  : %s\n", modAddr.length() ? modAddr.c_str() : "(no reply)");
  Serial.printf("  Baud     : %lu (answers at)   AT+IPR? says: %s\n",
                (unsigned long)detectedBaud,
                modIpr ? String(modIpr).c_str() : "(no reply)");
  Serial.println("  ------------------------------------------");
  return true;
}

// ===========================================================================
// STEP 3: CONFIGURE AND VERIFY
// ===========================================================================

bool runConfig(bool force, bool freshReport) {
  if (!okToConfigure(force)) return false;

  // Make sure our information is up to date (unless step 2 just ran).
  if (!freshReport) {
    if (!detectBaud(detectedBaud)) return false;
    queryNameAndBaud();
  }

  Serial.println();
  Serial.println("===== Step 3: configuration =====");

  bool changed = false;
  bool nameCmdOk = true, baudCmdOk = true;

  if (modName != TARGET_NAME) {
    Serial.printf("[bridge] name is '%s', want '%s': setting it\n", modName.c_str(), TARGET_NAME);
    nameCmdOk = command(String("AT+NAME=") + TARGET_NAME, "+OK");
    changed |= nameCmdOk;
  } else {
    Serial.printf("[bridge] name is already '%s'\n", TARGET_NAME);
  }

  if (detectedBaud != TARGET_BAUD || modIpr != TARGET_BAUD) {
    Serial.printf("[bridge] baud is %lu, want %lu: setting it\n",
                  (unsigned long)detectedBaud, (unsigned long)TARGET_BAUD);
    baudCmdOk = command(String("AT+IPR=") + TARGET_BAUD, "+OK");
    changed |= baudCmdOk;
  } else {
    Serial.printf("[bridge] baud is already %lu\n", (unsigned long)TARGET_BAUD);
  }

  bool sawReady = true;
  if (changed) {
    // New settings only take effect after a reset.
    Serial.println("[bridge] resetting the module so the new settings take effect");
    command("AT+RESET", "+RESET", nullptr, RESET_TIMEOUT_MS);
    // The module restarts at its NEW baud, so listen for +READY at that speed.
    setModuleBaud(baudCmdOk ? TARGET_BAUD : detectedBaud);
    sawReady = waitForLine("+READY", READY_TIMEOUT_MS);
    Serial.printf("[bridge] +READY %s at %lu baud\n", sawReady ? "received" : "NOT seen",
                  (unsigned long)moduleBaud);

    // Verify: find the baud again (target first), then read the settings back.
    if (detectBaud(TARGET_BAUD)) queryNameAndBaud();
  }

  // ----- Summary -----
  const bool namePass = (modName == TARGET_NAME);
  const bool baudPass = (detectedBaud == TARGET_BAUD && modIpr == TARGET_BAUD);

  Serial.println();
  Serial.println("  ========== Configuration summary ==========");
  if (namePass) {
    Serial.printf("  Name : PASS  (%s)\n", modName.c_str());
  } else {
    Serial.printf("  Name : FAIL  (want '%s', module says '%s'%s)\n", TARGET_NAME, modName.c_str(),
                  nameCmdOk ? "" : ", AT+NAME= was not accepted");
  }
  if (baudPass) {
    Serial.printf("  Baud : PASS  (%lu: answers at it, AT+IPR? agrees)\n", (unsigned long)TARGET_BAUD);
  } else {
    Serial.printf("  Baud : FAIL  (want %lu, answers at %lu, AT+IPR? says %lu%s)\n",
                  (unsigned long)TARGET_BAUD, (unsigned long)detectedBaud, (unsigned long)modIpr,
                  baudCmdOk ? "" : ", AT+IPR= was not accepted");
  }
  if (changed) {
    Serial.printf("  Reset: %s\n", sawReady ? "+READY seen" : "+READY not seen (see the log above)");
  } else {
    Serial.println("  Reset: not needed, nothing changed");
  }
  Serial.printf("  Overall: %s\n", (namePass && baudPass) ? "PASS" : "FAIL");
  Serial.println("  ===========================================");
  return namePass && baudPass;
}

// ===========================================================================
// BRIDGE COMMANDS (lines typed in the Serial Monitor that start with "!")
// ===========================================================================

void printHelp() {
  Serial.println();
  Serial.println("Bridge mode: whatever you type is sent to the module.");
  Serial.println("Serial Monitor: 115200 baud, line ending \"Both NL & CR\".");
  Serial.println("Commands for the bridge itself:");
  Serial.println("  !report        find the baud and print version/name/address/baud (steps 1-2)");
  Serial.println("  !config        set name and baud if needed, reset, verify (step 3)");
  Serial.println("  !ping          send \"PING <millis>\\n\" to the module (shows on a connected phone)");
  Serial.println("  !help          this list");
  Serial.println("  add 'force' to !report / !config to run them even while STATUS is HIGH");
  Serial.println();
}

void handleBridgeCommand(String cmd) {
  cmd.toLowerCase();
  const bool force = cmd.endsWith(" force");
  if (force) cmd = cmd.substring(0, cmd.length() - 6);
  cmd.trim();

  if (cmd == "!report") {
    runReport(force);
  } else if (cmd == "!config") {
    runConfig(force, false);
  } else if (cmd == "!ping") {
    char msg[32];
    snprintf(msg, sizeof(msg), "PING %lu\n", (unsigned long)millis());
    if (digitalRead(PIN_STATUS) == LOW) {
      Serial.println("[bridge] note: STATUS is LOW, so nothing seems connected. Sending anyway.");
    }
    flushModuleLine();
    Serial.printf("[to module @%lu] ", (unsigned long)moduleBaud);
    printVisible((const uint8_t *)msg, strlen(msg));
    Serial.println();
    Module.print(msg);
  } else if (cmd == "!help") {
    printHelp();
  } else {
    Serial.printf("[bridge] unknown command '%s'. Type !help\n", cmd.c_str());
  }
}

// ===========================================================================
// TYPED INPUT (USB serial -> module)
// ===========================================================================

String   usbLine;
uint32_t usbLastByteMs = 0;

void handleUsbLine(const String &raw) {
  String trimmed = raw;
  trimmed.trim();
  if (trimmed.length() == 0 && raw.length() == 0) return;

  if (trimmed.startsWith("!")) {
    handleBridgeCommand(trimmed);
    return;
  }
  // Not a bridge command: pass it to the module exactly as typed
  // (including the CR LF the Serial Monitor adds).
  flushModuleLine();
  Serial.printf("[to module @%lu] ", (unsigned long)moduleBaud);
  printVisible((const uint8_t *)raw.c_str(), raw.length());
  Serial.println();
  Module.print(raw);
}

void pollUsb() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    usbLine += c;
    usbLastByteMs = millis();
    if (c == '\n') {
      handleUsbLine(usbLine);
      usbLine = "";
    }
  }
  // Text without a newline (line ending "No line ending"): send it after a pause.
  if (usbLine.length() && millis() - usbLastByteMs >= USB_LINE_FLUSH_MS) {
    handleUsbLine(usbLine);
    usbLine = "";
  }
}

// ===========================================================================
// setup() and loop()
// ===========================================================================

void setup() {
  Serial.begin(USB_BAUD);
  pinMode(PIN_STATUS, INPUT_PULLDOWN);  // reads LOW if the STATUS wire is missing
  Module.setRxBufferSize(1024);
  Module.begin(TARGET_BAUD, SERIAL_8N1, PIN_MODULE_RX, PIN_MODULE_TX);
  moduleBaud = TARGET_BAUD;

  Serial.println();
  Serial.println("=================================================");
  Serial.println(" RYB2340_Lite configurator and logging bridge");
  Serial.printf(" target name: %s   target baud: %lu\n", TARGET_NAME, (unsigned long)TARGET_BAUD);
  Serial.println("=================================================");

  // If the module was powered up together with the ESP32, it is booting now.
  // Listen for a moment (at the target baud) so you can see what it prints.
  Serial.printf("[bridge] listening %lu ms at %lu baud for start-up messages...\n",
                (unsigned long)BOOT_LISTEN_MS, (unsigned long)moduleBaud);
  const uint32_t start = millis();
  String line;
  while (millis() - start < BOOT_LISTEN_MS) {
    pollStatus();
    pollModule(line);
    delay(1);
  }
  flushModuleLine();

  // Steps 1-3 on every boot, so a power cycle shows whether settings survived.
  if (runReport(false)) {
    runConfig(false, true);
  }
  printHelp();
  Serial.println("[bridge] bridge mode running");
}

void loop() {
  String line;
  pollStatus();
  pollModule(line);  // prints everything the module sends
  pollUsb();
}
