// =============================================================================
// hub.ino - ESP32 hub for the LLSEND coin-cell Bluetooth fob
// =============================================================================
//
// The fob (ATtiny85 + Reyax RYB2340_Lite) sleeps until its button is pressed.
// Then it powers the Bluetooth module, which advertises as "LLSEND-01" for up
// to about 15 s. This hub:
//
//   1. scans all the time for a device called FOB_NAME,
//   2. connects as soon as it sees it,
//   3. turns on notifications on the module's data characteristic (the fob
//      waits 1.5 s after the connection for this, then sends),
//   4. reads the fob's message lines:   B,<event>,<seq>,<battery mV>\n
//        event 1 = short press, event 2 = long press (1 s or more)
//        seq     = counts up by one on each press (so repeats can be dropped)
//   5. calls onFobEvent() once per press (put your own action there), and
//   6. hangs up straight away and goes back to scanning.
//
// The fob sends each message 3 times. The hub keeps the first and hangs up,
// so it is ready for the next press at once. (With HANG_UP_AFTER_EVENT set to
// false it stays connected, logs the other copies as "repeat", and waits for
// the fob to switch the module off; noticing that takes about 6 s.)
//
// The board's blue LED (GPIO2) blinks once for a short press and twice for a
// long press.
//
// Board: ESP32 Dev Module (DevKit V1), Arduino-ESP32 core 3.x.
// Serial Monitor: 115200 baud.
// =============================================================================

#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEAdvertisedDevice.h>

// ----------------------------- settings --------------------------------------

// The fob's Bluetooth name (set with the module-config sketch).
static const char *FOB_NAME = "LLSEND-01";

// The module's Bluetooth address (from AT+ADDR?). The hub also accepts the
// fob by this, in case an advert arrives without the name. Set it to "" to
// match by name only.
static const char *FOB_ADDRESS = "7c:72:e7:a0:97:49";

// Hang up as soon as an event has arrived (see the top of this file).
static const bool HANG_UP_AFTER_EVENT = true;
// After hanging up, ignore the fob for this long. The module keeps
// advertising for a moment until the fob switches it off, and the hub must
// not reconnect to it. The fob can't send a new press sooner than about 3 s
// later anyway (sending, result flash, 2 s lockout).
static const uint32_t IGNORE_AFTER_HANG_UP_MS = 2500;

// Troubleshooting: true logs every device the scan hears (once each), a
// "scanning..." line every 10 s, and the size of every notification.
static const bool VERBOSE = false;

// Troubleshooting: connect the fob's TX (ATtiny pin 6) to this ESP32 pin, plus
// fob GND to ESP32 GND, and the hub prints what the fob sends on the wire as
// "[wire]" lines. Shows whether the fob's serial output is correct,
// separately from Bluetooth (this found the fob running 8x too slow, with
// the factory clock fuse). -1 = off; 16 = GPIO16.
static const int WIRE_SNIFF_RX_PIN = -1;
static const uint32_t WIRE_SNIFF_BAUD = 9600;

// The Reyax module's data service. The characteristic with the "notify"
// property inside it carries what the fob sends.
static BLEUUID FOB_SERVICE_UUID("f000c0c0-0451-4000-b000-000000000000");

// The fob waits this long after the connection before sending. The hub must
// have notifications turned on by then; it warns if it got close.
static const uint32_t FOB_SUBSCRIBE_WAIT_MS = 1500;

// Warn about a weak battery below this. The ATtiny85 is only specified down
// to 2.7 V at 8 MHz.
static const uint16_t LOW_BATTERY_MV = 2700;

static const int LED_PIN = 2;  // DevKit V1 on-board LED

// ----------------------------- your action -----------------------------------

// Called once per button press. Put what the hub should do here: switch a
// relay, send a web request, and so on. Keep it quick, or the hub may miss
// the next press while it is busy.
static void onFobEvent(unsigned event, unsigned seq, unsigned batteryMv) {
  (void)seq;
  (void)batteryMv;
  int blinks = (event == 2) ? 2 : 1;
  for (int i = 0; i < blinks; i++) {
    digitalWrite(LED_PIN, HIGH);
    delay(80);
    digitalWrite(LED_PIN, LOW);
    delay(120);
  }
}

// ----------------------------- shared state ----------------------------------
// The Bluetooth stack runs its callbacks in its own task. They only set these
// variables; loop() does the actual work.

static volatile bool fobFound = false;      // scan saw the fob
static volatile bool scanRunning = false;   // a scan is in progress
static volatile bool linkUp = false;        // connected to the fob
static BLEAdvertisedDevice *fobDevice = nullptr;
static volatile uint32_t fobSeenMs = 0;     // when the scan first saw the fob
static volatile uint32_t advertsHeard = 0;  // for the scan heartbeat
static volatile uint32_t ignoreUntilMs = 0;  // after a hang-up, see above
static char knownAddrs[40][18];             // devices already logged
static int knownCount = 0;

// Notification data goes through a queue to loop().
struct NotifyChunk {
  uint32_t ms;
  uint8_t len;
  char data[64];
};
static QueueHandle_t notifyQueue;

static BLEClient *client = nullptr;
static uint32_t connectedMs = 0;
static bool haveLastSeq = false;
static bool hangUpPending = false;
static bool clearLineBuffer = false;  // set on each new connection
static unsigned lastSeq = 0;

// ----------------------------- helpers ---------------------------------------

// Timestamp as seconds with milliseconds, e.g. "12.345 s".
static void printTime(uint32_t ms) {
  Serial.printf("%lu.%03lu s", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
}

static void logLine(const char *msg) {
  Serial.print('[');
  printTime(millis());
  Serial.print("] ");
  Serial.println(msg);
}

// ----------------------------- Bluetooth callbacks ---------------------------

class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    advertsHeard = advertsHeard + 1;  // (++ on volatile is deprecated)
    String addr = dev.getAddress().toString();

    if (VERBOSE) {
      bool known = false;
      for (int i = 0; i < knownCount && !known; i++) known = strcasecmp(knownAddrs[i], addr.c_str()) == 0;
      if (!known && knownCount < 40) {
        strlcpy(knownAddrs[knownCount++], addr.c_str(), sizeof(knownAddrs[0]));
        Serial.printf("[scan] heard %s  name '%s'  rssi %d\n", addr.c_str(),
                      dev.haveName() ? dev.getName().c_str() : "", dev.getRSSI());
      }
    }

    if (fobFound || (int32_t)(millis() - ignoreUntilMs) < 0) return;
    bool nameMatch = dev.haveName() && dev.getName() == FOB_NAME;
    bool addrMatch = FOB_ADDRESS[0] != '\0' && strcasecmp(addr.c_str(), FOB_ADDRESS) == 0;
    if (!nameMatch && !addrMatch) return;
    fobSeenMs = millis();
    delete fobDevice;
    fobDevice = new BLEAdvertisedDevice(dev);
    fobFound = true;
    BLEDevice::getScan()->stop();
    scanRunning = false;  // stop() doesn't always call onScanEnd
  }
};

static void onScanEnd(BLEScanResults) {
  scanRunning = false;
}

class ClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient *) override {
    linkUp = true;
  }
  void onDisconnect(BLEClient *) override {
    linkUp = false;
  }
};

static void onNotify(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool) {
  if (VERBOSE) Serial.printf("[notify] %u bytes\n", (unsigned)len);
  // Long notifications are split into 64-byte chunks.
  while (len > 0) {
    NotifyChunk c;
    c.ms = millis();
    c.len = (len > sizeof(c.data)) ? sizeof(c.data) : len;
    memcpy(c.data, data, c.len);
    xQueueSend(notifyQueue, &c, 0);  // drops data if loop() is far behind
    data += c.len;
    len -= c.len;
  }
}

// ----------------------------- message handling ------------------------------

// Handles one complete line from the fob (without the '\n').
static void handleLine(const char *line, uint32_t rxMs) {
  // Module status messages start with '+'. The fob doesn't send these, but
  // ignore them in case the module adds any.
  if (line[0] == '+' || line[0] == '\0') return;

  unsigned event, seq, mv;
  char extra;
  if (sscanf(line, "B,%u,%u,%u%c", &event, &seq, &mv, &extra) != 3) {
    Serial.print("[");
    printTime(rxMs);
    Serial.printf("] unrecognised line: \"%s\"\n", line);
    return;
  }

  if (haveLastSeq && seq == lastSeq) {
    Serial.print("[");
    printTime(rxMs);
    Serial.printf("]   (repeat of seq %u)\n", seq);
    return;
  }
  haveLastSeq = true;
  lastSeq = seq;

  Serial.println();
  Serial.print("[");
  printTime(rxMs);
  Serial.printf("] >>> FOB EVENT: %s   seq %u   battery %u mV%s\n",
                event == 1 ? "short press" : event == 2 ? "LONG press" : "unknown event",
                seq, mv, mv < LOW_BATTERY_MV ? "   (LOW - replace the coin cell)" : "");
  Serial.printf("      %lu ms after the hub first saw the fob, %lu ms after connecting\n\n",
                (unsigned long)(rxMs - fobSeenMs), (unsigned long)(rxMs - connectedMs));

  onFobEvent(event, seq, mv);
  if (HANG_UP_AFTER_EVENT) hangUpPending = true;
}

// Collects notification bytes into lines. A line may arrive in pieces.
static void processNotifications() {
  static char line[80];
  static size_t lineLen = 0;
  // A fob that died mid-send (for example a weak coin cell) leaves half a
  // line behind. Start every connection with an empty line.
  if (clearLineBuffer) {
    clearLineBuffer = false;
    lineLen = 0;
  }
  NotifyChunk c;
  while (xQueueReceive(notifyQueue, &c, 0) == pdTRUE) {
    for (uint8_t i = 0; i < c.len; i++) {
      char ch = c.data[i];
      if (ch == '\r') continue;
      if (ch == '\n') {
        line[lineLen] = '\0';
        handleLine(line, c.ms);
        lineLen = 0;
      } else if (lineLen < sizeof(line) - 1) {
        line[lineLen++] = ch;
      }
    }
  }
}

// Prints bytes arriving on the sniffer wire, one line per '\n', with
// invisible bytes shown as <XX>. A line is also printed after 50 ms of quiet.
static void processWireSniffer() {
  if (WIRE_SNIFF_RX_PIN < 0) return;
  static char buf[160];
  static size_t n = 0;
  static uint32_t lastByteMs = 0;
  while (Serial2.available()) {
    int b = Serial2.read();
    lastByteMs = millis();
    if (b == '\n' || n > sizeof(buf) - 6) {
      buf[n] = '\0';
      Serial.printf("[wire] %s%s\n", buf, b == '\n' ? "<0A>" : "");
      n = 0;
      if (b == '\n') continue;
    }
    if (b >= 32 && b < 127) {
      buf[n++] = (char)b;
    } else {
      n += snprintf(buf + n, sizeof(buf) - n, "<%02X>", b);
    }
  }
  if (n > 0 && millis() - lastByteMs > 50) {
    buf[n] = '\0';
    Serial.printf("[wire] %s\n", buf);
    n = 0;
  }
}

// ----------------------------- connecting ------------------------------------

// Connects to the fob and turns on notifications. Returns true on success.
static bool connectToFob() {
  Serial.println();
  Serial.print("[");
  printTime(fobSeenMs);
  Serial.printf("] found %s (%s), connecting...\n", FOB_NAME,
                fobDevice->getAddress().toString().c_str());

  if (!client->connect(fobDevice)) {
    logLine("connect FAILED");
    return false;
  }
  connectedMs = millis();
  processNotifications();   // finish anything from the last connection first
  clearLineBuffer = true;
  Serial.print("[");
  printTime(connectedMs);
  Serial.printf("] connected (%lu ms after it was seen)\n",
                (unsigned long)(connectedMs - fobSeenMs));

  BLERemoteService *service = client->getService(FOB_SERVICE_UUID);
  if (service == nullptr) {
    logLine("data service not found - is this really the fob?");
    client->disconnect();
    return false;
  }

  // Find the characteristic that can notify.
  BLERemoteCharacteristic *notifyChar = nullptr;
  for (auto &entry : *service->getCharacteristics()) {
    if (entry.second->canNotify()) {
      notifyChar = entry.second;
      break;
    }
  }
  if (notifyChar == nullptr) {
    logLine("no notify characteristic found");
    client->disconnect();
    return false;
  }

  notifyChar->registerForNotify(onNotify);
  uint32_t subscribedMs = millis();
  uint32_t took = subscribedMs - connectedMs;
  Serial.print("[");
  printTime(subscribedMs);
  Serial.printf("] notifications on (characteristic %s), %lu ms after connecting%s\n",
                notifyChar->getUUID().toString().c_str(), (unsigned long)took,
                took > FOB_SUBSCRIBE_WAIT_MS - 200 ? "  WARNING: close to the fob's 1.5 s limit" : "");
  return true;
}

static void startScan() {
  BLEScan *scan = BLEDevice::getScan();
  scan->clearResults();
  fobFound = false;
  scanRunning = true;
  // 0 = scan until stopped.
  if (!scan->start(0, onScanEnd, false)) {
    scanRunning = false;
    logLine("could not start scan, retrying");
    delay(500);
  }
}

// ----------------------------- setup / loop ----------------------------------

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println("=================================================");
  Serial.println(" LLSEND fob hub");
  Serial.printf(" waiting for '%s'. Press the fob's button.\n", FOB_NAME);
  Serial.println("=================================================");

  notifyQueue = xQueueCreate(16, sizeof(NotifyChunk));

  if (WIRE_SNIFF_RX_PIN >= 0) {
    Serial2.begin(WIRE_SNIFF_BAUD, SERIAL_8N1, WIRE_SNIFF_RX_PIN, -1);  // receive only
    Serial.printf(" wire sniffer on GPIO%d at %lu baud\n", WIRE_SNIFF_RX_PIN,
                  (unsigned long)WIRE_SNIFF_BAUD);
  }

  BLEDevice::init("LLSEND-HUB");
  client = BLEDevice::createClient();
  client->setClientCallbacks(new ClientCallbacks());

  BLEScan *scan = BLEDevice::getScan();
  // true = report every advert, not just the first per device. The name may
  // only be in a later packet (the scan response), which would otherwise be
  // dropped as a duplicate.
  scan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), true);
  scan->setActiveScan(true);  // ask for scan responses, which may hold the name
  scan->setInterval(100);     // ms; window = interval means listen all the time
  scan->setWindow(100);
}

void loop() {
  static bool wasLinked = false;

  processNotifications();
  processWireSniffer();

  if (linkUp) {
    wasLinked = true;
    if (hangUpPending) {
      hangUpPending = false;
      ignoreUntilMs = millis() + IGNORE_AFTER_HANG_UP_MS;
      logLine("event received, hanging up");
      client->disconnect();
    }
    delay(5);
    return;
  }

  if (wasLinked) {
    wasLinked = false;
    hangUpPending = false;
    processNotifications();  // anything that arrived just before
    logLine("disconnected, scanning again");
  }

  if (fobFound) {
    if (!connectToFob() && client->isConnected()) client->disconnect();
    fobFound = false;
    if (client->isConnected()) return;  // stay until the fob drops the link
  }

  if (!scanRunning) startScan();

  // Every 10 s, show that the scan is alive.
  static uint32_t lastBeatMs = 0;
  if (VERBOSE && millis() - lastBeatMs >= 10000) {
    lastBeatMs = millis();
    char msg[64];
    snprintf(msg, sizeof(msg), "scanning... (%lu adverts heard so far)", (unsigned long)advertsHeard);
    logLine(msg);
  }
  delay(5);
}
