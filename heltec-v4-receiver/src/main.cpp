/*
 * Lodestone V4 node: a Heltec WiFi LoRa 32 V4 (internal SX1262, no GNSS) that
 * announces a position YOU type in below.
 *
 * Every ~10 s it broadcasts one beacon, the same format the T114 dummy node uses:
 *
 * BCN <name> <seq> <lat_e6> <lon_e6> <fix> <id>
 *
 * id is this node's unique number (NODE_ID below). It is the last field, so a parser that
 * reads the first five fields still works.
 *
 * It also listens between beacons, so the OLED and the serial monitor can show whether
 * this node can hear the rest of the group ("LINK OK") or not ("NO LINK").
 *
 * Radio settings match the rest of the system:
 * 915 MHz, 125 kHz BW, SF9, CR 4/5, sync word 0x12 (private), preamble 8
 *
 * Attach the antenna before powering the board.
 */

#include <Arduino.h>
#include <Wire.h>
#include <RadioLib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================================
// EDIT THESE FOUR LINES: who this node is and where it is sitting
// =====================================================================
#define NODE_NAME "V4" // up to 7 characters, no spaces
#define NODE_NAME "Emi" // up to 7 characters, no spaces
#define NODE_LAT_DEG 42.393694 // decimal degrees, north is positive, e.g. 42.393518
#define NODE_LON_DEG -72.529639 // decimal degrees, west is NEGATIVE, e.g. -72.528339
// While both are 0.0 the node sends "no fix" and the OLED says SET LAT/LON.
// =====================================================================

// Other settings
#define TX_POWER_DBM 0 // dBm from the SX1262 (the V4's front end adds gain on top). Keep low for bench tests, up to 22 for range.
#define BEACON_PERIOD_MS 10000 // one beacon this often...
#define BEACON_JITTER_MS 2000 // ...plus/minus a random amount so nodes don't collide
#define LINK_TIMEOUT_MS 30000 // "NO LINK" if nothing at all is heard for this long

// SX1262 pins on the Heltec V4
#define LORA_NSS 8
#define LORA_SCK 9
#define LORA_MOSI 10
#define LORA_MISO 11
#define LORA_RST 12
#define LORA_BUSY 13
#define LORA_DIO1 14

// Board power / front-end (GC1109) control
#define VEXT_CTRL 36 // powers OLED + RF front end
#define FEM_PWR 7 // front-end LDO enable
#define FEM_CSD 2 // front-end chip enable
#define FEM_TX_EN 46 // front-end TX enable: HIGH in TX, LOW in RX (RadioLib drives it)

// OLED (SSD1306 128x64, I2C)
#define OLED_SDA 17
#define OLED_SCL 18
#define OLED_RST 21
#define OLED_ADDR 0x3C

// Only print to Serial when a computer is connected (so battery use never blocks)
#define LOG(...) do { if (Serial) Serial.printf(__VA_ARGS__); } while (0)

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
Adafruit_SSD1306 display(128, 64, &Wire, OLED_RST);

volatile bool packetReady = false;

void IRAM_ATTR onPacket() {
  packetReady = true;
}

bool haveDisplay = false;
bool positionSet = false;
long myLatE6 = 0;
long myLonE6 = 0;

uint32_t seq = 0;
uint32_t txCount = 0;
uint32_t rxCount = 0;
uint32_t nextBeaconMs = 0;

bool everHeard = false;
uint32_t lastHeardMs = 0;
char lastFrom[12] = "";
float lastRssi = 0;
float lastSnr = 0;
bool lastLinkOk = false;

bool linkOk() {
  return everHeard && (uint32_t)(millis() - lastHeardMs) < LINK_TIMEOUT_MS;
}

// "4s" or "3m"
void ageText(uint32_t ms, char *out, size_t n) {
  uint32_t s = ms / 1000;
  if (s < 100) snprintf(out, n, "%lus", (unsigned long)s);
  else snprintf(out, n, "%lum", (unsigned long)(s / 60));
}

// ---------- display ----------
bool oledPresent() {
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

void resetOled() {
  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, LOW);
  delay(20);
  digitalWrite(OLED_RST, HIGH);
  delay(20);
}

// Bring up the OLED. Tries Vext LOW first (the usual Heltec setting),
// then HIGH in case this board revision uses the opposite polarity.
bool startDisplay() {
  Wire.begin(OLED_SDA, OLED_SCL);

  pinMode(VEXT_CTRL, OUTPUT);
  digitalWrite(VEXT_CTRL, LOW);
  delay(100);
  resetOled();
  if (!oledPresent()) {
    digitalWrite(VEXT_CTRL, HIGH);
    delay(100);
    resetOled();
    if (!oledPresent()) {
      digitalWrite(VEXT_CTRL, LOW); // back to the setting the radio is known to work with
      return false;
    }
    LOG("OLED found with Vext HIGH\n");
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, false, false)) {
    return false;
  }
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);
  return true;
}

void showStatus(const char *line1, const char *line2) {
  if (!haveDisplay) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(line1);
  display.setCursor(0, 16);
  display.print(line2);
  display.display();
}

void drawScreen() {
  if (!haveDisplay) return;
  uint32_t now = millis();
  char buf[48], age[8];

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  snprintf(buf, sizeof(buf), "Node %s ID %u", NODE_NAME, (unsigned)NODE_NAME);
  display.setCursor(0, 0);
  display.print(buf);

  if (positionSet) {
    snprintf(buf, sizeof(buf), "Lat %.6f", NODE_LAT_DEG);
    display.setCursor(0, 10);
    display.print(buf);
    snprintf(buf, sizeof(buf), "Lon %.6f", NODE_LON_DEG);
    display.setCursor(0, 20);
    display.print(buf);
  } else {
    display.setCursor(0, 10);
    display.print("SET LAT/LON IN CODE");
    display.setCursor(0, 20);
    display.print("(sending no fix)");
  }
  display.drawFastHLine(0, 31, 128, SSD1306_WHITE);

  // link banner (inverted when there is no link, so it stands out)
  bool ok = linkOk();
  if (!ok) {
    display.fillRect(0, 33, 128, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
  }
  display.setCursor(2, 34);
  if (ok) {
    ageText(now - lastHeardMs, age, sizeof(age));
    snprintf(buf, sizeof(buf), "LINK OK (%s ago)", age);
  } else if (everHeard) {
    ageText(now - lastHeardMs, age, sizeof(age));
    snprintf(buf, sizeof(buf), "NO LINK (last %s)", age);
  } else {
    snprintf(buf, sizeof(buf), "NO LINK (none yet)");
  }
  display.print(buf);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 44);
  if (everHeard) {
    snprintf(buf, sizeof(buf), "from %s %d dBm", lastFrom, (int)lroundf(lastRssi));
    display.print(buf);
  } else {
    display.print("listening...");
  }

  int32_t nextIn = (int32_t)(nextBeaconMs - now);
  if (nextIn < 0) nextIn = 0;
  snprintf(buf, sizeof(buf), "TX %lu RX %lu in %lus", (unsigned long)txCount, (unsigned long)rxCount, (unsigned long)(nextIn / 1000));
  display.setCursor(0, 54);
  display.print(buf);

  display.display();
}

// ---------- radio ----------
// Who sent this packet? TEL = the DK, OK = the base station's ack, BCN <name> = another node
void senderName(const String &msg, char *out, size_t n) {
  if (msg.startsWith("TEL ")) {
    snprintf(out, n, "DK");
  } else if (msg.startsWith("OK ")) {
    snprintf(out, n, "base");
  } else if (msg.startsWith("BCN ")) {
    char nm[12];
    if (sscanf(msg.c_str(), "BCN %11s", nm) == 1) snprintf(out, n, "%s", nm);
    else snprintf(out, n, "?");
  } else {
    snprintf(out, n, "?");
  }
}

void handlePacket() {
  String msg;
  int state = radio.readData(msg);
  if (state == RADIOLIB_ERR_NONE && msg.length() > 0) {
    lastRssi = radio.getRSSI();
    lastSnr = radio.getSNR();
    senderName(msg, lastFrom, sizeof(lastFrom));
    lastHeardMs = millis();
    everHeard = true;
    rxCount++;
    LOG("RX from %s: \"%s\" (RSSI %.0f dBm, SNR %.1f dB)\n", lastFrom, msg.c_str(), lastRssi, lastSnr);
  }
  radio.startReceive();
}

void scheduleNext() {
  nextBeaconMs = millis() + BEACON_PERIOD_MS + (int32_t)random(-BEACON_JITTER_MS, BEACON_JITTER_MS + 1);
}

void sendBeacon() {
  // Listen-before-talk: if another packet is on the air right now, try again in a moment
  int cad = radio.scanChannel();
  packetReady = false; // the scan's "done" interrupt is not a received packet
  if (cad == RADIOLIB_LORA_DETECTED) {
    nextBeaconMs = millis() + random(200, 800);
    radio.startReceive();
    return;
  }

  char msg[64];
  snprintf(msg, sizeof(msg), "BCN %.7s %lu %ld %ld %d %u", NODE_NAME, (unsigned long)seq, myLatE6, myLonE6, positionSet ? 1 : 0, (unsigned)NODE_NAME);

  uint32_t t0 = millis();
  int state = radio.transmit(msg);
  if (state == RADIOLIB_ERR_NONE) {
    txCount++;
    LOG("TX \"%s\" (%lu ms on air)\n", msg, (unsigned long)(millis() - t0));
  } else {
    LOG("TX FAILED, code %d\n", state);
  }
  packetReady = false; // ignore the TX-done interrupt from our own beacon
  seq++;
  scheduleNext();
  radio.startReceive();
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(500);
  LOG("Lodestone V4 node \"%s\" (ID %u) starting\n", NODE_NAME, (unsigned)NODE_NAME);

  positionSet = !(NODE_LAT_DEG == 0.0 && NODE_LON_DEG == 0.0);
  if (positionSet) {
    myLatE6 = lround(NODE_LAT_DEG * 1000000.0);
    myLonE6 = lround(NODE_LON_DEG * 1000000.0);
    LOG("Position: %ld %ld (e6) = %.6f, %.6f\n", myLatE6, myLonE6, NODE_LAT_DEG, NODE_LON_DEG);
  } else {
    LOG("WARNING: NODE_LAT_DEG / NODE_LON_DEG are still 0.0. Sending 'no fix' until you set them.\n");
  }

  haveDisplay = startDisplay();
  LOG(haveDisplay ? "OLED ready\n" : "OLED not found - continuing without it\n");
  showStatus("Starting radio...", "");

  // Power up the RF front end
  pinMode(FEM_PWR, OUTPUT); digitalWrite(FEM_PWR, HIGH);
  pinMode(FEM_CSD, OUTPUT); digitalWrite(FEM_CSD, HIGH);
  delay(50);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

  // freq, bw, sf, cr, sync word, tx power, preamble, TCXO voltage
  int state = radio.begin(915.0, 125.0, 9, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, TX_POWER_DBM, 8, 1.8);
  if (state != RADIOLIB_ERR_NONE) {
    char buf[24];
    snprintf(buf, sizeof(buf), "code %d", state);
    showStatus("radio.begin FAILED", buf);
    while (true) {
      LOG("radio.begin failed, code %d\n", state);
      delay(2000);
    }
  }

  radio.setDio2AsRfSwitch(true);
  radio.setRfSwitchPins(RADIOLIB_NC, FEM_TX_EN); // front end into TX only while transmitting
  radio.setCRC(true);
  radio.setRxBoostedGainMode(true);
  radio.setPacketReceivedAction(onPacket);

  state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    char buf[24];
    snprintf(buf, sizeof(buf), "code %d", state);
    showStatus("startReceive FAILED", buf);
    while (true) {
      LOG("startReceive failed, code %d\n", state);
      delay(2000);
    }
  }

  randomSeed(esp_random());
  scheduleNext();
  LOG("Radio ready. First beacon in %lu s\n", (unsigned long)((nextBeaconMs - millis()) / 1000));
  drawScreen();
}

void loop() {
  static uint32_t lastDraw = 0;

  if (packetReady) {
    packetReady = false;
    handlePacket();
  }

  if ((int32_t)(millis() - nextBeaconMs) >= 0) {
    sendBeacon();
  }

  // Print when the link comes or goes
  bool ok = linkOk();
  if (ok != lastLinkOk) {
    lastLinkOk = ok;
    if (ok) {
      LOG("LINK OK (heard %s)\n", lastFrom);
    } else {
      LOG("LINK LOST (nothing heard for %d s)\n", LINK_TIMEOUT_MS / 1000);
    }
  }

  if (millis() - lastDraw >= 500) {
    lastDraw = millis();
    drawScreen();
  }
}