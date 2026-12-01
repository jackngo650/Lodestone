// Lodestone - LoRa node finder for Heltec Mesh Node T114 (nRF52840 + SX1262)
// Listens for position packets from "dummy" nodes over LoRa, combines them with this
// device's own GNSS fix and IMU heading, and points one needle at each node.
//
// Needle straight UP = the node is straight ahead of where the device is facing.
// Node A = solid thick needle, filled tip.  Node B = dashed needle, hollow tip.
// (The Sharp memory display is 1-bit black/white, so nodes are told apart by SHAPE, not color.)
//
// NOT TESTED ON HARDWARE. Libraries: RadioLib (Jan Gromes), Adafruit BNO08x,
// Adafruit SHARP Memory Display, Adafruit GFX, TinyGPSPlus.

#include <Wire.h>
#include <RadioLib.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SharpMem.h>
#include <TinyGPSPlus.h>

// nRF52 Arduino pin number = port * 32 + pin.   P0.16 -> 16,   P1.10 -> 42
#define P0(n) (n)
#define P1(n) (32 + (n))

// =====================  PIN SETTINGS  =====================
#define BNO_SDA   P0(16)
#define BNO_SCL   P0(13)

#define SHARP_SCK   P0(28)   // display CLK
#define SHARP_MOSI  P0(29)   // display DI
#define SHARP_SS    P0(31)   // display CS

// SX1262 radio (fixed on the T114 board)
#define RF_NSS    P0(24)
#define RF_DIO1   P0(20)
#define RF_BUSY   P0(17)
#define RF_RST    P0(25)

// GNSS UART (tries both RX/TX orders automatically)
#define GNSS_PIN_A  P1(5)
#define GNSS_PIN_B  P1(7)
#define GNSS_BAUD   9600
#define PIN_GNSS_EN         -1
#define GNSS_EN_ACTIVE_LOW  1
#define PIN_GNSS_RST        -1

// Display size: Adafruit 1.3" = 144 x 168, LS013B7DH03 (1.28") = 128 x 128
#define DISP_W 144
#define DISP_H 168

#define USE_HW_SPI_DISPLAY 0
#define MIN_FRAME_MS 20

// Magnetic declination in degrees (east positive); about -14 for western Massachusetts.
#define DECLINATION_DEG -14.0f
// ==========================================================

// =====================  RADIO SETTINGS  ===================
// These MUST match the dummy nodes' transmitters exactly.
#define LORA_FREQ_MHZ   915000000UL
#define LORA_BW_KHZ     125000UL
#define LORA_SF         12
#define LORA_CR         5
#define LORA_SYNC       0x12
#define LORA_POWER_DBM  10
#define LORA_PREAMBLE   8

// Which node IDs map to legend slots A and B
#define NUM_NODES 2
const uint8_t NODE_IDS[NUM_NODES] = {1, 2};

// Packet format the dummy nodes must send (14 bytes, little-endian):
//   magic 0x4C | nodeId | seq (uint16) | lat*1e7 (int32) | lon*1e7 (int32) | sats | flags
//   flags bit0 = node has a GNSS fix (lat/lon valid)
#define PKT_MAGIC 0x4C
struct __attribute__((packed)) NodePacket {
  uint8_t  magic;
  uint8_t  nodeId;
  uint16_t seq;
  int32_t  latE7;
  int32_t  lonE7;
  uint8_t  sats;
  uint8_t  flags;
};

// 1 = fake two nodes near you (to test the display with no radios); 0 = real radio only
#define SIMULATE_NODES 0
// ==========================================================

#define BLACK 0
#define WHITE 1

#if USE_HW_SPI_DISPLAY
  #define SHARP_MISO_DUMMY P0(30)
  SPIClass displaySPI(NRF_SPIM2, SHARP_MISO_DUMMY, SHARP_SCK, SHARP_MOSI);
  Adafruit_SharpMem display(&displaySPI, SHARP_SS, DISP_W, DISP_H, 2000000);
#else
  Adafruit_SharpMem display(SHARP_SCK, SHARP_MOSI, SHARP_SS, DISP_W, DISP_H);
#endif
Adafruit_BNO08x   bno08x(-1);
sh2_SensorValue_t sensorValue;
TinyGPSPlus       gps;
SX1262            radio = new Module(RF_NSS, RF_DIO1, RF_RST, RF_BUSY);

volatile bool rxFlag = false;
bool radioOk = false;
void onRadioIrq() { rxFlag = true; }

float heading = 0.0f;
float accuracyDeg = 0.0f;
bool headingInit = false;
unsigned long lastDraw = 0, lastSerial = 0, startTime = 0;
unsigned long frameCount = 0;
float lastFrameMs = 0.0f;
bool gotFirstFix = false;

// GNSS UART auto-detect
bool gnssSwapped = false;
bool gnssLocked = false;
unsigned long gnssAttemptStart = 0;
unsigned long dollarSeen = 0;

// Node state (slot 0 = A, slot 1 = B)
struct NodeState {
  bool heard = false;
  bool hasPos = false;
  double lat = 0.0, lon = 0.0;
  unsigned long lastMs = 0;
  float rssi = 0.0f, snr = 0.0f;
  uint16_t seq = 0;
  uint32_t count = 0;
  uint8_t sats = 0;
};
NodeState nodes[NUM_NODES];

// ---------- helpers ----------
const char* cardinal(float h) {
  static const char* names[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  return names[(int)((h + 22.5f) / 45.0f) % 8];
}

float quatToHeading(float r, float i, float j, float k) {
  float sqr = r * r, sqi = i * i, sqj = j * j, sqk = k * k;
  float yaw = atan2(2.0f * (i * j + k * r), (sqi - sqj - sqk + sqr));
  float yawDeg = yaw * 180.0f / PI;
  float h = fmod(360.0f - yawDeg + 360.0f, 360.0f) + DECLINATION_DEG;
  return fmod(h + 360.0f, 360.0f);
}

float smoothAngle(float current, float target, float alpha) {
  float d = target - current;
  while (d > 180.0f)  d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  float out = current + alpha * d;
  while (out < 0.0f)    out += 360.0f;
  while (out >= 360.0f) out -= 360.0f;
  return out;
}

bool enableReports() {
  return bno08x.enableReport(SH2_ROTATION_VECTOR, 20000);
}

bool hasFix() {
  return gps.location.isValid() && gps.location.age() < 5000;
}

void showMessage(const char* msg) {
  display.clearDisplay();
  display.setTextColor(BLACK);
  display.setTextSize(1);
  display.setCursor(2, 2);
  display.print(msg);
  display.refresh();
}

// ---------- GNSS UART ----------
void startGnssUart(bool swapped) {
  Serial1.end();
  delay(20);
  int rx = swapped ? GNSS_PIN_B : GNSS_PIN_A;
  int tx = swapped ? GNSS_PIN_A : GNSS_PIN_B;
  Serial1.setPins(rx, tx);
  Serial1.begin(GNSS_BAUD);
  gnssAttemptStart = millis();
  dollarSeen = 0;
  Serial.printf("GNSS UART: MCU RX = Arduino pin %d, TX = pin %d\n", rx, tx);
}

void pollGnss() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '$') dollarSeen++;
    gps.encode(c);
  }
  if (!gnssLocked) {
    if (dollarSeen > 10) {
      gnssLocked = true;
      Serial.printf("GNSS data OK with swapped = %d\n", gnssSwapped);
    } else if (millis() - gnssAttemptStart > 5000) {
      gnssSwapped = !gnssSwapped;
      Serial.println("No GNSS data - trying the other RX/TX order");
      startGnssUart(gnssSwapped);
    }
  }
}

// ---------- LoRa ----------

bool startRadio() {

  ConfigLoRa_t config = {
  .frequency = LORA_FREQ_MHZ,
  .bandwidth = LORA_BW_KHZ,
  .spreadingFactor = LORA_SF,
  .codingRate = LORA_CR,
  .syncWord = LORA_SYNC,
  .power = LORA_POWER_DBM,
  .preambleLength = LORA_PREAMBLE
};

  // Configure the T114's 1.8 V TCXO
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;

  int st = radio.begin(config);

  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa begin FAILED, code %d\n", st);
    return false;
  }

  int e1 = radio.setDio2AsRfSwitch(true);

  Serial.printf("LoRa RF switch setup: %d (0 = OK)\n", e1);

  radio.setDio1Action(onRadioIrq);

  st = radio.startReceive();

  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa startReceive FAILED, code %d\n", st);
    return false;
  }

  Serial.println("LoRa listening");
  return true;
}


void handlePacket(const uint8_t* buf, size_t len, float rssi, float snr) {
  if (len < sizeof(NodePacket)) {
    Serial.printf("RX short packet (%u bytes) - ignored\n", (unsigned)len);
    return;
  }
  NodePacket p;
  memcpy(&p, buf, sizeof(p));
  if (p.magic != PKT_MAGIC) {
    Serial.printf("RX packet with wrong magic 0x%02X - ignored\n", p.magic);
    return;
  }
  int slot = -1;
  for (int i = 0; i < NUM_NODES; i++) if (NODE_IDS[i] == p.nodeId) slot = i;
  if (slot < 0) {
    Serial.printf("RX from unknown node id %u - ignored\n", p.nodeId);
    return;
  }
  NodeState& n = nodes[slot];
  n.heard = true;
  n.lastMs = millis();
  n.rssi = rssi;
  n.snr = snr;
  n.seq = p.seq;
  n.sats = p.sats;
  n.count++;
  if (p.flags & 0x01) {
    n.hasPos = true;
    n.lat = p.latE7 / 1e7;
    n.lon = p.lonE7 / 1e7;
  }
  Serial.printf("RX node %u seq %u  %s  lat %.6f lon %.6f  RSSI %.0f SNR %.1f\n",
                p.nodeId, p.seq, (p.flags & 1) ? "GPS" : "no GPS",
                n.lat, n.lon, rssi, snr);
}

void pollRadio() {
  if (!radioOk || !rxFlag) return;
  rxFlag = false;
  uint8_t buf[48];
  size_t len = radio.getPacketLength();
  if (len > sizeof(buf)) len = sizeof(buf);
  int st = radio.readData(buf, len);
  if (st == RADIOLIB_ERR_NONE) {
    handlePacket(buf, len, radio.getRSSI(), radio.getSNR());
  } else if (st == RADIOLIB_ERR_CRC_MISMATCH) {
    Serial.println("RX CRC error");
  } else {
    Serial.printf("RX read error %d\n", st);
  }
  radio.startReceive();
}

#if SIMULATE_NODES
void simulateNodes() {
  static bool placed = false;
  static double latA, lonA, latB, lonB;
  if (!hasFix()) return;
  if (!placed) {
    double mLat = 1.0 / 111320.0;
    double mLon = 1.0 / (111320.0 * cos(gps.location.lat() * PI / 180.0));
    latA = gps.location.lat() + 100.0 * mLat;  lonA = gps.location.lng();            // 100 m north
    latB = gps.location.lat();                 lonB = gps.location.lng() + 150.0 * mLon; // 150 m east
    placed = true;
  }
  double la[2] = {latA, latB}, lo[2] = {lonA, lonB};
  for (int i = 0; i < NUM_NODES; i++) {
    nodes[i].heard = true; nodes[i].hasPos = true;
    nodes[i].lat = la[i]; nodes[i].lon = lo[i];
    nodes[i].lastMs = millis(); nodes[i].count++;
  }
}
#endif

// ---------- drawing ----------
void drawDashedLine(int x0, int y0, int x1, int y1, int dash) {
  float len = sqrtf((float)((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)));
  int n = (int)(len / dash);
  if (n < 1) { display.drawLine(x0, y0, x1, y1, BLACK); return; }
  for (int i = 0; i < n; i += 2) {
    float t0 = (float)i / n;
    float t1 = min(1.0f, (float)(i + 1) / n);
    display.drawLine(x0 + (int)((x1 - x0) * t0), y0 + (int)((y1 - y0) * t0),
                     x0 + (int)((x1 - x0) * t1), y0 + (int)((y1 - y0) * t1), BLACK);
  }
}

// style 0 = solid thick needle + filled tip, style 1 = dashed needle + hollow tip
void drawNeedle(int cx, int cy, int len, float relDeg, int style) {
  float a = relDeg * PI / 180.0f;
  int tx = cx + (int)(len * sin(a));
  int ty = cy - (int)(len * cos(a));
  if (style == 0) {
    display.drawLine(cx, cy, tx, ty, BLACK);
    display.drawLine(cx + 1, cy, tx + 1, ty, BLACK);
    display.drawLine(cx, cy + 1, tx, ty + 1, BLACK);
    display.fillCircle(tx, ty, 5, BLACK);
  } else {
    drawDashedLine(cx, cy, tx, ty, 5);
    display.fillCircle(tx, ty, 5, WHITE);     // knock out the line under the tip
    display.drawCircle(tx, ty, 5, BLACK);
  }
}

void drawLegendIcon(int x, int y, int style) {
  if (style == 0) display.fillCircle(x, y, 3, BLACK);
  else            display.drawCircle(x, y, 3, BLACK);
}

void formatDistance(char* out, size_t n, double m) {
  if (m < 1000.0) snprintf(out, n, "%d m", (int)round(m));
  else            snprintf(out, n, "%.2f km", m / 1000.0);
}

void drawScreen() {
  char buf[40];
  display.fillScreen(WHITE);                 // clear the BUFFER only
  display.setTextColor(BLACK);
  display.setTextSize(1);

  // Row 0: our heading and GNSS status
  display.setCursor(2, 2);
  if (hasFix()) snprintf(buf, sizeof(buf), "%d%c %s  FIX s:%d", (int)round(heading), (char)247,
                         cardinal(heading), (int)gps.satellites.value());
  else          snprintf(buf, sizeof(buf), "%d%c %s  NO FIX", (int)round(heading), (char)247,
                         cardinal(heading));
  display.print(buf);

  // Rows 1-2: legend with distance and age per node
  double dist[NUM_NODES], bearing[NUM_NODES];
  bool showNeedle[NUM_NODES];
  for (int i = 0; i < NUM_NODES; i++) {
    NodeState& n = nodes[i];
    int y = 14 + i * 12;
    drawLegendIcon(6, y + 3, i);
    display.setCursor(14, y);
    showNeedle[i] = false;
    if (!n.heard) {
      snprintf(buf, sizeof(buf), "%c  no signal", 'A' + i);
    } else if (!n.hasPos) {
      snprintf(buf, sizeof(buf), "%c  heard, no GPS", 'A' + i);
    } else if (!hasFix()) {
      snprintf(buf, sizeof(buf), "%c  need own fix", 'A' + i);
    } else {
      dist[i]    = TinyGPSPlus::distanceBetween(gps.location.lat(), gps.location.lng(), n.lat, n.lon);
      bearing[i] = TinyGPSPlus::courseTo(gps.location.lat(), gps.location.lng(), n.lat, n.lon);
      showNeedle[i] = true;
      char d[16];
      formatDistance(d, sizeof(d), dist[i]);
      unsigned long age = (millis() - n.lastMs) / 1000;
      if (age > 99) snprintf(buf, sizeof(buf), "%c  %s  >99s", 'A' + i, d);
      else          snprintf(buf, sizeof(buf), "%c  %s  %lus", 'A' + i, d, age);
    }
    display.print(buf);
  }

  // Compass ring with needles
  int top = 40;
  int r  = min(DISP_W / 2 - 6, (DISP_H - top) / 2 - 4);
  int cx = DISP_W / 2;
  int cy = top + (DISP_H - top) / 2;
  display.drawCircle(cx, cy, r, BLACK);
  display.drawLine(cx, cy - r, cx, cy - r + 5, BLACK);   // tick = straight ahead

  bool any = false;
  for (int i = 0; i < NUM_NODES; i++) {
    if (!showNeedle[i]) continue;
    any = true;
    float rel = (float)bearing[i] - heading;
    drawNeedle(cx, cy, r - 7, rel, i);
  }
  display.fillCircle(cx, cy, 3, BLACK);                  // hub
  if (!any) {
    display.setCursor(cx - 30, cy + r / 2);
    display.print("listening...");
  }

  display.refresh();
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  Serial.println("Lodestone T114 LoRa node finder starting");

  if (PIN_GNSS_EN >= 0) {
    pinMode(PIN_GNSS_EN, OUTPUT);
    digitalWrite(PIN_GNSS_EN, GNSS_EN_ACTIVE_LOW ? LOW : HIGH);
  }
  if (PIN_GNSS_RST >= 0) {
    pinMode(PIN_GNSS_RST, OUTPUT);
    digitalWrite(PIN_GNSS_RST, HIGH);
  }
  delay(1000);

  display.begin();
  display.setRotation(0);
  display.clearDisplay();
  display.refresh();
  showMessage("Starting...");

  startGnssUart(false);
  startTime = millis();

  radioOk = startRadio();
  if (!radioOk) showMessage("LoRa init failed");

  Wire.setPins(BNO_SDA, BNO_SCL);
  Wire.begin();
  Wire.setClock(400000);
  if (!bno08x.begin_I2C(0x4B, &Wire) && !bno08x.begin_I2C(0x4A, &Wire)) {
    Serial.println("BNO08x not found - check wiring/pins");
    showMessage("BNO08x NOT FOUND");
    while (true) delay(100);
  }
  if (!enableReports()) {
    Serial.println("Could not enable rotation vector");
    showMessage("Report enable failed");
    while (true) delay(100);
  }
  Serial.println("IMU ready");
}

void loop() {
  pollGnss();
  pollRadio();

  if (bno08x.wasReset()) enableReports();
  while (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
      float raw = quatToHeading(sensorValue.un.rotationVector.real,
                                sensorValue.un.rotationVector.i,
                                sensorValue.un.rotationVector.j,
                                sensorValue.un.rotationVector.k);
      if (!headingInit) { heading = raw; headingInit = true; }
      else heading = smoothAngle(heading, raw, 0.3f);
      accuracyDeg = sensorValue.un.rotationVector.accuracy * 180.0f / PI;
    }
  }

  if (hasFix() && !gotFirstFix) {
    gotFirstFix = true;
    Serial.printf(">>> FIRST FIX after %lu s <<<\n", (millis() - startTime) / 1000);
  }

  if (millis() - lastDraw >= MIN_FRAME_MS) {
    lastDraw = millis();
    unsigned long f0 = micros();
    drawScreen();
    lastFrameMs = (micros() - f0) / 1000.0f;
    frameCount++;
  }

  if (millis() - lastSerial >= 1000) {
    lastSerial = millis();
#if SIMULATE_NODES
    simulateNodes();
#endif
    Serial.printf("[display %.0f ms, %lu fps] Heading %.1f (+/-%.1f)  ",
                  lastFrameMs, frameCount, heading, accuracyDeg);
    frameCount = 0;
    if (hasFix()) Serial.printf("FIX %.6f,%.6f sats %d\n", gps.location.lat(), gps.location.lng(),
                                (int)gps.satellites.value());
    else          Serial.printf("no fix, sats %d, GNSS chars %lu\n", (int)gps.satellites.value(),
                                (unsigned long)gps.charsProcessed());
    for (int i = 0; i < NUM_NODES; i++) {
      NodeState& n = nodes[i];
      if (!n.heard) { Serial.printf("   node %c: not heard\n", 'A' + i); continue; }
      Serial.printf("   node %c: pkts %lu, last %lus ago, RSSI %.0f SNR %.1f",
                    'A' + i, (unsigned long)n.count, (millis() - n.lastMs) / 1000, n.rssi, n.snr);
      if (n.hasPos && hasFix()) {
        double d = TinyGPSPlus::distanceBetween(gps.location.lat(), gps.location.lng(), n.lat, n.lon);
        double b = TinyGPSPlus::courseTo(gps.location.lat(), gps.location.lng(), n.lat, n.lon);
        Serial.printf(", dist %.1f m, bearing %.1f, relative %.1f", d, b, fmod(b - heading + 360.0, 360.0));
      }
      Serial.println();
    }
  }
}