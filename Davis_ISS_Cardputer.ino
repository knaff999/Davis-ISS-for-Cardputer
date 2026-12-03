// Davis Vantage Pro2 ISS receiver for M5Cardputer / Cardputer-ADV + CC1101
// Standalone register-level CC1101 driver, Davis frame decoder, hop following.
//
// Keys:  1-8 = ISS transmitter ID   r = resync (park + wait for a packet)
//
// Pins are set for the M5Stack Cap CC1101. Frequency table is the Australian Davis hop plan.

#include <M5Cardputer.h>
#include <SPI.h>

// ---------------- Config ----------------
// M5Stack Cap CC1101 on Cardputer-Adv (shared SPI bus with the ST25R3916 NFC chip)
#define CC_SCK     40
#define CC_MISO    39
#define CC_MOSI    14
#define CC_CS      5     // CC1101 chip select
#define NFC_CS     6     // ST25R3916 chip select - held HIGH so it stays off the bus
#define RF_SW0     13    // RF band switch, driven directly by the ESP32
// RF_SW1 is driven by CC1101 GDO2 (set in ccInit). 868/915 MHz path = SW0 high, SW1 high.

// Australian Davis hop table, in transmit (hop) order. Each entry is a 3-byte
// "FRF" value as used by the DavisRFM69 library: freq_Hz = FRF * 32e6 / 2^19 (61.035 Hz/step).
// Index in this table = position in the hop sequence (about 915-928 MHz).
static const uint8_t FRF_AU[51][3] = {
  {0xE5,0x84,0xDD}, {0xE6,0x43,0x43}, {0xE7,0x1F,0xCE},
  {0xE6,0x7F,0x7C}, {0xE5,0xD5,0x0E}, {0xE7,0x5B,0xF7},
  {0xE6,0xC5,0x81}, {0xE6,0x07,0x2B}, {0xE6,0xED,0xA1},
  {0xE6,0x61,0x58}, {0xE5,0xA3,0x02}, {0xE6,0xA7,0x8D},
  {0xE7,0x3D,0xB2}, {0xE6,0x25,0x3F}, {0xE5,0xB7,0x0A},
  {0xE6,0x93,0x85}, {0xE7,0x01,0xDB}, {0xE5,0xE9,0x26},
  {0xE7,0x70,0x00}, {0xE6,0x57,0x6C}, {0xE5,0x98,0xF5},
  {0xE6,0xB1,0x99}, {0xE7,0x29,0xDB}, {0xE6,0x11,0x37},
  {0xE7,0x65,0xE3}, {0xE5,0xCB,0x33}, {0xE6,0x75,0x60},
  {0xE6,0xD9,0xA9}, {0xE7,0x47,0xDF}, {0xE5,0x8E,0xF9},
  {0xE6,0x2F,0x4B}, {0xE7,0x0B,0xB6}, {0xE6,0x89,0x68},
  {0xE5,0xDF,0x2B}, {0xE6,0xBB,0xA5}, {0xE7,0x79,0xFB},
  {0xE6,0xF7,0xAE}, {0xE5,0xFD,0x2F}, {0xE6,0x4D,0x4F},
  {0xE6,0xCF,0x8D}, {0xE5,0xAD,0x0E}, {0xE7,0x33,0xD7},
  {0xE6,0x9D,0x91}, {0xE6,0x1B,0x33}, {0xE6,0xE3,0xA5},
  {0xE5,0xC1,0x16}, {0xE7,0x15,0xC2}, {0xE5,0xF3,0x33},
  {0xE6,0x6B,0x64}, {0xE7,0x51,0xDB}, {0xE6,0x39,0x58},
};
#define FRF_STEP_HZ 61.03515625

#define RAIN_MM_PER_TIP 0.2f   // 0.2 mm collector; use 0.254 for 0.01" collector
#define MAX_MISSES      8

// ---------------- CC1101 low-level ----------------
#define SRES   0x30
#define SCAL   0x33
#define SRX    0x34
#define SIDLE  0x36
#define SFRX   0x3A
#define RXBYTES 0x3B
#define RSSI_ST 0x34

SPIClass ccSPI(HSPI);   // separate from the display's SPI host
SPISettings ccSet(4000000, MSBFIRST, SPI_MODE0);

static void ccCsLow()  { digitalWrite(CC_CS, LOW);  delayMicroseconds(5); }
static void ccCsHigh() { digitalWrite(CC_CS, HIGH); }

static void ccStrobe(uint8_t s) {
  ccSPI.beginTransaction(ccSet); ccCsLow();
  ccSPI.transfer(s);
  ccCsHigh(); ccSPI.endTransaction();
}
static void ccWrite(uint8_t a, uint8_t v) {
  ccSPI.beginTransaction(ccSet); ccCsLow();
  ccSPI.transfer(a); ccSPI.transfer(v);
  ccCsHigh(); ccSPI.endTransaction();
}
static uint8_t ccReadReg(uint8_t a, bool status = false) {
  ccSPI.beginTransaction(ccSet); ccCsLow();
  ccSPI.transfer(a | (status ? 0xC0 : 0x80));
  uint8_t v = ccSPI.transfer(0);
  ccCsHigh(); ccSPI.endTransaction();
  return v;
}
static void ccReadFifo(uint8_t* buf, uint8_t n) {
  ccSPI.beginTransaction(ccSet); ccCsLow();
  ccSPI.transfer(0xFF);  // burst read of the RX FIFO (read 0x80 | burst 0x40 | FIFO 0x3F)
  for (uint8_t i = 0; i < n; i++) buf[i] = ccSPI.transfer(0);
  ccCsHigh(); ccSPI.endTransaction();
}

static void ccSetFreq(uint32_t hz) {
  uint32_t w = (uint32_t)(((uint64_t)hz << 16) / 26000000ULL);
  ccWrite(0x0D, (w >> 16) & 0xFF);
  ccWrite(0x0E, (w >> 8) & 0xFF);
  ccWrite(0x0F, w & 0xFF);
}

static void ccGoRx(uint8_t chanIdx) {
  ccStrobe(SIDLE);
  uint32_t frf = ((uint32_t)FRF_AU[chanIdx][0] << 16) | ((uint32_t)FRF_AU[chanIdx][1] << 8) | FRF_AU[chanIdx][2];
  ccSetFreq((uint32_t)(frf * FRF_STEP_HZ + 0.5));
  ccStrobe(SFRX);
  ccStrobe(SRX);   // MCSM0 auto-calibrates on IDLE->RX
}

static bool ccInit() {
  pinMode(NFC_CS, OUTPUT); digitalWrite(NFC_CS, HIGH);   // keep NFC chip deselected
  pinMode(CC_CS, OUTPUT);  digitalWrite(CC_CS, HIGH);
  pinMode(RF_SW0, OUTPUT); digitalWrite(RF_SW0, HIGH);   // 868/915 MHz path (SW0=1)
  ccSPI.begin(CC_SCK, CC_MISO, CC_MOSI, CC_CS);
  ccStrobe(SRES); delay(10);

  uint8_t ver = ccReadReg(0x31, true);   // VERSION
  if (ver == 0x00 || ver == 0xFF) return false;

  ccWrite(0x00, 0x6F);  // IOCFG2: GDO2 = inverted "HW to 0" -> drives RF_SW1 high
  ccWrite(0x02, 0x06);  // IOCFG0: sync detect (unused, we poll)
  ccWrite(0x03, 0x07);  // FIFOTHR
  ccWrite(0x04, 0xCB);  // SYNC1  (Davis sync 0xCB89)
  ccWrite(0x05, 0x89);  // SYNC0
  ccWrite(0x06, 10);    // PKTLEN = 10 bytes
  ccWrite(0x07, 0x04);  // PKTCTRL1: append RSSI/LQI, no addr check
  ccWrite(0x08, 0x00);  // PKTCTRL0: fixed length, no CRC (Davis CRC done in SW)
  ccWrite(0x0B, 0x06);  // FSCTRL1
  ccWrite(0x10, 0xC9);  // MDMCFG4: ~100 kHz RX BW, DRATE_E=9
  ccWrite(0x11, 0x83);  // MDMCFG3: DRATE_M -> ~19.2 kBaud
  ccWrite(0x12, 0x02);  // MDMCFG2: 2-FSK, 16/16 sync, no Manchester
  ccWrite(0x13, 0x22);  // MDMCFG1
  ccWrite(0x14, 0xF8);  // MDMCFG0
  ccWrite(0x15, 0x24);  // DEVIATN ~9.5 kHz
  ccWrite(0x17, 0x3C);  // MCSM1: stay in RX after packet
  ccWrite(0x18, 0x18);  // MCSM0: auto-cal IDLE->RX/TX
  ccWrite(0x19, 0x16);  // FOCCFG
  ccWrite(0x1A, 0x6C);  // BSCFG
  ccWrite(0x1B, 0x43);  // AGCCTRL2
  ccWrite(0x1C, 0x40);  // AGCCTRL1
  ccWrite(0x1D, 0x91);  // AGCCTRL0
  ccWrite(0x21, 0xB6);  // FREND1
  ccWrite(0x22, 0x10);  // FREND0
  ccWrite(0x23, 0xEA);  // FSCAL3
  ccWrite(0x24, 0x2A);  // FSCAL2
  ccWrite(0x25, 0x00);  // FSCAL1
  ccWrite(0x26, 0x1F);  // FSCAL0
  ccWrite(0x29, 0x59);  // FSTEST
  ccWrite(0x2C, 0x81);  // TEST2
  ccWrite(0x2D, 0x35);  // TEST1
  ccWrite(0x2E, 0x09);  // TEST0
  return true;
}

// ---------------- Davis decoding ----------------
static uint8_t revByte(uint8_t b) {
  b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
  b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
  b = (b & 0xAA) >> 1 | (b & 0x55) << 1;
  return b;
}
static uint16_t crc16ccitt(const uint8_t* d, uint8_t n) {
  uint16_t c = 0;
  for (uint8_t i = 0; i < n; i++) {
    c ^= (uint16_t)d[i] << 8;
    for (uint8_t j = 0; j < 8; j++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1);
  }
  return c;
}

struct Wx {
  float tempC = NAN, hum = NAN, solar = NAN, uv = NAN, superCap = NAN;
  int   windMph = -1, gustMph = -1, windDir = -1, rainTips = -1;
  bool  batLow = false;
  int   rssi = 0;
} wx;

static uint8_t issId = 1;
static uint32_t pktOk = 0, pktBad = 0, lastRxMs = 0;

static void decode(const uint8_t* p) {
  uint8_t type = p[0] >> 4;
  wx.batLow  = p[0] & 0x08;
  wx.windMph = p[1];
  wx.windDir = (int)(p[2] * 1.40625f + 0.3f) % 360;

  switch (type) {
    case 0x8: wx.tempC = (((int16_t)((p[3] << 8) | p[4])) / 160.0f - 32.0f) / 1.8f; break;
    case 0xA: wx.hum   = ((((uint16_t)p[4] >> 4) << 8) | p[3]) / 10.0f; break;
    case 0x9: wx.gustMph = p[3]; break;
    case 0xE: wx.rainTips = p[3] & 0x7F; break;
    case 0x6: { uint16_t r = (((p[3] << 8) | p[4]) >> 6) & 0x3FF; if (r != 0x3FF) wx.solar = r * 1.757936f; } break;
    case 0x4: { uint16_t r = (((p[3] << 8) | p[4]) >> 6) & 0x3FF; if (r != 0x3FF) wx.uv = r / 50.0f; } break;
    case 0x2: { uint16_t r = ((p[3] << 2) | (p[4] >> 6)) & 0x3FF; wx.superCap = r / 100.0f; } break;
    default: break;
  }
}

// Returns true if a valid packet for our ID was received
static bool pollPacket() {
  uint8_t rb = ccReadReg(RXBYTES, true);
  if (rb != ccReadReg(RXBYTES, true)) return 0;   // RXBYTES can misread while a byte arrives; retry next loop
  if (rb & 0x80) {                      // overflow
    ccStrobe(SIDLE); ccStrobe(SFRX); ccStrobe(SRX);
    return false;
  }
  if ((rb & 0x7F) < 12) return false;   // 10 data + RSSI + LQI

  uint8_t buf[12];
  ccReadFifo(buf, 12);
  int8_t r = (int8_t)buf[10];
  float rssi = (r >= 0 ? r / 2.0f - 74 : (r - 256) / 2.0f - 74);

  uint8_t p[10];
  for (uint8_t i = 0; i < 10; i++) p[i] = revByte(buf[i]);

  uint16_t crc = crc16ccitt(p, 6);
  if (crc != (uint16_t)((p[6] << 8) | p[7])) { pktBad++; return false; }
  if (((p[0] & 0x07) + 1) != issId) return false;   // different station

  pktOk++;
  wx.rssi = (int)rssi;
  decode(p);
  return true;
}

// ---------------- Hop following ----------------
static bool     locked = false;
static uint8_t  seqIdx = 0;         // current position in the hop table (FRF_AU)
static uint32_t nextDeadline = 0;
static uint8_t  misses = 0;

static uint32_t intervalMs() { return (40 + issId) * 1000UL / 16; }

static void resync() {
  locked = false; misses = 0; seqIdx = 0;
  ccGoRx(seqIdx);
}

// ---------------- UI ----------------
static const char* compass(int d) {
  static const char* n[] = {"N","NNE","NE","ENE","E","ESE","SE","SSE","S","SSW","SW","WSW","W","WNW","NW","NNW"};
  return n[((d * 16 + 180) / 360) % 16];
}

static void drawUI() {
  auto& d = M5Cardputer.Display;
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  char l[48];

  d.setTextSize(1);
  d.setCursor(2, 2);
  snprintf(l, sizeof l, "Davis ISS id%u  %-8s ch%02u    ", issId, locked ? "LOCKED" : "SEARCHING", seqIdx);
  d.setTextColor(locked ? TFT_GREEN : TFT_YELLOW, TFT_BLACK); d.print(l);

  d.setTextColor(TFT_WHITE, TFT_BLACK); d.setTextSize(2);
  d.setCursor(2, 16);
  if (isnan(wx.tempC)) snprintf(l, sizeof l, "T --.-C H --%%    ");
  else if (isnan(wx.hum)) snprintf(l, sizeof l, "T %.1fC H --%%    ", wx.tempC);
  else snprintf(l, sizeof l, "T %.1fC H %.0f%%   ", wx.tempC, wx.hum);
  d.print(l);

  d.setCursor(2, 36);
  if (wx.windMph < 0) snprintf(l, sizeof l, "Wind --          ");
  else snprintf(l, sizeof l, "W %dkph %-3s    ", (int)(wx.windMph * 1.609f + 0.5f), compass(wx.windDir));
  d.print(l);

  d.setCursor(2, 56);
  if (wx.gustMph < 0) snprintf(l, sizeof l, "Gust --  ");
  else snprintf(l, sizeof l, "Gust %dkph  ", (int)(wx.gustMph * 1.609f + 0.5f));
  d.print(l);

  d.setCursor(2, 76);
  if (wx.rainTips < 0) snprintf(l, sizeof l, "Rain --      ");
  else snprintf(l, sizeof l, "Rain %.1fmm  ", wx.rainTips * RAIN_MM_PER_TIP);
  d.print(l);

  d.setTextSize(1);
  d.setCursor(2, 98);
  snprintf(l, sizeof l, "Sol %s  UV %s  SC %s   ",
           isnan(wx.solar) ? "--" : String((int)wx.solar).c_str(),
           isnan(wx.uv) ? "--" : String(wx.uv, 1).c_str(),
           isnan(wx.superCap) ? "--" : String(wx.superCap, 1).c_str());
  d.print(l);

  d.setCursor(2, 109);
  snprintf(l, sizeof l, "Bat %s  RSSI %d  ok %lu bad %lu   ", wx.batLow ? "LOW" : "OK", wx.rssi,
           (unsigned long)pktOk, (unsigned long)pktBad);
  d.print(l);

  d.setCursor(2, 122);
  uint32_t age = lastRxMs ? (millis() - lastRxMs) / 1000 : 0;
  snprintf(l, sizeof l, "age %lus  1-8:ID  r:resync      ", (unsigned long)age);
  d.print(l);
}

// Force landscape (width > height). Press 'o' to flip 180 degrees if it comes up upside down.
static void fixRotation(bool flip = false) {
  auto& d = M5Cardputer.Display;
  uint8_t r = d.getRotation();
  if (flip) r = (r + 2) % 4;
  d.setRotation(r);
  if (d.width() < d.height()) d.setRotation((r + 1) % 4);
  d.fillScreen(TFT_BLACK);
}

// ---------------- Arduino ----------------
void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  fixRotation();
  M5Cardputer.Display.setTextSize(2);
  M5Cardputer.Display.setCursor(4, 4);

  if (!ccInit()) {
    M5Cardputer.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5Cardputer.Display.println("CC1101 not found");
    M5Cardputer.Display.setTextSize(1);
    M5Cardputer.Display.println("Check wiring / pins in sketch");
    while (true) delay(1000);
  }
  resync();
}

void loop() {
  M5Cardputer.update();

  if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) {
    for (char c : M5Cardputer.Keyboard.keysState().word) {
      if (c >= '1' && c <= '8') { issId = c - '0'; resync(); }
      else if (c == 'r') resync();
      else if (c == 'o') fixRotation(true);
    }
  }

  uint32_t now = millis();

  if (pollPacket()) {
    lastRxMs = now;
    locked = true;
    misses = 0;
    seqIdx = (seqIdx + 1) % 51;
    nextDeadline = now + intervalMs();
    ccGoRx(seqIdx);               // already waiting on the next channel
  } else if (locked && (int32_t)(now - (nextDeadline + 150)) >= 0) {
    // Missed one: assume it still hopped, move to the following slot
    if (++misses >= MAX_MISSES) {
      resync();
    } else {
      seqIdx = (seqIdx + 1) % 51;
      nextDeadline += intervalMs();
      ccGoRx(seqIdx);
    }
  }

  static uint32_t lastDraw = 0;
  if (now - lastDraw > 500) { lastDraw = now; drawUI(); }
  delay(2);
}
