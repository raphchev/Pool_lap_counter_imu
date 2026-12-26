// Pool lap counter: 50 Hz IMU logger for the ESP32-C3-DevKit-RUST-1.
//
// Press BOOT to start a recording, hold it for 1 s to stop. The LED flashes blue when a turn
// is detected. Each recording goes to its own 1.5 MB
// flash slot. tools/download.py fetches them over USB.
//
// Slots are erased ahead of time (at boot or by the ERASE command), never while
// recording: a sector erase stalls the CPU for longer than a sample period.
// Pages are self-contained, so a reset or flat battery loses at most 0.4 s.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_mac.h>
#include <esp_partition.h>
#include <soc/rtc.h>
#include <soc/usb_serial_jtag_struct.h>

#include "turn_detector.h"

// ---- Board pins ----
constexpr uint8_t PIN_SDA = 10, PIN_SCL = 8, PIN_RGB = 2, PIN_BUTTON = 9;

// ---- Settings ----
constexpr uint32_t CPU_RECORD_MHZ = 40;  // on battery
constexpr uint32_t CPU_USB_MHZ = 80;     // USB needs the PLL, which 40 MHz turns off
constexpr uint32_t DEBOUNCE_MS = 30;
constexpr uint32_t STOP_HOLD_MS = 1000;
constexpr uint32_t TURN_FLASH_MS = 200;
constexpr uint32_t IMU_TIMEOUT_MS = 1000;
constexpr uint32_t TEMP_PERIOD_US = 60 * 1000000;
constexpr uint8_t LED_LEVEL = 24;        // 0-255

// ---- Flash layout (keep in step with tools/download.py) ----
constexpr uint32_t SLOT_SIZE = 1536 * 1024;  // about 41 min
constexpr uint32_t PAGE_SIZE = 256;
constexpr uint32_t PAGES_PER_SLOT = SLOT_SIZE / PAGE_SIZE;
constexpr uint32_t ERASE_BLOCK = 64 * 1024;
constexpr int MAX_SLOTS = 2;
constexpr uint8_t SAMPLES_PER_PAGE = 20;
constexpr uint16_t PAGE_MAGIC = 0x4C50;
constexpr int16_t NO_TEMP = INT16_MIN;
constexpr uint32_t READ_MAX = 4096;

struct __attribute__((packed)) FileHeader {  // page 0 of a slot
  char magic[8];
  uint32_t recId;
  uint16_t odrHz, accelFsG, gyroFsDps, samplesPerPage;
  uint8_t mac[6];
  uint16_t cpuMhz;
  uint32_t crc;
};

struct __attribute__((packed)) DataPage {  // pages 1..6143
  uint16_t magic;
  uint8_t count;
  uint8_t turns;    // turns detected so far (0xFF in files from older firmware)
  uint16_t seq;     // 1-based, equals the page number
  int16_t tempRaw;  // degC = raw / 128 + 25, once a minute, otherwise NO_TEMP
  uint32_t tUs;     // time of the first sample since recording start
  uint32_t crc;     // over the page without this field
  int16_t s[SAMPLES_PER_PAGE][6];  // ax ay az gx gy gz
};
static_assert(sizeof(DataPage) == PAGE_SIZE, "page must be one flash page");

// ---- State ----
struct Slot { bool used; uint32_t recId; uint32_t bytes; };
static Slot slots[MAX_SLOTS];
static int slotCount = 0;
static const esp_partition_t *part = nullptr;
static bool imuOk = false;

static int recSlot = -1;  // -1 when idle
static bool recSlow = false;
static uint32_t recPage, recSamples, lastSampleMs, nextTempUs;
static int64_t recStartUs;
static DataPage page;
static uint8_t ioBuf[READ_MAX];
static TurnDetector detector;
static bool flashing = false;
static uint32_t flashMs;

static uint32_t crc32(const void *data, size_t len, uint32_t crc = 0) {  // same as zlib
  static const uint32_t T[16] = {
      0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
      0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
      0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
  const uint8_t *p = static_cast<const uint8_t *>(data);
  crc = ~crc;
  while (len--) {
    crc ^= *p++;
    crc = (crc >> 4) ^ T[crc & 15];
    crc = (crc >> 4) ^ T[crc & 15];
  }
  return ~crc;
}

// ---- LED (WS2812) ----
// Not neopixelWrite(): its timing is only right with an 80 MHz bus, and ours drops to 40.
static void led(uint8_t r, uint8_t g, uint8_t b) {
  static rmt_obj_t *rmt = rmtInit(PIN_RGB, RMT_TX_MODE, RMT_MEM_64);
  if (!rmt) return;
  // rmtSetTick() assumes 80 MHz, so scale the request to get real 100 ns ticks.
  rmtSetTick(rmt, 100.0f * rtc_clk_apb_freq_get() / 80000000);
  uint32_t grb = (uint32_t)g << 16 | (uint32_t)r << 8 | b;
  rmt_data_t bits[24];
  for (int i = 0; i < 24; i++) {
    bool one = grb >> (23 - i) & 1;
    bits[i].level0 = 1;
    bits[i].duration0 = one ? 8 : 4;
    bits[i].level1 = 0;
    bits[i].duration1 = one ? 4 : 8;
  }
  rmtWriteBlocking(rmt, bits, 24);
}
static void ledOff() { led(0, 0, 0); }
static void blinkRed(int n) {
  while (n--) {
    led(LED_LEVEL, 0, 0); delay(120);
    ledOff(); delay(120);
  }
}

// ---- ICM-42670-P ----
namespace imu {
constexpr uint8_t ADDR = 0x68, WHO_AM_I_VALUE = 0x67;
constexpr uint8_t SIGNAL_PATH_RESET = 0x02, TEMP_DATA1 = 0x09, ACCEL_DATA_X1 = 0x0B, PWR_MGMT0 = 0x1F,
                  GYRO_CONFIG0 = 0x20, ACCEL_CONFIG0 = 0x21, GYRO_CONFIG1 = 0x23,
                  ACCEL_CONFIG1 = 0x24, INT_STATUS_DRDY = 0x39, WHO_AM_I = 0x75;

static bool write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool read(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, n) != n) return false;
  Wire.readBytes(buf, n);
  return true;
}
static bool begin() {
  uint8_t id = 0;
  write(SIGNAL_PATH_RESET, 0x10);  // soft reset
  delay(10);
  return read(WHO_AM_I, &id, 1) && id == WHO_AM_I_VALUE;
}
static bool start() {
  bool ok = write(GYRO_CONFIG0, 0x0A)       // +-2000 dps, 50 Hz
            && write(ACCEL_CONFIG0, 0x0A)   // +-16 g, 50 Hz
            && write(GYRO_CONFIG1, 0x07)    // 16 Hz low-pass, below the 25 Hz Nyquist limit
            && write(ACCEL_CONFIG1, 0x07)
            && write(PWR_MGMT0, 0x0F);      // both on, low noise
  delay(200);  // gyro start-up and filter settling
  uint8_t st;
  return ok && read(INT_STATUS_DRDY, &st, 1);  // also clears a stale flag
}
static void stop() { write(PWR_MGMT0, 0x00); }

// 1 = new sample, 0 = nothing yet, -1 = bus error
static int poll(int16_t out[6]) {
  uint8_t st, b[12];
  if (!read(INT_STATUS_DRDY, &st, 1)) return -1;
  if (!(st & 1)) return 0;
  if (!read(ACCEL_DATA_X1, b, sizeof b)) return -1;
  for (int i = 0; i < 6; i++) out[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
  return 1;
}

static int16_t temperature() {
  uint8_t b[2];
  return read(TEMP_DATA1, b, 2) ? (int16_t)(b[0] << 8 | b[1]) : NO_TEMP;
}
}  // namespace imu

// ---- Slots ----
static bool pageBlank(int slot, uint32_t pg) {
  uint32_t w[PAGE_SIZE / 4];
  if (esp_partition_read(part, slot * SLOT_SIZE + pg * PAGE_SIZE, w, sizeof w) != ESP_OK) return false;
  for (uint32_t v : w) if (v != 0xFFFFFFFF) return false;
  return true;
}

static bool eraseSlot(int slot) {
  // Header goes last, so an interrupted erase still leaves the slot marked used.
  for (int32_t off = SLOT_SIZE - ERASE_BLOCK; off >= 0; off -= ERASE_BLOCK) {
    if (esp_partition_erase_range(part, slot * SLOT_SIZE + off, ERASE_BLOCK) != ESP_OK) return false;
    delay(1);  // keep the watchdog fed
  }
  slots[slot] = {false, 0, 0};
  return true;
}

static void scanSlot(int slot) {
  FileHeader h;
  esp_partition_read(part, slot * SLOT_SIZE, &h, sizeof h);
  if (memcmp(h.magic, "LAPLOG01", 8) == 0 && h.crc == crc32(&h, offsetof(FileHeader, crc))) {
    uint32_t lo = 1, hi = PAGES_PER_SLOT;  // find the first blank page
    while (lo < hi) {
      uint32_t mid = (lo + hi) / 2;
      if (pageBlank(slot, mid)) hi = mid; else lo = mid + 1;
    }
    slots[slot] = {true, h.recId, lo * PAGE_SIZE};
    return;
  }
  slots[slot] = {false, 0, 0};
  for (uint32_t pg = 0; pg < PAGES_PER_SLOT; pg++) {
    if (!pageBlank(slot, pg)) {
      led(0, 0, LED_LEVEL);
      eraseSlot(slot);
      ledOff();
      return;
    }
  }
}

// ---- Recording ----
static void usbReattach() {  // make the host enumerate us again after the PLL was off
  USB_SERIAL_JTAG.conf0.dp_pullup = 0;
  USB_SERIAL_JTAG.conf0.pad_pull_override = 1;
  delay(50);
  USB_SERIAL_JTAG.conf0.pad_pull_override = 0;
  USB_SERIAL_JTAG.conf0.dp_pullup = 1;
}

static void newPage() {
  memset(&page, 0xFF, sizeof page);
  page.count = 0;
}

static bool flushPage() {
  if (page.count == 0) return true;
  page.magic = PAGE_MAGIC;
  page.seq = recPage;
  page.turns = detector.turns();
  page.crc = crc32(page.s, sizeof page.s, crc32(&page, offsetof(DataPage, crc)));
  bool ok = esp_partition_write(part, recSlot * SLOT_SIZE + recPage * PAGE_SIZE, &page, PAGE_SIZE) == ESP_OK;
  recPage++;
  newPage();
  return ok;
}

static const char *startRecording() {  // nullptr on success
  if (recSlot >= 0) return "already recording";
  int slot = -1;
  for (int i = 0; i < slotCount && slot < 0; i++) if (!slots[i].used) slot = i;
  if (slot < 0) return "all slots full";
  if (!imuOk) imuOk = imu::begin();
  if (!imuOk || !imu::start()) { imuOk = false; return "IMU not responding"; }

  Preferences nvs;
  nvs.begin("laplog");
  uint32_t id = nvs.getUInt("id", 0) + 1;
  nvs.putUInt("id", id);
  nvs.end();

  // With a computer attached, stay at 80 MHz so USB keeps working for bench tests.
  recSlow = !HWCDC::isPlugged();
  FileHeader h = {};
  memcpy(h.magic, "LAPLOG01", 8);
  h.recId = id;
  h.odrHz = 50; h.accelFsG = 16; h.gyroFsDps = 2000; h.samplesPerPage = SAMPLES_PER_PAGE;
  esp_read_mac(h.mac, ESP_MAC_WIFI_STA);
  h.cpuMhz = recSlow ? CPU_RECORD_MHZ : CPU_USB_MHZ;
  h.crc = crc32(&h, offsetof(FileHeader, crc));
  if (esp_partition_write(part, slot * SLOT_SIZE, &h, sizeof h) != ESP_OK) {
    imu::stop();
    return "flash write failed";
  }

  slots[slot] = {true, id, PAGE_SIZE};
  recSlot = slot;
  recPage = 1;
  recSamples = 0;
  nextTempUs = 0;
  newPage();
  detector.reset();
  flashing = false;
  led(0, LED_LEVEL, 0);
  if (recSlow) setCpuFrequencyMhz(CPU_RECORD_MHZ);
  recStartUs = esp_timer_get_time();
  lastSampleMs = millis();
  return nullptr;
}

static void stopRecording(bool error = false) {
  if (recSlot < 0) return;
  detector.finish();
  if (!flushPage()) error = true;
  slots[recSlot].bytes = recPage * PAGE_SIZE;
  recSlot = -1;
  if (recSlow) {
    setCpuFrequencyMhz(CPU_USB_MHZ);
    delay(5);
    usbReattach();
  }
  imu::stop();
  ledOff();
  if (error) blinkRed(5);
}

static void recordStep() {
  if (flashing && millis() - flashMs >= TURN_FLASH_MS) {
    flashing = false;
    led(0, LED_LEVEL, 0);
  }
  int16_t v[6];
  int r = imu::poll(v);
  if (r <= 0) {
    if (millis() - lastSampleMs > IMU_TIMEOUT_MS) { imuOk = false; stopRecording(true); }
    return;
  }
  lastSampleMs = millis();
  uint32_t tUs = (uint32_t)(esp_timer_get_time() - recStartUs);
  if (detector.add(v, tUs * 1e-6f)) {
    led(0, 0, LED_LEVEL);
    flashing = true;
    flashMs = millis();
  }
  if (page.count == 0) {
    page.tUs = tUs;
    page.tempRaw = NO_TEMP;
    if (tUs >= nextTempUs) {
      page.tempRaw = imu::temperature();
      nextTempUs += TEMP_PERIOD_US;
    }
  }
  memcpy(page.s[page.count++], v, sizeof v);
  recSamples++;
  if (page.count == SAMPLES_PER_PAGE) {
    if (!flushPage()) stopRecording(true);
    else if (recPage >= PAGES_PER_SLOT) stopRecording();  // slot full
  }
}

// ---- USB commands, one per line. Replies start with OK, ERR, SLOT or DATA. ----
static void handleCommand(const char *cmd) {
  unsigned a, b, c;
  if (!strcmp(cmd, "LIST")) {
    for (int i = 0; i < slotCount; i++) {
      const char *state = i == recSlot ? "RECORDING" : slots[i].used ? "READY" : "EMPTY";
      uint32_t bytes = i == recSlot ? recPage * PAGE_SIZE : slots[i].bytes;
      Serial.printf("SLOT %d %s %u %u\n", i, state, (unsigned)slots[i].recId, (unsigned)bytes);
    }
    Serial.printf("OK imu=%d samples=%u turns=%u\n", imuOk, (unsigned)recSamples, detector.turns());
  } else if (!strcmp(cmd, "START")) {
    const char *err = startRecording();
    if (err) Serial.printf("ERR %s\n", err); else Serial.println("OK");
  } else if (!strcmp(cmd, "STOP")) {
    stopRecording();
    Serial.println("OK");
  } else if (recSlot >= 0) {
    Serial.println("ERR busy recording");
  } else if (sscanf(cmd, "READ %u %u %u", &a, &b, &c) == 3) {
    if (a >= (unsigned)slotCount || c == 0 || c > READ_MAX || b > SLOT_SIZE - c ||
        esp_partition_read(part, a * SLOT_SIZE + b, ioBuf, c) != ESP_OK) {
      Serial.println("ERR bad read");
      return;
    }
    Serial.printf("DATA %u %08x\n", c, (unsigned)crc32(ioBuf, c));
    Serial.write(ioBuf, c);
  } else if (sscanf(cmd, "ERASE %u %u", &a, &b) == 2) {
    // The recording id must match, so a stale command can't erase a newer one.
    if (a >= (unsigned)slotCount || !slots[a].used || slots[a].recId != b) {
      Serial.println("ERR no such recording");
      return;
    }
    led(0, 0, LED_LEVEL);
    bool ok = eraseSlot(a);
    ledOff();
    Serial.println(ok ? "OK" : "ERR erase failed");
  } else {
    Serial.println("ERR unknown command");
  }
}

static void serviceSerial() {
  static char line[48];
  static size_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      line[n] = 0;
      if (n) handleCommand(line);
      n = 0;
    } else if (ch != '\r' && n < sizeof line - 1) {
      line[n++] = ch;
    }
  }
}

static void serviceButton() {  // press to start, hold to stop
  static bool stable = true, last = true, armed = false;
  static uint32_t changed = 0;
  bool now = digitalRead(PIN_BUTTON);
  if (now != last) { last = now; changed = millis(); }
  uint32_t held = millis() - changed;
  if (now != stable && held >= DEBOUNCE_MS) {
    stable = now;
    armed = !now && recSlot >= 0;  // the press that starts a recording can't also stop it
    if (!now && recSlot < 0 && startRecording()) blinkRed(3);
  }
  if (armed && !stable && !now && held >= STOP_HOLD_MS) {
    armed = false;
    stopRecording();
  }
}

void setup() {
  setCpuFrequencyMhz(CPU_USB_MHZ);
  Serial.setTxBufferSize(READ_MAX + 256);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(500);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  ledOff();
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  imuOk = imu::begin();

  part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "imulog");
  if (part) {
    slotCount = min<int>(MAX_SLOTS, part->size / SLOT_SIZE);
    for (int i = 0; i < slotCount; i++) scanSlot(i);
  }
  if (!imuOk || !part) blinkRed(5);
}

void loop() {
  if (recSlot >= 0) recordStep();
  serviceButton();
  serviceSerial();
  delay(4);
}
