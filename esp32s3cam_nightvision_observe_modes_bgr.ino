// Near-IR night vision monocular -- ESP32-S3 CAM V1.1 + GC9A01 240x240 display
// Works with an OV3660 or an OV5640 camera: the camera driver detects which one is
// fitted. For about 6 seconds after start-up the sensor ID is shown on screen
// (3660 = OV3660, 5640 = OV5640).
// NO EXTRA LIBRARIES: uses only SPI.h and esp_camera.h from the ESP32 core,
// with a small built-in GC9A01 driver.
//
// Performance: SPI @ 80 MHz + DMA (validated on this wiring). Dual-core pipeline
// keeps capture/process on one core and display on the other. YUV path kept so
// edge detection uses real 8-bit luminance.
// OV3660 defaults: H-mirror ON, V-flip ON (menu rows H/V can change either).
//
// Display pins for this board (GPIO21 is not broken out):
//   MOSI=47  SCLK=14  CS=41  DC=42  RST=43  BL=48
//
// 20 settings, each with and without EDGE HIGHLIGHTING:
//   L1-L4 = low-gain settings for bright / supplemental IR (L1 dimmest)
//   1-10  = night gain levels (10 = the old BOOST setting)
//   F1-F3 = capped exposure, modest gain: higher frame rate
//   B1-B3 = capped exposure, boosted gain: higher frame rate, brighter, grainier
// After the last setting the cycle repeats all of them with edge highlighting on,
// then goes back to plain again.
//
// BOOT button (GPIO0), normal mode:
//   short press (under 0.8 s) = next setting
//   medium hold (0.8 - 2 s)   = cycle LCD backlight (4% -> 15% -> 50% -> 100%; boots at 50%)
//   long hold   (over 2 s)    = open the MENU
// BOOT button, inside the MENU (a panel appears on the picture):
//   short press = change the value of the selected row
//   medium hold = move to the next row
//   long hold   = close the menu
//   Row F  = picture filter / tint: grey, green, amber, red, blue, colour
//   Row E  = edge highlight colour: yellow, red, green, cyan, magenta, white
//   Row M  = stationary observation: 0 = off, 1 = boxes (with P / V / A letters),
//            2 = thin red edge highlight on moving objects only. While it is on, the
//            normal whole-picture edge highlight (row E / the E setting) is switched off.
//   Row S  = motion sensitivity 1-5 (5 = most sensitive)
//   Row H  = horizontal mirror on/off (for different camera modules / optics)
//   Row V  = vertical flip on/off
//   Row AE = AE target bias -2..+2 (shifts auto-exposure brightness when AEC is on)
//   Row GC = gain ceiling 2x..128x (max AGC gain the sensor may use)
//   Row N  = night mode (AEC2): allows slower frame rate for more exposure
//   Row W  = auto white balance on/off (mainly affects colour filter mode)
//
// Status overlay (bottom-centre; backlight bars beside it):
//   square          = current filter colour
//   first number    = setting L1-L4, 1-10, F1-F3 or B1-B3 (cyan), "E" after it = edges on
//   second number   = frames per second (green)
//   4 bars          = backlight level
//
// Stationary observation (menu row M). Whole-picture edge highlighting is off in both modes.
//   Mode 1: a box round each moving object and a letter above it. Colour = guess:
//     red P = person, blue V = vehicle, green A = animal, yellow ? = not sure.
//   Mode 2: moving objects get a thin red edge highlight (only them, the rest of the
//     picture is untouched). No guessing, no letters.
//   A red bar appears at the top-left while a person is being followed. The labels are a
//   best guess from the shape and movement of each object (tall and narrow = person, wide
//   and big or fast and straight = vehicle, wide and small = animal). There is no neural
//   network and no extra library. Anything that stands completely still is not seen.
//   Tuning values are in the "tuning" blocks of the stationary-observation section.
//
// Board settings: ESP32S3 Dev Module, PSRAM = OPI PSRAM, Flash = 8MB.
// Start-up error colours: RED screen = no PSRAM, MAGENTA = camera init failed.
//
// Speed-ups (set to 0 to turn off if anything misbehaves):
//   USE_PIPELINE : camera capture + processing run on one CPU core while the other
//                  core sends the previous frame to the screen
//   USE_DMA_SPI  : screen transfer uses DMA (falls back to the plain SPI library
//                  automatically if DMA is unavailable or fails to start)

#define USE_PIPELINE 1
#define USE_DMA_SPI  1

// 1 = capture YUV422 and convert to RGB565 on the ESP32, with edge detection working
// on true 8-bit brightness (looked better in testing). 0 = camera outputs RGB565.
#define CAPTURE_YUV  1
// If CAPTURE_YUV is 1 and the picture looks wrong (grainy/striped or odd colours),
// try 1 here: it switches the expected byte order from YUYV to UYVY.
#define YUV_ORDER_UYVY 0

#include <SPI.h>
#include "esp_camera.h"

#if USE_DMA_SPI && defined(__has_include)
#if __has_include(<driver/spi_master.h>)
#include <driver/spi_master.h>
#include <esp_heap_caps.h>
#define LCD_DMA 1
#endif
#endif
#ifndef LCD_DMA
#define LCD_DMA 0
#endif

// OV5640 autofocus. Only used if (a) an OV5640 is detected, (b) its lens has autofocus and
// (c) the "OV5640 Auto Focus for ESP32 Camera" library is installed. Otherwise ignored.
#define USE_OV5640_AF 1
#if USE_OV5640_AF && defined(__has_include)
#if __has_include("ESP32_OV5640_AF.h")
#include "ESP32_OV5640_AF.h"
#define OV5640_AF_AVAILABLE 1
#endif
#endif
#ifndef OV5640_AF_AVAILABLE
#define OV5640_AF_AVAILABLE 0
#endif

// 1 = ask the compiler to optimise this sketch for speed (the ESP32 core normally
// optimises for size). Set to 0 if the build complains.
#define FORCE_SPEED_OPT 1
#if FORCE_SPEED_OPT
#pragma GCC optimize ("O3")
#endif

// ---------- LCD pins ----------
// ESP32-S3 CAM V1.1 — only pins that are broken out on this board
#define TFT_MOSI 47
#define TFT_SCLK 14
#define TFT_CS   41
#define TFT_DC   42
#define TFT_RST  43
#define TFT_BL   48
#define BTN_PIN  0

#define SPI_HZ   40000000   // 40 MHz — more reliable on cold boot than 80 MHz with GC9A01
#define ROW_OFF  0          // GC9A01 is 240x240, no offset
#define SCR_W    240
#define SCR_H    240
#define STRIP_H  20         // work-buffer height used when clearing the screen
// Camera resolution. 240x240 fills the screen width. Smaller sizes (for example
// FRAMESIZE_HQVGA = 240x176, FRAMESIZE_QQVGA = 160x120) leave black borders; the
// picture is always centred on the screen.
#define CAM_FRAMESIZE FRAMESIZE_240X240
#define SWAP_BYTES 0        // set to 1 if red and blue look swapped
#define PANEL_BGR  1        // display colour order: 1 = swap red and blue on the screen (use this if red
                            // things look blue and blue things look red), 0 = normal. Change only this number.

// ---------- Camera pins (ESP32-S3 CAM V1.1 / Goouuu / Freenove style) ----------
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM   13
#define Y2_GPIO_NUM     11
#define Y3_GPIO_NUM     9
#define Y4_GPIO_NUM     8
#define Y5_GPIO_NUM     10
#define Y6_GPIO_NUM     12
#define Y7_GPIO_NUM     18
#define Y8_GPIO_NUM     17
#define Y9_GPIO_NUM     16

// Default flips for OV3660 (overridden at runtime by menu rows H and V)
#define IMG_VFLIP    1
#define IMG_HMIRROR  1
// OV5640 often needs the same; menu H/V can still change either at runtime
#define OV5640_VFLIP    1
#define OV5640_HMIRROR  1

// Status LED. Set to -1 (GPIO48 is now used for display backlight).
#define LED_GPIO -1

// Edge highlighting. Each setting has its own sensitivity in the table below.
// EDGE_SCALE adjusts them all at once, in percent: below 100 = more edges (and more
// noise), above 100 = fewer edges.
#define EDGE_SCALE     100
#define EDGE_THICK     0        // 0 = 1-pixel highlights, 1 = 2 pixels thick

// ---------- types used by function parameters ----------
// (kept ahead of every function: the Arduino build inserts a prototype for each function
// near the top of the file, and a prototype can only mention types that are already defined)
#define RING_N      12                  // trail positions kept per object (one every 100 ms)
struct MotionTrack {
  bool used, moved, lost;
  uint8_t age, cls, votes[4];
  float x0, y0, x1, y1;          // box in blocks (x1, y1 = last block, inclusive)
  float cx, cy;                  // box centre
  float vx, vy;                  // velocity, blocks per second
  float sW, sH;                  // smoothed box size
  float speed, straight;         // blocks per second; 0..1 (1 = dead straight path)
  float ax, ay;                  // anchor: where it last moved to
  uint32_t tSeen, tAnchor;       // ms
  uint8_t rn, rh;                // trail samples stored / index of the newest
  float rx[RING_N], ry[RING_N];
  uint32_t rt[RING_N];
};
struct MotionDet { int16_t x0, y0, x1, y1, n; };

// =====================================================================
//  Minimal GC9A01 driver (240x240)
// =====================================================================
SPIClass lcdSPI(HSPI);
static const SPISettings lcdSettings(SPI_HZ, MSBFIRST, SPI_MODE0);
static uint8_t stripBuf[SCR_W * STRIP_H * 2];   // 9600 bytes, used for clearing the screen

// ---------- low-level SPI backend: DMA if available, otherwise the SPI library ----------
#if LCD_DMA
#define DMA_CHUNK 8192                 // bytes per DMA transfer (even number)
static spi_device_handle_t lcdDev = NULL;
static uint8_t *dmaBuf[2] = {NULL, NULL};
static spi_transaction_t dmaTrans[2];
static bool useDma = false;

static bool dmaInit() {
  spi_bus_config_t bus = {};
  bus.mosi_io_num = TFT_MOSI;
  bus.miso_io_num = -1;
  bus.sclk_io_num = TFT_SCLK;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = DMA_CHUNK;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

  const uint32_t speeds[2] = {SPI_HZ, 40000000};   // try the full speed, then 40 MHz
  for (int i = 0; i < 2 && !lcdDev; i++) {
    spi_device_interface_config_t dev = {};
    dev.clock_speed_hz = speeds[i];
    dev.mode = 0;
    dev.spics_io_num = -1;             // chip-select is driven by hand
    dev.queue_size = 2;
    if (spi_bus_add_device(SPI2_HOST, &dev, &lcdDev) != ESP_OK) lcdDev = NULL;
  }
  if (!lcdDev) { spi_bus_free(SPI2_HOST); return false; }

  for (int i = 0; i < 2; i++)
    dmaBuf[i] = (uint8_t *)heap_caps_malloc(DMA_CHUNK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!dmaBuf[0] || !dmaBuf[1]) {
    for (int i = 0; i < 2; i++) { if (dmaBuf[i]) heap_caps_free(dmaBuf[i]); dmaBuf[i] = NULL; }
    spi_bus_remove_device(lcdDev);
    lcdDev = NULL;
    spi_bus_free(SPI2_HOST);
    return false;
  }
  return true;
}
#endif

static void spiInit() {
#if LCD_DMA
  useDma = dmaInit();
  if (useDma) return;
#endif
  lcdSPI.begin(TFT_SCLK, -1, TFT_MOSI, -1);
}

// Sends n bytes. With DMA: copies 8 KB pieces into internal memory and queues them,
// so the copy of one piece overlaps the DMA transfer of the previous one.
static void spiWrite(const uint8_t *d, size_t n) {
#if LCD_DMA
  if (useDma) {
    int inflight = 0, idx = 0;
    size_t off = 0;
    while (off < n) {
      size_t len = n - off;
      if (len > DMA_CHUNK) len = DMA_CHUNK;
      if (inflight == 2) {                               // both buffers busy: wait for the older one
        spi_transaction_t *done;
        spi_device_get_trans_result(lcdDev, &done, portMAX_DELAY);
        inflight--;
      }
      memcpy(dmaBuf[idx], d + off, len);
      memset(&dmaTrans[idx], 0, sizeof(spi_transaction_t));
      dmaTrans[idx].length = len * 8;                    // length is in bits
      dmaTrans[idx].tx_buffer = dmaBuf[idx];
      spi_device_queue_trans(lcdDev, &dmaTrans[idx], portMAX_DELAY);
      inflight++;
      idx ^= 1;
      off += len;
    }
    while (inflight > 0) {
      spi_transaction_t *done;
      spi_device_get_trans_result(lcdDev, &done, portMAX_DELAY);
      inflight--;
    }
    return;
  }
#endif
  lcdSPI.beginTransaction(lcdSettings);
  lcdSPI.writeBytes(d, n);
  lcdSPI.endTransaction();
}

void lcdCmd(uint8_t c) {
  digitalWrite(TFT_DC, LOW);
  digitalWrite(TFT_CS, LOW);
  spiWrite(&c, 1);
  digitalWrite(TFT_CS, HIGH);
}

void lcdData(const uint8_t *d, size_t n) {
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_CS, LOW);
  spiWrite(d, n);
  digitalWrite(TFT_CS, HIGH);
}

void lcdCmdData(uint8_t c, const uint8_t *d, size_t n) {
  lcdCmd(c);
  if (n) lcdData(d, n);
}

#define CMD(c, ...) do { const uint8_t d_[] = {__VA_ARGS__}; lcdCmdData(c, d_, sizeof(d_)); } while (0)

void lcdSetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  y0 += ROW_OFF;
  y1 += ROW_OFF;
  CMD(0x2A, (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1);
  CMD(0x2B, (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1);
  lcdCmd(0x2C);   // memory write
}

// data = big-endian RGB565 (high byte first)
void lcdPush(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *data) {
  lcdSetWindow(x, y, x + w - 1, y + h - 1);
  lcdData(data, (size_t)w * h * 2);
}

void lcdInit() {
  pinMode(TFT_DC, OUTPUT);
  pinMode(TFT_CS, OUTPUT);
  pinMode(TFT_RST, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  spiInit();

  // Longer hardware reset — GC9A01 is picky on cold power-up
  digitalWrite(TFT_RST, HIGH); delay(20);
  digitalWrite(TFT_RST, LOW);  delay(50);
  digitalWrite(TFT_RST, HIGH); delay(150);

  // Software reset (helps some modules that show vertical banding until reset)
  lcdCmd(0x01);
  delay(120);

  // GC9A01 init sequence (1.28" 240x240 round / square)
  lcdCmd(0xEF);
  CMD(0xEB, 0x14);
  lcdCmd(0xFE);
  lcdCmd(0xEF);
  CMD(0xEB, 0x14);
  CMD(0x84, 0x40);
  CMD(0x85, 0xFF);
  CMD(0x86, 0xFF);
  CMD(0x87, 0xFF);
  CMD(0x88, 0x0A);
  CMD(0x89, 0x21);
  CMD(0x8A, 0x00);
  CMD(0x8B, 0x80);
  CMD(0x8C, 0x01);
  CMD(0x8D, 0x01);
  CMD(0x8E, 0xFF);
  CMD(0x8F, 0xFF);
  CMD(0xB6, 0x00, 0x00);
  CMD(0x36, PANEL_BGR ? 0x08 : 0x00); // MADCTL: no mirror; 0x08 = red/blue swapped (see PANEL_BGR at the top)
  CMD(0x3A, 0x05);                   // 16-bit colour
  CMD(0x90, 0x08, 0x08, 0x08, 0x08);
  CMD(0xBD, 0x06);
  CMD(0xBC, 0x00);
  CMD(0xFF, 0x60, 0x01, 0x04);
  CMD(0xC3, 0x13);
  CMD(0xC4, 0x13);
  CMD(0xC9, 0x22);
  CMD(0xBE, 0x11);
  CMD(0xE1, 0x10, 0x0E);
  CMD(0xDF, 0x21, 0x0C, 0x02);
  CMD(0xF0, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A);
  CMD(0xF1, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F);
  CMD(0xF2, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A);
  CMD(0xF3, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F);
  CMD(0xED, 0x1B, 0x0B);
  CMD(0xAE, 0x77);
  CMD(0xCD, 0x63);
  CMD(0x70, 0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03);
  CMD(0xE8, 0x34);
  CMD(0x62, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70);
  CMD(0x63, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70);
  CMD(0x64, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07);
  CMD(0x66, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00);
  CMD(0x67, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98);
  CMD(0x74, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00);
  CMD(0x98, 0x3E, 0x07);
  lcdCmd(0x35);
  lcdCmd(0x21);                      // inversion on
  lcdCmd(0x11); delay(200);          // sleep out (longer settle)

  // Clear GRAM before display-on to avoid the classic GC9A01
  // cold-boot vertical banding (black stripes that go white).
  uint8_t black[2] = {0x00, 0x00};
  lcdSetWindow(0, 0, SCR_W - 1, SCR_H - 1);
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_CS, LOW);
  for (int i = 0; i < SCR_W * SCR_H; i++) spiWrite(black, 2);
  digitalWrite(TFT_CS, HIGH);
  delay(20);

  lcdCmd(0x29); delay(50);           // display on
}

// Fill the whole screen with one RGB565 colour
void lcdFill(uint16_t color) {
  for (size_t i = 0; i < sizeof(stripBuf); i += 2) {
    stripBuf[i] = color >> 8;
    stripBuf[i + 1] = color & 0xFF;
  }
  for (int y = 0; y < SCR_H; y += STRIP_H) lcdPush(0, y, SCR_W, STRIP_H, stripBuf);
}

// =====================================================================
//  On-image overlay helpers (draw straight into the camera frame, big-endian RGB565)
// =====================================================================
// 3x5 digit font, 15 bits each (row-major, MSB = top-left)
static const uint16_t DIGITS[19] = {0x7B6F, 0x2C97, 0x73E7, 0x73CF, 0x5BC9,
                                    0x79CF, 0x79EF, 0x7249, 0x7BEF, 0x7BCF,
                                    0x79E7 /* 10 = E */, 0x4927 /* 11 = L */,
                                    0x79E4 /* 12 = F */, 0x6BAE /* 13 = B */,
                                    0x5FED /* 14 = M */,
                                    0x7BE4 /* 15 = P */, 0x5B6A /* 16 = V */,
                                    0x2BED /* 17 = A */, 0x72C2 /* 18 = ? */};
static uint16_t *ovBuf;
static int ovW, ovH;

static void ovPix(int x, int y, uint16_t c) {
  if (x < 0 || x >= ovW || y < 0 || y >= ovH) return;
  ovBuf[(size_t)y * ovW + x] = __builtin_bswap16(c);
}
static void ovRect(int x, int y, int w, int h, uint16_t c) {
  for (int yy = 0; yy < h; yy++) for (int xx = 0; xx < w; xx++) ovPix(x + xx, y + yy, c);
}
// Glyph drawn at 2x size with a black drop-shadow.
// Each character is horizontally mirrored so it is not backwards on this panel.
static void ovGlyph(int x, int y, int idx, uint16_t c) {
  uint16_t g = DIGITS[idx];
  for (int pass = 0; pass < 2; pass++)
    for (int r = 0; r < 5; r++)
      for (int col = 0; col < 3; col++)
        if (g & (1 << (14 - (r * 3 + col)))) {
          // Place font column 0 on the right side of the 6px glyph
          int mx = x + (2 - col) * 2 + (pass == 0);
          ovRect(mx, y + r * 2 + (pass == 0), 2, 2, pass == 0 ? 0x0000 : c);
        }
}

// =====================================================================
//  Backlight PWM (works on Arduino-ESP32 core 2.x and 3.x)
// =====================================================================
// Backlight PWM on TFT_BL. Board status LED is forced off in ledsOff().
// Medium-press cycles 4% → 15% → 50% → 100% → …  Default = 50%.
// Uses LEDC channel 1 / timer 1 so it does not collide with the camera XCLK (ch7/t3).
static const uint8_t BL_LEVELS[] = {10, 38, 128, 255};
static uint8_t blIndex = 2;
#define BL_LEDC_CH  1
#define BL_LEDC_HZ  5000

void backlightInit() {
  // Drive the pin high immediately so the panel is not black before PWM starts
  // (some GC9A01 modules need BL high on cold power-on).
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  // Detach any previous attach, then bind channel explicitly
  ledcDetach(TFT_BL);
  ledcAttachChannel(TFT_BL, BL_LEDC_HZ, 8, BL_LEDC_CH);
#else
  ledcSetup(BL_LEDC_CH, BL_LEDC_HZ, 8);
  ledcAttachPin(TFT_BL, BL_LEDC_CH);
#endif
}

void backlightSet(uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(TFT_BL, duty);
#else
  ledcWrite(BL_LEDC_CH, duty);
#endif
}

// =====================================================================
//  Gain levels (10 grayscale + 10 colour)
// =====================================================================
#define NUM_LEVELS 20
#define NUM_LOW    4     // entries 0-3   = L1..L4 (low gain for bright / supplemental IR)
#define NUM_NIGHT  10    // entries 4-13  = night levels 1..10
                         // entries 14-16 = F1..F3 (capped exposure, modest gain)
                         // entries 17-19 = B1..B3 (capped exposure, boosted gain)

// Capped-exposure values for F1-F3 and B1-B3. The camera is told to use exactly this
// exposure, so the frame rate stays high. Bigger number = longer exposure = brighter
// but slower. The units are sensor lines; the camera driver limits the value to one
// frame. If F3/B3 show a lower fps than F2/B2, lower EXP_LONG.
#define EXP_SHORT  150
#define EXP_MED    350
#define EXP_LONG   1200

// One row per setting.
//   gain   : manual camera gain (0-30)
//   ae     : auto-exposure target (-2 darker .. +2 brighter), used when exp = 0
//   bright : brightness (-2..2)
//   aec2   : 1 = sensor night-mode exposure (can slow the frame rate), 0 = off
//   exp    : 0 = automatic exposure, otherwise a fixed (capped) exposure
//   edge   : edge-detection threshold on a 0-255 brightness scale (lower = more sensitive)
//   clean  : 1 = noise clean-up for high-gain settings: removes horizontal banding
//            from the picture and uses smoother edge detection (YUV mode only for banding)
struct LevelDef { int8_t gain, ae, bright, aec2; int16_t exp; int16_t edge; int8_t clean; };
static const LevelDef LEVELS[NUM_LEVELS] = {
  {  0,  0,  0, 0, 0, 12, 0 },   // L1  (brightest IR scenes)
  {  1,  1,  0, 0, 0, 14, 0 },   // L2
  {  2,  1,  1, 0, 0, 18, 0 },   // L3
  {  4,  2,  1, 0, 0, 22, 0 },   // L4
  {  6,  2,  2, 1, 0, 32, 0 },   // 1
  {  9,  2,  2, 1, 0, 32, 0 },   // 2
  { 11,  2,  2, 1, 0, 32, 0 },   // 3
  { 13,  2,  2, 1, 0, 32, 0 },   // 4
  { 15,  2,  2, 1, 0, 32, 0 },   // 5
  { 18,  2,  2, 1, 0, 32, 0 },   // 6
  { 21,  2,  2, 1, 0, 32, 0 },   // 7
  { 24,  2,  2, 1, 0, 32, 0 },   // 8
  { 27,  2,  2, 1, 0, 32, 0 },   // 9
  { 30,  2,  2, 1, 0, 32, 0 },   // 10 = old BOOST
  {  8,  0,  2, 0, EXP_SHORT, 32, 0 },   // F1  fast, modest gain
  {  8,  0,  2, 0, EXP_MED,   32, 0 },   // F2
  {  8,  0,  2, 0, EXP_LONG,  32, 0 },   // F3
  { 30,  0,  2, 0, EXP_SHORT, 46, 1 },   // B1  fast, boosted gain (noisy: less sensitive edges + clean-up)
  { 30,  0,  2, 0, EXP_MED,   42, 1 },   // B2
  { 30,  0,  2, 0, EXP_LONG,  38, 1 },   // B3
};

static int  gainLevel  = 8;      // 0-based index into LEVELS, so this is night level 5
// ---------- picture filters and edge colours (chosen in the menu) ----------
#define NUM_FILTERS      6
#define FILTER_COLOUR    5          // the last filter = real colour
#define NUM_EDGE_COLORS  6
// Tint colour (R, G, B) for each filter. Brightness is mapped onto this colour.
static const uint8_t TINT[NUM_FILTERS][3] = {
  {255, 255, 255},   // 0 grey
  { 40, 255,  60},   // 1 green (night-vision phosphor)
  {255, 170,  30},   // 2 amber
  {255,  40,  30},   // 3 red (best for keeping your eyes dark-adapted)
  { 70, 170, 255},   // 4 blue
  {  0,   0,   0},   // 5 colour (not a tint)
};
// Edge highlight colours, RGB565: yellow, red, green, cyan, magenta, white
static const uint16_t EDGE_COLORS[NUM_EDGE_COLORS] = {0xFFE0, 0xF800, 0x07E0, 0x07FF, 0xF81F, 0xFFFF};

static int  filterIdx    = 0;
static int  edgeColorIdx = 0;
static bool menuOpen     = false;
static int  menuItem     = 0;      // 0=F 1=E 2=M 3=S 4=H 5=V 6=AE 7=GC 8=N 9=W
static bool imgHMirror   = IMG_HMIRROR;  // runtime horizontal mirror (menu row H)
static bool imgVFlip     = IMG_VFLIP;    // runtime vertical flip (menu row V)
// Sensor tune (menu rows 6-9) — applied on top of the gain level table
static int  tuneAeLevel  = 0;      // -2 .. +2  (row AE)
static int  tuneGainCeil = 6;      // index into TUNE_GC[]  (row GC)
static bool tuneNight    = false;  // AEC2 night mode (row N)
static bool tuneAwb      = true;   // auto white balance when in colour (row W)
static const gainceiling_t TUNE_GC[] = {
  GAINCEILING_2X, GAINCEILING_4X, GAINCEILING_8X, GAINCEILING_16X,
  GAINCEILING_32X, GAINCEILING_64X, GAINCEILING_128X
};
static const int TUNE_GC_N = 7;
static const int TUNE_GC_LABEL[] = { 2, 4, 8, 16, 32, 64, 128 }; // shown as 2/4/8/1/3/6/9 style digits
static uint16_t sensorPid = 0;         // camera sensor ID (0x3660 = OV3660, 0x5640 = OV5640)
static uint32_t bootShowUntil = 0;     // show the sensor ID on screen until this time
static inline uint16_t rgb565(int r, int g, int b) { return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)); }

// ---------- stationary observation: motion detection, tracking and classification ----------
// Works best with the camera held still (mounted or braced). The picture is split into
// 4x4-pixel blocks; each block is compared with a slowly updating background. Changed
// blocks are grouped into objects, pieces of one object are joined together, and objects
// are followed from frame to frame using a speed prediction, so they are not lost when
// they move. Each followed object is then labelled PERSON, VEHICLE or ANIMAL (or "?" when
// unsure) from its shape and the way it moves. This is NOT a neural network: it needs no
// extra library and costs almost no frame rate. Labels are a best guess from geometry.
// Needs CAPTURE_YUV 1 (the default). For the steadiest result use a setting with fixed
// exposure (F1-F3 or B1-B3) so automatic exposure doesn't change the whole picture.
#define MB          4                   // block size in pixels (the code assumes 4)
#define GW_MAX      (SCR_W / MB)        // 60 blocks across
#define GH_MAX      (SCR_H / MB)        // 60 blocks down
#define MAXTRK      6                   // objects followed at once
#define MAXDET      10                  // objects found per frame
#define MAXRAW      24                  // pieces found per frame, before pieces are joined

#define CLS_UNKNOWN 0
#define CLS_PERSON  1
#define CLS_VEHICLE 2
#define CLS_ANIMAL  3

// ---- tuning: following ----
#define MERGE_GAP       3       // changed areas closer than this many blocks are one object
#define COAST_MS_OLD    1500    // an established object that vanishes is followed (dimmed) this long
#define COAST_MS_NEW    400     // a brand-new one only this long
#define STILL_NEW_MS    3000    // something that never moved is dropped (absorbed) after this long
#define STILL_MOVED_MS  10000   // something that moved and then stopped, after this long

// ---- tuning: classification (sizes are in 4-pixel blocks; the picture is 60 blocks wide) ----
#define CLS_MIN_AGE     4       // frames an object is followed before it can get a label
#define PERSON_ASPECT   1.2f    // height / width at or above this (and 5+ blocks tall) = PERSON
#define PERSON_MAX_W    20      // ...but not if it is wider than this many blocks
#define WIDE_ASPECT     0.75f   // height / width at or below this = clearly wide: VEHICLE or ANIMAL
#define VEHICLE_MIN_W   12      // a wide object at least this many blocks (48 px) wide = VEHICLE
#define VEHICLE_FAST    18.0f   // ...or one this fast (blocks per second) moving in a straight line

// ---- tuning: appearance ----
#define OBJ_EDGE_COLOR  0xF800  // mode 2: colour of the edge highlight on moving objects (red)
#define OBJ_EDGE_THICK  0       // mode 2: 0 = 1-pixel edges, 1 = 2 pixels thick
#define OBJ_EDGE_SCALE  70      // mode 2: edge sensitivity inside objects, as a percent of the normal
                                // edge threshold of the current setting (lower = more edges)
#define SHOW_TRAILS     1       // mode 1: 1 = white dots showing the path each object took, 0 = off

// Box / letter colours (RGB565) for mode 1: unknown, person, vehicle, animal. "Dim" = lost a moment ago.
static const uint16_t CLS_COLOR[4]     = {0xFFE0, 0xF800, 0x041F, 0x07E0};   // yellow, red, blue, green
static const uint16_t CLS_COLOR_DIM[4] = {0x8400, 0x8000, 0x020F, 0x03E0};
static const int      CLS_GLYPH[4]     = {18, 15, 16, 17};                    // ? P V A
static const char    *CLS_NAME[4]      = {"unknown", "PERSON", "VEHICLE", "ANIMAL"};

static bool motionOn    = false;        // stationary observation active (motionMode 1 or 2)
static int  motionMode  = 0;            // 0 = off, 1 = boxes + letters, 2 = red edges on moving objects only
static int  motionSens  = 2;            // 0..4, shown as 1-5
static bool motionReset = true;         // rebuild the background on the next frame
static int  motionWarm  = 0;            // frames left before detection starts
static int  confirmedTracks = 0;        // objects currently being followed
static int  personTracks    = 0;        // ...of which labelled PERSON and currently visible
static const uint8_t MOTION_THR[5]    = {28, 22, 16, 12, 9};   // brightness change needed (0-255)
static const uint8_t MOTION_MINBLK[5] = { 6,  5,  4,  3, 2};   // smallest object, in blocks

static MotionTrack tracks[MAXTRK];
static bool edgesOn    = false;  // edge highlighting
static camera_config_t camCfg;   // kept so the camera can be restarted
static volatile float lastFps = 0;   // written by the display side, read by the overlay

// Call a sensor function only if this sensor driver implements it.
#define SET(fn, ...) do { if (s->fn) s->fn(s, __VA_ARGS__); } while (0)

void applyLevel() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;

  motionReset = true;                          // brightness changes: relearn the background
  SET(set_vflip, imgVFlip ? 1 : 0);
  SET(set_hmirror, imgHMirror ? 1 : 0);
  SET(set_lenc, 1);

  if (filterIdx == FILTER_COLOUR) {
    SET(set_special_effect, 0);    // normal colour
    SET(set_whitebal, tuneAwb ? 1 : 0);
    SET(set_awb_gain, tuneAwb ? 1 : 0);
    SET(set_saturation, 0);
  } else {
#if CAPTURE_YUV
    SET(set_special_effect, 2);    // grayscale; the tint is added in software
#else
    static const uint8_t SENSOR_FX[NUM_FILTERS] = {2, 4, 6, 3, 5, 0};   // grey, green, sepia, red, blue
    SET(set_special_effect, SENSOR_FX[filterIdx]);                     // (tints done by the camera)
#endif
    SET(set_whitebal, 0);
    SET(set_awb_gain, 0);
    SET(set_saturation, -2);
  }

  const LevelDef &d = LEVELS[gainLevel];
  SET(set_gain_ctrl, 0);                       // manual gain...
  SET(set_agc_gain, d.gain);                   // ...stepped by level
  if (d.exp > 0) {
    SET(set_exposure_ctrl, 0);                 // fixed exposure: keeps the frame rate up
    SET(set_aec_value, d.exp);
  } else {
    SET(set_exposure_ctrl, 1);                 // exposure stays automatic
  }
  // Night mode: level table OR menu override
  SET(set_aec2, (d.aec2 || tuneNight) ? 1 : 0);
  // AE target: level base + menu bias, clamped to sensor range
  int ae = d.ae + tuneAeLevel;
  if (ae < -5) ae = -5;
  if (ae >  5) ae =  5;
  SET(set_ae_level, ae);
  SET(set_gainceiling, TUNE_GC[tuneGainCeil]);
  SET(set_brightness, d.bright);
  SET(set_contrast, 1);
}

// ---------- two-core pipeline: core 1 captures/processes, core 0 sends to the screen ----------
#if USE_PIPELINE
static QueueHandle_t qFrames = NULL;     // holds at most one frame waiting for the screen
static int inFlight = 0;                 // frames queued or currently being sent

static void displayTask(void *arg) {
  (void)arg;
  uint32_t frames = 0, t0 = millis();
  for (;;) {
    camera_fb_t *fb = NULL;
    if (xQueueReceive(qFrames, &fb, portMAX_DELAY) != pdTRUE || !fb) continue;
    uint16_t x0 = (SCR_W - fb->width) / 2;
    uint16_t y0 = (SCR_H - fb->height) / 2;          // centred vertically
    lcdPush(x0, y0, fb->width, fb->height, fb->buf);
    esp_camera_fb_return(fb);
    __atomic_fetch_sub(&inFlight, 1, __ATOMIC_SEQ_CST);

    frames++;
    if (millis() - t0 >= 1000) {
      lastFps = frames * 1000.0f / (millis() - t0);
      Serial.printf("filter %d setting %d%s  %.1f fps  backlight step %d\n",
                    filterIdx, gainLevel, edgesOn ? " +edges" : "", (float)lastFps, blIndex);
      frames = 0;
      t0 = millis();
    }
  }
}

// Hand a finished frame to the display task. A frame still waiting there is stale,
// so it is dropped and replaced: the screen always gets the newest picture.
static void sendToDisplay(camera_fb_t *fb) {
  camera_fb_t *stale = NULL;
  if (xQueueReceive(qFrames, &stale, 0) == pdTRUE && stale) {
    esp_camera_fb_return(stale);
    __atomic_fetch_sub(&inFlight, 1, __ATOMIC_SEQ_CST);
  }
  __atomic_fetch_add(&inFlight, 1, __ATOMIC_SEQ_CST);
  if (xQueueSend(qFrames, &fb, 0) != pdTRUE) {
    esp_camera_fb_return(fb);
    __atomic_fetch_sub(&inFlight, 1, __ATOMIC_SEQ_CST);
  }
}
#endif

// Make sure no frame is queued or being sent (needed before restarting the camera)
static void drainDisplay() {
#if USE_PIPELINE
  camera_fb_t *stale = NULL;
  while (xQueueReceive(qFrames, &stale, 0) == pdTRUE) {
    if (stale) esp_camera_fb_return(stale);
    __atomic_fetch_sub(&inFlight, 1, __ATOMIC_SEQ_CST);
  }
  while (__atomic_load_n(&inFlight, __ATOMIC_SEQ_CST) > 0) delay(1);
#endif
}

// Start continuous autofocus on an OV5640 with an autofocus lens (needs the library, see top)
static void startAutofocus() {
#if OV5640_AF_AVAILABLE
  if (sensorPid != 0x5640) return;
  static OV5640 ov5640;
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  ov5640.start(s);
  if (ov5640.focusInit() == 0) ov5640.autoFocusMode();
#endif
}

// Full camera restart: clears any stuck exposure/gain state. Used when the gain
// drops back from level 10 to level 1.
void cameraRestart() {
  drainDisplay();
  esp_camera_deinit();
  delay(50);
  if (esp_camera_init(&camCfg) != ESP_OK) {
    lcdFill(0xF81F);                 // magenta screen
    while (true) delay(1000);
  }
  startAutofocus();
  motionReset = true;
}

// ---------- edge highlighting ----------
static uint8_t gRowA[SCR_W], gRowB[SCR_W], gRowC[SCR_W];

static void loadRowG(const uint16_t *row, uint8_t *dst, int w) {
  for (int x = 0; x < w; x++) dst[x] = (__builtin_bswap16(row[x]) >> 5) & 63;   // 6-bit green = brightness
}

// px = big-endian RGB565 frame. Marks pixels where brightness changes sharply.
// Works one row at a time on copies of the ORIGINAL brightness, so painting
// highlights never disturbs the pixels still to be examined.
void drawEdges(uint16_t *px, int w, int h, int thr) {
  uint8_t *up = gRowA, *cur = gRowB, *down = gRowC;
  loadRowG(px, cur, w);
  memcpy(up, cur, w);                               // top edge: repeat first row
  for (int y = 0; y < h; y++) {
    if (y + 1 < h) loadRowG(px + (size_t)(y + 1) * w, down, w);
    else memcpy(down, cur, w);                      // bottom edge: repeat last row
    uint16_t *row = px + (size_t)y * w;
    for (int x = 1; x < w - 1; x++) {
      int gx = cur[x + 1] - cur[x - 1];
      int gy = down[x] - up[x];
      if (gx < 0) gx = -gx;
      if (gy < 0) gy = -gy;
      if (gx + gy > thr) {
        const uint16_t e = __builtin_bswap16(EDGE_COLORS[edgeColorIdx]);
        row[x] = e;
#if EDGE_THICK
        row[x + 1] = e;                              // x+1 always exists (loop stops at w-2)
        if (y + 1 < h) { row[w + x] = e; row[w + x + 1] = e; }   // and the row below
#endif
      }
    }
    uint8_t *tmp = up; up = cur; cur = down; down = tmp;
  }
}

#if CAPTURE_YUV
// ---------- YUV422 path: true 8-bit brightness for edges, conversion done here ----------
static uint8_t  yPlane[SCR_W * SCR_H];          // copy of the brightness (Y) values

static uint16_t tintLut[NUM_FILTERS][256];      // brightness -> big-endian RGB565, one table per tint

void initTintLuts() {
  for (int f = 0; f < NUM_FILTERS; f++)
    for (int i = 0; i < 256; i++) {
      int r = i * TINT[f][0] / 255, g = i * TINT[f][1] / 255, bl = i * TINT[f][2] / 255;
      tintLut[f][i] = __builtin_bswap16(rgb565(r, g, bl));
    }
}

static inline int clamp8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

static inline uint16_t packRgb565(int r, int g, int b) {
  r = clamp8(r); g = clamp8(g); b = clamp8(b);
  return __builtin_bswap16((uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)));
}

// ---------- horizontal-banding removal (row noise at high gain) ----------
// Each row's average brightness is compared with the average of nearby rows that have
// a similar brightness; the difference is treated as row noise and subtracted. Rows
// on the other side of a real horizontal edge differ a lot, so they are ignored and
// the edge is left alone. Bands thinner than about 9 rows disappear.
#define DEBAND_RADIUS 4     // rows either side that are compared
#define DEBAND_TOL    16    // rows differing from this row by more than this are ignored
#define DEBAND_MAX    16    // largest correction applied to any row (brightness units)
static int32_t rowMean16[SCR_H];   // row averages in 1/16 brightness units
static int8_t  rowCorr[SCR_H];

static void computeRowCorr(const uint8_t *buf, int w, int h) {
  const int yoff = YUV_ORDER_UYVY ? 1 : 0;
  for (int r = 0; r < h; r++) {
    const uint8_t *p = buf + (size_t)r * w * 2 + yoff;
    int32_t s = 0;
    for (int x = 0; x < w; x++) s += p[2 * x];
    rowMean16[r] = (s * 16 + w / 2) / w;
  }
  for (int r = 0; r < h; r++) {
    int32_t sum = 0, count = 0;
    for (int k = r - DEBAND_RADIUS; k <= r + DEBAND_RADIUS; k++) {
      if (k < 0 || k >= h || k == r) continue;
      int32_t d = rowMean16[k] - rowMean16[r];
      if (d < 0) d = -d;
      if (d <= DEBAND_TOL * 16) { sum += rowMean16[k]; count++; }
    }
    int32_t c = 0;
    if (count > 0) {
      const int32_t diff = rowMean16[r] - sum / count;                // 1/16 units
      c = (diff >= 0) ? (diff + 8) / 16 : -((-diff + 8) / 16);        // rounded
    }
    if (c > DEBAND_MAX) c = DEBAND_MAX;
    if (c < -DEBAND_MAX) c = -DEBAND_MAX;
    rowCorr[r] = (int8_t)c;
  }
}

// buf = YUV422 frame (4 bytes = 2 pixels). Converts in place to big-endian RGB565
// and keeps the brightness values in yPlane. In grayscale the colour is ignored,
// so each pixel is a single table look-up (this is also how tints work). deband = remove horizontal banding first.
void yuvToRgb565(uint8_t *buf, int w, int h, bool deband) {
  uint16_t *out = (uint16_t *)buf;
  if (deband) computeRowCorr(buf, w, h);
  for (int r = 0; r < h; r++) {
    const int c = deband ? rowCorr[r] : 0;
    const size_t base = (size_t)r * w;
    for (int x = 0; x + 1 < w; x += 2) {
      const size_t i = base + x;
#if YUV_ORDER_UYVY
      const uint8_t u = buf[2 * i], ya = buf[2 * i + 1], v = buf[2 * i + 2], yb = buf[2 * i + 3];
#else
      const uint8_t ya = buf[2 * i], u = buf[2 * i + 1], yb = buf[2 * i + 2], v = buf[2 * i + 3];
#endif
      const int y0 = clamp8((int)ya - c);
      const int y1 = clamp8((int)yb - c);
      yPlane[i] = (uint8_t)y0;
      yPlane[i + 1] = (uint8_t)y1;
      if (filterIdx != FILTER_COLOUR) {
        out[i] = tintLut[filterIdx][y0];
        out[i + 1] = tintLut[filterIdx][y1];
      } else {
        const int du = (int)u - 128, dv = (int)v - 128;
        const int rr = (359 * dv) >> 8;
        const int gg = (88 * du + 183 * dv) >> 8;
        const int bb = (454 * du) >> 8;
        out[i]     = packRgb565(y0 + rr, y0 - gg, y0 + bb);
        out[i + 1] = packRgb565(y1 + rr, y1 - gg, y1 + bb);
      }
    }
  }
}

// Edge highlighting from the saved brightness values (the frame is already RGB565).
// smooth = Sobel-style averaging over 3 neighbours, which cuts noise from false edges.
void drawEdgesY(uint16_t *px, int w, int h, int thr, bool smooth) {
  const uint16_t e = __builtin_bswap16(EDGE_COLORS[edgeColorIdx]);
  for (int y = 1; y < h - 1; y++) {
    const uint8_t *r0 = yPlane + (size_t)(y - 1) * w;
    const uint8_t *r1 = yPlane + (size_t)y * w;
    const uint8_t *r2 = yPlane + (size_t)(y + 1) * w;
    uint16_t *row = px + (size_t)y * w;
    for (int x = 1; x < w - 1; x++) {
      int gx, gy;
      if (smooth) {
        gx = (r0[x + 1] + 2 * r1[x + 1] + r2[x + 1]) - (r0[x - 1] + 2 * r1[x - 1] + r2[x - 1]);
        gy = (r2[x - 1] + 2 * r2[x] + r2[x + 1]) - (r0[x - 1] + 2 * r0[x] + r0[x + 1]);
        if (gx < 0) gx = -gx;
        if (gy < 0) gy = -gy;
        gx >>= 2;
        gy >>= 2;
      } else {
        gx = r1[x + 1] - r1[x - 1];
        gy = r2[x] - r0[x];
        if (gx < 0) gx = -gx;
        if (gy < 0) gy = -gy;
      }
      if (gx + gy > thr) {
        row[x] = e;
#if EDGE_THICK
        row[x + 1] = e;
        row[w + x] = e;
        row[w + x + 1] = e;
#endif
      }
    }
  }
}
#endif

#if CAPTURE_YUV
// ---------- motion detection, tracking and classification (uses the brightness plane yPlane) ----------
static int16_t  bgq[GW_MAX * GH_MAX];        // background brightness x16, one value per block
static uint8_t  prevMov[GW_MAX * GH_MAX];    // block had changed in the previous frame
static uint8_t  movNow[GW_MAX * GH_MAX];     // block has changed in this frame
static uint8_t  flagGrid[GW_MAX * GH_MAX];   // 1 = confirmed change, 2 = already grouped
static uint8_t  curBlk[GW_MAX * GH_MAX];     // this frame's block brightness
static uint16_t blkStack[GW_MAX * GH_MAX];
static uint8_t  objMap[GW_MAX * GH_MAX];     // which object owns each block (0xFF = none; bit 7 = margin block)
static bool     objMapOn = false;            // objMap is valid for the current frame
static int motionGW = 0, motionGH = 0;

// Guess what an object is from the size/shape of its box and how it moves.
static uint8_t rawClass(const MotionTrack &t) {
  const float w = t.sW, h = t.sH;
  if (w < 1.0f || h < 1.0f) return CLS_UNKNOWN;
  const float asp = h / w;
  if (asp >= PERSON_ASPECT && h >= 5.0f && w <= PERSON_MAX_W) return CLS_PERSON;   // tall and narrow
  if (asp <= WIDE_ASPECT) {                                                        // wide
    if (w >= VEHICLE_MIN_W) return CLS_VEHICLE;                                    //   big
    if (t.speed >= VEHICLE_FAST && t.straight >= 0.9f) return CLS_VEHICLE;        //   small but fast and straight
    return CLS_ANIMAL;                                                             //   small and low
  }
  if (w >= VEHICLE_MIN_W && h >= 10.0f) return CLS_VEHICLE;                        // big and squarish
  return CLS_UNKNOWN;                                                              // in between: don't guess
}

// Label changes only after several frames agree, so the box doesn't flicker between classes.
static void classifyTrack(MotionTrack &t, int slot) {
  if (t.age < CLS_MIN_AGE) return;
  const uint8_t r = rawClass(t);
  for (int c = 0; c < 4; c++) {
    if (c == r) { if (t.votes[c] < 38) t.votes[c] += 2; }
    else if (t.votes[c] > 0) t.votes[c]--;
  }
  int best = 0;
  for (int c = 1; c < 4; c++) if (t.votes[c] > t.votes[best]) best = c;
  if (best != t.cls && t.votes[best] >= 6 && t.votes[best] >= t.votes[t.cls] + 4) {
    t.cls = (uint8_t)best;
    Serial.printf("object %d: %s  (h/w %.1f, %.0f x %.0f blocks, %.1f blocks/s)\n",
                  slot, CLS_NAME[best], t.sH / t.sW, t.sW, t.sH, t.speed);
  }
}

// Trail positions are stored every 100 ms. Speed and straightness come from this trail,
// which is much steadier than frame-to-frame jitter of the box.
static void ringPush(MotionTrack &t, float x, float y, uint32_t now) {
  t.rh = (t.rn == 0) ? 0 : (uint8_t)((t.rh + 1) % RING_N);
  t.rx[t.rh] = x; t.ry[t.rh] = y; t.rt[t.rh] = now;
  if (t.rn < RING_N) t.rn++;
}

static void ringKinematics(MotionTrack &t) {
  if (t.rn < 2) return;
  int back = t.rn - 1;
  if (back > 3) back = 3;                                  // speed over about the last 0.3 s
  const int io = (t.rh + RING_N - back) % RING_N;
  const float dts = (float)(t.rt[t.rh] - t.rt[io]) * 0.001f;
  if (dts > 0.05f) {
    t.vx = (t.rx[t.rh] - t.rx[io]) / dts;
    t.vy = (t.ry[t.rh] - t.ry[io]) / dts;
    const float sp = sqrtf(t.vx * t.vx + t.vy * t.vy);
    t.speed += (sp - t.speed) * 0.5f;
  }
  int prev = (t.rh + RING_N - (t.rn - 1)) % RING_N;        // oldest sample
  const int oldest = prev;
  float path = 0;
  for (int j = 1; j < t.rn; j++) {
    const int cur = (prev + 1) % RING_N;
    const float dx = t.rx[cur] - t.rx[prev], dy = t.ry[cur] - t.ry[prev];
    path += sqrtf(dx * dx + dy * dy);
    prev = cur;
  }
  const float nx = t.rx[t.rh] - t.rx[oldest], ny = t.ry[t.rh] - t.ry[oldest];
  t.straight = (path > 4.0f) ? sqrtf(nx * nx + ny * ny) / path : 0.0f;
}

void motionUpdate(int w, int h) {
  const int gw = w / MB, gh = h / MB;
  if (gw > GW_MAX || gh > GH_MAX || gw < 1 || gh < 1) return;
  const int n = gw * gh;
  const uint32_t now = millis();
  objMapOn = false;
  static uint32_t lastMs = 0;
  float fdt = lastMs ? (float)(now - lastMs) * 0.001f : 0.07f;   // time since the previous frame
  if (fdt > 0.5f) fdt = 0.5f;
  lastMs = now;

  // 1. average brightness of every 4x4 block
  for (int gy = 0; gy < gh; gy++)
    for (int gx = 0; gx < gw; gx++) {
      const uint8_t *p = yPlane + (size_t)(gy * MB) * w + gx * MB;
      int s = 0;
      for (int dy = 0; dy < MB; dy++) { const uint8_t *q = p + (size_t)dy * w; s += q[0] + q[1] + q[2] + q[3]; }
      curBlk[gy * gw + gx] = (uint8_t)(s >> 4);
    }

  // 2. (re)start: learn the background from this frame and wait a moment for exposure to settle
  if (motionReset || gw != motionGW || gh != motionGH) {
    for (int i = 0; i < n; i++) { bgq[i] = (int16_t)(curBlk[i] << 4); prevMov[i] = 0; }
    motionGW = gw; motionGH = gh;
    motionReset = false;
    motionWarm = 8;
    for (int k = 0; k < MAXTRK; k++) tracks[k].used = false;
    confirmedTracks = 0;
    personTracks = 0;
    return;
  }

  // 3. overall brightness drift (lighting or exposure changes) is measured and ignored
  int sum = 0, cnt = 0;
  for (int i = 0; i < n; i++) {
    const int d = curBlk[i] - ((bgq[i] + 8) >> 4);
    if (d > -20 && d < 20) { sum += d; cnt++; }
  }
  const int drift = cnt ? ((sum >= 0) ? (sum + cnt / 2) / cnt : -((-sum + cnt / 2) / cnt)) : 0;

  // 4. mark changed blocks and update the background
  const int thr = MOTION_THR[motionSens];
  int movCount = 0;
  for (int i = 0; i < n; i++) {
    int d = curBlk[i] - ((bgq[i] + 8) >> 4) - drift;
    if (d < 0) d = -d;
    const bool mov = d > thr;
    movNow[i] = mov ? 1 : 0;
    if (mov) movCount++;
    const int shift = mov ? 8 : 5;                          // changing blocks barely update
    bgq[i] = (int16_t)(bgq[i] + ((((int)curBlk[i] << 4) - bgq[i] + (1 << (shift - 1))) >> shift));
  }
  if (movCount * 5 > n * 2) { motionReset = true; return; } // over 40% changed: camera moved or lights changed
  // A block counts when it changed now AND in the previous frame at the same spot or close
  // by. The allowed distance grows when the frame rate is low, because an object then moves
  // further between frames (this is what lets a fast-moving object still be seen).
  const int pr = (fdt <= 0.10f) ? 1 : (fdt <= 0.15f) ? 2 : (fdt <= 0.22f) ? 3 : 4;
  for (int gy = 0; gy < gh; gy++)
    for (int gx = 0; gx < gw; gx++) {
      const int i = gy * gw + gx;
      uint8_t f = 0;
      if (movNow[i]) {
        if (prevMov[i]) f = 1;
        else {
          const int ya = gy - pr < 0 ? 0 : gy - pr, yb = gy + pr > gh - 1 ? gh - 1 : gy + pr;
          const int xa = gx - pr < 0 ? 0 : gx - pr, xb = gx + pr > gw - 1 ? gw - 1 : gx + pr;
          for (int yy = ya; yy <= yb && !f; yy++)
            for (int xx = xa; xx <= xb; xx++)
              if (prevMov[yy * gw + xx]) { f = 1; break; }
        }
      }
      flagGrid[i] = f;
    }
  memcpy(prevMov, movNow, (size_t)n);
  if (motionWarm > 0) { motionWarm--; return; }

  // 5. group changed blocks into pieces (8-neighbour flood fill)
  MotionDet raw[MAXRAW];
  int nRaw = 0;
  for (int s0 = 0; s0 < n; s0++) {
    if (flagGrid[s0] != 1) continue;
    int sp = 0;
    blkStack[sp++] = (uint16_t)s0;
    flagGrid[s0] = 2;
    int x0 = gw, y0 = gh, x1 = -1, y1 = -1, c = 0;
    while (sp > 0) {
      const int idx = blkStack[--sp];
      const int gx = idx % gw, gy = idx / gw;
      c++;
      if (gx < x0) x0 = gx;
      if (gx > x1) x1 = gx;
      if (gy < y0) y0 = gy;
      if (gy > y1) y1 = gy;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          if (!dx && !dy) continue;
          const int nx = gx + dx, ny = gy + dy;
          if (nx < 0 || ny < 0 || nx >= gw || ny >= gh) continue;
          const int ni = ny * gw + nx;
          if (flagGrid[ni] == 1) { flagGrid[ni] = 2; blkStack[sp++] = (uint16_t)ni; }
        }
    }
    if (c < 2) continue;                                    // single blocks are noise
    MotionDet d = {(int16_t)x0, (int16_t)y0, (int16_t)x1, (int16_t)y1, (int16_t)c};
    if (nRaw < MAXRAW) raw[nRaw++] = d;
    else {                                                  // keep the largest pieces
      int smallest = 0;
      for (int k = 1; k < MAXRAW; k++) if (raw[k].n < raw[smallest].n) smallest = k;
      if (d.n > raw[smallest].n) raw[smallest] = d;
    }
  }

  // 5b. join pieces that are close together (head, body and legs of one person often show
  //     up as separate patches, especially in the dark)
  bool joined = true;
  while (joined && nRaw > 1) {
    joined = false;
    for (int a = 0; a < nRaw && !joined; a++)
      for (int b = a + 1; b < nRaw && !joined; b++) {
        if (raw[a].x0 - MERGE_GAP > raw[b].x1 || raw[b].x0 - MERGE_GAP > raw[a].x1 ||
            raw[a].y0 - MERGE_GAP > raw[b].y1 || raw[b].y0 - MERGE_GAP > raw[a].y1) continue;
        if (raw[b].x0 < raw[a].x0) raw[a].x0 = raw[b].x0;
        if (raw[b].y0 < raw[a].y0) raw[a].y0 = raw[b].y0;
        if (raw[b].x1 > raw[a].x1) raw[a].x1 = raw[b].x1;
        if (raw[b].y1 > raw[a].y1) raw[a].y1 = raw[b].y1;
        raw[a].n = (int16_t)(raw[a].n + raw[b].n);
        raw[b] = raw[--nRaw];
        joined = true;
      }
  }
  MotionDet det[MAXDET];
  int nDet = 0;
  const int minBlk = MOTION_MINBLK[motionSens];
  for (int k = 0; k < nRaw; k++) {
    if (raw[k].n < minBlk) continue;
    if (nDet < MAXDET) det[nDet++] = raw[k];
    else {
      int smallest = 0;
      for (int j = 1; j < MAXDET; j++) if (det[j].n < det[smallest].n) smallest = j;
      if (raw[k].n > det[smallest].n) det[smallest] = raw[k];
    }
  }

  // 6. follow objects from frame to frame: each object is expected where its speed says it
  //    should be now; the closest match wins
  bool dDone[MAXDET], tDone[MAXTRK];
  for (int i = 0; i < MAXDET; i++) dDone[i] = false;
  for (int i = 0; i < MAXTRK; i++) tDone[i] = false;
  for (;;) {
    int bk = -1, bd = -1;
    float best = 1e9f;
    for (int k = 0; k < MAXTRK; k++) {
      const MotionTrack &tr = tracks[k];
      if (!tr.used || tDone[k]) continue;
      const float lostSec = (float)(now - tr.tSeen) * 0.001f;
      const float pdt = lostSec < 0.5f ? lostSec : 0.5f;
      const float pdx = tr.vx * pdt, pdy = tr.vy * pdt;
      const float tw = tr.x1 - tr.x0 + 1.0f, th = tr.y1 - tr.y0 + 1.0f;
      float gate = 8.0f + 0.5f * (tw > th ? tw : th) + 6.0f * lostSec;
      if (gate > 36.0f) gate = 36.0f;
      for (int di = 0; di < nDet; di++) {
        if (dDone[di]) continue;
        const MotionDet &d = det[di];
        const float ex = (d.x0 + d.x1 + 1) * 0.5f - (tr.cx + pdx);
        const float ey = (d.y0 + d.y1 + 1) * 0.5f - (tr.cy + pdy);
        const float dist = sqrtf(ex * ex + ey * ey);
        bool ok = dist < gate;
        if (!ok)                                            // boxes overlapping also counts
          ok = !(d.x0 > tr.x1 + pdx + 2 || d.x1 < tr.x0 + pdx - 2 ||
                 d.y0 > tr.y1 + pdy + 2 || d.y1 < tr.y0 + pdy - 2);
        if (ok && dist < best) { best = dist; bk = k; bd = di; }
      }
    }
    if (bk < 0) break;
    MotionTrack &tr = tracks[bk];
    const MotionDet &d = det[bd];
    tDone[bk] = true; dDone[bd] = true;
    tr.x0 = d.x0; tr.y0 = d.y0; tr.x1 = d.x1; tr.y1 = d.y1;
    tr.cx = (d.x0 + d.x1 + 1) * 0.5f; tr.cy = (d.y0 + d.y1 + 1) * 0.5f;
    tr.sW += ((d.x1 - d.x0 + 1) - tr.sW) * 0.3f;
    tr.sH += ((d.y1 - d.y0 + 1) - tr.sH) * 0.3f;
    tr.tSeen = now; tr.lost = false;
    if (tr.age < 255) tr.age++;
    const float adx = tr.cx - tr.ax, ady = tr.cy - tr.ay;   // has it moved more than 2 blocks from its anchor?
    if (adx * adx + ady * ady > 4.0f) { tr.moved = true; tr.ax = tr.cx; tr.ay = tr.cy; tr.tAnchor = now; }
    if (tr.rn == 0 || now - tr.rt[tr.rh] >= 100) { ringPush(tr, tr.cx, tr.cy, now); ringKinematics(tr); }
    classifyTrack(tr, bk);
  }

  // objects that were not matched: keep following them a little while, drifting along
  // their last velocity, then give up
  for (int k = 0; k < MAXTRK; k++) {
    MotionTrack &tr = tracks[k];
    if (!tr.used || tDone[k]) continue;
    const uint32_t lostMs = now - tr.tSeen;
    if (lostMs > (tr.age >= 6 ? COAST_MS_OLD : COAST_MS_NEW)) { tr.used = false; continue; }
    tr.lost = true;
    const float sx = tr.vx * fdt * 0.8f, sy = tr.vy * fdt * 0.8f;
    tr.x0 += sx; tr.x1 += sx; tr.cx += sx;
    tr.y0 += sy; tr.y1 += sy; tr.cy += sy;
    tr.vx *= 0.96f; tr.vy *= 0.96f;
  }

  // new objects from detections nobody claimed
  for (int di = 0; di < nDet; di++) {
    if (dDone[di]) continue;
    int slot = -1;
    for (int k = 0; k < MAXTRK; k++) if (!tracks[k].used) { slot = k; break; }
    if (slot < 0) {                                         // full: replace the weakest lost one, if any
      int weakest = -1;
      for (int k = 0; k < MAXTRK; k++)
        if (tracks[k].lost && (weakest < 0 || tracks[k].age < tracks[weakest].age)) weakest = k;
      slot = weakest;
    }
    if (slot < 0) break;
    MotionTrack &tr = tracks[slot];
    const MotionDet &d = det[di];
    memset(&tr, 0, sizeof(tr));
    tr.used = true; tr.age = 1;
    tr.x0 = d.x0; tr.y0 = d.y0; tr.x1 = d.x1; tr.y1 = d.y1;
    tr.cx = (d.x0 + d.x1 + 1) * 0.5f; tr.cy = (d.y0 + d.y1 + 1) * 0.5f;
    tr.sW = d.x1 - d.x0 + 1; tr.sH = d.y1 - d.y0 + 1;
    tr.ax = tr.cx; tr.ay = tr.cy;
    tr.tSeen = now; tr.tAnchor = now;
    ringPush(tr, tr.cx, tr.cy, now);
  }

  // 7. objects that have stopped moving are absorbed into the background and dropped
  for (int k = 0; k < MAXTRK; k++) {
    MotionTrack &tr = tracks[k];
    if (!tr.used) continue;
    const uint32_t still = now - tr.tAnchor;
    if ((!tr.moved && still >= STILL_NEW_MS) || (tr.moved && still >= STILL_MOVED_MS)) {
      int ya = (int)tr.y0, yb = (int)tr.y1, xa = (int)tr.x0, xb = (int)tr.x1;
      if (ya < 0) ya = 0;
      if (xa < 0) xa = 0;
      if (yb > gh - 1) yb = gh - 1;
      if (xb > gw - 1) xb = gw - 1;
      for (int gy = ya; gy <= yb; gy++)
        for (int gx = xa; gx <= xb; gx++) {
          const int i = gy * gw + gx;
          bgq[i] = (int16_t)(curBlk[i] << 4);
          prevMov[i] = 0;
        }
      tr.used = false;
    }
  }

  // 7b. work out which blocks belong to which object, for the coloured outline. A block
  //     belongs to an object if it is inside the object's box and has changed; blocks right
  //     next to those are included too, so the object's outline itself is covered.
  memset(objMap, 0xFF, (size_t)n);
  for (int k = 0; k < MAXTRK; k++) {
    const MotionTrack &tr = tracks[k];
    if (!tr.used || tr.lost || tr.age < 3) continue;
    int xa = (int)tr.x0, xb = (int)tr.x1, ya = (int)tr.y0, yb = (int)tr.y1;
    if (xa < 0) xa = 0;
    if (ya < 0) ya = 0;
    if (xb > gw - 1) xb = gw - 1;
    if (yb > gh - 1) yb = gh - 1;
    for (int gy = ya; gy <= yb; gy++)
      for (int gx = xa; gx <= xb; gx++) {
        const int i = gy * gw + gx;
        if (flagGrid[i] && objMap[i] == 0xFF) objMap[i] = (uint8_t)k;
      }
  }
  for (int k = 0; k < MAXTRK; k++) {                         // margin: one block around each object
    const MotionTrack &tr = tracks[k];
    if (!tr.used || tr.lost || tr.age < 3) continue;
    int xa = (int)tr.x0 - 1, xb = (int)tr.x1 + 1, ya = (int)tr.y0 - 1, yb = (int)tr.y1 + 1;
    if (xa < 0) xa = 0;
    if (ya < 0) ya = 0;
    if (xb > gw - 1) xb = gw - 1;
    if (yb > gh - 1) yb = gh - 1;
    for (int gy = ya; gy <= yb; gy++)
      for (int gx = xa; gx <= xb; gx++) {
        const int i = gy * gw + gx;
        if (objMap[i] != 0xFF) continue;
        bool next = false;
        for (int dy = -1; dy <= 1 && !next; dy++)
          for (int dx = -1; dx <= 1; dx++) {
            const int nx = gx + dx, ny = gy + dy;
            if (nx < 0 || ny < 0 || nx >= gw || ny >= gh) continue;
            if (objMap[ny * gw + nx] == k) { next = true; break; }   // (margin blocks are tagged 0x80|k, so they don't spread)
          }
        if (next) objMap[i] = (uint8_t)(0x80 | k);
      }
  }
  objMapOn = true;

  // 8. count the objects that have been followed for at least 3 frames
  confirmedTracks = 0;
  personTracks = 0;
  for (int k = 0; k < MAXTRK; k++) {
    const MotionTrack &tr = tracks[k];
    if (!tr.used || tr.age < 3) continue;
    confirmedTracks++;
    if (tr.cls == CLS_PERSON && !tr.lost) personTracks++;
  }
}
// Mode 2: edge highlighting on the moving objects only, all in one colour (red by default).
// Edges are found the same way as for
// the normal edge highlight, but only inside the blocks the motion detector assigned to an
// object; the rest of the picture is left exactly as it was.
void drawObjectEdges(uint16_t *px, int w, int h, int thr, bool smooth) {
  if (!objMapOn || motionGW < 1 || w / MB != motionGW || h / MB != motionGH) return;
  int t = thr * OBJ_EDGE_SCALE / 100;
  if (t < 1) t = 1;
  const uint16_t c = __builtin_bswap16(OBJ_EDGE_COLOR);
  for (int by = 0; by < motionGH; by++)
    for (int bx = 0; bx < motionGW; bx++) {
      const uint8_t o = objMap[by * motionGW + bx];
      if (o == 0xFF) continue;
      int xa = bx * MB, xb = bx * MB + MB - 1, ya = by * MB, yb = by * MB + MB - 1;
      if (xa < 1) xa = 1;
      if (ya < 1) ya = 1;
      if (xb > w - 2) xb = w - 2;
      if (yb > h - 2) yb = h - 2;
      for (int y = ya; y <= yb; y++) {
        const uint8_t *r0 = yPlane + (size_t)(y - 1) * w;
        const uint8_t *r1 = yPlane + (size_t)y * w;
        const uint8_t *r2 = yPlane + (size_t)(y + 1) * w;
        uint16_t *row = px + (size_t)y * w;
        for (int x = xa; x <= xb; x++) {
          int ex, ey;
          if (smooth) {
            ex = (r0[x + 1] + 2 * r1[x + 1] + r2[x + 1]) - (r0[x - 1] + 2 * r1[x - 1] + r2[x - 1]);
            ey = (r2[x - 1] + 2 * r2[x] + r2[x + 1]) - (r0[x - 1] + 2 * r0[x] + r0[x + 1]);
            if (ex < 0) ex = -ex;
            if (ey < 0) ey = -ey;
            ex >>= 2;
            ey >>= 2;
          } else {
            ex = r1[x + 1] - r1[x - 1];
            ey = r2[x] - r0[x];
            if (ex < 0) ex = -ex;
            if (ey < 0) ey = -ey;
          }
          if (ex + ey > t) {
            row[x] = c;
#if OBJ_EDGE_THICK
            if (x + 1 < w) row[x + 1] = c;
            if (y + 1 < h) { row[w + x] = c; if (x + 1 < w) row[w + x + 1] = c; }
#endif
          }
        }
      }
    }
}
#endif

// Kill status / flash LEDs so nothing blinds you in the dark
void ledsOff() {
  if (LED_GPIO >= 0) {
    neopixelWrite(LED_GPIO, 0, 0, 0);
    delay(2);
    neopixelWrite(LED_GPIO, 0, 0, 0);
  }
  // Common onboard white LED on many ESP32-S3-CAM boards (GPIO2)
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(BTN_PIN, INPUT_PULLUP);

  // Keep backlight off until the display is fully initialised and cleared.
  // Turning it on too early shows the GC9A01’s random power-on pattern.
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW);

  ledsOff();

  lcdInit();                         // clears GRAM before display-on
  backlightInit();
  backlightSet(BL_LEVELS[blIndex]);  // 50% default
  lcdFill(0x0000);

  if (!psramFound()) {
    Serial.println("PSRAM not found - set Tools > PSRAM > OPI PSRAM");
    lcdFill(0xF800);                 // red screen
    while (true) delay(1000);
  }

#if CAPTURE_YUV
  initTintLuts();
#endif
  camera_config_t &cfg = camCfg;   // global copy, so the camera can be restarted
  cfg.ledc_channel = LEDC_CHANNEL_7;   // camera clock gets its own LEDC timer/channel
  cfg.ledc_timer   = LEDC_TIMER_3;     // so it can't collide with the backlight PWM
  cfg.pin_d0 = Y2_GPIO_NUM;  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM;  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM;  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM;  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk  = XCLK_GPIO_NUM;
  cfg.pin_pclk  = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM;
  cfg.pin_href  = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn  = PWDN_GPIO_NUM;
  cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000;
  cfg.pixel_format = CAPTURE_YUV ? PIXFORMAT_YUV422 : PIXFORMAT_RGB565;
  cfg.frame_size   = CAM_FRAMESIZE;
  cfg.fb_count     = USE_PIPELINE ? 3 : 2;   // pipeline needs a third buffer
  cfg.fb_location  = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    lcdFill(0xF81F);                 // magenta screen
    while (true) delay(1000);
  }
  {
    sensor_t *s0 = esp_camera_sensor_get();
    if (s0) sensorPid = s0->id.PID;
    Serial.printf("Camera sensor ID 0x%04x\n", sensorPid);
    bootShowUntil = millis() + 6000;
  }
  startAutofocus();
  applyLevel();
  ledsOff();                         // again, in case camera setup disturbed the pin
  backlightInit();                   // camera LEDC init can disrupt PWM — restore BL
  backlightSet(BL_LEVELS[blIndex]);

#if USE_PIPELINE
  qFrames = xQueueCreate(1, sizeof(camera_fb_t *));
  xTaskCreatePinnedToCore(displayTask, "display", 6144, NULL, 2, NULL, 0);   // core 0
#endif
}

// Returns 0 = nothing, 1 = short press, 2 = medium hold, 3 = long hold
// (reported when the button is released)
int readButton() {
  static bool down = false;
  static uint32_t tDown = 0;
  bool pressed = (digitalRead(BTN_PIN) == LOW);
  if (pressed && !down) { down = true; tDown = millis(); }
  if (!pressed && down) {
    down = false;
    uint32_t held = millis() - tDown;
    if (held > 2000) return 3;
    if (held > 800)  return 2;
    if (held > 30)   return 1;
  }
  return 0;
}

// One hex digit of the sensor ID (0-9, B, E, F have letters; others show a block)
static void ovHexDigit(int x, int y, int nib, uint16_t c) {
  if (nib <= 9)       ovGlyph(x, y, nib, c);
  else if (nib == 11) ovGlyph(x, y, 13, c);   // B
  else if (nib == 14) ovGlyph(x, y, 10, c);   // E
  else if (nib == 15) ovGlyph(x, y, 12, c);   // F
  else                ovRect(x, y, 6, 10, c);
}

// Mode 1: boxes, letters and trails for objects found by the motion detector. Box colour
// and the letter above it show the guess: red P = person, blue V = vehicle, green A =
// animal, yellow ? = not sure yet. A dimmer box means the object was lost a moment ago and
// the box is drifting along its last speed. White dots = the path it took.
// (Mode 2 draws nothing here: its red edges are drawn by drawObjectEdges().)
static void drawTracks() {
  if (motionMode != 1) return;
  for (int k = 0; k < MAXTRK; k++) {
    const MotionTrack &tr = tracks[k];
    if (!tr.used || tr.age < 3) continue;
    const uint16_t col = tr.lost ? CLS_COLOR_DIM[tr.cls] : CLS_COLOR[tr.cls];
    const int px0 = (int)(tr.x0 * MB + 0.5f), py0 = (int)(tr.y0 * MB + 0.5f);
    int bw = (int)((tr.x1 - tr.x0 + 1.0f) * MB + 0.5f), bh = (int)((tr.y1 - tr.y0 + 1.0f) * MB + 0.5f);
    if (bw < 2) bw = 2;
    if (bh < 2) bh = 2;
    ovRect(px0, py0, bw, 1, col);
    ovRect(px0, py0 + bh - 1, bw, 1, col);
    ovRect(px0, py0, 1, bh, col);
    ovRect(px0 + bw - 1, py0, 1, bh, col);
#if SHOW_TRAILS
    for (int j = 0; j < tr.rn; j++)
      ovRect((int)(tr.rx[j] * MB) - 1, (int)(tr.ry[j] * MB) - 1, 2, 2, 0xFFFF);
#endif
    int gy = py0 - 12;                                             // letter above the box...
    if (gy < 0) gy = py0 + bh + 2;                                 // ...or below it at the top edge
    ovGlyph(px0 + bw / 2 - 3, gy, CLS_GLYPH[tr.cls], col);
  }
}

// Small square showing a filter: its tint colour, or red/green/blue stripes for colour
static void ovFilterSwatch(int x, int y, int w, int h, int idx) {
  if (idx == FILTER_COLOUR) {
    const int s = w / 3;
    ovRect(x, y, s, h, 0xF800);
    ovRect(x + s, y, s, h, 0x07E0);
    ovRect(x + 2 * s, y, w - 2 * s, h, 0x001F);
  } else {
    ovRect(x, y, w, h, rgb565(TINT[idx][0], TINT[idx][1], TINT[idx][2]));
  }
}

// Menu panel — centred so the round bezel never clips it.
// Rows: F filter, E edge, M motion, S sens, H mirror, V flip,
//       AE level, GC gain-ceiling, N night, W AWB
static void drawMenu() {
  const int rows = 10;
  const int rh = 14;
  const int pw = 78, ph = 8 + rows * rh;
  const int px = (ovW - pw) / 2;
  const int py = (ovH - ph) / 2;
  ovRect(px - 2, py - 2, pw + 4, ph + 4, 0xFFFF);
  ovRect(px - 1, py - 1, pw + 2, ph + 2, 0x0000);
  // Glyph indices: 0-9 digits, 10=E, 11=L, 12=F, 13=B, 14=M
  static const int rowGlyph[10] = {12, 10, 14, 5, -1, -1, -2, -3, 14, -4};
  for (int r = 0; r < rows; r++) {
    const int ry = py + 4 + r * rh;
    if (menuItem == r) ovRect(px + 3, ry + 2, 4, 6, 0xFFE0);
    if (rowGlyph[r] >= 0)
      ovGlyph(px + 12, ry, rowGlyph[r], 0x07FF);
    else if (r == 4) {  // H
      ovRect(px + 12, ry, 2, 10, 0x07FF);
      ovRect(px + 18, ry, 2, 10, 0x07FF);
      ovRect(px + 12, ry + 4, 8, 2, 0x07FF);
    } else if (r == 5) { // V
      ovRect(px + 12, ry, 2, 6, 0x07FF);
      ovRect(px + 18, ry, 2, 6, 0x07FF);
      ovRect(px + 14, ry + 6, 4, 2, 0x07FF);
      ovRect(px + 15, ry + 8, 2, 2, 0x07FF);
    } else if (r == 6) { // AE — A
      ovRect(px + 12, ry + 2, 8, 2, 0x07FF);
      ovRect(px + 12, ry + 2, 2, 8, 0x07FF);
      ovRect(px + 18, ry + 2, 2, 8, 0x07FF);
      ovRect(px + 12, ry + 5, 8, 2, 0x07FF);
    } else if (r == 7) { // GC — G-ish
      ovRect(px + 12, ry + 1, 8, 2, 0x07FF);
      ovRect(px + 12, ry + 1, 2, 8, 0x07FF);
      ovRect(px + 12, ry + 7, 8, 2, 0x07FF);
      ovRect(px + 18, ry + 5, 2, 4, 0x07FF);
    } else {             // W
      ovRect(px + 12, ry, 2, 8, 0x07FF);
      ovRect(px + 18, ry, 2, 8, 0x07FF);
      ovRect(px + 14, ry + 4, 2, 4, 0x07FF);
      ovRect(px + 16, ry + 4, 2, 4, 0x07FF);
    }
    int number = 0;
    if (r == 0) { ovFilterSwatch(px + 28, ry, 22, 10, filterIdx); number = filterIdx + 1; }
    else if (r == 1) { ovRect(px + 28, ry, 22, 10, EDGE_COLORS[edgeColorIdx]); number = edgeColorIdx + 1; }
    else if (r == 2) { ovRect(px + 28, ry, 22, 10, motionMode == 0 ? 0x4208 : (motionMode == 1 ? 0xFFE0 : 0xF800)); number = motionMode; }
    else if (r == 3) {
      for (int i = 0; i < 5; i++) ovRect(px + 28 + i * 5, ry, 4, 10, (i <= motionSens) ? 0xFFFF : 0x4208);
      number = motionSens + 1;
    } else if (r == 4) {
      ovRect(px + 28, ry, 22, 10, imgHMirror ? 0x07E0 : 0x4208);
      number = imgHMirror ? 1 : 0;
    } else if (r == 5) {
      ovRect(px + 28, ry, 22, 10, imgVFlip ? 0x07E0 : 0x4208);
      number = imgVFlip ? 1 : 0;
    } else if (r == 6) {
      // AE bias: show 0..4 for -2..+2
      number = tuneAeLevel + 2;
      ovRect(px + 28, ry, 22, 10, 0x4208);
      ovRect(px + 28 + number * 4, ry, 4, 10, 0x07E0);
    } else if (r == 7) {
      ovRect(px + 28, ry, 22, 10, 0x4208);
      int g = TUNE_GC_LABEL[tuneGainCeil];
      if (g >= 10) number = g / 10;  // 1 for 16, 3 for 32, 6 for 64, 1 for 128
      else number = g;
      if (g == 128) number = 9;      // stand-in for 128
      else if (g == 64) number = 6;
      else if (g == 32) number = 3;
      else if (g == 16) number = 1;
    } else if (r == 8) {
      ovRect(px + 28, ry, 22, 10, tuneNight ? 0x07E0 : 0x4208);
      number = tuneNight ? 1 : 0;
    } else {
      ovRect(px + 28, ry, 22, 10, tuneAwb ? 0x07E0 : 0x4208);
      number = tuneAwb ? 1 : 0;
    }
    ovGlyph(px + 58, ry, number > 9 ? 9 : number, 0xFFFF);
  }
}

// Settings overlay — mode on LEFT middle, brightness on RIGHT middle.
// Avoids top/bottom of the round GC9A01 where the bezel clips.
void drawOverlay(uint16_t *px, int w, int h, float fps) {
  ovBuf = px; ovW = w; ovH = h;
  if (motionOn) drawTracks();

  const int y = h / 2 - 6;   // vertical middle

  // ---- LEFT middle: filter swatch + mode + optional E + fps + motion ----
  int x = 8;

  ovRect(x - 1, y - 1, 12, 12, 0x0000);
  ovFilterSwatch(x, y, 10, 10, filterIdx);
  x += 16;

  if (gainLevel < NUM_LOW) {
    ovGlyph(x, y, 11, 0x07FF);                 // L
    ovGlyph(x + 8, y, gainLevel + 1, 0x07FF);
    x += 16;
  } else if (gainLevel >= NUM_LOW + NUM_NIGHT) {
    int k = gainLevel - (NUM_LOW + NUM_NIGHT);
    ovGlyph(x, y, k < 3 ? 12 : 13, 0x07FF);    // F or B
    ovGlyph(x + 8, y, (k % 3) + 1, 0x07FF);
    x += 16;
  } else {
    int lvl = gainLevel - NUM_LOW + 1;
    if (lvl >= 10) {
      ovGlyph(x, y, 1, 0x07FF);
      ovGlyph(x + 8, y, 0, 0x07FF);
      x += 16;
    } else {
      ovGlyph(x, y, lvl, 0x07FF);
      x += 8;
    }
  }
  if (edgesOn && !motionOn) { ovGlyph(x + 2, y, 10, 0xFFE0); x += 10; }   // E (off while observing)
  x += 3;
  ovRect(x - 1, y + 3, 6, 4, 0x0000);
  ovRect(x, y + 4, 4, 2, 0x7BEF);
  x += 8;

  int f = (int)(fps + 0.5f);
  if (f > 99) f = 99;
  if (f >= 10) { ovGlyph(x, y, f / 10, 0x07E0); x += 8; }
  ovGlyph(x, y, f % 10, 0x07E0);
  if (motionOn) {
    x += 12;
    ovGlyph(x, y, 14, motionWarm > 0 ? 0x7BEF : (motionMode == 1 ? 0xFFE0 : 0xF800));   // M: yellow = mode 1, red = mode 2
    ovGlyph(x + 8, y, confirmedTracks > 9 ? 9 : confirmedTracks, 0xFFFF);
  }

  // PERSON indicator (mode 1 only): red bar at top-left while a person is being followed
  if (motionMode == 1 && personTracks > 0) {
    for (int i = 0; i < 28; i++) {
      px[i]     = __builtin_bswap16(0xF800);
      px[w + i] = __builtin_bswap16(0xF800);
    }
  }

  // ---- RIGHT middle: backlight bars ----
  const int xb = w - 36;
  ovRect(xb - 1, y - 1, 28, 12, 0x0000);
  for (int i = 0; i < 4; i++)
    ovRect(xb + i * 7, y, 5, 10, (i <= blIndex) ? 0xFFFF : 0x4208);

  // Sensor ID briefly at centre (same mirrored glyphs as the rest of the overlay)
  if (millis() < bootShowUntil && sensorPid) {
    int sx = (w - 32) / 2;
    for (int i = 0; i < 4; i++)
      ovHexDigit(sx + i * 8, h / 2 - 24, (sensorPid >> (12 - 4 * i)) & 0xF, 0xFFFF);
  }
  if (menuOpen) drawMenu();
}

void loop() {
#if !USE_PIPELINE
  static uint32_t frames = 0, t0 = millis();
#endif

  int b = readButton();
  if (menuOpen) {                         // ---- menu: short = change value, medium = next row, long = close
    if (b == 1) {
      if (menuItem == 0)      { filterIdx = (filterIdx + 1) % NUM_FILTERS; applyLevel(); }
      else if (menuItem == 1) { edgeColorIdx = (edgeColorIdx + 1) % NUM_EDGE_COLORS; }
      else if (menuItem == 2) { motionMode = (motionMode + 1) % 3; motionOn = (motionMode != 0); motionReset = true; }
      else if (menuItem == 3) { motionSens = (motionSens + 1) % 5; }
      else if (menuItem == 4) { imgHMirror = !imgHMirror; applyLevel(); }
      else if (menuItem == 5) { imgVFlip   = !imgVFlip;   applyLevel(); }
      else if (menuItem == 6) { tuneAeLevel = (tuneAeLevel >= 2) ? -2 : (tuneAeLevel + 1); applyLevel(); }
      else if (menuItem == 7) { tuneGainCeil = (tuneGainCeil + 1) % TUNE_GC_N; applyLevel(); }
      else if (menuItem == 8) { tuneNight = !tuneNight; applyLevel(); }
      else                    { tuneAwb = !tuneAwb; applyLevel(); }
    }
    if (b == 2) menuItem = (menuItem + 1) % 10;
    if (b == 3) menuOpen = false;
  } else {                                // ---- normal: short = next setting, medium = backlight, long = menu
    if (b == 1) {
      gainLevel = (gainLevel + 1) % NUM_LEVELS;
      if (gainLevel == 0) {               // wrapped round to the start: toggle edges, restart camera
        edgesOn = !edgesOn;
        cameraRestart();
      }
      applyLevel();
    }
    if (b == 2) { blIndex = (blIndex + 1) % 4; backlightSet(BL_LEVELS[blIndex]); }
    if (b == 3) { menuOpen = true; menuItem = 0; }
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;

  if (fb->width > SCR_W || fb->height > SCR_H) {           // frame doesn't fit the screen
    esp_camera_fb_return(fb);
    return;
  }

#if CAPTURE_YUV
  const LevelDef &lv = LEVELS[gainLevel];
  const int thr = lv.edge * EDGE_SCALE / 100;
  yuvToRgb565(fb->buf, fb->width, fb->height, lv.clean);        // also saves brightness for edges
  if (edgesOn && !motionOn) drawEdgesY((uint16_t *)fb->buf, fb->width, fb->height, thr, lv.clean);   // whole-picture edges: off while observing
  if (motionOn) {
    motionUpdate(fb->width, fb->height);                        // uses the brightness plane
    if (motionMode == 2) drawObjectEdges((uint16_t *)fb->buf, fb->width, fb->height, thr, lv.clean);  // mode 2: red edges on moving objects only
  }
#else
#if SWAP_BYTES
  for (size_t i = 0; i + 1 < fb->len; i += 2) { uint8_t t = fb->buf[i]; fb->buf[i] = fb->buf[i + 1]; fb->buf[i + 1] = t; }
#endif
  {
    int thr6 = LEVELS[gainLevel].edge * EDGE_SCALE / 100 / 4;     // RGB565 green is 6-bit
    if (thr6 < 1) thr6 = 1;
    if (edgesOn) drawEdges((uint16_t *)fb->buf, fb->width, fb->height, thr6);
  }
#endif
  drawOverlay((uint16_t *)fb->buf, fb->width, fb->height, lastFps);

#if USE_PIPELINE
  sendToDisplay(fb);                       // display task sends it and returns the buffer
#else
  uint16_t x0 = (SCR_W - fb->width) / 2;
  uint16_t y0 = (SCR_H - fb->height) / 2;                  // centred vertically
  lcdPush(x0, y0, fb->width, fb->height, fb->buf);
  esp_camera_fb_return(fb);

  frames++;
  if (millis() - t0 >= 1000) {
    lastFps = frames * 1000.0f / (millis() - t0);
    Serial.printf("filter %d setting %d%s  %.1f fps  backlight step %d\n",
                  filterIdx, gainLevel, edgesOn ? " +edges" : "", (float)lastFps, blIndex);
    frames = 0;
    t0 = millis();
  }
#endif
}
