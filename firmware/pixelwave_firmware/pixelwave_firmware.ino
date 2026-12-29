// Pixel Wave 1.0 - BLE brightness + preset control
// ESP32 Arduino core 3.x (BLEDevice.h API) | Library: Adafruit NeoPixel
// Board: ESP32S3 Dev Module | USB CDC On Boot: Enabled | Flash 8MB | Partition: 8M with spiffs
//
// Connect with nRF Connect to "PixelWave-XXXX", then write TEXT (UTF-8) to the command
// characteristic (...0003). Turn on notifications on the status characteristic (...0002).
// The same commands also work from the Serial Monitor (115200, "Newline").
//
//   +  / -      brightness up / down one step
//   b<1-255>    set brightness, e.g. b60
//   >  / <      next / previous preset
//   p<num>      pick a preset, e.g. p5
//   c<num>      pick a colour palette, e.g. c3   (c> / c< = next / previous)
//   s<pct>      animation speed in percent, e.g. s50 = half, s200 = double  (s+ / s- = step)
//   n<count>    number of LEDs on the string, e.g. n60 (1-500, saved; default 60)
//   k<i><hex>   set colour i (0-3) of the custom palette and switch to it, e.g. k0ff0080
//               (send k0..k3 to define all four; the custom palette is palette 13, saved)
//   on / off    lights on / off (off also cuts LED power)
//   ?           send status now
//
// Presets:  0 rainbow, 1 twinkle, 2 breathe, 3 aurora, 4 plasma, 5 lava lamp, 6 ocean waves,
//           7 fire, 8 palette drift, 9 gradient wipe
// Palettes: 0 rainbow, 1 ocean, 2 fire, 3 aurora, 4 neon, 5 ice, 6 forest, 7 christmas,
//           8 sunset, 9 pastel, 10 synthwave, 11 halloween, 12 red-white-blue, 13 custom
// Picking a preset also switches to that preset's default palette; c<num> overrides it.
//
// SW1: short press = next preset, hold 1 s = on/off.
// Settings are saved and restored after power cycles.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include "esp_mac.h"
#include "sdkconfig.h"
#if defined(CONFIG_BLUEDROID_ENABLED) && !defined(CONFIG_NIMBLE_ENABLED)
#include <BLE2902.h>
#define NEED_2902 1
#endif

// ---------------- Hardware ----------------
const int PIN_LED_DATA  = 47;
const int PIN_LED_EN    = 15;
const int PIN_DEBUG_LED = 13;
const int PIN_BUTTON    = 8;
const int PIN_BATT_ADC  = 6;
const int PIN_USB_DET   = 5;
const float VBAT_DIVIDER = 2.0;   // set to match R9/R10

// ---------------- LED settings ----------------
const int   MAX_LEDS        = 500;   // largest string supported (sets buffer size)
const int   DEFAULT_LEDS    = 60;    // used until you send n<count>
const int   BRIGHT_STEP     = 15;
const int   DEFAULT_BRIGHT  = 40;
// Power cap: estimated current is limited to this (LEDs only)
const int   POWER_BUDGET_MA = 1200;
const float MA_PER_CHANNEL  = 12.0f;   // approx. current of one colour channel at full on (fairy-light WS2812)
// Low battery: below this (while on battery) the lights turn off
const float LOW_BATT_V      = 3.45f;

// ---------------- BLE ----------------
#define NAME_PREFIX  "PixelWave-"
#define SERVICE_UUID "7a1e0001-3c4b-4a8e-9d2f-5049584c5741"
#define STATUS_UUID  "7a1e0002-3c4b-4a8e-9d2f-5049584c5741"
#define COMMAND_UUID "7a1e0003-3c4b-4a8e-9d2f-5049584c5741"

Adafruit_NeoPixel strip(MAX_LEDS, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);
Preferences prefs;

uint8_t frame[MAX_LEDS][3];   // rendered colours before brightness/power scaling

// ---------------- Presets and palettes ----------------
enum Preset {
  PRESET_RAINBOW, PRESET_TWINKLE, PRESET_BREATHE, PRESET_AURORA, PRESET_PLASMA,
  PRESET_LAVA, PRESET_OCEAN, PRESET_FIRE, PRESET_DRIFT, PRESET_WIPE, PRESET_COUNT
};
const char *presetNames[] = {"rainbow", "twinkle", "breathe", "aurora", "plasma",
                             "lava lamp", "ocean waves", "fire", "palette drift", "gradient wipe"};

enum PaletteId {
  PAL_RAINBOW, PAL_OCEAN, PAL_FIRE, PAL_AURORA, PAL_NEON, PAL_ICE, PAL_FOREST,
  PAL_CHRISTMAS, PAL_SUNSET, PAL_PASTEL, PAL_SYNTHWAVE, PAL_HALLOWEEN, PAL_RWB, PAL_CUSTOM, PAL_COUNT
};
const char *paletteNames[] = {"rainbow", "ocean", "fire", "aurora", "neon", "ice", "forest",
                              "christmas", "sunset", "pastel", "synthwave", "halloween", "red-white-blue", "custom"};
// Default palette per preset (same order as Preset)
const uint8_t presetDefaultPalette[] = {PAL_RAINBOW, PAL_RAINBOW, PAL_RAINBOW, PAL_AURORA, PAL_RAINBOW,
                                        PAL_SUNSET, PAL_OCEAN, PAL_FIRE, PAL_SYNTHWAVE, PAL_RAINBOW};

// 4 colour stops per palette; the palette loops smoothly from the last stop back to the first.
// (PAL_RAINBOW is generated from hue instead. PAL_CUSTOM is set over BLE with k<i><hex>.)
uint8_t paletteStops[PAL_COUNT][4][3] = {
  {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},                              // rainbow (unused)
  {{0, 20, 80}, {0, 90, 170}, {0, 170, 200}, {120, 220, 255}},               // ocean
  {{120, 0, 0}, {220, 40, 0}, {255, 120, 0}, {255, 200, 40}},                // fire
  {{0, 255, 90}, {0, 190, 170}, {70, 40, 220}, {170, 0, 190}},               // aurora
  {{255, 0, 130}, {130, 0, 255}, {0, 210, 255}, {255, 230, 0}},              // neon
  {{170, 220, 255}, {60, 120, 255}, {190, 190, 255}, {255, 255, 255}},       // ice
  {{20, 130, 10}, {90, 190, 0}, {0, 100, 40}, {190, 210, 40}},               // forest
  {{255, 0, 0}, {255, 180, 120}, {0, 200, 0}, {255, 150, 30}},               // christmas: red, warm white, green, gold
  {{255, 100, 0}, {255, 40, 90}, {120, 0, 160}, {20, 10, 90}},               // sunset
  {{255, 150, 190}, {140, 255, 200}, {190, 150, 255}, {255, 200, 140}},      // pastel
  {{255, 0, 160}, {140, 0, 255}, {0, 220, 255}, {40, 0, 140}},               // synthwave
  {{255, 90, 0}, {130, 0, 200}, {120, 255, 0}, {255, 60, 0}},                // halloween
  {{255, 0, 0}, {255, 255, 255}, {0, 40, 255}, {255, 255, 255}},             // red-white-blue
  {{255, 0, 80}, {255, 140, 0}, {0, 200, 255}, {140, 0, 255}},               // custom (default until set)
};

// ---------------- State ----------------
int  preset     = PRESET_RAINBOW;
int  palette    = PAL_RAINBOW;
int  brightness = DEFAULT_BRIGHT;
int  speedPct   = 100;
int  numLeds    = DEFAULT_LEDS;   // LEDs on the attached string (n<count> command)
bool lightsOn   = true;
int  effectiveBrightness = 0;
bool lowBattLock = false;

float animT = 0;              // animation clock in ms, scaled by speedPct

volatile bool phoneConnected = false;
BLECharacteristic *statusChr = nullptr;
String devName;

// Commands arrive on the BLE task; hand them to loop() through this small queue
QueueHandle_t cmdQueue;
struct Cmd { char text[32]; };

uint32_t lastChangeMs = 0;
bool pendingSave = false;
volatile bool statusDirty = true;

// ---------------- Helpers ----------------
float readVbat() { return analogReadMilliVolts(PIN_BATT_ADC) * VBAT_DIVIDER / 1000.0f; }
bool usbPresent() { return digitalRead(PIN_USB_DET) == HIGH; }

void setLedPower(bool on) {
  digitalWrite(PIN_LED_EN, on ? HIGH : LOW);
  if (on) delay(50);
}

void markChanged() {
  lastChangeMs = millis();
  pendingSave = true;
  statusDirty = true;
}

void saveSettings() {
  prefs.putUChar("preset", preset);
  prefs.putUChar("palette", palette);
  prefs.putUChar("bright", brightness);
  prefs.putUShort("speed", speedPct);
  prefs.putUShort("leds", numLeds);
  prefs.putBool("on", lightsOn);
  prefs.putBytes("custom", paletteStops[PAL_CUSTOM], sizeof(paletteStops[PAL_CUSTOM]));
  pendingSave = false;
}

String statusText() {
  char vb[8], cu[40] = "";
  float v = readVbat();
  if (usbPresent() && v < 0.5f) strcpy(vb, "off");   // SW3 off while charging: no reading
  else snprintf(vb, sizeof(vb), "%.2f", v);
  if (palette == PAL_CUSTOM) {
    const uint8_t (*st)[3] = paletteStops[PAL_CUSTOM];
    snprintf(cu, sizeof(cu), " cu=%02x%02x%02x,%02x%02x%02x,%02x%02x%02x,%02x%02x%02x",
             st[0][0], st[0][1], st[0][2], st[1][0], st[1][1], st[1][2],
             st[2][0], st[2][1], st[2][2], st[3][0], st[3][1], st[3][2]);
  }
  char buf[200];
  snprintf(buf, sizeof(buf), "%s p=%d(%s) c=%d(%s) bri=%d eff=%d spd=%d leds=%d vbat=%s usb=%d%s%s",
           lightsOn ? "ON" : "OFF", preset, presetNames[preset], palette, paletteNames[palette],
           brightness, effectiveBrightness, speedPct, numLeds, vb, usbPresent(), cu,
           lowBattLock ? " LOWBATT" : "");
  return String(buf);
}

void sendStatus() {
  String s = statusText();
  Serial.println(s);
  if (statusChr) {
    statusChr->setValue(s.c_str());
    if (phoneConnected) statusChr->notify();
  }
  statusDirty = false;
}

// Send "off" to every LED up to MAX_LEDS, so LEDs past the configured count are dark too
void blankAll() {
  strip.updateLength(MAX_LEDS);
  strip.clear();
  strip.show();
  strip.updateLength(numLeds);
}

void turnOn() {
  if (lowBattLock && !usbPresent()) { Serial.println("battery too low"); statusDirty = true; return; }
  if (!lightsOn) { lightsOn = true; setLedPower(true); blankAll(); markChanged(); }
}

void turnOff() {
  if (lightsOn) {
    lightsOn = false;
    strip.clear();
    strip.show();
    setLedPower(false);
    markChanged();
  }
}

void setBrightness(int b) { brightness = constrain(b, 1, 255); markChanged(); }
void setSpeed(int s) { speedPct = constrain(s, 10, 500); markChanged(); }
void setNumLeds(int n) {
  n = constrain(n, 1, MAX_LEDS);
  if (n == numLeds) { statusDirty = true; return; }
  numLeds = n;
  blankAll();   // switches off any LEDs past a shorter count
  memset(frame, 0, sizeof(frame));
  markChanged();
}

// k<i><RRGGBB>: set one colour of the custom palette and switch to it
void setCustomStop(const String &arg) {
  if (arg.length() != 7 || arg[0] < '0' || arg[0] > '3') { Serial.println("use k<0-3><rrggbb>"); return; }
  int i = arg[0] - '0';
  long rgb = strtol(arg.substring(1).c_str(), nullptr, 16);
  paletteStops[PAL_CUSTOM][i][0] = (rgb >> 16) & 0xFF;
  paletteStops[PAL_CUSTOM][i][1] = (rgb >> 8) & 0xFF;
  paletteStops[PAL_CUSTOM][i][2] = rgb & 0xFF;
  palette = PAL_CUSTOM;
  markChanged();
}

void setPalette(int p) { palette = ((p % PAL_COUNT) + PAL_COUNT) % PAL_COUNT; markChanged(); }

void setPreset(int p) {
  preset = ((p % PRESET_COUNT) + PRESET_COUNT) % PRESET_COUNT;
  palette = presetDefaultPalette[preset];
  memset(frame, 0, sizeof(frame));   // presets that fade the previous frame start clean
  markChanged();
}

// ---------------- Commands ----------------
void handleCommand(const char *raw) {
  String cmd(raw);
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "+")        setBrightness(brightness + BRIGHT_STEP);
  else if (cmd == "-")   setBrightness(brightness - BRIGHT_STEP);
  else if (cmd == ">")   setPreset(preset + 1);
  else if (cmd == "<")   setPreset(preset - 1);
  else if (cmd == "c>")  setPalette(palette + 1);
  else if (cmd == "c<")  setPalette(palette - 1);
  else if (cmd == "s+")  setSpeed(speedPct + 25);
  else if (cmd == "s-")  setSpeed(speedPct - 25);
  else if (cmd == "on")  turnOn();
  else if (cmd == "off") turnOff();
  else if (cmd == "?")   statusDirty = true;
  else if (cmd[0] == 'b' && cmd.length() > 1) setBrightness(cmd.substring(1).toInt());
  else if (cmd[0] == 'p' && cmd.length() > 1) setPreset(cmd.substring(1).toInt());
  else if (cmd[0] == 'c' && cmd.length() > 1) setPalette(cmd.substring(1).toInt());
  else if (cmd[0] == 's' && cmd.length() > 1) setSpeed(cmd.substring(1).toInt());
  else if (cmd[0] == 'n' && cmd.length() > 1) setNumLeds(cmd.substring(1).toInt());
  else if (cmd[0] == 'k' && cmd.length() > 1) setCustomStop(cmd.substring(1));
  else Serial.printf("unknown command: '%s'\n", cmd.c_str());
}

void queueCommand(const char *text, size_t len) {
  Cmd c;
  len = min(len, sizeof(c.text) - 1);
  memcpy(c.text, text, len);
  c.text[len] = 0;
  xQueueSend(cmdQueue, &c, 0);
}

// ---------------- BLE ----------------
class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { phoneConnected = true; statusDirty = true; }
  void onDisconnect(BLEServer *s) override { phoneConnected = false; BLEDevice::startAdvertising(); }
};

class CommandCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    if (v.length()) queueCommand(v.c_str(), v.length());
  }
};

void startBle() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  char nm[24];
  snprintf(nm, sizeof(nm), NAME_PREFIX "%02X%02X", mac[4], mac[5]);
  devName = nm;

  BLEDevice::init(devName.c_str());
  BLEDevice::setMTU(185);   // room for the longer status text
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  BLEService *svc = server->createService(SERVICE_UUID);

  statusChr = svc->createCharacteristic(
      STATUS_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
#ifdef NEED_2902
  statusChr->addDescriptor(new BLE2902());
#endif
  BLECharacteristic *cmd = svc->createCharacteristic(
      COMMAND_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  cmd->setCallbacks(new CommandCB());
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// ---------------- Colour helpers ----------------
void setPx(int i, uint8_t r, uint8_t g, uint8_t b) { frame[i][0] = r; frame[i][1] = g; frame[i][2] = b; }

void setPxRgb(int i, uint32_t c) { setPx(i, (c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF); }

// Colour from the current palette. pos 0-255 walks once around the palette; val = 0-255 brightness.
uint32_t paletteColor(uint8_t pos, uint8_t val = 255) {
  if (palette == PAL_RAINBOW) return strip.gamma32(strip.ColorHSV((uint16_t)pos << 8, 255, val));
  int seg = pos >> 6;              // 4 segments of 64
  int frac = pos & 63;
  const uint8_t *a = paletteStops[palette][seg];
  const uint8_t *b = paletteStops[palette][(seg + 1) & 3];
  uint8_t rgb[3];
  for (int k = 0; k < 3; k++) {
    int v = a[k] + ((b[k] - a[k]) * frac) / 64;
    rgb[k] = strip.gamma8((uint8_t)(v * val / 255));
  }
  return ((uint32_t)rgb[0] << 16) | ((uint32_t)rgb[1] << 8) | rgb[2];
}

void fadeFrame(int keep256) {   // multiply every pixel by keep256/256
  for (int i = 0; i < numLeds; i++)
    for (int k = 0; k < 3; k++) frame[i][k] = frame[i][k] * keep256 >> 8;
}

// ---------------- Presets (render into frame[]) ----------------
// t = animation clock (ms, speed-scaled).

void renderRainbow(float t) {
  uint8_t base = (uint32_t)(t / 22);   // full palette cycle about every 5.6 s
  for (int i = 0; i < numLeds; i++) setPxRgb(i, paletteColor(base + i * 256 / 60));
}

void renderTwinkle(float t) {
  static float last = 0;
  if (t - last < 20 && t >= last) return;
  last = t;
  fadeFrame(230);
  for (int n = 0; n < 3; n++) setPxRgb(random(numLeds), paletteColor(random(256)));
}

void renderBreathe(float t) {
  float phase = fmodf(t, 4000.0f) / 4000.0f;
  uint8_t val = (uint8_t)(30 + 225 * (0.5f - 0.5f * cosf(phase * 2 * PI)));
  uint8_t pos = (uint32_t)(t / 40);
  for (int i = 0; i < numLeds; i++) setPxRgb(i, paletteColor(pos, val));
}

// Aurora: two slow sine waves set brightness, a third drifts the colour along the palette
void renderAurora(float t) {
  float ts = t * 0.001f;
  for (int i = 0; i < numLeds; i++) {
    float w1 = sinf(i * 0.065f + ts * 0.9f);
    float w2 = sinf(i * 0.023f - ts * 0.55f);
    float level = 0.5f + 0.25f * (w1 + w2);          // 0..1
    level = level * level;                           // more contrast: dark gaps between curtains
    float c = sinf(i * 0.012f + ts * 0.25f);         // -1..1
    uint8_t pos = (uint8_t)(128 + 110 * c);
    setPxRgb(i, paletteColor(pos, (uint8_t)(15 + 240 * level)));
  }
}

// Saturating add / max blend into the frame
void addPx(int i, uint32_t c) {
  if (i < 0 || i >= numLeds) return;
  uint8_t add[3] = {(uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
  for (int k = 0; k < 3; k++) frame[i][k] = min(255, frame[i][k] + add[k]);
}

// Plasma: layered sine waves make smooth, constantly morphing colour fields
void renderPlasma(float t) {
  float ts = t * 0.001f;
  for (int i = 0; i < numLeds; i++) {
    float v = sinf(i * 0.050f + ts * 1.3f)
            + sinf(i * 0.021f - ts * 0.7f)
            + sinf((i * 0.013f + ts * 0.4f) * 2.3f);
    uint8_t pos = (uint8_t)((v + 3.0f) * 42.5f + ts * 20.0f);
    setPxRgb(i, paletteColor(pos));
  }
}

// ---- Smooth 2D value noise (0..1), used by lava lamp and fire ----
float hashNoise(int x, int y) {
  uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0f;
}

float valueNoise(float x, float y) {
  int ix = (int)floorf(x), iy = (int)floorf(y);
  float fx = x - ix, fy = y - iy;
  float ux = fx * fx * (3 - 2 * fx), uy = fy * fy * (3 - 2 * fy);
  float a = hashNoise(ix, iy), b = hashNoise(ix + 1, iy);
  float c = hashNoise(ix, iy + 1), d = hashNoise(ix + 1, iy + 1);
  return (a + (b - a) * ux) + ((c + (d - c) * ux) - (a + (b - a) * ux)) * uy;
}

uint32_t blendColor(uint32_t a, uint32_t b, float f) {   // f = 0 -> a, 1 -> b
  uint32_t out = 0;
  for (int sh = 16; sh >= 0; sh -= 8) {
    int ca = (a >> sh) & 0xFF, cb = (b >> sh) & 0xFF;
    out |= (uint32_t)(ca + (cb - ca) * f) << sh;
  }
  return out;
}

// Lava lamp: big soft blobs of colour slowly drifting and merging
void renderLava(float t) {
  for (int i = 0; i < numLeds; i++) {
    float n  = valueNoise(i * 0.025f, t * 0.00025f);
    float n2 = valueNoise(i * 0.06f + 50.0f, t * 0.0004f);
    uint8_t pos = (uint8_t)(n * 255.0f + t * 0.004f);
    setPxRgb(i, paletteColor(pos, (uint8_t)(150 + 105 * n2)));
  }
}

// Ocean waves: rolling swells of colour with bright crests
void renderOcean(float t) {
  for (int i = 0; i < numLeds; i++) {
    float w = 0.50f * sinf(i * 0.090f - t * 0.0016f)
            + 0.35f * sinf(i * 0.037f + t * 0.0009f)
            + 0.15f * sinf(i * 0.210f - t * 0.0031f);      // -1..1
    float h = (w + 1.0f) * 0.5f;                            // 0..1
    setPxRgb(i, paletteColor((uint8_t)(h * 170), (uint8_t)(140 + 115 * h)));
    if (w > 0.7f) addPx(i, paletteColor(190, (uint8_t)((w - 0.7f) / 0.3f * 160)));   // crest
  }
}

// Fire: every LED flickers like flames; hotter spots shift towards the bright end of the palette
void renderFire(float t) {
  for (int i = 0; i < numLeds; i++) {
    float heat = 0.6f * valueNoise(i * 0.15f, t * 0.004f)
               + 0.4f * valueNoise(i * 0.50f + 20.0f, t * 0.012f)
               + (random(100) - 50) / 1000.0f;              // a little sparkle
    heat = constrain(heat, 0.0f, 1.0f);
    setPxRgb(i, paletteColor((uint8_t)(heat * 190), (uint8_t)(110 + 145 * heat)));
  }
}

// Palette drift: the whole palette spread once across the string, slowly scrolling
void renderDrift(float t) {
  for (int i = 0; i < numLeds; i++)
    setPxRgb(i, paletteColor((uint8_t)(i * 256 / numLeds + (uint32_t)(t * 0.01f))));
}

// Gradient wipe: a new colour sweeps along the string with a soft edge, alternating direction
void renderWipe(float t) {
  const float SPEED = 0.04f, EDGE = 14.0f, HOLD = 1500.0f;
  static float start = -1;
  static uint8_t fromPos = 0, toPos = 64;
  static bool reverse = false;
  if (start < 0 || t < start) start = t;
  float edge = (t - start) * SPEED;
  if (edge > numLeds + EDGE + HOLD * SPEED) {   // done (plus a pause): start the next wipe
    fromPos = toPos;
    toPos += 64;
    reverse = !reverse;
    start = t;
    edge = 0;
  }
  uint32_t a = paletteColor(fromPos), b = paletteColor(toPos);
  for (int i = 0; i < numLeds; i++) {
    int j = reverse ? numLeds - 1 - i : i;
    float f = constrain((edge - j) / EDGE, 0.0f, 1.0f);
    setPxRgb(i, blendColor(a, b, f));
  }
}

// Apply brightness, cap power, push to the strip
void showFrame() {
  uint32_t sum = 0;
  for (int i = 0; i < numLeds; i++) sum += frame[i][0] + frame[i][1] + frame[i][2];
  float estMa = sum * (brightness / 255.0f) * (MA_PER_CHANNEL / 255.0f);
  int eff = brightness;
  if (estMa > POWER_BUDGET_MA) eff = max(1, (int)(brightness * POWER_BUDGET_MA / estMa));
  effectiveBrightness = eff;

  // Scale here (instead of strip.setBrightness) so a lit pixel never rounds down to fully off
  for (int i = 0; i < numLeds; i++) {
    uint8_t out[3];
    uint8_t peak = 0, peakK = 0;
    for (int k = 0; k < 3; k++) {
      out[k] = (frame[i][k] * eff + 127) / 255;
      if (frame[i][k] > peak) { peak = frame[i][k]; peakK = k; }
    }
    if (peak > 0 && out[0] == 0 && out[1] == 0 && out[2] == 0) out[peakK] = 1;   // keep it glowing
    strip.setPixelColor(i, out[0], out[1], out[2]);
  }
  strip.show();
}

// ---------------- Button ----------------
void handleButton(uint32_t now) {
  static bool last = HIGH;
  static uint32_t downAt = 0;
  static bool longDone = false;
  bool b = digitalRead(PIN_BUTTON);
  if (last == HIGH && b == LOW) { downAt = now; longDone = false; }
  if (b == LOW && !longDone && now - downAt > 1000) {
    longDone = true;
    if (lightsOn) turnOff(); else turnOn();
  }
  if (last == LOW && b == HIGH && !longDone && now - downAt > 30) {
    if (!lightsOn) turnOn(); else setPreset(preset + 1);
  }
  last = b;
}

// ---------------- Battery ----------------
void checkBattery(uint32_t now) {
  static uint32_t lowSince = 0, lastCheck = 0;
  if (now - lastCheck < 1000) return;
  lastCheck = now;
  float v = readVbat();
  if (usbPresent()) { lowSince = 0; if (lowBattLock) { lowBattLock = false; statusDirty = true; } return; }
  if (v < LOW_BATT_V) {
    if (lowSince == 0) lowSince = now;
    if (now - lowSince > 5000 && !lowBattLock) {
      lowBattLock = true;
      Serial.println("low battery - lights off");
      turnOff();
    }
  } else {
    lowSince = 0;
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(PIN_DEBUG_LED, OUTPUT);
  pinMode(PIN_LED_EN, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_USB_DET, INPUT);
  analogReadResolution(12);
  setLedPower(false);
  randomSeed(esp_random());

  prefs.begin("pixelwave", false);
  preset     = prefs.getUChar("preset", PRESET_RAINBOW) % PRESET_COUNT;
  palette    = prefs.getUChar("palette", presetDefaultPalette[preset]) % PAL_COUNT;
  brightness = prefs.getUChar("bright", DEFAULT_BRIGHT);
  speedPct   = constrain(prefs.getUShort("speed", 100), 10, 500);
  numLeds    = constrain(prefs.getUShort("leds", DEFAULT_LEDS), 1, MAX_LEDS);
  lightsOn   = prefs.getBool("on", true);
  if (prefs.getBytesLength("custom") == sizeof(paletteStops[PAL_CUSTOM]))
    prefs.getBytes("custom", paletteStops[PAL_CUSTOM], sizeof(paletteStops[PAL_CUSTOM]));
  if (brightness < 1) brightness = DEFAULT_BRIGHT;

  cmdQueue = xQueueCreate(8, sizeof(Cmd));
  memset(frame, 0, sizeof(frame));
  strip.begin();
  strip.setBrightness(255);   // brightness is applied in showFrame()
  strip.clear();
  strip.show();

  startBle();
  Serial.println("\nPixel Wave 1.0 - BLE control as " + devName);
  Serial.println("Commands: + - b<n> > < p<n> c<n> c> c< s<pct> s+ s- n<leds> k<i><hex> on off ?");

  if (lightsOn) setLedPower(true);
  blankAll();   // clear the whole string, then drive just numLeds
  statusDirty = true;
}

void loop() {
  uint32_t now = millis();

  // Commands from BLE
  Cmd c;
  while (xQueueReceive(cmdQueue, &c, 0) == pdTRUE) handleCommand(c.text);

  // Commands from Serial
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { handleCommand(line.c_str()); line = ""; }
    else if (line.length() < 31) line += ch;
  }

  handleButton(now);
  checkBattery(now);

  // Render at ~50 fps
  static uint32_t lastFrame = 0;
  if (now - lastFrame >= 20) {
    uint32_t dt = now - lastFrame;
    lastFrame = now;
    if (dt > 200) dt = 20;
    animT += dt * speedPct / 100.0f;
    if (animT > 1.0e7f) animT = 0;   // wrap well before float precision suffers

    if (lightsOn) {
      switch (preset) {
        case PRESET_RAINBOW: renderRainbow(animT); break;
        case PRESET_TWINKLE: renderTwinkle(animT); break;
        case PRESET_BREATHE: renderBreathe(animT); break;
        case PRESET_AURORA:  renderAurora(animT); break;
        case PRESET_PLASMA:  renderPlasma(animT); break;
        case PRESET_LAVA:    renderLava(animT); break;
        case PRESET_OCEAN:   renderOcean(animT); break;
        case PRESET_FIRE:    renderFire(animT); break;
        case PRESET_DRIFT:   renderDrift(animT); break;
        case PRESET_WIPE:    renderWipe(animT); break;
      }
      showFrame();
    }
  }

  // Status: on change, and every 5 s while connected
  static uint32_t lastStatus = 0;
  if (statusDirty || (phoneConnected && now - lastStatus > 5000)) {
    lastStatus = now;
    sendStatus();
  }

  // Save settings 3 s after the last change (limits flash writes)
  if (pendingSave && now - lastChangeMs > 3000) saveSettings();

  // Debug LED: solid when a phone is connected, slow blink otherwise
  digitalWrite(PIN_DEBUG_LED, phoneConnected || ((now / 1000) % 2));
}
