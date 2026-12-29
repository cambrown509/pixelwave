// Pixel Wave 1.0 - board bring-up test
// Board: "ESP32S3 Dev Module"  |  USB CDC On Boot: Enabled  |  Flash Size: 8MB  |  PSRAM: Disabled
// Library: Adafruit NeoPixel (Library Manager)
//
// What it does:
//   - Blinks the debug LED (IO13)
//   - Prints button, BT switch, USB-detect and battery voltage every 500 ms
//   - Serial commands (type in Serial Monitor, press Enter):
//       e  = toggle LED_EN (LED power switch)
//       r  = toggle a dim rainbow on the first NUM_LEDS pixels (turns LED_EN on)
//       0  = all pixels off

#include <Adafruit_NeoPixel.h>

// ---- Pin map (Pixel Wave 1.0) ----
const int PIN_LED_DATA  = 47;
const int PIN_BATT_ADC  = 6;
const int PIN_USB_DET   = 5;
const int PIN_LED_EN    = 15;
const int PIN_BT_A      = 9;
const int PIN_BT_B      = 10;
const int PIN_DEBUG_LED = 13;
const int PIN_BUTTON    = 8;

// ---- Settings ----
const int   NUM_LEDS      = 8;     // keep small for the first test
const int   BRIGHTNESS    = 20;    // 0-255, keep low on first power-up
// Battery divider ratio = (R9 + R10) / R_bottom. Set from your schematic.
// Example: two equal resistors -> 2.0
const float VBAT_DIVIDER  = 2.0;

Adafruit_NeoPixel strip(NUM_LEDS, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);

bool ledEn = false;
bool rainbowOn = false;
uint16_t hue = 0;

void setLedEn(bool on) {
  ledEn = on;
  digitalWrite(PIN_LED_EN, on ? HIGH : LOW);
  Serial.printf(">> LED_EN %s\n", on ? "ON" : "OFF");
}

void setup() {
  Serial.begin(115200);
  delay(1500);  // give USB CDC time to come up
  Serial.println("\nPixel Wave 1.0 bring-up");

  pinMode(PIN_DEBUG_LED, OUTPUT);
  pinMode(PIN_LED_EN, OUTPUT);
  setLedEn(false);

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BT_A, INPUT_PULLUP);
  pinMode(PIN_BT_B, INPUT_PULLUP);
  pinMode(PIN_USB_DET, INPUT);
  analogReadResolution(12);

  strip.begin();
  strip.setBrightness(BRIGHTNESS);
  strip.clear();
  strip.show();

  Serial.println("Commands: e = toggle LED_EN, r = toggle rainbow, 0 = pixels off");
}

void loop() {
  static uint32_t lastPrint = 0, lastBlink = 0, lastAnim = 0;
  static bool dbg = false;
  uint32_t now = millis();

  // Serial commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'e') setLedEn(!ledEn);
    else if (c == 'r') {
      rainbowOn = !rainbowOn;
      if (rainbowOn && !ledEn) setLedEn(true);
      if (!rainbowOn) { strip.clear(); strip.show(); }
      Serial.printf(">> rainbow %s\n", rainbowOn ? "ON" : "OFF");
    } else if (c == '0') {
      rainbowOn = false; strip.clear(); strip.show();
      Serial.println(">> pixels off");
    }
  }

  // Debug LED blink
  if (now - lastBlink >= 500) {
    lastBlink = now; dbg = !dbg;
    digitalWrite(PIN_DEBUG_LED, dbg);
  }

  // Rainbow
  if (rainbowOn && now - lastAnim >= 20) {
    lastAnim = now;
    for (int i = 0; i < NUM_LEDS; i++) {
      strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(hue + i * 65536L / NUM_LEDS)));
    }
    strip.show();
    hue += 256;
  }

  // Status print
  if (now - lastPrint >= 500) {
    lastPrint = now;
    uint32_t adc_mV = analogReadMilliVolts(PIN_BATT_ADC);
    float vbat = adc_mV * VBAT_DIVIDER / 1000.0;
    Serial.printf("BTN=%d  BT_A=%d BT_B=%d  USB_DET=%d  ADC=%4lu mV  VBAT~%.2f V  LED_EN=%d\n",
                  digitalRead(PIN_BUTTON), digitalRead(PIN_BT_A), digitalRead(PIN_BT_B),
                  digitalRead(PIN_USB_DET), (unsigned long)adc_mV, vbat, ledEn);
  }
}