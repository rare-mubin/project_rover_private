/*
  ILI9341 3.2" SPI TFT (8-pin) test - Arduino UNO R4 WiFi
  Libraries (Library Manager): "Adafruit ILI9341" + "Adafruit GFX Library"

  WIRING (display pin -> UNO R4 WiFi)
    VCC   -> 5V  (if the module has an onboard 3.3V regulator, else 3.3V)
    GND   -> GND
    CS    -> D10
    RESET -> D8
    DC/RS -> D9
    SDI   -> D11 (MOSI, hardware SPI)
    SCK   -> D13 (SCK, hardware SPI)
    LED   -> 3.3V (backlight; or via ~100 ohm resistor to 5V)

  NOTE: UNO R4 pins are 5V logic. Most ILI9341 modules are 3.3V logic.
  Use a level shifter (or 1k/2k resistor dividers) on CS, RESET, DC, SDI, SCK.
*/

#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);   // hardware SPI

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("ILI9341 test - UNO R4 WiFi"));

  tft.begin(24000000);          // 24 MHz SPI; drop to 8000000 if image is glitchy
  tft.setRotation(1);           // landscape 320x240

  Serial.print(F("Size: "));
  Serial.print(tft.width()); Serial.print('x'); Serial.println(tft.height());
}

void loop() {
  Serial.print(F("Fill screen     ")); Serial.println(testFillScreen());   delay(500);
  Serial.print(F("Text            ")); Serial.println(testText());         delay(2000);
  Serial.print(F("Lines           ")); Serial.println(testLines());        delay(500);
  Serial.print(F("Rects           ")); Serial.println(testRects());        delay(500);
  Serial.print(F("Filled circles  ")); Serial.println(testFilledCircles());delay(500);
  Serial.print(F("Triangles       ")); Serial.println(testTriangles());    delay(500);
  Serial.print(F("Rounded rects   ")); Serial.println(testRoundRects());   delay(500);
  testColorBars();                                                       delay(2000);
  testRotation();
  Serial.println(F("--- cycle done ---\n"));
}

unsigned long testFillScreen() {
  unsigned long t = micros();
  tft.fillScreen(ILI9341_BLACK);
  tft.fillScreen(ILI9341_RED);
  tft.fillScreen(ILI9341_GREEN);
  tft.fillScreen(ILI9341_BLUE);
  tft.fillScreen(ILI9341_BLACK);
  return micros() - t;
}

unsigned long testText() {
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  tft.setCursor(0, 0);
  tft.setTextColor(ILI9341_WHITE);  tft.setTextSize(1);
  tft.println(F("Hello UNO R4 WiFi!"));
  tft.setTextColor(ILI9341_YELLOW); tft.setTextSize(2);
  tft.println(F("ILI9341 3.2\" TFT"));
  tft.setTextColor(ILI9341_RED);    tft.setTextSize(3);
  tft.println(0xDEADBEEF, HEX);
  tft.setTextColor(ILI9341_GREEN);  tft.setTextSize(4);
  tft.println(F("Groop"));
  tft.setTextColor(ILI9341_CYAN);   tft.setTextSize(2);
  tft.print(F("millis: ")); tft.println(millis());
  tft.setTextColor(ILI9341_MAGENTA);
  tft.println(F("SPI display working :)"));
  return micros() - t;
}

unsigned long testLines() {
  int w = tft.width(), h = tft.height();
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  for (int x = 0; x < w; x += 6) tft.drawLine(0, 0, x, h - 1, ILI9341_CYAN);
  for (int y = 0; y < h; y += 6) tft.drawLine(0, 0, w - 1, y, ILI9341_CYAN);
  for (int x = 0; x < w; x += 6) tft.drawLine(w - 1, h - 1, x, 0, ILI9341_ORANGE);
  for (int y = 0; y < h; y += 6) tft.drawLine(w - 1, h - 1, 0, y, ILI9341_ORANGE);
  return micros() - t;
}

unsigned long testRects() {
  int cx = tft.width() / 2, cy = tft.height() / 2;
  int n = min(tft.width(), tft.height());
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  for (int i = 2; i < n; i += 6) {
    int i2 = i / 2;
    tft.drawRect(cx - i2, cy - i2, i, i, ILI9341_GREEN);
  }
  return micros() - t;
}

unsigned long testFilledCircles() {
  int r = 10;
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  for (int x = r; x < tft.width(); x += r * 2)
    for (int y = r; y < tft.height(); y += r * 2)
      tft.fillCircle(x, y, r, tft.color565(x, y, 255 - x));
  return micros() - t;
}

unsigned long testTriangles() {
  int cx = tft.width() / 2 - 1, cy = tft.height() / 2 - 1;
  int n = min(cx, cy);
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  for (int i = 0; i < n; i += 5)
    tft.drawTriangle(cx, cy - i, cx - i, cy + i, cx + i, cy + i,
                     tft.color565(i * 2, i * 3, 255 - i));
  return micros() - t;
}

unsigned long testRoundRects() {
  int cx = tft.width() / 2 - 1, cy = tft.height() / 2 - 1;
  int w = min(tft.width(), tft.height());
  tft.fillScreen(ILI9341_BLACK);
  unsigned long t = micros();
  for (int i = 0; i < w; i += 6) {
    int i2 = i / 2;
    tft.drawRoundRect(cx - i2, cy - i2, i, i, i / 8, tft.color565(i, 0, 0));
  }
  return micros() - t;
}

void testColorBars() {
  const uint16_t c[] = { ILI9341_WHITE, ILI9341_YELLOW, ILI9341_CYAN, ILI9341_GREEN,
                         ILI9341_MAGENTA, ILI9341_RED, ILI9341_BLUE, ILI9341_BLACK };
  int bw = tft.width() / 8;
  for (int i = 0; i < 8; i++) tft.fillRect(i * bw, 0, bw, tft.height(), c[i]);
}

void testRotation() {
  for (uint8_t r = 0; r < 4; r++) {
    tft.setRotation(r);
    tft.fillScreen(ILI9341_NAVY);
    tft.drawRect(0, 0, tft.width(), tft.height(), ILI9341_WHITE);
    tft.setCursor(10, 10);
    tft.setTextColor(ILI9341_WHITE); tft.setTextSize(2);
    tft.print(F("Rotation ")); tft.println(r);
    tft.setCursor(10, 35);
    tft.print(tft.width()); tft.print('x'); tft.println(tft.height());
    tft.fillTriangle(10, 70, 40, 70, 10, 100, ILI9341_YELLOW);  // marks top-left
    delay(1500);
  }
  tft.setRotation(1);
}