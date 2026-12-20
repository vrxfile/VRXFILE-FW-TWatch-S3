#ifndef APP_CLOCK_H
#define APP_CLOCK_H

// ============================================================================
// CLOCK WATCH-FACE MODULE (SCREEN_CLOCK):
//   - 8 selectable watch faces with top-right switch button ("1/8".."8/8"):
//       0: 7-Segment LED/LCD Digital Display (HH:MM + SS + Date + UTC)
//       1: Classic Analog Watch Dial (60 ticks, 12 markers, H/M/S hands, date)
//       2: Matrix Digital Rain Clock (animated falling glyphs + glowing time HUD)
//       3: Metro 2033 Post-Apocalyptic Nixie Watch (Nixie tubes, stealth LED, filter)
//       4: GTA Vice City / Miami 86 Synthwave (sliced sunset, palms, wanted stars)
//       5: Fallout Pip-Boy 3000 Mk IV (phosphor green CRT, Vault-Boy, HP/AP HUD)
//       6: Umbrella Corporation (8-segment red/white emblem, Bio-Level 4 terminal)
//       7: New Year Festive Watch (twinkling garland, spruce trees, animated snow)
//   - Selected watch face persisted in Flash NVS via settingClockFace ("clk_face")
//   - Note: All RTC time/date editing & GPS/NTP sync functions live in app_settings.h
// ============================================================================

#define CLOCK_FACE_COUNT      8
#define CLOCK_FACE_7SEG       0
#define CLOCK_FACE_ANALOG     1
#define CLOCK_FACE_MATRIX     2
#define CLOCK_FACE_METRO      3
#define CLOCK_FACE_GTA_MIAMI  4
#define CLOCK_FACE_FALLOUT    5
#define CLOCK_FACE_UMBRELLA   6
#define CLOCK_FACE_NEW_YEAR   7

#define MATRIX_COL_COUNT     20
#define MATRIX_STEP_MS       90UL
#define NEW_YEAR_SNOW_COUNT  22
#define NEW_YEAR_STEP_MS     120UL

// Matrix digital rain column state
struct ClockMatrixColumn {
  int16_t headY;
  uint8_t speed;
  uint8_t trailLen;
  uint16_t seed;
};

struct ClockNewYearFlake {
  int16_t x;
  int16_t y;
  uint8_t speedY;
  uint8_t driftPhase;
  uint8_t radius;
};

static ClockMatrixColumn clockMatrixCols[MATRIX_COL_COUNT];
static bool clockMatrixInited = false;
static uint32_t clockMatrixLastStepMs = 0;

static ClockNewYearFlake clockNewYearFlakes[NEW_YEAR_SNOW_COUNT];
static bool clockNewYearInited = false;
static uint32_t clockNewYearLastStepMs = 0;
static uint8_t clockNewYearTwinkle = 0;

// Deterministic fast PRNG for Matrix characters
static uint16_t clockMatrixNextRand(uint16_t &state) {
  state ^= (uint16_t)(state << 7);
  state ^= (uint16_t)(state >> 9);
  state ^= (uint16_t)(state << 8);
  if (state == 0) state = 0xACE1;
  return state;
}

static char clockMatrixGlyph(uint16_t v) {
  static const char GLYPHS[] = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ$+-*/=#@&%";
  return GLYPHS[v % (sizeof(GLYPHS) - 1)];
}

static void initClockMatrixRain() {
  uint16_t rng = (uint16_t)(0x5A3Cu ^ (uint16_t)(millis() & 0xFFFFU));
  if (rng == 0) rng = 0x1357;
  for (uint8_t i = 0; i < MATRIX_COL_COUNT; i++) {
    uint16_t r1 = clockMatrixNextRand(rng);
    uint16_t r2 = clockMatrixNextRand(rng);
    clockMatrixCols[i].headY    = (int16_t)(34 + (r1 % 200));
    clockMatrixCols[i].speed    = (uint8_t)(4 + (r2 % 5));
    clockMatrixCols[i].trailLen = (uint8_t)(6 + ((r1 >> 4) % 7));
    clockMatrixCols[i].seed     = (uint16_t)(r2 ^ (uint16_t)(i * 257U + 19U));
  }
  clockMatrixInited = true;
  clockMatrixLastStepMs = millis();
}

// Draw top-right watch face switch button ("1/3", "2/3", "3/3")
static void drawClockFaceSwitchButton(uint16_t borderCol, uint16_t fillCol, uint16_t textCol) {
  char lbl[8];
  uint8_t faceIdx = (settingClockFace < CLOCK_FACE_COUNT) ? settingClockFace : 0;
  snprintf(lbl, sizeof(lbl), "%u/%u", (unsigned)(faceIdx + 1), (unsigned)CLOCK_FACE_COUNT);
  canvas.fillRoundRect(196, 3, 40, 24, 6, fillCol);
  canvas.drawRoundRect(196, 3, 40, 24, 6, borderCol);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(textCol, fillCol);
  canvas.drawString(lbl, 216, 15);
}

// ----------------------------------------------------------------------------
// FACE 1: 7-SEGMENT DIGITAL INDICATOR
// ----------------------------------------------------------------------------

// Draw one chamfered horizontal segment centered on (x, y) with length len and thickness t
static void drawClock7SegH(int16_t x, int16_t y, int16_t len, int16_t t, uint16_t col) {
  int16_t half = t / 2;
  if (len <= t) {
    canvas.fillRect(x, y, len, t, col);
    return;
  }
  canvas.fillRect(x + half, y, len - t, t, col);
  canvas.fillTriangle(x, y + half, x + half, y, x + half, y + t - 1, col);
  canvas.fillTriangle(x + len - 1, y + half, x + len - 1 - half, y, x + len - 1 - half, y + t - 1, col);
}

// Draw one chamfered vertical segment at (x, y) with height len and thickness t
static void drawClock7SegV(int16_t x, int16_t y, int16_t len, int16_t t, uint16_t col) {
  int16_t half = t / 2;
  if (len <= t) {
    canvas.fillRect(x, y, t, len, col);
    return;
  }
  canvas.fillRect(x, y + half, t, len - t, col);
  canvas.fillTriangle(x + half, y, x, y + half, x + t - 1, y + half, col);
  canvas.fillTriangle(x + half, y + len - 1, x, y + len - 1 - half, x + t - 1, y + len - 1 - half, col);
}

// Draw one 7-segment digit (0..9) at (x, y) with bounding box (w x h) and thickness t
static void drawClock7SegDigit(int16_t x, int16_t y, int16_t w, int16_t h, int16_t t,
                               uint8_t digit, uint16_t onCol, uint16_t offCol) {
  // Bit order: bit0=a(top), bit1=b(top-right), bit2=c(bot-right), bit3=d(bot),
  //            bit4=e(bot-left), bit5=f(top-left), bit6=g(middle)
  static const uint8_t SEG_MASK[10] = {
    0x3F, // 0
    0x06, // 1
    0x5B, // 2
    0x4F, // 3
    0x66, // 4
    0x6D, // 5
    0x7D, // 6
    0x07, // 7
    0x7F, // 8
    0x6F  // 9
  };
  uint8_t mask = (digit < 10) ? SEG_MASK[digit] : 0;
  int16_t halfH = h / 2;
  int16_t gap = 2;
  int16_t hLen = w - 2 * gap - 2;
  int16_t vTopLen = halfH - gap - 2;
  int16_t vBotLen = h - halfH - gap - 2;

  drawClock7SegH(x + gap + 1, y,                  hLen, t, (mask & 0x01) ? onCol : offCol); // a
  drawClock7SegV(x + w - t,   y + gap + 1,        vTopLen, t, (mask & 0x02) ? onCol : offCol); // b
  drawClock7SegV(x + w - t,   y + halfH + 1,      vBotLen, t, (mask & 0x04) ? onCol : offCol); // c
  drawClock7SegH(x + gap + 1, y + h - t,          hLen, t, (mask & 0x08) ? onCol : offCol); // d
  drawClock7SegV(x,           y + halfH + 1,      vBotLen, t, (mask & 0x10) ? onCol : offCol); // e
  drawClock7SegV(x,           y + gap + 1,        vTopLen, t, (mask & 0x20) ? onCol : offCol); // f
  drawClock7SegH(x + gap + 1, y + halfH - t / 2,  hLen, t, (mask & 0x40) ? onCol : offCol); // g
}

static void drawClockFaceSevenSeg() {
  const uint16_t PANEL_BG = 0x0863;
  const uint16_t SEG_ON   = 0x07FF; // Bright cyan-aqua LED
  const uint16_t SEG_SEC  = 0x27E9; // Bright emerald-green seconds LED
  const uint16_t SEG_OFF  = 0x1125; // Dim ghost unlit segment

  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(COLOR_ACCENT, COLOR_HEX_FILL, COLOR_ACCENT);

  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
  canvas.drawString("7-SEGMENT CLOCK", 120, 34);

  // Main HH:MM LED housing
  canvas.fillRoundRect(8, 54, 224, 102, 10, PANEL_BG);
  canvas.drawRoundRect(8, 54, 224, 102, 10, COLOR_ACCENT);

  uint8_t h1 = (uint8_t)((rtcTime.hour / 10) % 10);
  uint8_t h2 = (uint8_t)(rtcTime.hour % 10);
  uint8_t m1 = (uint8_t)((rtcTime.minute / 10) % 10);
  uint8_t m2 = (uint8_t)(rtcTime.minute % 10);
  uint8_t s1 = (uint8_t)((rtcTime.second / 10) % 10);
  uint8_t s2 = (uint8_t)(rtcTime.second % 10);

  drawClock7SegDigit(18,  67, 40, 76, 7, h1, SEG_ON, SEG_OFF);
  drawClock7SegDigit(64,  67, 40, 76, 7, h2, SEG_ON, SEG_OFF);

  uint16_t colonCol = ((rtcTime.second & 1U) == 0) ? SEG_ON : SEG_OFF;
  canvas.fillCircle(120, 91, 4, colonCol);
  canvas.fillCircle(120, 119, 4, colonCol);

  drawClock7SegDigit(136, 67, 40, 76, 7, m1, SEG_ON, SEG_OFF);
  drawClock7SegDigit(182, 67, 40, 76, 7, m2, SEG_ON, SEG_OFF);

  // Bottom sub-panel: Date / DOW / UTC on left, 7-segment SS on right
  canvas.fillRoundRect(8, 164, 224, 68, 10, PANEL_BG);
  canvas.drawRoundRect(8, 164, 224, 68, 10, COLOR_HEX_BORDER);

  char dateBuf[20];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year);
  canvas.setTextDatum(top_left);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, PANEL_BG);
  canvas.drawString(dateBuf, 18, 174);

  char subBuf[24];
  snprintf(subBuf, sizeof(subBuf), "%s  UTC%+d",
           DOW_NAMES[rtcTime.dayOfWeek % 7], (int16_t)utcOffset);
  canvas.setTextColor(COLOR_GREEN, PANEL_BG);
  canvas.drawString(subBuf, 18, 200);

  // Seconds 7-segment digits
  canvas.drawFastVLine(148, 172, 52, COLOR_HEX_BORDER);
  drawClock7SegDigit(158, 177, 26, 42, 4, s1, SEG_SEC, SEG_OFF);
  drawClock7SegDigit(192, 177, 26, 42, 4, s2, SEG_SEC, SEG_OFF);
}

// ----------------------------------------------------------------------------
// FACE 2: CLASSIC ANALOG WATCH DIAL
// ----------------------------------------------------------------------------

static void drawClockAnalogHand(int16_t cx, int16_t cy, float angleDeg,
                                float length, float tailLen, int16_t halfW, uint16_t col) {
  float rad = (angleDeg - 90.0f) * 0.0174532925f;
  float cosA = cosf(rad);
  float sinA = sinf(rad);
  float px = -sinA;
  float py = cosA;

  int16_t tipX  = (int16_t)lroundf(cx + cosA * length);
  int16_t tipY  = (int16_t)lroundf(cy + sinA * length);
  int16_t tailX = (int16_t)lroundf(cx - cosA * tailLen);
  int16_t tailY = (int16_t)lroundf(cy - sinA * tailLen);

  if (halfW <= 1) {
    canvas.drawLine(tailX, tailY, tipX, tipY, col);
    return;
  }

  int16_t lx = (int16_t)lroundf(cx + px * (float)halfW);
  int16_t ly = (int16_t)lroundf(cy + py * (float)halfW);
  int16_t rx = (int16_t)lroundf(cx - px * (float)halfW);
  int16_t ry = (int16_t)lroundf(cy - py * (float)halfW);

  canvas.fillTriangle(tipX, tipY, lx, ly, rx, ry, col);
  canvas.fillTriangle(tailX, tailY, lx, ly, rx, ry, col);
}

static void drawClockFaceAnalog() {
  const int16_t cx = 120;
  const int16_t cy = 135;
  const int16_t outerR = 94;
  const uint16_t DIAL_BG = 0x0863;

  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(COLOR_ACCENT, COLOR_HEX_FILL, COLOR_ACCENT);

  // Outer bezel rings & dial background
  canvas.fillCircle(cx, cy, outerR, COLOR_HEX_FILL);
  canvas.drawCircle(cx, cy, outerR, COLOR_ACCENT);
  canvas.drawCircle(cx, cy, outerR - 2, COLOR_HEX_BORDER);
  canvas.fillCircle(cx, cy, outerR - 5, DIAL_BG);

  // 60 minute ticks and 12 hour markers
  for (int i = 0; i < 60; i++) {
    float rad = ((float)i * 6.0f - 90.0f) * 0.0174532925f;
    float c = cosf(rad);
    float s = sinf(rad);
    bool isHour = ((i % 5) == 0);
    bool isQuarter = ((i % 15) == 0);
    float rOuter = (float)(outerR - 7);
    float rInner = isQuarter ? (float)(outerR - 18) : (isHour ? (float)(outerR - 15) : (float)(outerR - 11));

    int16_t x0 = (int16_t)lroundf(cx + c * rInner);
    int16_t y0 = (int16_t)lroundf(cy + s * rInner);
    int16_t x1 = (int16_t)lroundf(cx + c * rOuter);
    int16_t y1 = (int16_t)lroundf(cy + s * rOuter);

    uint16_t tickCol = isQuarter ? COLOR_ACCENT : (isHour ? COLOR_TEXT : COLOR_HEX_BORDER);
    canvas.drawLine(x0, y0, x1, y1, tickCol);
    if (isQuarter) {
      int16_t ox = (int16_t)lroundf(-s);
      int16_t oy = (int16_t)lroundf(c);
      canvas.drawLine(x0 + ox, y0 + oy, x1 + ox, y1 + oy, tickCol);
    }
  }

  // Cardinal numerals: 12, 3, 6, 9
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_TEXT, DIAL_BG);
  canvas.drawString("12", cx, cy - 66);
  canvas.drawString("3",  cx + 67, cy);
  canvas.drawString("6",  cx, cy + 67);
  canvas.drawString("9",  cx - 67, cy);

  // Date window centered cleanly above "6"
  char dateBadge[16];
  snprintf(dateBadge, sizeof(dateBadge), "%s %02u.%02u",
           DOW_NAMES[rtcTime.dayOfWeek % 7], (unsigned)rtcTime.day, (unsigned)rtcTime.month);
  canvas.fillRoundRect(cx - 34, cy + 31, 68, 18, 4, COLOR_TOPBAR);
  canvas.drawRoundRect(cx - 34, cy + 31, 68, 18, 4, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
  canvas.drawString(dateBadge, cx, cy + 40);

  // Subtle brand/UTC label above center
  char utcBuf[12];
  snprintf(utcBuf, sizeof(utcBuf), "UTC%+d", (int16_t)utcOffset);
  canvas.setTextColor(COLOR_SUBTEXT, DIAL_BG);
  canvas.drawString(utcBuf, cx, cy - 36);

  // Hands: hour, minute, second
  float hourAngle = (float)(rtcTime.hour % 12) * 30.0f + (float)rtcTime.minute * 0.5f;
  float minAngle  = (float)rtcTime.minute * 6.0f + (float)rtcTime.second * 0.1f;
  float secAngle  = (float)rtcTime.second * 6.0f;

  drawClockAnalogHand(cx, cy, hourAngle, 48.0f, 10.0f, 3, COLOR_TEXT);
  drawClockAnalogHand(cx, cy, minAngle,  68.0f, 12.0f, 2, COLOR_ACCENT);
  drawClockAnalogHand(cx, cy, secAngle,  76.0f, 16.0f, 1, COLOR_RED);

  // Center pinion
  canvas.fillCircle(cx, cy, 5, COLOR_TEXT);
  canvas.fillCircle(cx, cy, 3, COLOR_RED);
}

// ----------------------------------------------------------------------------
// FACE 3: MATRIX DIGITAL RAIN CLOCK
// ----------------------------------------------------------------------------

static void drawClockFaceMatrix() {
  if (!clockMatrixInited) {
    initClockMatrixRain();
  }

  const uint16_t MX_BG     = 0x0000;
  const uint16_t MX_HEAD   = 0xD7FA; // White-mint glowing head
  const uint16_t MX_BRIGHT = 0x07E0; // Pure phosphor Matrix green
  const uint16_t MX_MID    = 0x04A0; // Mid emerald green
  const uint16_t MX_DIM    = 0x0220; // Deep dark green tail
  const uint16_t MX_FRAME  = 0x0380; // HUD border green

  canvas.fillScreen(MX_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(MX_BRIGHT, 0x0160, MX_BRIGHT);

  // Draw falling Matrix digital rain columns below top status bar
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);

  for (uint8_t c = 0; c < MATRIX_COL_COUNT; c++) {
    int16_t colX = (int16_t)(6 + c * 12);
    int16_t headY = clockMatrixCols[c].headY;
    uint8_t tLen = clockMatrixCols[c].trailLen;
    uint16_t colSeed = clockMatrixCols[c].seed;

    for (uint8_t k = 0; k < tLen; k++) {
      int16_t gy = (int16_t)(headY - (int16_t)k * 10);
      if (gy < 30 || gy > 232) continue;

      uint16_t chHash = (uint16_t)(colSeed + (uint16_t)(gy / 10) * 37U + (uint16_t)k * 13U);
      char chBuf[2];
      chBuf[0] = clockMatrixGlyph(chHash);
      chBuf[1] = '\0';

      uint16_t col = MX_DIM;
      if (k == 0) col = MX_HEAD;
      else if (k <= 2) col = MX_BRIGHT;
      else if (k <= 5) col = MX_MID;

      canvas.setTextColor(col, MX_BG);
      canvas.drawString(chBuf, colX, gy);
    }
  }

  // Centered Matrix digital clock HUD plate with glowing corner brackets
  const int16_t bx = 20;
  const int16_t by = 82;
  const int16_t bw = 200;
  const int16_t bh = 98;

  canvas.fillRoundRect(bx, by, bw, bh, 8, 0x0040);
  canvas.drawRoundRect(bx, by, bw, bh, 8, MX_FRAME);

  // Corner tech brackets
  canvas.drawFastHLine(bx + 2, by + 2, 14, MX_BRIGHT);
  canvas.drawFastVLine(bx + 2, by + 2, 14, MX_BRIGHT);
  canvas.drawFastHLine(bx + bw - 16, by + 2, 14, MX_BRIGHT);
  canvas.drawFastVLine(bx + bw - 3, by + 2, 14, MX_BRIGHT);
  canvas.drawFastHLine(bx + 2, by + bh - 3, 14, MX_BRIGHT);
  canvas.drawFastVLine(bx + 2, by + bh - 16, 14, MX_BRIGHT);
  canvas.drawFastHLine(bx + bw - 16, by + bh - 3, 14, MX_BRIGHT);
  canvas.drawFastVLine(bx + bw - 3, by + bh - 16, 14, MX_BRIGHT);

  // Header tag
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(MX_MID, 0x0040);
  canvas.drawString("MATRIX TIME STREAM", 120, by + 9);

  // Main HH:MM:SS readout
  char timeBuf[16];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
           (unsigned)rtcTime.hour, (unsigned)rtcTime.minute, (unsigned)rtcTime.second);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(MX_BRIGHT, 0x0040);
  canvas.drawString(timeBuf, 120, by + 44);

  // Date & weekday + UTC offset
  char dateBuf[28];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u  %s  UTC%+d",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7], (int16_t)utcOffset);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(MX_HEAD, 0x0040);
  canvas.drawString(dateBuf, 120, by + 79);
}

// ----------------------------------------------------------------------------
// FACE 4: METRO 2033 POST-APOCALYPTIC NIXIE WRIST WATCH
// ----------------------------------------------------------------------------

static void drawClockMetroNixiePod(int16_t x, int16_t y, int16_t w, int16_t h,
                                   uint8_t digit, int16_t segThick) {
  const uint16_t M_GLASS_BG = 0x1040; // Deep smoky amber tube interior
  const uint16_t M_RIM      = 0x6240; // Warm copper/amber glass rim
  const uint16_t M_MESH     = 0x20A0; // Subtle anode mesh lines
  const uint16_t M_GLOW     = 0xB240; // Outer warm orange halo
  const uint16_t M_FILAMENT = 0xFCA0; // Bright glowing Nixie orange-gold
  const uint16_t M_OFF_SEG  = 0x2080; // Unlit dark cathode wire

  canvas.fillRoundRect(x, y, w, h, 8, M_GLASS_BG);
  canvas.drawRoundRect(x, y, w, h, 8, M_RIM);
  canvas.drawRoundRect(x + 2, y + 2, w - 4, h - 4, 6, M_MESH);

  // Subtle horizontal anode mesh grid lines
  for (int16_t gy = y + 8; gy < y + h - 6; gy += 8) {
    canvas.drawFastHLine(x + 4, gy, w - 8, M_MESH);
  }

  // Soft cathode halo + glowing Nixie digit
  int16_t padX = 5;
  int16_t padY = 6;
  drawClock7SegDigit(x + padX - 1, y + padY, w - padX * 2, h - padY * 2, segThick, digit, M_GLOW, M_OFF_SEG);
  drawClock7SegDigit(x + padX,     y + padY, w - padX * 2, h - padY * 2, segThick, digit, M_FILAMENT, M_OFF_SEG);

  // Glass specular highlight streak on left edge
  canvas.drawFastVLine(x + 4, y + 6, h - 14, 0x528A);
}

static void drawClockFaceMetro() {
  const uint16_t M_BG      = 0x0841; // Charcoal gunmetal background
  const uint16_t M_CASE    = 0x18E3; // Armored steel housing
  const uint16_t M_BEZEL   = 0x52AA; // Brushed steel edge
  const uint16_t M_RIVET   = 0x7BCF; // Hex bolt heads
  const uint16_t M_COPPER  = 0xB340; // Copper/brass accent
  const uint16_t M_NIXIE   = 0xFCA0; // Bright Nixie orange
  const uint16_t M_STEALTH = 0x05FF; // Iconic Metro blue stealth indicator LED
  const uint16_t M_FILT_G  = 0x17E8; // Gas-mask filter phosphor green
  const uint16_t M_FILT_Y  = 0xFE40; // Filter amber warning segment

  canvas.fillScreen(M_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(M_NIXIE, 0x2080, M_NIXIE);

  // Armored steel watch bezel plate with corner bolts
  canvas.fillRoundRect(5, 30, 230, 205, 12, M_CASE);
  canvas.drawRoundRect(5, 30, 230, 205, 12, M_BEZEL);
  canvas.drawRoundRect(8, 33, 224, 199, 10, 0x2965);

  const int16_t boltX[4] = { 16, 224, 16, 224 };
  const int16_t boltY[4] = { 41, 41, 224, 224 };
  for (uint8_t b = 0; b < 4; b++) {
    canvas.fillCircle(boltX[b], boltY[b], 4, M_RIVET);
    canvas.drawLine(boltX[b] - 2, boltY[b] - 2, boltX[b] + 2, boltY[b] + 2, M_BG);
  }

  // Upper tactical strip: Blue Stealth Indicator + METRO 2033 stamp + Geiger readout
  bool stealthBright = ((rtcTime.second & 1U) == 0);
  canvas.fillCircle(34, 51, 9, 0x0188);
  canvas.drawCircle(34, 51, 9, M_BEZEL);
  canvas.fillCircle(34, 51, 6, stealthBright ? M_STEALTH : 0x0352);
  canvas.fillCircle(32, 49, 2, TFT_WHITE);

  canvas.setTextDatum(TL_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(M_STEALTH, M_CASE);
  canvas.drawString("STEALTH", 48, 43);
  canvas.setTextColor(COLOR_SUBTEXT, M_CASE);
  canvas.drawString("LIGHT OK", 48, 53);

  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(M_COPPER, M_CASE);
  canvas.drawString("METRO 2033", 142, 45);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(M_FILT_Y, M_CASE);
  canvas.drawString("RAD 0.12 uSv/h", 142, 59);

  // Recessed Nixie tube cage (HH : MM)
  canvas.fillRoundRect(12, 70, 216, 86, 8, 0x0820);
  canvas.drawRoundRect(12, 70, 216, 86, 8, M_COPPER);

  uint8_t h1 = (uint8_t)((rtcTime.hour / 10) % 10);
  uint8_t h2 = (uint8_t)(rtcTime.hour % 10);
  uint8_t m1 = (uint8_t)((rtcTime.minute / 10) % 10);
  uint8_t m2 = (uint8_t)(rtcTime.minute % 10);
  uint8_t s1 = (uint8_t)((rtcTime.second / 10) % 10);
  uint8_t s2 = (uint8_t)(rtcTime.second % 10);

  drawClockMetroNixiePod(18,  76, 44, 74, h1, 6);
  drawClockMetroNixiePod(66,  76, 44, 74, h2, 6);

  // Pulsing neon separator bulbs between HH and MM
  uint16_t neonCol = ((rtcTime.second & 1U) == 0) ? M_NIXIE : 0x4120;
  canvas.fillCircle(120, 100, 4, neonCol);
  canvas.fillCircle(120, 126, 4, neonCol);

  drawClockMetroNixiePod(130, 76, 44, 74, m1, 6);
  drawClockMetroNixiePod(178, 76, 44, 74, m2, 6);

  // Lower deck left: Gas-mask Filter gauge + Date
  canvas.fillRoundRect(14, 163, 134, 58, 7, 0x1082);
  canvas.drawRoundRect(14, 163, 134, 58, 7, M_BEZEL);

  uint8_t filtMin = (uint8_t)(14 - (rtcTime.minute % 15));
  uint8_t filtSec = (uint8_t)(59 - rtcTime.second);
  char filtBuf[24];
  snprintf(filtBuf, sizeof(filtBuf), "FILTER %02u:%02u", (unsigned)filtMin, (unsigned)filtSec);
  canvas.setTextDatum(TL_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(M_FILT_G, 0x1082);
  canvas.drawString(filtBuf, 22, 170);

  // 10-segment phosphor filter bar
  uint8_t litSegs = (uint8_t)(((uint16_t)(filtMin + 1) * 10U) / 15U);
  if (litSegs > 10) litSegs = 10;
  for (uint8_t s = 0; s < 10; s++) {
    int16_t sx = (int16_t)(22 + s * 12);
    uint16_t segCol = 0x18C3;
    if (s < litSegs) {
      segCol = (s < 3) ? COLOR_RED : ((s < 6) ? M_FILT_Y : M_FILT_G);
    }
    canvas.fillRect(sx, 183, 9, 10, segCol);
  }

  char dateBuf[24];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u %s",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7]);
  canvas.setTextColor(M_NIXIE, 0x1082);
  canvas.drawString(dateBuf, 22, 203);

  // Lower deck right: Twin miniature Nixie seconds tubes (SS)
  drawClockMetroNixiePod(155, 163, 33, 58, s1, 4);
  drawClockMetroNixiePod(192, 163, 33, 58, s2, 4);
}

// ----------------------------------------------------------------------------
// FACE 5: GTA VICE CITY / MIAMI 86 SYNTHWAVE
// ----------------------------------------------------------------------------

static void drawClockGtaStar(int16_t cx, int16_t cy, int16_t rOuter, int16_t rInner, uint16_t col) {
  int16_t px[10];
  int16_t py[10];
  for (uint8_t i = 0; i < 10; i++) {
    float rad = ((float)i * 36.0f - 90.0f) * 0.0174532925f;
    float r = ((i & 1U) == 0) ? (float)rOuter : (float)rInner;
    px[i] = (int16_t)lroundf((float)cx + cosf(rad) * r);
    py[i] = (int16_t)lroundf((float)cy + sinf(rad) * r);
  }
  for (uint8_t i = 0; i < 10; i++) {
    uint8_t nxt = (uint8_t)((i + 1U) % 10U);
    canvas.fillTriangle(cx, cy, px[i], py[i], px[nxt], py[nxt], col);
  }
}

static void drawClockGtaPalm(int16_t baseX, int16_t baseY, int8_t leanDir) {
  const uint16_t PALM_COL = 0x0802;
  int16_t crownX = (int16_t)(baseX + leanDir * 11);
  int16_t crownY = (int16_t)(baseY - 52);
  int16_t midX   = (int16_t)(baseX + leanDir * 8);
  int16_t midY   = (int16_t)(baseY - 26);

  // Curved silhouette trunk
  for (int16_t dx = -2; dx <= 2; dx++) {
    canvas.drawLine(baseX + dx, baseY, midX + dx / 2, midY, PALM_COL);
    canvas.drawLine(midX + dx / 2, midY, crownX, crownY, PALM_COL);
  }

  // Six arched tropical fronds radiating from crown
  static const int8_t FROND_DX[6] = { -22, -18, -8, 10, 20, 22 };
  static const int8_t FROND_DY[6] = {   4, -10, -16, -15, -8,  6 };
  for (uint8_t f = 0; f < 6; f++) {
    int16_t fx = (int16_t)(crownX + FROND_DX[f]);
    int16_t fy = (int16_t)(crownY + FROND_DY[f]);
    int16_t ctrlX = (int16_t)((crownX + fx) / 2);
    int16_t ctrlY = (int16_t)((crownY + fy) / 2 - 4);
    canvas.drawLine(crownX, crownY, ctrlX, ctrlY, PALM_COL);
    canvas.drawLine(ctrlX, ctrlY, fx, fy, PALM_COL);
    canvas.drawLine(crownX, crownY + 1, ctrlX, ctrlY + 2, PALM_COL);
    canvas.drawLine(ctrlX, ctrlY + 2, fx, fy + 2, PALM_COL);
  }
}

static void drawClockFaceGtaMiami() {
  const uint16_t SKY_0    = 0x1004; // Deep midnight violet
  const uint16_t SKY_1    = 0x2007; // Dusk purple
  const uint16_t SKY_2    = 0x380A; // Twilight plum
  const uint16_t SKY_3    = 0x580D; // Warm magenta dusk
  const uint16_t SKY_4    = 0x7810; // Horizon violet-rose
  const uint16_t NEON_PNK = 0xF938; // Vice hot magenta-pink
  const uint16_t NEON_CYN = 0x07FF; // Vice electric cyan
  const uint16_t SUN_GOLD = 0xFFE6; // Miami sun gold
  const uint16_t GRID_MAG = 0xA816; // Retrowave horizon grid

  canvas.fillScreen(SKY_0);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(NEON_PNK, 0x2808, NEON_CYN);

  // Horizontal tropical sunset sky bands down to horizon y=120
  canvas.fillRect(0,  30, 240, 20, SKY_0);
  canvas.fillRect(0,  50, 240, 18, SKY_1);
  canvas.fillRect(0,  68, 240, 18, SKY_2);
  canvas.fillRect(0,  86, 240, 17, SKY_3);
  canvas.fillRect(0, 103, 240, 17, SKY_4);

  // Sliced retrowave Miami sun centered at (120, 92), radius 33 (fully visible above HUD!)
  const int16_t sunCx = 120;
  const int16_t sunCy = 92;
  const int16_t sunR  = 33;
  for (int16_t dy = -sunR; dy <= sunR; dy++) {
    int16_t sy = (int16_t)(sunCy + dy);
    if (sy < 52 || sy >= 120) continue;
    // Classic synthwave horizontal slice gaps across lower half of sun
    if (sy == 94 || sy == 95 || sy == 101 || sy == 102 ||
        sy == 107 || sy == 108 || sy == 109 ||
        sy == 114 || sy == 115 || sy == 116) {
      continue;
    }
    int16_t halfW = (int16_t)lroundf(sqrtf((float)(sunR * sunR - dy * dy)));
    uint16_t bandCol = SUN_GOLD;
    if (dy > 14) bandCol = 0xF8B4;       // Hot magenta bottom
    else if (dy > 3) bandCol = 0xFA66;   // Coral orange
    else if (dy > -10) bandCol = 0xFD04; // Warm sunset tangerine
    canvas.drawFastHLine(sunCx - halfW, sy, halfW * 2 + 1, bandCol);
  }

  // Twin silhouetted Miami palm trees framing the sunset above horizon
  drawClockGtaPalm(22, 120, 1);
  drawClockGtaPalm(218, 120, -1);

  // Lower perspective retrowave neon grid floor (y=120..240)
  canvas.fillRect(0, 120, 240, 120, 0x1004);
  canvas.drawFastHLine(0, 120, 240, NEON_PNK);
  static const int16_t GRID_Y[7] = { 126, 134, 145, 159, 176, 198, 224 };
  for (uint8_t i = 0; i < 7; i++) {
    canvas.drawFastHLine(0, GRID_Y[i], 240, GRID_MAG);
  }
  for (int16_t ray = -4; ray <= 4; ray++) {
    int16_t xTop = (int16_t)(120 + ray * 16);
    int16_t xBot = (int16_t)(120 + ray * 58);
    canvas.drawLine(xTop, 120, xBot, 239, GRID_MAG);
  }

  // Header: VICE CITY title + 5-Star GTA Wanted Level
  canvas.setTextDatum(TL_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(NEON_CYN, SKY_0);
  canvas.drawString("VICE CITY", 13, 35);
  canvas.setTextColor(NEON_PNK, SKY_0);
  canvas.drawString("VICE CITY", 12, 34);

  uint8_t activeStars = ((rtcTime.second & 1U) == 0) ? 5 : 4;
  for (uint8_t st = 0; st < 5; st++) {
    int16_t sx = (int16_t)(152 + st * 18);
    uint16_t stCol = (st < activeStars) ? SUN_GOLD : 0x380A;
    drawClockGtaStar(sx, 42, 6, 3, stCol);
  }

  // Lower-center neon glass time HUD card sitting cleanly over retrowave grid
  canvas.fillRoundRect(12, 126, 216, 64, 9, 0x1005);
  canvas.drawRoundRect(12, 126, 216, 64, 9, NEON_PNK);
  canvas.drawRoundRect(14, 128, 212, 60, 7, NEON_CYN);

  char timeBuf[16];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
           (unsigned)rtcTime.hour, (unsigned)rtcTime.minute, (unsigned)rtcTime.second);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(NEON_PNK, 0x1005);
  canvas.drawString(timeBuf, 121, 151);
  canvas.setTextColor(NEON_CYN, 0x1005);
  canvas.drawString(timeBuf, 120, 150);

  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(NEON_PNK, 0x1005);
  canvas.drawString("MIAMI BEACH  1986", 120, 177);

  // Bottom retrowave date & UTC telemetry bar
  canvas.fillRoundRect(10, 198, 220, 32, 6, 0x1004);
  canvas.drawRoundRect(10, 198, 220, 32, 6, NEON_CYN);

  char dateBuf[24];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u %s",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7]);
  canvas.setTextDatum(ML_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(TFT_WHITE, 0x1004);
  canvas.drawString(dateBuf, 18, 214);

  char utcBuf[12];
  snprintf(utcBuf, sizeof(utcBuf), "UTC%+d", (int16_t)utcOffset);
  canvas.setTextDatum(MR_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(SUN_GOLD, 0x1004);
  canvas.drawString(utcBuf, 222, 214);
}

// ----------------------------------------------------------------------------
// FACE 6: FALLOUT PIP-BOY 3000 MK IV PHOSPHOR CRT
// ----------------------------------------------------------------------------

static void drawClockFalloutVaultBoy(int16_t cx, int16_t cy, bool wink,
                                     uint16_t col, uint16_t bgCol) {
  // Vault-Boy iconic silhouette in monochrome Pip-Boy phosphor green
  // Head circle
  canvas.drawCircle(cx, cy - 16, 13, col);
  canvas.drawCircle(cx, cy - 16, 12, col);
  // Swept retro hair curl on top
  canvas.drawLine(cx - 10, cy - 26, cx - 2, cy - 33, col);
  canvas.drawLine(cx - 2, cy - 33, cx + 10, cy - 29, col);
  canvas.drawLine(cx + 10, cy - 29, cx + 14, cy - 22, col);
  canvas.drawLine(cx - 6, cy - 28, cx + 4, cy - 31, col);
  // Eyes (right eye winks on odd seconds)
  canvas.fillCircle(cx - 5, cy - 18, 2, col);
  if (wink) {
    canvas.drawFastHLine(cx + 2, cy - 18, 6, col);
  } else {
    canvas.fillCircle(cx + 5, cy - 18, 2, col);
  }
  // Classic Vault-Boy grin
  canvas.drawLine(cx - 6, cy - 11, cx - 2, cy - 8, col);
  canvas.drawFastHLine(cx - 2, cy - 8, 5, col);
  canvas.drawLine(cx + 3, cy - 8, cx + 6, cy - 11, col);
  // Torso & Vault jumpsuit shoulders
  canvas.drawRoundRect(cx - 12, cy - 2, 24, 28, 4, col);
  canvas.drawLine(cx - 6, cy - 2, cx, cy + 5, col);
  canvas.drawLine(cx + 6, cy - 2, cx, cy + 5, col);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(col, bgCol);
  canvas.drawString("111", cx, cy + 14);
  // Raised thumbs-up arm on right
  canvas.drawLine(cx + 12, cy + 4, cx + 22, cy - 4, col);
  canvas.drawLine(cx + 12, cy + 6, cx + 22, cy - 2, col);
  canvas.fillRect(cx + 20, cy - 12, 4, 8, col);
  canvas.drawFastVLine(cx + 22, cy - 16, 5, col);
  // Left arm resting on hip
  canvas.drawLine(cx - 12, cy + 4, cx - 19, cy + 12, col);
  canvas.drawLine(cx - 19, cy + 12, cx - 13, cy + 19, col);
}

static void drawClockFaceFallout() {
  const uint16_t PB_BG     = 0x0080; // Deep CRT phosphor black-green
  const uint16_t PB_SCAN   = 0x0140; // Subtle CRT scanline
  const uint16_t PB_PANEL  = 0x0120; // Recessed CRT module fill
  const uint16_t PB_DIM    = 0x0321; // Dim phosphor border
  const uint16_t PB_MID    = 0x0CC4; // Secondary phosphor green
  const uint16_t PB_BRIGHT = 0x1FE8; // Iconic Pip-Boy phosphor green
  const uint16_t PB_HI     = 0x9FFA; // Bright CRT bloom highlight

  canvas.fillScreen(PB_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(PB_BRIGHT, 0x0240, PB_BRIGHT);

  // Subtle horizontal CRT scanlines across watch face
  for (int16_t sy = 32; sy < 236; sy += 4) {
    canvas.drawFastHLine(4, sy, 232, PB_SCAN);
  }

  // Outer Pip-Boy phosphor CRT frame
  canvas.drawRoundRect(5, 31, 230, 204, 8, PB_BRIGHT);
  canvas.drawRoundRect(7, 33, 226, 200, 6, PB_DIM);

  // Classic Pip-Boy top navigation tabs (STAT INV [DATA] MAP RAD)
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(PB_MID, PB_BG);
  canvas.drawString("STAT", 28, 43);
  canvas.drawString("INV",  66, 43);
  canvas.drawString("MAP",  166, 43);
  canvas.drawString("RAD",  208, 43);

  // Active DATA tab notch connected to rule line
  canvas.fillRect(88, 36, 48, 15, PB_PANEL);
  canvas.drawFastHLine(8, 51, 80, PB_BRIGHT);
  canvas.drawFastVLine(88, 36, 15, PB_BRIGHT);
  canvas.drawFastHLine(88, 36, 48, PB_BRIGHT);
  canvas.drawFastVLine(136, 36, 15, PB_BRIGHT);
  canvas.drawFastHLine(136, 51, 96, PB_BRIGHT);
  canvas.setTextColor(PB_HI, PB_PANEL);
  canvas.drawString("DATA", 112, 43);

  // Center-left CRT time readout box
  canvas.fillRoundRect(12, 58, 146, 100, 5, PB_PANEL);
  canvas.drawRoundRect(12, 58, 146, 100, 5, PB_DIM);

  canvas.setTextDatum(TL_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(PB_MID, PB_PANEL);
  canvas.drawString("PIP-BOY 3000 MK IV", 19, 64);
  canvas.drawFastHLine(18, 75, 134, PB_DIM);

  char hmBuf[10];
  snprintf(hmBuf, sizeof(hmBuf), "%02u:%02u", (unsigned)rtcTime.hour, (unsigned)rtcTime.minute);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(PB_BRIGHT, PB_PANEL);
  canvas.drawString(hmBuf, 85, 98);

  char secBuf[20];
  snprintf(secBuf, sizeof(secBuf), "SEC : %02u", (unsigned)rtcTime.second);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(PB_HI, PB_PANEL);
  canvas.drawString(secBuf, 85, 125);

  char dateBuf[24];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u %s",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7]);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(PB_BRIGHT, PB_PANEL);
  canvas.drawString(dateBuf, 85, 146);

  // Center-right Vault-Boy wireframe module
  canvas.fillRoundRect(162, 58, 66, 100, 5, PB_PANEL);
  canvas.drawRoundRect(162, 58, 66, 100, 5, PB_DIM);
  drawClockFalloutVaultBoy(193, 104, ((rtcTime.second & 1U) == 1U), PB_BRIGHT, PB_PANEL);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(PB_HI, PB_PANEL);
  canvas.drawString("VAULT OK", 195, 146);

  // Bottom Pip-Boy HP / AP / CND / UTC HUD bar
  canvas.fillRoundRect(12, 164, 216, 64, 5, PB_PANEL);
  canvas.drawRoundRect(12, 164, 216, 64, 5, PB_BRIGHT);

  // HP bar
  canvas.setTextDatum(ML_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(PB_BRIGHT, PB_PANEL);
  canvas.drawString("HP", 19, 176);
  for (uint8_t s = 0; s < 10; s++) {
    canvas.fillRect(38 + s * 11, 171, 8, 10, (s < 9) ? PB_BRIGHT : PB_DIM);
  }
  canvas.setTextDatum(MR_DATUM);
  canvas.drawString("95/100", 221, 176);

  // AP bar (subtly animates with seconds)
  uint8_t apSegs = (uint8_t)(6 + ((rtcTime.second / 3) % 5));
  if (apSegs > 10) apSegs = 10;
  canvas.setTextDatum(ML_DATUM);
  canvas.drawString("AP", 19, 195);
  for (uint8_t s = 0; s < 10; s++) {
    canvas.fillRect(38 + s * 11, 190, 8, 10, (s < apSegs) ? PB_HI : PB_DIM);
  }
  char utcBuf[12];
  snprintf(utcBuf, sizeof(utcBuf), "UTC%+d", (int16_t)utcOffset);
  canvas.setTextDatum(MR_DATUM);
  canvas.drawString(utcBuf, 221, 195);

  // Bottom telemetry line
  canvas.drawFastHLine(18, 207, 204, PB_DIM);
  canvas.setTextDatum(MC_DATUM);
  canvas.setTextColor(PB_MID, PB_PANEL);
  canvas.drawString("LVL 42   RAD 0.0   CND 100%", 120, 217);
}

// ----------------------------------------------------------------------------
// FACE 7: UMBRELLA CORPORATION BIO-LEVEL 4 TACTICAL TERMINAL
// ----------------------------------------------------------------------------

static void drawClockUmbrellaEmblem(int16_t cx, int16_t cy, int16_t radius) {
  const uint16_t UM_RED   = 0xE084; // Corporate crimson red
  const uint16_t UM_WHITE = 0xFFFF; // Sterile stark white
  const uint16_t UM_DARK  = 0x0841; // Crisp seam black

  // Draw 8 alternating red/white octagonal umbrella wedges
  for (uint8_t i = 0; i < 8; i++) {
    float a0 = ((float)i * 45.0f - 22.5f) * 0.0174532925f;
    float a1 = ((float)(i + 1) * 45.0f - 22.5f) * 0.0174532925f;
    int16_t x0 = (int16_t)lroundf((float)cx + cosf(a0) * (float)radius);
    int16_t y0 = (int16_t)lroundf((float)cy + sinf(a0) * (float)radius);
    int16_t x1 = (int16_t)lroundf((float)cx + cosf(a1) * (float)radius);
    int16_t y1 = (int16_t)lroundf((float)cy + sinf(a1) * (float)radius);
    uint16_t col = ((i & 1U) == 0) ? UM_RED : UM_WHITE;
    canvas.fillTriangle(cx, cy, x0, y0, x1, y1, col);
  }

  // Crisp black ribs & outer octagon edge
  for (uint8_t i = 0; i < 8; i++) {
    float a0 = ((float)i * 45.0f - 22.5f) * 0.0174532925f;
    float a1 = ((float)(i + 1) * 45.0f - 22.5f) * 0.0174532925f;
    int16_t x0 = (int16_t)lroundf((float)cx + cosf(a0) * (float)radius);
    int16_t y0 = (int16_t)lroundf((float)cy + sinf(a0) * (float)radius);
    int16_t x1 = (int16_t)lroundf((float)cx + cosf(a1) * (float)radius);
    int16_t y1 = (int16_t)lroundf((float)cy + sinf(a1) * (float)radius);
    canvas.drawLine(cx, cy, x0, y0, UM_DARK);
    canvas.drawLine(x0, y0, x1, y1, UM_DARK);
  }
  canvas.fillCircle(cx, cy, 4, UM_DARK);
  canvas.drawCircle(cx, cy, 4, UM_RED);
}

static void drawClockFaceUmbrella() {
  const uint16_t UM_BG     = 0x0841; // Obsidian tactical slate
  const uint16_t UM_PANEL  = 0x10A2; // Brushed dark terminal plate
  const uint16_t UM_RED    = 0xE084; // Corporate crimson red
  const uint16_t UM_RED_DK = 0x5801; // Dim crimson LED
  const uint16_t UM_SILVER = 0xCE79; // Sterile silver text
  const uint16_t UM_BORDER = 0x39E7; // Steel hairline border

  canvas.fillScreen(UM_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(UM_RED, 0x2801, TFT_WHITE);

  // Corporate header bar
  canvas.fillRect(10, 33, 18, 4, UM_RED);
  canvas.fillRect(212, 33, 18, 4, UM_RED);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(TFT_WHITE, UM_BG);
  canvas.drawString("UMBRELLA CORP.", 120, 41);
  canvas.drawFastHLine(10, 51, 220, UM_RED);

  // Upper centerpiece: iconic 8-segment Umbrella logo + Bio-Level telemetry flanks
  drawClockUmbrellaEmblem(120, 93, 35);

  // Left tactical telemetry
  canvas.setTextDatum(TL_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(UM_SILVER, UM_BG);
  canvas.drawString("BIO-LVL", 12, 66);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(UM_RED, UM_BG);
  canvas.drawString("LEVEL 4", 12, 78);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(UM_SILVER, UM_BG);
  canvas.drawString("HIVE", 12, 102);
  canvas.setTextColor(TFT_WHITE, UM_BG);
  canvas.drawString("LOCKED", 12, 113);

  // Right tactical telemetry
  canvas.setTextDatum(TR_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(UM_SILVER, UM_BG);
  canvas.drawString("SECTOR", 228, 66);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(TFT_WHITE, UM_BG);
  canvas.drawString("RACCOON", 228, 78);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(UM_SILVER, UM_BG);
  canvas.drawString("T-CELL", 228, 102);
  canvas.setTextColor(UM_RED, UM_BG);
  canvas.drawString("ACTIVE", 228, 113);

  // Digital time console directly below emblem
  canvas.fillRoundRect(10, 136, 220, 56, 6, 0x0000);
  canvas.drawRoundRect(10, 136, 220, 56, 6, UM_RED);
  // Crimson corner brackets
  canvas.fillRect(10, 136, 12, 3, UM_RED);
  canvas.fillRect(218, 136, 12, 3, UM_RED);
  canvas.fillRect(10, 189, 12, 3, UM_RED);
  canvas.fillRect(218, 189, 12, 3, UM_RED);

  char timeBuf[16];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
           (unsigned)rtcTime.hour, (unsigned)rtcTime.minute, (unsigned)rtcTime.second);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(TFT_WHITE, 0x0000);
  canvas.drawString(timeBuf, 120, 165);

  // Bottom corporate security footer with crimson-black hazard stripe
  for (int16_t hx = 10; hx < 226; hx += 12) {
    canvas.fillRect(hx, 198, 6, 4, UM_RED);
    canvas.fillRect(hx + 6, 198, 6, 4, UM_PANEL);
  }
  canvas.fillRoundRect(10, 203, 220, 28, 4, UM_PANEL);
  canvas.drawRoundRect(10, 203, 220, 28, 4, UM_BORDER);

  char footBuf[28];
  snprintf(footBuf, sizeof(footBuf), "%02u.%02u.%04u %s UTC%+d",
           (unsigned)rtcTime.day, (unsigned)rtcTime.month, (unsigned)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7], (int16_t)utcOffset);
  canvas.setTextDatum(ML_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(UM_SILVER, UM_PANEL);
  canvas.drawString(footBuf, 18, 217);

  bool pulseOn = ((rtcTime.second & 1U) == 0);
  canvas.fillCircle(216, 217, 4, pulseOn ? UM_RED : UM_RED_DK);
  canvas.drawCircle(216, 217, 5, UM_BORDER);
}

// ----------------------------------------------------------------------------
// FACE 8: NEW YEAR FESTIVE CLOCK (GARLAND, SPRUCE TREES, ANIMATED SNOW)
// ----------------------------------------------------------------------------

void initClockNewYearSnow() {
  uint16_t rng = (uint16_t)((millis() & 0xFFFFU) ^ 0x2026U);
  if (rng == 0) rng = 0x1234U;
  for (uint8_t i = 0; i < NEW_YEAR_SNOW_COUNT; i++) {
    uint16_t r1 = clockMatrixNextRand(rng);
    uint16_t r2 = clockMatrixNextRand(rng);
    clockNewYearFlakes[i].x          = (int16_t)(6 + (r1 % 228));
    clockNewYearFlakes[i].y          = (int16_t)(32 + (r2 % 200));
    clockNewYearFlakes[i].speedY     = (uint8_t)(2 + (r2 % 3));
    clockNewYearFlakes[i].driftPhase = (uint8_t)((r2 >> 3) & 0x07U);
    clockNewYearFlakes[i].radius     = ((r2 & 0x04U) == 0) ? 1 : 2;
  }
  clockNewYearInited = true;
  clockNewYearLastStepMs = millis();
}

static void drawClockNewYearTree(int16_t cx, int16_t topY, uint8_t phase) {
  const uint16_t PINE_DK  = 0x0B24; // Deep spruce (#0D6526)
  const uint16_t PINE_LT  = 0x1D88; // Bright spruce (#1DB144)
  const uint16_t TRUNK    = 0x6A02; // Warm wood (#6B4210)
  const uint16_t GOLD     = 0xFEA8; // Warm festive gold (#FFD540)
  const uint16_t RED_ORN  = 0xF167; // Ruby ornament (#F42C3A)
  const uint16_t CYAN_ORN = 0x3F3F; // Ice cyan ornament (#38E6FF)

  // Three tiered pine triangles
  canvas.fillTriangle(cx, topY, cx - 12, topY + 18, cx + 12, topY + 18, PINE_LT);
  canvas.fillTriangle(cx, topY + 11, cx - 16, topY + 32, cx + 16, topY + 32, PINE_DK);
  canvas.fillTriangle(cx, topY + 23, cx - 20, topY + 46, cx + 20, topY + 46, PINE_LT);

  // Trunk
  canvas.fillRect(cx - 3, topY + 46, 6, 8, TRUNK);

  // Star topper
  canvas.fillCircle(cx, topY - 1, 3, GOLD);
  canvas.drawFastHLine(cx - 5, topY - 1, 11, GOLD);
  canvas.drawFastVLine(cx, topY - 6, 11, GOLD);

  // Twinkling ornaments
  uint16_t c1 = ((phase & 1U) == 0) ? RED_ORN : GOLD;
  uint16_t c2 = ((phase & 1U) == 0) ? CYAN_ORN : RED_ORN;
  uint16_t c3 = ((phase & 1U) == 0) ? GOLD : CYAN_ORN;
  canvas.fillCircle(cx - 5, topY + 14, 2, c1);
  canvas.fillCircle(cx + 6, topY + 25, 2, c2);
  canvas.fillCircle(cx - 9, topY + 36, 2, c3);
  canvas.fillCircle(cx + 10, topY + 40, 2, c1);
  canvas.fillCircle(cx, topY + 32, 2, GOLD);
}

static void drawClockNewYearSnowflakeIcon(int16_t cx, int16_t cy, int16_t r, uint16_t col) {
  canvas.drawFastHLine(cx - r, cy, r * 2 + 1, col);
  canvas.drawFastVLine(cx, cy - r, r * 2 + 1, col);
  int16_t d = (int16_t)((r * 7) / 10);
  canvas.drawLine(cx - d, cy - d, cx + d, cy + d, col);
  canvas.drawLine(cx - d, cy + d, cx + d, cy - d, col);
  canvas.fillCircle(cx, cy, 2, 0xFFFF);
}

static void drawClockFaceNewYear() {
  if (!clockNewYearInited) {
    initClockNewYearSnow();
  }

  const uint16_t NY_SKY      = 0x00A5; // Midnight winter navy (#06142A)
  const uint16_t NY_SKY_MID  = 0x0949; // Deep winter twilight (#0C294A)
  const uint16_t NY_SNOW     = 0xF7DF; // Crisp snow white (#F0FAFF)
  const uint16_t NY_ICE      = 0x8EFD; // Frost blue (#8EDFFF)
  const uint16_t NY_GOLD     = 0xFEA8; // Warm holiday gold (#FFD540)
  const uint16_t NY_CRIMSON  = 0xB8C6; // Festive crimson (#BC1832)
  const uint16_t NY_CARD_BG  = 0x10C7; // Frosted midnight panel (#101A3A)
  const uint16_t NY_EMERALD  = 0x1DE9; // Spruce emerald (#19BD4A)
  const uint16_t NY_CYAN     = 0x3F3F; // Garland cyan (#38E6FF)

  canvas.fillScreen(NY_SKY);
  canvas.fillRect(0, 120, 240, 120, NY_SKY_MID);

  // Subtle snowy ground drift at bottom
  canvas.fillEllipse(60, 240, 95, 22, 0x218B);
  canvas.fillEllipse(185, 240, 95, 22, 0x218B);

  drawTopStatusBar();
  drawTopLeftCloseIcon();
  drawClockFaceSwitchButton(NY_GOLD, NY_CRIMSON, NY_SNOW);

  // Festive top garland cable & twinkling bulbs (y = 30..44)
  uint8_t phase = (uint8_t)((rtcTime.second + (clockNewYearTwinkle >> 2)) & 0x03U);
  const uint16_t bulbPalette[4] = { 0xF167, NY_GOLD, NY_CYAN, NY_EMERALD };
  int16_t prevGx = 8;
  int16_t prevGy = 31;
  for (uint8_t i = 0; i < 11; i++) {
    int16_t gx = (int16_t)(12 + i * 21);
    int16_t dist = (int16_t)(i - 5);
    int16_t gy = (int16_t)(41 - (dist * dist) / 3);
    if (i > 0) {
      canvas.drawLine(prevGx, prevGy, gx, gy, 0x1B66);
    }
    prevGx = gx;
    prevGy = gy;
    uint16_t bCol = bulbPalette[(i + phase) & 3U];
    canvas.fillCircle(gx, gy + 3, 3, bCol);
    canvas.drawPixel(gx - 1, gy + 2, NY_SNOW);
  }

  // Animated falling snowflakes (behind trees & clock panel)
  for (uint8_t i = 0; i < NEW_YEAR_SNOW_COUNT; i++) {
    int16_t fx = clockNewYearFlakes[i].x;
    int16_t fy = clockNewYearFlakes[i].y;
    if (fy < 30 || fy > 236) continue;
    uint16_t sCol = ((i & 1U) == 0) ? NY_SNOW : NY_ICE;
    if (clockNewYearFlakes[i].radius >= 2) {
      canvas.fillCircle(fx, fy, 1, sCol);
      canvas.drawPixel(fx - 2, fy, NY_ICE);
      canvas.drawPixel(fx + 2, fy, NY_ICE);
      canvas.drawPixel(fx, fy - 2, NY_ICE);
      canvas.drawPixel(fx, fy + 2, NY_ICE);
    } else {
      canvas.fillRect(fx, fy, 2, 2, sCol);
    }
  }

  // Flanking decorated New Year spruce trees
  drawClockNewYearTree(30, 62, phase);
  drawClockNewYearTree(210, 62, (uint8_t)(phase + 1));

  // Center holiday crest (snowflake emblem + current year banner)
  drawClockNewYearSnowflakeIcon(120, 69, 13, NY_ICE);
  char yrBuf[12];
  snprintf(yrBuf, sizeof(yrBuf), "%04u", (uint16_t)rtcTime.year);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(NY_GOLD, NY_SKY);
  canvas.drawString(yrBuf, 120, 102);

  // Frosted festive digital clock card (y = 122..182)
  canvas.fillRoundRect(12, 122, 216, 60, 10, NY_CARD_BG);
  canvas.drawRoundRect(12, 122, 216, 60, 10, NY_GOLD);
  canvas.drawRoundRect(14, 124, 212, 56, 8, NY_CRIMSON);

  // Decorative snow caps along top edge of clock card
  canvas.fillRoundRect(24, 120, 44, 5, 2, NY_SNOW);
  canvas.fillRoundRect(96, 120, 48, 5, 2, NY_SNOW);
  canvas.fillRoundRect(172, 120, 44, 5, 2, NY_SNOW);

  // Digital time HH:MM:SS
  char timeBuf[12];
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
           (uint16_t)rtcTime.hour, (uint16_t)rtcTime.minute, (uint16_t)rtcTime.second);
  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font4);
  canvas.setTextColor(NY_SNOW, NY_CARD_BG);
  canvas.drawString(timeBuf, 120, 154);

  // Festive crimson-gold footer banner (y = 190..232)
  canvas.fillRoundRect(12, 190, 216, 40, 8, NY_CRIMSON);
  canvas.drawRoundRect(12, 190, 216, 40, 8, NY_GOLD);

  canvas.setTextDatum(MC_DATUM);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(NY_GOLD, NY_CRIMSON);
  canvas.drawString("* HAPPY NEW YEAR! *", 120, 203);

  char dateBuf[32];
  snprintf(dateBuf, sizeof(dateBuf), "%02u.%02u.%04u %s UTC%+d",
           (uint16_t)rtcTime.day, (uint16_t)rtcTime.month, (uint16_t)rtcTime.year,
           DOW_NAMES[rtcTime.dayOfWeek % 7], (int16_t)utcOffset);
  canvas.setTextColor(NY_SNOW, NY_CRIMSON);
  canvas.drawString(dateBuf, 120, 219);
}

// ----------------------------------------------------------------------------
// PUBLIC CLOCK SCREEN API (SCREEN_CLOCK)
// ----------------------------------------------------------------------------

// Non-blocking Matrix rain & New Year snowfall scheduler called from loop() when SCREEN_CLOCK is active
void updateClockScreen() {
  if (currentScreen != SCREEN_CLOCK || blState == BL_STATE_OFF) return;

  uint32_t now = millis();
  if (settingClockFace == CLOCK_FACE_MATRIX) {
    if (now - clockMatrixLastStepMs < MATRIX_STEP_MS) return;
    clockMatrixLastStepMs = now;

    if (!clockMatrixInited) {
      initClockMatrixRain();
    }
    for (uint8_t c = 0; c < MATRIX_COL_COUNT; c++) {
      clockMatrixCols[c].headY += (int16_t)clockMatrixCols[c].speed;
      if ((clockMatrixCols[c].seed & 0x03U) == 0) {
        clockMatrixNextRand(clockMatrixCols[c].seed);
      }
      int16_t tailBottom = (int16_t)(clockMatrixCols[c].headY - (int16_t)clockMatrixCols[c].trailLen * 10);
      if (tailBottom > 240) {
        uint16_t r = clockMatrixNextRand(clockMatrixCols[c].seed);
        clockMatrixCols[c].headY    = (int16_t)(28 - (r % 36));
        clockMatrixCols[c].speed    = (uint8_t)(4 + ((r >> 3) % 5));
        clockMatrixCols[c].trailLen = (uint8_t)(6 + ((r >> 6) % 7));
      }
    }
    renderCurrentScreen();
    return;
  }

  if (settingClockFace == CLOCK_FACE_NEW_YEAR) {
    if (now - clockNewYearLastStepMs < NEW_YEAR_STEP_MS) return;
    clockNewYearLastStepMs = now;
    if (!clockNewYearInited) {
      initClockNewYearSnow();
    }
    static const int8_t driftLut[8] = { -1, 0, 1, 1, 1, 0, -1, -1 };
    clockNewYearTwinkle++;
    for (uint8_t i = 0; i < NEW_YEAR_SNOW_COUNT; i++) {
      uint8_t ph = (uint8_t)((clockNewYearFlakes[i].driftPhase + 1U) & 0x07U);
      clockNewYearFlakes[i].driftPhase = ph;
      int16_t nx = (int16_t)(clockNewYearFlakes[i].x + driftLut[ph]);
      if (nx < 4) nx = 235;
      if (nx > 235) nx = 4;
      int16_t ny = (int16_t)(clockNewYearFlakes[i].y + clockNewYearFlakes[i].speedY);
      if (ny > 236) {
        ny = (int16_t)(30 + ((i * 7) % 14));
      }
      clockNewYearFlakes[i].x = nx;
      clockNewYearFlakes[i].y = ny;
    }
    renderCurrentScreen();
  }
}

// Draw active Clock watch face (0..7: 7-Seg, Analog, Matrix, Metro, GTA, Fallout, Umbrella, New Year)
void drawClockScreen() {
  if (settingClockFace >= CLOCK_FACE_COUNT) {
    settingClockFace = CLOCK_FACE_7SEG;
  }
  if (settingClockFace == CLOCK_FACE_ANALOG) {
    drawClockFaceAnalog();
  } else if (settingClockFace == CLOCK_FACE_MATRIX) {
    drawClockFaceMatrix();
  } else if (settingClockFace == CLOCK_FACE_METRO) {
    drawClockFaceMetro();
  } else if (settingClockFace == CLOCK_FACE_GTA_MIAMI) {
    drawClockFaceGtaMiami();
  } else if (settingClockFace == CLOCK_FACE_FALLOUT) {
    drawClockFaceFallout();
  } else if (settingClockFace == CLOCK_FACE_UMBRELLA) {
    drawClockFaceUmbrella();
  } else if (settingClockFace == CLOCK_FACE_NEW_YEAR) {
    drawClockFaceNewYear();
  } else {
    drawClockFaceSevenSeg();
  }
}

// Handle touch input on Clock watch-face screen (SCREEN_CLOCK)
void handleClockScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  // Top-right button -> cycle 8 watch faces and save selection to Flash NVS
  if (x >= 192 && y <= 34) {
    settingClockFace = (uint8_t)((settingClockFace + 1) % CLOCK_FACE_COUNT);
    if (settingClockFace == CLOCK_FACE_MATRIX) {
      initClockMatrixRain();
    } else if (settingClockFace == CLOCK_FACE_NEW_YEAR) {
      initClockNewYearSnow();
    }
    saveWatchSettings();
    renderCurrentScreen();
    return;
  }
}

#endif // APP_CLOCK_H
