#ifndef APP_PAINT_H
#define APP_PAINT_H

// ============================================================================
// PAINT MODULE (120x86 4-BIT CANVAS, 4 BRUSHES, FLASH SAVE/LOAD & TOUCH/DRAG)
// ============================================================================

inline uint8_t paintGetPixel(int16_t lx, int16_t ly) {
  if (lx < 0 || lx >= PAINT_BUF_W || ly < 0 || ly >= PAINT_BUF_H) return 0;
  uint32_t idx = (uint32_t)ly * PAINT_BUF_W + (uint32_t)lx;
  uint8_t b = paintCanvas[idx >> 1];
  return (idx & 1u) ? (uint8_t)((b >> 4) & 0x0F) : (uint8_t)(b & 0x0F);
}

inline void paintSetPixel(int16_t lx, int16_t ly, uint8_t colorId) {
  if (lx < 0 || lx >= PAINT_BUF_W || ly < 0 || ly >= PAINT_BUF_H) return;
  uint32_t idx = (uint32_t)ly * PAINT_BUF_W + (uint32_t)lx;
  uint8_t &b = paintCanvas[idx >> 1];
  if (idx & 1u) {
    b = (uint8_t)((b & 0x0F) | ((colorId & 0x0F) << 4));
  } else {
    b = (uint8_t)((b & 0xF0) | (colorId & 0x0F));
  }
}

void paintClearCanvas() {
  memset(paintCanvas, 0, sizeof(paintCanvas));
  paintStrokeStep = 0;
  paintSaveBannerMs = 0;
}

void savePaintToFlash() {
  if (!paintPrefs.begin("paint_img", false)) return;
  paintPrefs.putUChar("ver", 1);
  paintPrefs.putUChar("fg", paintColorIdx % PAINT_COLOR_COUNT);
  paintPrefs.putUChar("bg", paintBgIdx % PAINT_BG_COUNT);
  paintPrefs.putUChar("sz", paintSizeIdx % PAINT_SIZE_COUNT);
  paintPrefs.putUChar("br", paintBrushIdx % PAINT_BRUSH_COUNT);
  paintPrefs.putBytes("p0", paintCanvas, PAINT_CHUNK_BYTES);
  paintPrefs.putBytes("p1", paintCanvas + PAINT_CHUNK_BYTES, PAINT_BUF_BYTES - PAINT_CHUNK_BYTES);
  paintPrefs.end();
}

void loadPaintFromFlash() {
  paintClearCanvas();
  if (!paintPrefs.begin("paint_img", true)) return;
  uint8_t ver = paintPrefs.getUChar("ver", 0);
  if (ver == 1) {
    paintColorIdx = paintPrefs.getUChar("fg", 5) % PAINT_COLOR_COUNT;
    paintBgIdx    = paintPrefs.getUChar("bg", 0) % PAINT_BG_COUNT;
    paintSizeIdx  = paintPrefs.getUChar("sz", 1) % PAINT_SIZE_COUNT;
    paintBrushIdx = paintPrefs.getUChar("br", 0) % PAINT_BRUSH_COUNT;
    size_t n0 = paintPrefs.getBytesLength("p0");
    size_t n1 = paintPrefs.getBytesLength("p1");
    if (n0 == PAINT_CHUNK_BYTES && n1 == (PAINT_BUF_BYTES - PAINT_CHUNK_BYTES)) {
      paintPrefs.getBytes("p0", paintCanvas, PAINT_CHUNK_BYTES);
      paintPrefs.getBytes("p1", paintCanvas + PAINT_CHUNK_BYTES, PAINT_BUF_BYTES - PAINT_CHUNK_BYTES);
    }
  }
  paintPrefs.end();
}

static uint32_t paintSprayHash(int32_t x, int32_t y, uint32_t step) {
  uint32_t h = (uint32_t)(x * 374761393L + y * 668265263L) + step * 1442695041UL;
  h = (h ^ (h >> 13)) * 1274126177UL;
  return h ^ (h >> 16);
}

void paintStampBrush(int16_t lx, int16_t ly, uint8_t colorId, uint8_t size, uint8_t brushIdx, uint32_t step) {
  // Brush 3 = Dashed: skip alternating 4-step segments
  if (brushIdx == 3 && ((step / 4UL) & 1UL) == 1UL) return;

  int16_t radius = (size > 0) ? (int16_t)(size - 1) : 0;

  if (brushIdx == 2) {
    // Brush 2 = Spray airbrush scatter
    int16_t sprayR = (size + 2 < 2) ? 2 : (int16_t)(size + 2);
    uint8_t dots   = (size * 3 < 4) ? 4 : (uint8_t)(size * 3);
    for (uint8_t i = 0; i < dots; i++) {
      uint32_t h1 = paintSprayHash(lx + i, ly, step + (uint32_t)i * 7UL);
      uint32_t h2 = paintSprayHash(lx, ly + i, step + (uint32_t)i * 13UL + 3UL);
      int16_t ox = (int16_t)(h1 % (uint32_t)(sprayR * 2 + 1)) - sprayR;
      int16_t oy = (int16_t)(h2 % (uint32_t)(sprayR * 2 + 1)) - sprayR;
      if (ox * ox + oy * oy <= sprayR * sprayR) {
        paintSetPixel(lx + ox, ly + oy, colorId);
      }
    }
    return;
  }

  for (int16_t dy = -radius; dy <= radius; dy++) {
    for (int16_t dx = -radius; dx <= radius; dx++) {
      if (brushIdx == 0 || brushIdx == 3) {
        // Round / Dashed circular nib
        if (dx * dx + dy * dy <= radius * radius + radius) {
          paintSetPixel(lx + dx, ly + dy, colorId);
        }
      } else {
        // Square nib
        paintSetPixel(lx + dx, ly + dy, colorId);
      }
    }
  }
}

void paintDrawSegment(int16_t sx0, int16_t sy0, int16_t sx1, int16_t sy1) {
  if (sy0 < PAINT_CANVAS_Y || sy0 >= PAINT_CANVAS_Y + PAINT_CANVAS_H) return;
  if (sy1 < PAINT_CANVAS_Y || sy1 >= PAINT_CANVAS_Y + PAINT_CANVAS_H) return;

  int16_t x0 = constrain(sx0 / 2, 0, PAINT_BUF_W - 1);
  int16_t y0 = constrain((sy0 - PAINT_CANVAS_Y) / 2, 0, PAINT_BUF_H - 1);
  int16_t x1 = constrain(sx1 / 2, 0, PAINT_BUF_W - 1);
  int16_t y1 = constrain((sy1 - PAINT_CANVAS_Y) / 2, 0, PAINT_BUF_H - 1);

  uint8_t colorId = (uint8_t)((paintColorIdx % PAINT_COLOR_COUNT) + 1);
  uint8_t sz      = PAINT_SIZES[paintSizeIdx % PAINT_SIZE_COUNT];
  uint8_t br      = paintBrushIdx % PAINT_BRUSH_COUNT;

  int16_t dx = abs(x1 - x0);
  int16_t dy = abs(y1 - y0);
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx - dy;

  for (int16_t guard = 0; guard < 512; guard++) {
    paintStampBrush(x0, y0, colorId, sz, br, paintStrokeStep);
    paintStrokeStep++;
    if (x0 == x1 && y0 == y1) break;
    int16_t e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
}

void drawPaintScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Clear canvas button (x=198..236, y=4..26)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_RED);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString("CLR", 217, 15);

  // Drawing canvas region (x=0..239, y=28..199 -> 120x86 logical pixels scaled 2x2)
  uint16_t bgCol = PAINT_BG_COLORS[paintBgIdx % PAINT_BG_COUNT];
  canvas.fillRect(0, PAINT_CANVAS_Y, 240, PAINT_CANVAS_H, bgCol);

  for (int16_t ly = 0; ly < PAINT_BUF_H; ly++) {
    int16_t sy = PAINT_CANVAS_Y + ly * 2;
    for (int16_t lx = 0; lx < PAINT_BUF_W; lx++) {
      uint8_t pix = paintGetPixel(lx, ly);
      if (pix > 0 && pix <= PAINT_COLOR_COUNT) {
        canvas.fillRect(lx * 2, sy, 2, 2, PAINT_COLORS[pix - 1]);
      }
    }
  }

  // Subtle divider above bottom toolbar
  canvas.drawFastHLine(0, 199, 240, COLOR_HEX_BORDER);
  canvas.fillRect(0, 200, 240, 40, COLOR_TOPBAR);

  // Bottom 5 buttons (y=202..238, w=44 each): Color, BG, Size, Brush, Save
  const int16_t btnY = 202;
  const int16_t btnH = 36;
  const int16_t btnW = 44;
  uint16_t fgCol = PAINT_COLORS[paintColorIdx % PAINT_COLOR_COUNT];
  uint8_t szVal  = PAINT_SIZES[paintSizeIdx % PAINT_SIZE_COUNT];
  uint8_t brIdx  = paintBrushIdx % PAINT_BRUSH_COUNT;

  // 0: Line Color button
  canvas.fillRoundRect(4, btnY, btnW, btnH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(4, btnY, btnW, btnH, 6, COLOR_ACCENT);
  canvas.fillRoundRect(11, btnY + 5, 30, 14, 3, fgCol);
  canvas.drawRoundRect(11, btnY + 5, 30, 14, 3, COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("COL", 26, btnY + 28);

  // 1: Background Color button
  canvas.fillRoundRect(51, btnY, btnW, btnH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(51, btnY, btnW, btnH, 6, COLOR_HEX_BORDER);
  canvas.fillRoundRect(58, btnY + 5, 30, 14, 3, bgCol);
  canvas.drawRoundRect(58, btnY + 5, 30, 14, 3, COLOR_ACCENT);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("BG", 73, btnY + 28);

  // 2: Line Thickness (Size) button
  canvas.fillRoundRect(98, btnY, btnW, btnH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(98, btnY, btnW, btnH, 6, COLOR_HEX_BORDER);
  uint8_t dotR = (szVal == 1) ? 2 : (szVal == 2) ? 3 : (szVal == 4) ? 5 : 7;
  canvas.fillCircle(120, btnY + 12, dotR, COLOR_ACCENT);
  char szBuf[8];
  snprintf(szBuf, sizeof(szBuf), "%upx", (unsigned)(szVal * 2));
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(szBuf, 120, btnY + 28);

  // 3: Line / Brush Type button (RND / SQR / SPR / DSH)
  canvas.fillRoundRect(145, btnY, btnW, btnH, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(145, btnY, btnW, btnH, 6, COLOR_HEX_BORDER);
  if (brIdx == 0) {
    canvas.fillCircle(167, btnY + 12, 5, COLOR_TEXT);
  } else if (brIdx == 1) {
    canvas.fillRect(162, btnY + 7, 10, 10, COLOR_TEXT);
  } else if (brIdx == 2) {
    canvas.fillCircle(163, btnY + 9, 1, COLOR_ACCENT);
    canvas.fillCircle(170, btnY + 8, 1, COLOR_ACCENT);
    canvas.fillCircle(167, btnY + 12, 1, COLOR_TEXT);
    canvas.fillCircle(162, btnY + 15, 1, COLOR_ACCENT);
    canvas.fillCircle(172, btnY + 15, 1, COLOR_TEXT);
  } else {
    canvas.fillRect(154, btnY + 11, 7, 3, COLOR_ACCENT);
    canvas.fillRect(164, btnY + 11, 7, 3, COLOR_ACCENT);
    canvas.fillRect(174, btnY + 11, 7, 3, COLOR_ACCENT);
  }
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(PAINT_BRUSH_NAMES[brIdx], 167, btnY + 28);

  // 4: Save to Flash button
  bool justSaved = (paintSaveBannerMs != 0 && (millis() - paintSaveBannerMs < 1600UL));
  canvas.fillRoundRect(192, btnY, btnW, btnH, 6, justSaved ? COLOR_GREEN : COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(192, btnY, btnW, btnH, 6, COLOR_GREEN);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(justSaved ? COLOR_BG : COLOR_GREEN, justSaved ? COLOR_GREEN : COLOR_HEX_ACTIVE);
  canvas.drawString(justSaved ? "OK!" : "SAVE", 214, btnY + 18);

  // Brief SAVED TO FLASH badge overlay on top of canvas
  if (justSaved) {
    canvas.fillRoundRect(68, 34, 104, 20, 6, COLOR_TOPBAR);
    canvas.drawRoundRect(68, 34, 104, 20, 6, COLOR_GREEN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_GREEN, COLOR_TOPBAR);
    canvas.drawString("SAVED TO FLASH", 120, 44);
  }
}

void handlePaintScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    paintDrawing = false;
    paintLastX = -1;
    paintLastY = -1;
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right CLR button -> clear canvas
  if (x >= 194 && y <= 34) {
    paintDrawing = false;
    paintClearCanvas();
    renderCurrentScreen();
    return;
  }
  // Bottom toolbar (y >= 200): Color, BG, Size, Brush, Save
  if (y >= 200) {
    paintDrawing = false;
    if (x < 48) {
      paintColorIdx = (paintColorIdx + 1) % PAINT_COLOR_COUNT;
    } else if (x < 96) {
      paintBgIdx = (paintBgIdx + 1) % PAINT_BG_COUNT;
    } else if (x < 144) {
      paintSizeIdx = (paintSizeIdx + 1) % PAINT_SIZE_COUNT;
    } else if (x < 192) {
      paintBrushIdx = (paintBrushIdx + 1) % PAINT_BRUSH_COUNT;
    } else {
      savePaintToFlash();
      paintSaveBannerMs = millis();
    }
    renderCurrentScreen();
    return;
  }
  // Drawing canvas area (y = 28..199)
  if (y >= PAINT_CANVAS_Y && y < PAINT_CANVAS_Y + PAINT_CANVAS_H) {
    paintDrawing = true;
    paintLastX = x;
    paintLastY = y;
    paintSaveBannerMs = 0;
    paintDrawSegment(x, y, x, y);
    renderCurrentScreen();
    return;
  }
}

void handlePaintScreenDrag(int16_t tx, int16_t ty) {
  if (ty >= PAINT_CANVAS_Y && ty < PAINT_CANVAS_Y + PAINT_CANVAS_H) {
    if (paintLastX >= 0 && paintLastY >= 0) {
      paintDrawSegment(paintLastX, paintLastY, tx, ty);
    } else {
      paintDrawSegment(tx, ty, tx, ty);
    }
    paintLastX = tx;
    paintLastY = ty;
    renderCurrentScreen();
  }
}

#endif // APP_PAINT_H
