#ifndef APP_TETRIS_H
#define APP_TETRIS_H

// ============================================================================
// TETRIS MODULE (10x20 WELL, 7 TETROMINOES, WALL-KICK, SCORE & TOUCH UI)
// ============================================================================

bool tetrisCanPlace(uint8_t type, uint8_t rot, int8_t px, int8_t py) {
  uint16_t mask = TETRIS_SHAPES[type % 7][rot & 3];
  for (int8_t r = 0; r < 4; r++) {
    for (int8_t c = 0; c < 4; c++) {
      uint16_t bit = 0x8000u >> (r * 4 + c);
      if (!(mask & bit)) continue;
      int8_t gx = px + c;
      int8_t gy = py + r;
      if (gx < 0 || gx >= TETRIS_COLS || gy >= TETRIS_ROWS) return false;
      if (gy >= 0 && tetrisBoard[gy][gx] != 0) return false;
    }
  }
  return true;
}

int8_t tetrisComputeGhostY() {
  int8_t gy = tetrisCurY;
  while (tetrisCanPlace(tetrisCurType, tetrisCurRot, tetrisCurX, gy + 1)) {
    gy++;
  }
  return gy;
}

uint32_t tetrisDropIntervalMs() {
  int32_t ms = 700 - (int32_t)(tetrisLevel - 1) * 55;
  return (uint32_t)((ms < 120) ? 120 : ms);
}

void tetrisResetGame() {
  memset(tetrisBoard, 0, sizeof(tetrisBoard));
  tetrisCurType  = (uint8_t)(esp_random() % 7);
  tetrisNextType = (uint8_t)(esp_random() % 7);
  tetrisCurRot   = 0;
  tetrisCurX     = 3;
  tetrisCurY     = 0;
  tetrisScore    = 0;
  tetrisLines    = 0;
  tetrisLevel    = 1;
  tetrisPaused   = false;
  tetrisGameOver = false;
  lastTetrisDropMs = millis();
}

void tetrisLockAndSpawn() {
  uint16_t mask = TETRIS_SHAPES[tetrisCurType % 7][tetrisCurRot & 3];
  for (int8_t r = 0; r < 4; r++) {
    for (int8_t c = 0; c < 4; c++) {
      uint16_t bit = 0x8000u >> (r * 4 + c);
      if (!(mask & bit)) continue;
      int8_t gx = tetrisCurX + c;
      int8_t gy = tetrisCurY + r;
      if (gy >= 0 && gy < TETRIS_ROWS && gx >= 0 && gx < TETRIS_COLS) {
        tetrisBoard[gy][gx] = tetrisCurType + 1;
      }
    }
  }

  // Clear any completed horizontal rows
  uint8_t cleared = 0;
  for (int8_t row = TETRIS_ROWS - 1; row >= 0; row--) {
    bool full = true;
    for (int8_t col = 0; col < TETRIS_COLS; col++) {
      if (tetrisBoard[row][col] == 0) {
        full = false;
        break;
      }
    }
    if (full) {
      cleared++;
      for (int8_t shift = row; shift > 0; shift--) {
        memcpy(tetrisBoard[shift], tetrisBoard[shift - 1], TETRIS_COLS);
      }
      memset(tetrisBoard[0], 0, TETRIS_COLS);
      row++; // re-check shifted row
    }
  }

  if (cleared > 0) {
    static const uint16_t LINE_PTS[5] = {0, 100, 300, 500, 800};
    uint8_t idx = (cleared > 4) ? 4 : cleared;
    tetrisScore += (uint32_t)LINE_PTS[idx] * (uint32_t)tetrisLevel;
    tetrisLines += cleared;
    uint16_t lvl = 1 + (tetrisLines / 10);
    tetrisLevel = (uint8_t)((lvl > 15) ? 15 : lvl);
  }

  // Spawn next tetromino
  tetrisCurType  = tetrisNextType;
  tetrisNextType = (uint8_t)(esp_random() % 7);
  tetrisCurRot   = 0;
  tetrisCurX     = 3;
  tetrisCurY     = 0;
  lastTetrisDropMs = millis();

  if (!tetrisCanPlace(tetrisCurType, tetrisCurRot, tetrisCurX, tetrisCurY)) {
    tetrisGameOver = true;
    playGameSfx(SFX_TET_GAMEOVER);
  } else if (cleared >= 4) {
    playGameSfx(SFX_TET_TETRIS);
  } else if (cleared > 0) {
    playGameSfx(SFX_TET_LINE);
  } else {
    playGameSfx(SFX_TET_DROP);
  }
}

void tetrisMoveHoriz(int8_t dx) {
  if (tetrisPaused || tetrisGameOver) return;
  if (tetrisCanPlace(tetrisCurType, tetrisCurRot, tetrisCurX + dx, tetrisCurY)) {
    tetrisCurX += dx;
    playGameSfx(SFX_TET_MOVE);
  }
}

void tetrisRotateCW() {
  if (tetrisPaused || tetrisGameOver) return;
  uint8_t nextRot = (uint8_t)((tetrisCurRot + 1) & 3);
  static const int8_t KICKS[5] = {0, -1, 1, -2, 2};
  for (uint8_t k = 0; k < 5; k++) {
    if (tetrisCanPlace(tetrisCurType, nextRot, tetrisCurX + KICKS[k], tetrisCurY)) {
      tetrisCurRot = nextRot;
      tetrisCurX += KICKS[k];
      playGameSfx(SFX_TET_ROTATE);
      return;
    }
  }
}

void tetrisStepDown(bool softDrop) {
  if (tetrisPaused || tetrisGameOver) return;
  if (tetrisCanPlace(tetrisCurType, tetrisCurRot, tetrisCurX, tetrisCurY + 1)) {
    tetrisCurY++;
    if (softDrop) {
      tetrisScore += 1;
      playGameSfx(SFX_TET_MOVE);
    }
  } else {
    tetrisLockAndSpawn();
  }
  lastTetrisDropMs = millis();
}

void updateTetrisGame() {
  if (tetrisPaused || tetrisGameOver) return;
  uint32_t now = millis();
  if (now - lastTetrisDropMs >= tetrisDropIntervalMs()) {
    tetrisStepDown(false);
    renderCurrentScreen();
  }
}

void drawTetrisScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button (x=198..236, y=4..26)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST", 217, 15);

  // 10x20 Playing field (bx=16, by=31, cell=8 -> 80x160 px, y=31..191)
  const int16_t bx = 16;
  const int16_t by = 31;
  const int16_t cs = 8;
  canvas.fillRect(bx - 1, by - 1, TETRIS_COLS * cs + 2, TETRIS_ROWS * cs + 2, 0x0000);
  canvas.drawRect(bx - 2, by - 2, TETRIS_COLS * cs + 4, TETRIS_ROWS * cs + 4, COLOR_HEX_BORDER);

  // Subtle grid lines
  for (int8_t c = 1; c < TETRIS_COLS; c++) {
    canvas.drawFastVLine(bx + c * cs, by, TETRIS_ROWS * cs, 0x1082);
  }
  for (int8_t r = 1; r < TETRIS_ROWS; r++) {
    canvas.drawFastHLine(bx, by + r * cs, TETRIS_COLS * cs, 0x1082);
  }

  // Locked blocks
  for (int8_t r = 0; r < TETRIS_ROWS; r++) {
    for (int8_t c = 0; c < TETRIS_COLS; c++) {
      uint8_t cell = tetrisBoard[r][c];
      if (cell > 0 && cell <= 7) {
        uint16_t col = TETRIS_COLORS[cell - 1];
        canvas.fillRect(bx + c * cs + 1, by + r * cs + 1, cs - 2, cs - 2, col);
      }
    }
  }

  // Ghost piece preview + active falling piece
  if (!tetrisGameOver) {
    uint16_t mask = TETRIS_SHAPES[tetrisCurType % 7][tetrisCurRot & 3];
    int8_t ghostY = tetrisComputeGhostY();
    uint16_t activeCol = TETRIS_COLORS[tetrisCurType % 7];
    for (int8_t r = 0; r < 4; r++) {
      for (int8_t c = 0; c < 4; c++) {
        uint16_t bit = 0x8000u >> (r * 4 + c);
        if (!(mask & bit)) continue;
        int8_t gx = tetrisCurX + c;
        int8_t gyGhost = ghostY + r;
        if (gx >= 0 && gx < TETRIS_COLS && gyGhost >= 0 && gyGhost < TETRIS_ROWS) {
          canvas.drawRect(bx + gx * cs + 1, by + gyGhost * cs + 1, cs - 2, cs - 2, COLOR_HEX_BORDER);
        }
        int8_t gyCur = tetrisCurY + r;
        if (gx >= 0 && gx < TETRIS_COLS && gyCur >= 0 && gyCur < TETRIS_ROWS) {
          canvas.fillRect(bx + gx * cs + 1, by + gyCur * cs + 1, cs - 2, cs - 2, activeCol);
        }
      }
    }
  }

  // Right HUD panel (x=106..232): SCORE, NEXT, LVL/LINES
  // SCORE card (y=31..73)
  canvas.fillRoundRect(106, 31, 126, 42, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(106, 31, 126, 42, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("SCORE", 169, 36);
  char scoreBuf[16];
  snprintf(scoreBuf, sizeof(scoreBuf), "%lu", (unsigned long)tetrisScore);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(scoreBuf, 169, 49);

  // NEXT card (y=78..136)
  canvas.fillRoundRect(106, 78, 126, 58, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(106, 78, 126, 58, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("NEXT", 169, 83);
  uint16_t nextMask = TETRIS_SHAPES[tetrisNextType % 7][0];
  uint16_t nextCol  = TETRIS_COLORS[tetrisNextType % 7];
  const int16_t nx0 = 151;
  const int16_t ny0 = 96;
  const int16_t ncs = 9;
  for (int8_t r = 0; r < 4; r++) {
    for (int8_t c = 0; c < 4; c++) {
      if (nextMask & (0x8000u >> (r * 4 + c))) {
        canvas.fillRect(nx0 + c * ncs + 1, ny0 + r * ncs + 1, ncs - 2, ncs - 2, nextCol);
      }
    }
  }

  // LVL & LINES card (y=141..191)
  canvas.fillRoundRect(106, 141, 126, 50, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(106, 141, 126, 50, 6, tetrisPaused ? COLOR_WARN : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);
  char statBuf[24];
  snprintf(statBuf, sizeof(statBuf), "LVL:   %u", (unsigned)tetrisLevel);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(statBuf, 116, 155);
  snprintf(statBuf, sizeof(statBuf), "LINES: %u", (unsigned)tetrisLines);
  canvas.drawString(statBuf, 116, 169);
  canvas.setTextDatum(middle_center);
  if (tetrisPaused) {
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("PAUSED", 169, 182);
  } else {
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("PLAYING", 169, 182);
  }

  // Bottom 5 control buttons (y=196..236): Left, Right, Down, Rotate, Pause
  const int16_t btnY = 196;
  const int16_t btnH = 40;
  for (uint8_t b = 0; b < 5; b++) {
    int16_t bxBtn = 4 + b * 47;
    int16_t bwBtn = 44;
    bool isPauseActive = (b == 4 && tetrisPaused);
    uint16_t bgCol = isPauseActive ? COLOR_WARN : COLOR_HEX_FILL;
    uint16_t bdCol = isPauseActive ? COLOR_WARN : COLOR_HEX_BORDER;
    uint16_t fgCol = isPauseActive ? COLOR_BG : COLOR_TEXT;
    canvas.fillRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bgCol);
    canvas.drawRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bdCol);
    int16_t cx = bxBtn + bwBtn / 2;
    int16_t cy = btnY + btnH / 2;
    if (b == 0) {
      // Left arrow
      canvas.fillTriangle(cx - 8, cy, cx + 6, cy - 8, cx + 6, cy + 8, fgCol);
    } else if (b == 1) {
      // Right arrow
      canvas.fillTriangle(cx + 8, cy, cx - 6, cy - 8, cx - 6, cy + 8, fgCol);
    } else if (b == 2) {
      // Down arrow
      canvas.fillTriangle(cx, cy + 8, cx - 8, cy - 6, cx + 8, cy - 6, COLOR_ACCENT);
    } else if (b == 3) {
      // Rotate icon (circular arrow)
      canvas.drawCircle(cx, cy, 8, COLOR_ACCENT);
      canvas.fillRect(cx + 2, cy - 10, 8, 8, bgCol);
      canvas.fillTriangle(cx + 9, cy - 5, cx + 3, cy - 9, cx + 4, cy - 2, COLOR_ACCENT);
    } else {
      // Pause / Play icon
      if (tetrisPaused) {
        canvas.fillTriangle(cx + 7, cy, cx - 5, cy - 7, cx - 5, cy + 7, fgCol);
      } else {
        canvas.fillRect(cx - 6, cy - 7, 4, 14, fgCol);
        canvas.fillRect(cx + 2, cy - 7, 4, 14, fgCol);
      }
    }
  }

  // Game Over modal dialog with OK button to restart
  if (tetrisGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("Game over", 120, 86);
    char goBuf[24];
    snprintf(goBuf, sizeof(goBuf), "Score: %lu", (unsigned long)tetrisScore);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(goBuf, 120, 112);

    canvas.fillRoundRect(64, 132, 112, 36, 8, COLOR_GREEN);
    canvas.drawRoundRect(64, 132, 112, 36, 8, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_BG, COLOR_GREEN);
    canvas.drawString("OK", 120, 150);
  }
}

void handleTetrisScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right Restart button
  if (x >= 194 && y <= 34) {
    tetrisResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over dialog OK button -> restart game
  if (tetrisGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      tetrisResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom 5 buttons (y >= 192): Left, Right, Down, Rotate, Pause
  if (y >= 192) {
    if (x < 48) {
      tetrisMoveHoriz(-1);
    } else if (x < 96) {
      tetrisMoveHoriz(1);
    } else if (x < 144) {
      tetrisStepDown(true);
    } else if (x < 192) {
      tetrisRotateCW();
    } else {
      tetrisPaused = !tetrisPaused;
      lastTetrisDropMs = millis();
    }
    renderCurrentScreen();
    return;
  }
}

#endif // APP_TETRIS_H
