#ifndef APP_FLAPPY_BIRD_H
#define APP_FLAPPY_BIRD_H

// ============================================================================
// FLAPPY BIRD MODULE (SCROLLING PIPES, GRAVITY, MEDALS, SCORE & TOUCH UI)
// Modeled after app_tetris.h for LILYGO T-Watch S3 Plus (240x240)
// ============================================================================

#define FLP_FIELD_X      6
#define FLP_FIELD_Y      50
#define FLP_FIELD_W      228
#define FLP_FIELD_H      140
#define FLP_GROUND_H     14
#define FLP_PLAY_BOTTOM  (FLP_FIELD_Y + FLP_FIELD_H - FLP_GROUND_H)
#define FLP_BIRD_X       66.0f
#define FLP_BIRD_R       6.5f
#define FLP_PIPE_COUNT   3
#define FLP_PIPE_W       24
#define FLP_PIPE_SPACING 88
#define FLP_TICK_MS      32UL

struct FlappyPipe {
  float   x;
  int16_t gapY;
  int16_t gapH;
  bool    scored;
};

static FlappyPipe flpPipes[FLP_PIPE_COUNT];
static float      flpBirdY = 114.0f;
static float      flpBirdVy = 0.0f;
static uint32_t   flpScore = 0;
static uint32_t   flpBestScore = 0;
static uint16_t   flpTickCount = 0;
static uint16_t   flpScrollX = 0;
static bool       flpStarted = false;
static bool       flpPaused = false;
static bool       flpGameOver = false;
static uint32_t   lastFlpTickMs = 0;

static int16_t flappyCalcGapH(uint32_t sc) {
  int16_t gap = 48 - (int16_t)(sc / 5);
  if (gap < 36) gap = 36;
  return gap;
}

static float flappyCalcSpeed(uint32_t sc) {
  float spd = 2.15f + (float)(sc / 4) * 0.14f;
  if (spd > 3.6f) spd = 3.6f;
  return spd;
}

static int16_t flappyRandomGapY(int16_t gapH) {
  int16_t minY = FLP_FIELD_Y + 14 + gapH / 2;
  int16_t maxY = FLP_PLAY_BOTTOM - 14 - gapH / 2;
  if (maxY <= minY) return (FLP_FIELD_Y + FLP_PLAY_BOTTOM) / 2;
  uint32_t span = (uint32_t)(maxY - minY + 1);
  return (int16_t)(minY + (int16_t)(esp_random() % span));
}

static void flappyInitPipes() {
  int16_t gapH = flappyCalcGapH(0);
  for (uint8_t i = 0; i < FLP_PIPE_COUNT; i++) {
    flpPipes[i].x = (float)(FLP_FIELD_X + FLP_FIELD_W + 18 + i * FLP_PIPE_SPACING);
    flpPipes[i].gapH = gapH;
    flpPipes[i].gapY = flappyRandomGapY(gapH);
    flpPipes[i].scored = false;
  }
}

void flappyResetGame() {
  flpBirdY = 114.0f;
  flpBirdVy = 0.0f;
  flpScore = 0;
  flpTickCount = 0;
  flpScrollX = 0;
  flpStarted = false;
  flpPaused = false;
  flpGameOver = false;
  flappyInitPipes();
  lastFlpTickMs = millis();
}

static void flappyDoFlap(float impulse) {
  if (flpPaused || flpGameOver) return;
  if (!flpStarted) {
    flpStarted = true;
    lastFlpTickMs = millis();
  }
  flpBirdVy = impulse;
  playGameSfx(SFX_FLP_FLAP);
}

static void flappyStepPhysics() {
  if (flpPaused || flpGameOver) return;
  flpTickCount++;

  if (!flpStarted) {
    // Gentle hover bob before first tap
    static const int8_t HOVER_LUT[16] = {
      0, 1, 2, 3, 4, 3, 2, 1, 0, -1, -2, -3, -4, -3, -2, -1
    };
    flpBirdY = 114.0f + (float)HOVER_LUT[(flpTickCount >> 1) & 15];
    flpScrollX = (uint16_t)((flpScrollX + 1) % 16);
    return;
  }

  float spd = flappyCalcSpeed(flpScore);
  flpScrollX = (uint16_t)((flpScrollX + (uint16_t)(spd + 0.5f)) % 16);

  // Gravity & vertical velocity clamp
  flpBirdVy += 0.34f;
  if (flpBirdVy > 5.6f) flpBirdVy = 5.6f;
  flpBirdY += flpBirdVy;

  // Ceiling clamp
  float minBirdY = (float)FLP_FIELD_Y + FLP_BIRD_R + 1.0f;
  if (flpBirdY < minBirdY) {
    flpBirdY = minBirdY;
    if (flpBirdVy < 0.0f) flpBirdVy = 0.0f;
  }

  // Ground collision
  float maxBirdY = (float)FLP_PLAY_BOTTOM - FLP_BIRD_R;
  if (flpBirdY >= maxBirdY) {
    flpBirdY = maxBirdY;
    flpGameOver = true;
    if (flpScore > flpBestScore) flpBestScore = flpScore;
    playGameSfx(SFX_FLP_HIT);
    return;
  }

  // Find rightmost pipe X for recycling
  float maxPipeX = 0.0f;
  for (uint8_t i = 0; i < FLP_PIPE_COUNT; i++) {
    if (flpPipes[i].x > maxPipeX) maxPipeX = flpPipes[i].x;
  }

  // Advance pipes, check scoring & collisions
  for (uint8_t i = 0; i < FLP_PIPE_COUNT; i++) {
    flpPipes[i].x -= spd;

    if (!flpPipes[i].scored && flpPipes[i].x + (float)FLP_PIPE_W * 0.5f < FLP_BIRD_X) {
      flpPipes[i].scored = true;
      flpScore++;
      if (flpScore > flpBestScore) flpBestScore = flpScore;
      playGameSfx(SFX_FLP_SCORE);
    }

    if (flpPipes[i].x + (float)FLP_PIPE_W < (float)FLP_FIELD_X - 4.0f) {
      float spawnX = maxPipeX + (float)FLP_PIPE_SPACING;
      if (spawnX < (float)(FLP_FIELD_X + FLP_FIELD_W + 8)) {
        spawnX = (float)(FLP_FIELD_X + FLP_FIELD_W + 8);
      }
      flpPipes[i].x = spawnX;
      flpPipes[i].gapH = flappyCalcGapH(flpScore);
      flpPipes[i].gapY = flappyRandomGapY(flpPipes[i].gapH);
      flpPipes[i].scored = false;
      maxPipeX = spawnX;
    }

    // Forgiving circular-vs-AABB pipe hitbox
    float hitR = FLP_BIRD_R - 1.2f;
    float pLeft = flpPipes[i].x;
    float pRight = flpPipes[i].x + (float)FLP_PIPE_W;
    if (FLP_BIRD_X + hitR > pLeft && FLP_BIRD_X - hitR < pRight) {
      float gapTop = (float)(flpPipes[i].gapY - flpPipes[i].gapH / 2);
      float gapBot = (float)(flpPipes[i].gapY + flpPipes[i].gapH / 2);
      if (flpBirdY - hitR < gapTop || flpBirdY + hitR > gapBot) {
        flpGameOver = true;
        if (flpScore > flpBestScore) flpBestScore = flpScore;
        playGameSfx(SFX_FLP_HIT);
        return;
      }
    }
  }
}

void updateFlappyBirdGame() {
  if (flpPaused || flpGameOver) return;
  uint32_t now = millis();
  if (now - lastFlpTickMs < FLP_TICK_MS) return;
  lastFlpTickMs = now;
  flappyStepPhysics();
  renderCurrentScreen();
}

void drawFlappyBirdScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right RST button (matching Tetris)
  canvas.fillRoundRect(204, 2, 32, 24, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(204, 2, 32, 24, 6, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("RST", 220, 14);

  // Compact HUD strip (y=30..47)
  canvas.fillRoundRect(6, 30, 228, 17, 4, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 30, 228, 17, 4, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_left);
  char hudBuf[24];
  snprintf(hudBuf, sizeof(hudBuf), "SC:%lu", (unsigned long)flpScore);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 12, 38);

  snprintf(hudBuf, sizeof(hudBuf), "BEST:%lu", (unsigned long)flpBestScore);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 84, 38);

  canvas.setTextDatum(middle_right);
  const char* stLbl = flpGameOver ? "OVER" : (flpPaused ? "PAUSE" : (!flpStarted ? "READY" : "PLAY"));
  uint16_t stCol = flpGameOver ? COLOR_RED : (flpPaused ? COLOR_WARN : (!flpStarted ? 0xFFE0 : COLOR_GREEN));
  canvas.setTextColor(stCol, COLOR_HEX_FILL);
  canvas.drawString(stLbl, 228, 38);

  // Arcade night-sky playfield (x=6..234, y=50..190)
  const uint16_t SKY_BG = 0x0886;
  canvas.fillRect(FLP_FIELD_X, FLP_FIELD_Y, FLP_FIELD_W, FLP_FIELD_H - FLP_GROUND_H, SKY_BG);

  // Subtle parallax clouds & twinkling stars
  static const int16_t STAR_POS[8][2] = {
    { 24, 60 }, { 72, 66 }, { 118, 57 }, { 164, 64 },
    { 206, 58 }, { 46, 84 }, { 142, 78 }, { 192, 82 }
  };
  for (uint8_t s = 0; s < 8; s++) {
    uint16_t sCol = (((flpTickCount >> 3) + s) & 3) == 0 ? 0xFFFF : 0x5AEB;
    canvas.drawPixel(STAR_POS[s][0], STAR_POS[s][1], sCol);
  }
  int16_t cloudOffset = (int16_t)((flpTickCount >> 2) % 240);
  for (uint8_t c = 0; c < 3; c++) {
    int16_t cx = FLP_FIELD_X + ((c * 84 + 240 - cloudOffset) % 240) - 10;
    int16_t cy = FLP_FIELD_Y + 26 + (c & 1) * 16;
    if (cx > FLP_FIELD_X + 12 && cx < FLP_FIELD_X + FLP_FIELD_W - 14) {
      canvas.fillRoundRect(cx - 12, cy, 24, 7, 3, 0x194B);
      canvas.fillCircle(cx - 4, cy, 5, 0x194B);
      canvas.fillCircle(cx + 4, cy + 1, 4, 0x194B);
    }
  }

  // Green beveled pipes clipped to playfield
  for (uint8_t i = 0; i < FLP_PIPE_COUNT; i++) {
    int16_t px = (int16_t)flpPipes[i].x;
    int16_t pw = FLP_PIPE_W;
    if (px + pw < FLP_FIELD_X || px > FLP_FIELD_X + FLP_FIELD_W) continue;

    int16_t clipX0 = (px < FLP_FIELD_X) ? FLP_FIELD_X : px;
    int16_t clipX1 = (px + pw > FLP_FIELD_X + FLP_FIELD_W) ? (FLP_FIELD_X + FLP_FIELD_W) : (px + pw);
    int16_t drawW = clipX1 - clipX0;
    if (drawW <= 0) continue;

    int16_t gapTop = flpPipes[i].gapY - flpPipes[i].gapH / 2;
    int16_t gapBot = flpPipes[i].gapY + flpPipes[i].gapH / 2;

    // Top pipe body + lip
    int16_t topH = gapTop - FLP_FIELD_Y;
    if (topH > 0) {
      canvas.fillRect(clipX0, FLP_FIELD_Y, drawW, topH, 0x1644);
      if (clipX0 + 4 < clipX1) {
        canvas.fillRect(clipX0 + 2, FLP_FIELD_Y, 3, topH, 0x47E8);
      }
      if (clipX1 - 3 >= clipX0) {
        canvas.fillRect(clipX1 - 3, FLP_FIELD_Y, 3, topH, 0x0C82);
      }
      int16_t capY = gapTop - 7;
      if (capY < FLP_FIELD_Y) capY = FLP_FIELD_Y;
      int16_t capX0 = (px - 2 < FLP_FIELD_X) ? FLP_FIELD_X : (px - 2);
      int16_t capX1 = (px + pw + 2 > FLP_FIELD_X + FLP_FIELD_W) ? (FLP_FIELD_X + FLP_FIELD_W) : (px + pw + 2);
      if (capX1 > capX0) {
        canvas.fillRect(capX0, capY, capX1 - capX0, gapTop - capY, 0x2705);
        canvas.drawRect(capX0, capY, capX1 - capX0, gapTop - capY, 0x0C82);
      }
    }

    // Bottom pipe body + lip
    int16_t botH = FLP_PLAY_BOTTOM - gapBot;
    if (botH > 0) {
      canvas.fillRect(clipX0, gapBot, drawW, botH, 0x1644);
      if (clipX0 + 4 < clipX1) {
        canvas.fillRect(clipX0 + 2, gapBot, 3, botH, 0x47E8);
      }
      if (clipX1 - 3 >= clipX0) {
        canvas.fillRect(clipX1 - 3, gapBot, 3, botH, 0x0C82);
      }
      int16_t capH = (botH < 7) ? botH : 7;
      int16_t capX0 = (px - 2 < FLP_FIELD_X) ? FLP_FIELD_X : (px - 2);
      int16_t capX1 = (px + pw + 2 > FLP_FIELD_X + FLP_FIELD_W) ? (FLP_FIELD_X + FLP_FIELD_W) : (px + pw + 2);
      if (capX1 > capX0) {
        canvas.fillRect(capX0, gapBot, capX1 - capX0, capH, 0x2705);
        canvas.drawRect(capX0, gapBot, capX1 - capX0, capH, 0x0C82);
      }
    }
  }

  // Scrolling ground strip
  canvas.fillRect(FLP_FIELD_X, FLP_PLAY_BOTTOM, FLP_FIELD_W, 4, 0x2705);
  canvas.fillRect(FLP_FIELD_X, FLP_PLAY_BOTTOM + 4, FLP_FIELD_W, FLP_GROUND_H - 4, 0x6A64);
  for (int16_t gx = FLP_FIELD_X - (int16_t)flpScrollX; gx < FLP_FIELD_X + FLP_FIELD_W; gx += 16) {
    int16_t sx0 = (gx < FLP_FIELD_X) ? FLP_FIELD_X : gx;
    int16_t sx1 = (gx + 8 > FLP_FIELD_X + FLP_FIELD_W) ? (FLP_FIELD_X + FLP_FIELD_W) : (gx + 8);
    if (sx1 > sx0) {
      canvas.fillRect(sx0, FLP_PLAY_BOTTOM, sx1 - sx0, 3, 0x47E8);
    }
  }

  // Playfield border
  canvas.drawRect(FLP_FIELD_X, FLP_FIELD_Y, FLP_FIELD_W, FLP_FIELD_H, COLOR_HEX_BORDER);

  // Flappy Bird sprite
  int16_t bx = (int16_t)FLP_BIRD_X;
  int16_t by = (int16_t)flpBirdY;
  // Golden body + belly highlight
  canvas.fillCircle(bx, by, 7, 0xFFE0);
  canvas.fillCircle(bx - 1, by + 2, 4, 0xFD20);
  canvas.drawCircle(bx, by, 7, 0x8200);
  // Flapping wing
  int16_t wingY = (flpBirdVy < -0.5f || ((flpTickCount & 3) < 2 && !flpStarted)) ? (by + 2) : (by - 2);
  canvas.fillRoundRect(bx - 6, wingY - 2, 7, 4, 2, 0xFFFF);
  // Eye + pupil
  canvas.fillCircle(bx + 3, by - 2, 2, 0xFFFF);
  canvas.drawPixel(bx + 4, by - 2, 0x0000);
  // Orange beak
  canvas.fillTriangle(bx + 6, by - 1, bx + 11, by + 1, bx + 6, by + 3, 0xFB20);

  if (!flpStarted && !flpGameOver && !flpPaused) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0xFFE0, SKY_BG);
    canvas.drawString("TAP TO FLAP!", 142, 114);
  }

  // Bottom control bar (y=196..236): giant FLAP, HOP, Pause
  canvas.fillRoundRect(4, 196, 138, 40, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(4, 196, 138, 40, 6, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("FLAP", 73, 216);

  canvas.fillRoundRect(145, 196, 44, 40, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(145, 196, 44, 40, 6, COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString("HOP", 167, 216);

  uint16_t pBg = flpPaused ? COLOR_WARN : COLOR_HEX_FILL;
  uint16_t pBd = flpPaused ? COLOR_WARN : COLOR_HEX_BORDER;
  uint16_t pFg = flpPaused ? COLOR_BG : COLOR_TEXT;
  canvas.fillRoundRect(192, 196, 44, 40, 6, pBg);
  canvas.drawRoundRect(192, 196, 44, 40, 6, pBd);
  int16_t pcx = 214;
  int16_t pcy = 216;
  if (flpPaused) {
    canvas.fillTriangle(pcx + 7, pcy, pcx - 5, pcy - 7, pcx - 5, pcy + 7, pFg);
  } else {
    canvas.fillRect(pcx - 6, pcy - 7, 4, 14, pFg);
    canvas.fillRect(pcx + 2, pcy - 7, 4, 14, pFg);
  }

  // Game Over modal dialog (exact Tetris pattern)
  if (flpGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("Game over", 120, 84);

    char goBuf[32];
    snprintf(goBuf, sizeof(goBuf), "Score: %lu  Best: %lu", (unsigned long)flpScore, (unsigned long)flpBestScore);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(goBuf, 120, 108);

    const char* medal = (flpScore >= 20) ? "GOLD MEDAL" : ((flpScore >= 10) ? "SILVER MEDAL" : ((flpScore >= 5) ? "BRONZE MEDAL" : "TRY AGAIN"));
    uint16_t mCol = (flpScore >= 20) ? 0xFFE0 : ((flpScore >= 10) ? 0xCE79 : ((flpScore >= 5) ? 0xFD20 : COLOR_SUBTEXT));
    canvas.setTextColor(mCol, COLOR_TOPBAR);
    canvas.drawString(medal, 120, 121);

    canvas.fillRoundRect(64, 134, 112, 36, 8, COLOR_GREEN);
    canvas.drawRoundRect(64, 134, 112, 36, 8, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_BG, COLOR_GREEN);
    canvas.drawString("OK", 120, 152);
  }
}

void handleFlappyBirdScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right Restart button
  if (x >= 194 && y <= 34) {
    flappyResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over modal OK
  if (flpGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      flappyResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom controls (y >= 192): FLAP, HOP, Pause
  if (y >= 192) {
    if (x >= 190) {
      flpPaused = !flpPaused;
      lastFlpTickMs = millis();
    } else if (x >= 144) {
      flappyDoFlap(-3.5f);
    } else {
      flappyDoFlap(-4.8f);
    }
    renderCurrentScreen();
    return;
  }
  // Direct playfield tap -> FLAP
  if (y >= FLP_FIELD_Y && y < 192 && !flpPaused) {
    flappyDoFlap(-4.8f);
    renderCurrentScreen();
  }
}

#endif // APP_FLAPPY_BIRD_H
