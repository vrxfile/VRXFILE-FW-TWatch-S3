#ifndef APP_SPACE_INVADERS_H
#define APP_SPACE_INVADERS_H

// ============================================================================
// SPACE INVADERS MODULE (4x7 FORMATION, SHIELDS, UFO, WAVES & TOUCH UI)
// Modeled after app_tetris.h for LILYGO T-Watch S3 Plus (240x240)
// ============================================================================

#define INV_ROWS         4
#define INV_COLS         7
#define INV_FIELD_X      6
#define INV_FIELD_Y      50
#define INV_FIELD_W      228
#define INV_FIELD_H      140
#define INV_PLAYER_Y     178
#define INV_SHIELD_COUNT 3
#define INV_SHIELD_Y     158
#define INV_MAX_PBULLETS 2
#define INV_MAX_EBULLETS 3
#define INV_TICK_MS      36UL

struct InvBullet {
  bool  active;
  float x;
  float y;
};

static uint8_t   invAliens[INV_ROWS][INV_COLS];
static uint8_t   invAliveCount = 0;
static float     invFormX = 24.0f;
static float     invFormY = 64.0f;
static int8_t    invFormDir = 1;
static uint8_t   invStepTimer = 0;
static bool      invAnimFrame = false;

static uint8_t   invShields[INV_SHIELD_COUNT][2][4];
static float     invPlayerX = 120.0f;
static InvBullet invPBullets[INV_MAX_PBULLETS];
static InvBullet invEBullets[INV_MAX_EBULLETS];

static bool      invUfoActive = false;
static float     invUfoX = 0.0f;
static int8_t    invUfoDir = 1;

static uint32_t  invScore = 0;
static uint32_t  invBestScore = 0;
static uint8_t   invWave = 1;
static uint8_t   invLives = 3;
static uint16_t  invTickCount = 0;
static bool      invPaused = false;
static bool      invGameOver = false;
static uint32_t  lastInvTickMs = 0;

static const uint16_t INV_ROW_PTS[INV_ROWS] = { 30, 20, 10, 10 };
static const uint16_t INV_ROW_COLS[INV_ROWS] = { 0xF81F, 0x07FF, 0x07E0, 0x07E0 };

static void invadersInitShields() {
  for (uint8_t s = 0; s < INV_SHIELD_COUNT; s++) {
    for (uint8_t r = 0; r < 2; r++) {
      for (uint8_t c = 0; c < 4; c++) {
        invShields[s][r][c] = 2;
      }
    }
  }
}

static void invadersClearBullets() {
  for (uint8_t i = 0; i < INV_MAX_PBULLETS; i++) invPBullets[i].active = false;
  for (uint8_t i = 0; i < INV_MAX_EBULLETS; i++) invEBullets[i].active = false;
}

static void invadersLoadWave(uint8_t wave) {
  invAliveCount = 0;
  for (uint8_t r = 0; r < INV_ROWS; r++) {
    for (uint8_t c = 0; c < INV_COLS; c++) {
      invAliens[r][c] = 1;
      invAliveCount++;
    }
  }
  invFormX = 24.0f;
  float startY = 64.0f + (float)((wave - 1) % 4) * 5.0f;
  if (startY > 78.0f) startY = 78.0f;
  invFormY = startY;
  invFormDir = 1;
  invStepTimer = 0;
  invAnimFrame = false;
  invUfoActive = false;
  invadersClearBullets();
  invadersInitShields();
}

void invadersResetGame() {
  invScore = 0;
  invWave = 1;
  invLives = 3;
  invPlayerX = 120.0f;
  invTickCount = 0;
  invPaused = false;
  invGameOver = false;
  invadersLoadWave(1);
  lastInvTickMs = millis();
}

static void invadersClampPlayer() {
  float minX = (float)INV_FIELD_X + 12.0f;
  float maxX = (float)(INV_FIELD_X + INV_FIELD_W) - 12.0f;
  if (invPlayerX < minX) invPlayerX = minX;
  if (invPlayerX > maxX) invPlayerX = maxX;
}

static void invadersFirePlayer() {
  if (invPaused || invGameOver) return;
  for (uint8_t i = 0; i < INV_MAX_PBULLETS; i++) {
    if (!invPBullets[i].active) {
      invPBullets[i].active = true;
      invPBullets[i].x = invPlayerX;
      invPBullets[i].y = (float)(INV_PLAYER_Y - 7);
      playGameSfx(SFX_INV_SHOOT);
      return;
    }
  }
}

static int16_t invadersShieldOriginX(uint8_t idx) {
  return (int16_t)(34 + idx * 72);
}

static bool invadersHitShield(float bx, float by) {
  for (uint8_t s = 0; s < INV_SHIELD_COUNT; s++) {
    int16_t sx0 = invadersShieldOriginX(s);
    if (bx < (float)sx0 || bx > (float)(sx0 + 28)) continue;
    if (by < (float)INV_SHIELD_Y || by > (float)(INV_SHIELD_Y + 10)) continue;
    int8_t c = (int8_t)((bx - (float)sx0) / 7.0f);
    int8_t r = (int8_t)((by - (float)INV_SHIELD_Y) / 5.0f);
    if (c >= 0 && c < 4 && r >= 0 && r < 2 && invShields[s][r][c] > 0) {
      invShields[s][r][c]--;
      return true;
    }
  }
  return false;
}

static void invadersStepSimulation() {
  if (invPaused || invGameOver) return;
  invTickCount++;

  // Update UFO mystery saucer
  if (invUfoActive) {
    invUfoX += (float)invUfoDir * 2.2f;
    if (invUfoX < (float)INV_FIELD_X - 16.0f || invUfoX > (float)(INV_FIELD_X + INV_FIELD_W) + 16.0f) {
      invUfoActive = false;
    }
  } else if ((invTickCount % 260) == 130) {
    invUfoActive = true;
    invUfoDir = ((esp_random() & 1) == 0) ? 1 : -1;
    invUfoX = (invUfoDir > 0) ? (float)(INV_FIELD_X - 8) : (float)(INV_FIELD_X + INV_FIELD_W + 8);
  }

  // Update player laser bolts
  for (uint8_t b = 0; b < INV_MAX_PBULLETS; b++) {
    if (!invPBullets[b].active) continue;
    invPBullets[b].y -= 5.2f;
    if (invPBullets[b].y < (float)INV_FIELD_Y + 2.0f) {
      invPBullets[b].active = false;
      continue;
    }
    if (invadersHitShield(invPBullets[b].x, invPBullets[b].y)) {
      invPBullets[b].active = false;
      continue;
    }
    // Check UFO hit
    if (invUfoActive && fabs(invPBullets[b].x - invUfoX) <= 11.0f && fabs(invPBullets[b].y - 57.0f) <= 5.5f) {
      invUfoActive = false;
      invPBullets[b].active = false;
      invScore += 100;
      if (invScore > invBestScore) invBestScore = invScore;
      playGameSfx(SFX_INV_UFO);
      continue;
    }
    // Check alien formation hit
    bool hit = false;
    for (uint8_t r = 0; r < INV_ROWS && !hit; r++) {
      for (uint8_t c = 0; c < INV_COLS && !hit; c++) {
        if (!invAliens[r][c]) continue;
        float ax = invFormX + (float)c * 24.0f;
        float ay = invFormY + (float)r * 16.0f;
        if (fabs(invPBullets[b].x - ax) <= 9.0f && fabs(invPBullets[b].y - ay) <= 6.5f) {
          invAliens[r][c] = 0;
          if (invAliveCount > 0) invAliveCount--;
          invPBullets[b].active = false;
          invScore += INV_ROW_PTS[r];
          if (invScore > invBestScore) invBestScore = invScore;
          playGameSfx(SFX_INV_HIT);
          hit = true;
        }
      }
    }
  }

  // Wave clear check
  if (invAliveCount == 0) {
    invScore += (uint32_t)invWave * 200UL;
    if (invScore > invBestScore) invBestScore = invScore;
    if (invWave < 99) invWave++;
    playGameSfx(SFX_INV_WIN);
    invadersLoadWave(invWave);
    return;
  }

  // Dynamic alien march cadence (faster as fewer aliens remain)
  uint8_t cadence = (uint8_t)(3 + invAliveCount / 3);
  if (invWave > 1 && cadence > 3) {
    uint8_t dec = (invWave - 1 > 3) ? 3 : (invWave - 1);
    cadence = (cadence > dec + 2) ? (uint8_t)(cadence - dec) : 2;
  }
  invStepTimer++;
  if (invStepTimer >= cadence) {
    invStepTimer = 0;
    invAnimFrame = !invAnimFrame;
    playGameSfx(SFX_INV_MARCH);

    // Determine active horizontal bounds
    float minX = 240.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;
    for (uint8_t r = 0; r < INV_ROWS; r++) {
      for (uint8_t c = 0; c < INV_COLS; c++) {
        if (!invAliens[r][c]) continue;
        float ax = invFormX + (float)c * 24.0f;
        float ay = invFormY + (float)r * 16.0f;
        if (ax < minX) minX = ax;
        if (ax > maxX) maxX = ax;
        if (ay > maxY) maxY = ay;
      }
    }

    float nextMin = minX + (float)invFormDir * 6.0f;
    float nextMax = maxX + (float)invFormDir * 6.0f;
    if (nextMin < (float)INV_FIELD_X + 11.0f || nextMax > (float)(INV_FIELD_X + INV_FIELD_W) - 11.0f) {
      invFormDir = (int8_t)(-invFormDir);
      invFormY += 7.0f;
      maxY += 7.0f;
    } else {
      invFormX += (float)invFormDir * 6.0f;
    }

    // Invaders reached shield/cannon defense line -> Game Over
    if (maxY + 6.0f >= (float)INV_SHIELD_Y - 1.0f) {
      invLives = 0;
      invGameOver = true;
      playGameSfx(SFX_INV_PLAYER_HIT);
      return;
    }

    // Occasional alien plasma fire from a random bottom-most alien
    uint8_t fireChance = (uint8_t)(30 + invWave * 6);
    if (fireChance > 70) fireChance = 70;
    if ((esp_random() % 100) < fireChance) {
      uint8_t cols[INV_COLS];
      uint8_t rows[INV_COLS];
      uint8_t cnt = 0;
      for (uint8_t c = 0; c < INV_COLS; c++) {
        for (int8_t r = INV_ROWS - 1; r >= 0; r--) {
          if (invAliens[r][c]) {
            cols[cnt] = c;
            rows[cnt] = (uint8_t)r;
            cnt++;
            break;
          }
        }
      }
      if (cnt > 0) {
        uint8_t pick = (uint8_t)(esp_random() % cnt);
        for (uint8_t e = 0; e < INV_MAX_EBULLETS; e++) {
          if (!invEBullets[e].active) {
            invEBullets[e].active = true;
            invEBullets[e].x = invFormX + (float)cols[pick] * 24.0f;
            invEBullets[e].y = invFormY + (float)rows[pick] * 16.0f + 7.0f;
            break;
          }
        }
      }
    }
  }

  // Update descending alien plasma bolts
  for (uint8_t e = 0; e < INV_MAX_EBULLETS; e++) {
    if (!invEBullets[e].active) continue;
    invEBullets[e].y += 2.7f + (float)((invWave - 1) % 4) * 0.25f;
    if (invEBullets[e].y > (float)(INV_FIELD_Y + INV_FIELD_H - 3)) {
      invEBullets[e].active = false;
      continue;
    }
    if (invadersHitShield(invEBullets[e].x, invEBullets[e].y)) {
      invEBullets[e].active = false;
      continue;
    }
    if (fabs(invEBullets[e].x - invPlayerX) <= 9.5f && fabs(invEBullets[e].y - (float)INV_PLAYER_Y) <= 6.5f) {
      invEBullets[e].active = false;
      playGameSfx(SFX_INV_PLAYER_HIT);
      if (invLives > 1) {
        invLives--;
        invPlayerX = 120.0f;
        invadersClearBullets();
      } else {
        invLives = 0;
        invGameOver = true;
      }
      return;
    }
  }
}

void updateSpaceInvadersGame() {
  if (invPaused || invGameOver) return;
  uint32_t now = millis();
  if (now - lastInvTickMs < INV_TICK_MS) return;
  lastInvTickMs = now;
  invadersStepSimulation();
  renderCurrentScreen();
}

static void drawAlienSprite(int16_t cx, int16_t cy, uint8_t row, bool frame) {
  uint16_t col = INV_ROW_COLS[row];
  if (row == 0) {
    // Squid
    canvas.fillRect(cx - 2, cy - 5, 4, 2, col);
    canvas.fillRect(cx - 4, cy - 3, 8, 4, col);
    canvas.fillRect(cx - 6, cy - 1, 12, 3, col);
    canvas.fillRect(cx - 3, cy - 2, 2, 2, 0x0000);
    canvas.fillRect(cx + 1, cy - 2, 2, 2, 0x0000);
    if (frame) {
      canvas.fillRect(cx - 5, cy + 2, 2, 3, col);
      canvas.fillRect(cx - 1, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 3, cy + 2, 2, 3, col);
    } else {
      canvas.fillRect(cx - 6, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 4, cy + 2, 2, 3, col);
    }
  } else if (row == 1) {
    // Crab
    canvas.fillRect(cx - 5, cy - 5, 2, 2, col);
    canvas.fillRect(cx + 3, cy - 5, 2, 2, col);
    canvas.fillRect(cx - 6, cy - 3, 12, 5, col);
    canvas.fillRect(cx - 3, cy - 2, 2, 2, 0x0000);
    canvas.fillRect(cx + 1, cy - 2, 2, 2, 0x0000);
    if (frame) {
      canvas.fillRect(cx - 8, cy - 1, 2, 4, col);
      canvas.fillRect(cx + 6, cy - 1, 2, 4, col);
      canvas.fillRect(cx - 4, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 2, cy + 2, 2, 3, col);
    } else {
      canvas.fillRect(cx - 8, cy - 4, 2, 3, col);
      canvas.fillRect(cx + 6, cy - 4, 2, 3, col);
      canvas.fillRect(cx - 6, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 4, cy + 2, 2, 3, col);
    }
  } else {
    // Octopus
    canvas.fillRoundRect(cx - 6, cy - 4, 12, 6, 2, col);
    canvas.fillRect(cx - 3, cy - 2, 2, 2, 0x0000);
    canvas.fillRect(cx + 1, cy - 2, 2, 2, 0x0000);
    if (frame) {
      canvas.fillRect(cx - 6, cy + 2, 2, 3, col);
      canvas.fillRect(cx - 1, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 4, cy + 2, 2, 3, col);
    } else {
      canvas.fillRect(cx - 4, cy + 2, 2, 3, col);
      canvas.fillRect(cx + 2, cy + 2, 2, 3, col);
    }
  }
}

void drawSpaceInvadersScreen() {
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
  snprintf(hudBuf, sizeof(hudBuf), "SC:%lu", (unsigned long)invScore);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 11, 38);

  snprintf(hudBuf, sizeof(hudBuf), "WV:%u", (unsigned)invWave);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 82, 38);

  for (uint8_t i = 0; i < 3; i++) {
    int16_t lx = 132 + i * 12;
    if (i < invLives) {
      canvas.fillTriangle(lx, 35, lx - 4, 42, lx + 4, 42, COLOR_GREEN);
    } else {
      canvas.drawTriangle(lx, 35, lx - 4, 42, lx + 4, 42, COLOR_HEX_BORDER);
    }
  }
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(invGameOver ? COLOR_RED : (invPaused ? COLOR_WARN : COLOR_GREEN), COLOR_HEX_FILL);
  canvas.drawString(invGameOver ? "OVER" : (invPaused ? "PAUSE" : "PLAY"), 229, 38);

  // Space arena
  canvas.fillRect(INV_FIELD_X, INV_FIELD_Y, INV_FIELD_W, INV_FIELD_H, 0x0000);
  canvas.drawRect(INV_FIELD_X, INV_FIELD_Y, INV_FIELD_W, INV_FIELD_H, COLOR_HEX_BORDER);

  // Starfield dots
  static const int16_t SPACE_STARS[10][2] = {
    { 18, 58 }, { 56, 72 }, { 98, 56 }, { 148, 66 }, { 210, 62 },
    { 30, 124 }, { 88, 138 }, { 166, 128 }, { 218, 146 }, { 126, 98 }
  };
  for (uint8_t i = 0; i < 10; i++) {
    canvas.drawPixel(SPACE_STARS[i][0], SPACE_STARS[i][1], 0x4208);
  }

  // Mystery UFO
  if (invUfoActive) {
    int16_t ux = (int16_t)invUfoX;
    if (ux > INV_FIELD_X + 8 && ux < INV_FIELD_X + INV_FIELD_W - 8) {
      canvas.fillRoundRect(ux - 10, 55, 20, 5, 2, COLOR_RED);
      canvas.fillRoundRect(ux - 5, 52, 10, 4, 2, 0xFFE0);
    }
  }

  // Alien formation
  for (uint8_t r = 0; r < INV_ROWS; r++) {
    for (uint8_t c = 0; c < INV_COLS; c++) {
      if (!invAliens[r][c]) continue;
      int16_t ax = (int16_t)(invFormX + (float)c * 24.0f);
      int16_t ay = (int16_t)(invFormY + (float)r * 16.0f);
      drawAlienSprite(ax, ay, r, invAnimFrame);
    }
  }

  // Destructible shields
  for (uint8_t s = 0; s < INV_SHIELD_COUNT; s++) {
    int16_t sx0 = invadersShieldOriginX(s);
    for (uint8_t r = 0; r < 2; r++) {
      for (uint8_t c = 0; c < 4; c++) {
        uint8_t hp = invShields[s][r][c];
        if (hp == 0) continue;
        uint16_t col = (hp >= 2) ? 0x07E0 : 0x04A0;
        canvas.fillRect(sx0 + c * 7, INV_SHIELD_Y + r * 5, 6, 4, col);
      }
    }
  }

  // Player cannon
  int16_t px = (int16_t)invPlayerX;
  canvas.fillRoundRect(px - 10, INV_PLAYER_Y, 20, 6, 2, COLOR_ACCENT);
  canvas.fillRect(px - 3, INV_PLAYER_Y - 4, 6, 4, 0xFFFF);
  canvas.fillRect(px - 1, INV_PLAYER_Y - 7, 2, 3, 0xFFE0);

  // Player laser bolts
  for (uint8_t b = 0; b < INV_MAX_PBULLETS; b++) {
    if (!invPBullets[b].active) continue;
    canvas.fillRect((int16_t)invPBullets[b].x - 1, (int16_t)invPBullets[b].y - 4, 2, 8, 0xFFE0);
  }

  // Alien plasma bolts
  for (uint8_t e = 0; e < INV_MAX_EBULLETS; e++) {
    if (!invEBullets[e].active) continue;
    canvas.fillRect((int16_t)invEBullets[e].x - 1, (int16_t)invEBullets[e].y - 3, 3, 6, COLOR_RED);
  }

  // Bottom 5 control buttons (y=196..236): <<, <, FIRE, >, Pause
  const int16_t btnY = 196;
  const int16_t btnH = 40;
  for (uint8_t b = 0; b < 5; b++) {
    int16_t bxBtn = 4 + b * 47;
    int16_t bwBtn = 44;
    bool isFire = (b == 2);
    bool isPauseActive = (b == 4 && invPaused);
    uint16_t bgCol = isPauseActive ? COLOR_WARN : (isFire ? 0x6000 : COLOR_HEX_FILL);
    uint16_t bdCol = isPauseActive ? COLOR_WARN : (isFire ? COLOR_RED : COLOR_HEX_BORDER);
    uint16_t fgCol = isPauseActive ? COLOR_BG : COLOR_TEXT;
    canvas.fillRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bgCol);
    canvas.drawRoundRect(bxBtn, btnY, bwBtn, btnH, 6, bdCol);
    int16_t cx = bxBtn + bwBtn / 2;
    int16_t cy = btnY + btnH / 2;
    if (b == 0) {
      canvas.fillTriangle(cx - 10, cy, cx - 1, cy - 7, cx - 1, cy + 7, COLOR_ACCENT);
      canvas.fillTriangle(cx, cy, cx + 9, cy - 7, cx + 9, cy + 7, COLOR_ACCENT);
    } else if (b == 1) {
      canvas.fillTriangle(cx - 7, cy, cx + 6, cy - 8, cx + 6, cy + 8, fgCol);
    } else if (b == 2) {
      canvas.setTextDatum(middle_center);
      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(0xFFE0, bgCol);
      canvas.drawString("FIRE", cx, cy);
    } else if (b == 3) {
      canvas.fillTriangle(cx + 7, cy, cx - 6, cy - 8, cx - 6, cy + 8, fgCol);
    } else {
      if (invPaused) {
        canvas.fillTriangle(cx + 7, cy, cx - 5, cy - 7, cx - 5, cy + 7, fgCol);
      } else {
        canvas.fillRect(cx - 6, cy - 7, 4, 14, fgCol);
        canvas.fillRect(cx + 2, cy - 7, 4, 14, fgCol);
      }
    }
  }

  // Game Over modal dialog (exact Tetris pattern)
  if (invGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("Game over", 120, 84);
    char goBuf[32];
    snprintf(goBuf, sizeof(goBuf), "Score: %lu  Wv: %u", (unsigned long)invScore, (unsigned)invWave);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    canvas.drawString(goBuf, 120, 110);

    canvas.fillRoundRect(64, 132, 112, 36, 8, COLOR_GREEN);
    canvas.drawRoundRect(64, 132, 112, 36, 8, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_BG, COLOR_GREEN);
    canvas.drawString("OK", 120, 150);
  }
}

void handleSpaceInvadersScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right Restart button
  if (x >= 194 && y <= 34) {
    invadersResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over dialog OK
  if (invGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      invadersResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom 5 buttons (y >= 192): <<, <, FIRE, >, Pause
  if (y >= 192) {
    if (x < 48) {
      invPlayerX -= 24.0f;
      invadersClampPlayer();
    } else if (x < 96) {
      invPlayerX -= 12.0f;
      invadersClampPlayer();
    } else if (x < 144) {
      invadersFirePlayer();
    } else if (x < 192) {
      invPlayerX += 12.0f;
      invadersClampPlayer();
    } else {
      invPaused = !invPaused;
      lastInvTickMs = millis();
    }
    renderCurrentScreen();
    return;
  }
  // Direct playfield tap -> position cannon at x and fire laser
  if (y >= INV_FIELD_Y && y < 192 && !invPaused) {
    invPlayerX = (float)x;
    invadersClampPlayer();
    invadersFirePlayer();
    renderCurrentScreen();
  }
}

#endif // APP_SPACE_INVADERS_H
