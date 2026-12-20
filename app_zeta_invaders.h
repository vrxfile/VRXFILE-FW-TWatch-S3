#pragma once
// ============================================================================
// ZETA INVADERS APP MODULE (FALLOUT 76 PIP-BOY HOLOTAPE EDITION)
// Extracted into app_zeta_invaders.h (100% pure ASCII)
// ============================================================================

#define ZET_FIELD_X          6
#define ZET_FIELD_Y          48
#define ZET_FIELD_W          228
#define ZET_FIELD_H          138

#define ZET_ROWS             4
#define ZET_COLS             7
#define ZET_ALIEN_W          18
#define ZET_ALIEN_H          11
#define ZET_ALIEN_GAP_X      25
#define ZET_ALIEN_GAP_Y      17

#define ZET_PLAYER_Y         174
#define ZET_PLAYER_W         18
#define ZET_PLAYER_H         8
#define ZET_PLAYER_MIN_X     18
#define ZET_PLAYER_MAX_X     222

#define ZET_SHIELD_COUNT     3
#define ZET_SHIELD_COLS      5
#define ZET_SHIELD_ROWS      3
#define ZET_SHIELD_CELL      4
#define ZET_SHIELD_Y         154

#define ZET_MAX_PBULLETS     2
#define ZET_MAX_EBULLETS     4
#define ZET_TICK_MS          40

// Authentic Fallout Pip-Boy phosphor-green CRT palette (RGB565)
#define ZET_COL_BG           0x0101
#define ZET_COL_PANEL        0x0182
#define ZET_COL_GRID         0x0263
#define ZET_COL_DIM          0x0384
#define ZET_COL_MID          0x1E27
#define ZET_COL_BRIGHT       0x4FE8
#define ZET_COL_AMBER        0xFD20
#define ZET_COL_DANGER       0xFB2C
#define ZET_COL_WHITE        0xFFFF

struct ZetBullet {
  bool active;
  float x;
  float y;
  float vy;
};

static uint8_t zetAliens[ZET_ROWS][ZET_COLS]; // 0=dead, 1=drone, 2=saucer, 3=commander
static uint8_t zetShields[ZET_SHIELD_COUNT][ZET_SHIELD_ROWS][ZET_SHIELD_COLS];
static ZetBullet zetPBullets[ZET_MAX_PBULLETS];
static ZetBullet zetEBullets[ZET_MAX_EBULLETS];

static float zetFleetX = 24.0f;
static float zetFleetY = 62.0f;
static int8_t zetFleetDir = 1;
static uint8_t zetAnimFrame = 0;
static uint16_t zetAliveCount = ZET_ROWS * ZET_COLS;
static uint8_t zetMarchCd = 0;

static bool zetUfoActive = false;
static float zetUfoX = 0.0f;
static int8_t zetUfoDir = 1;
static uint8_t zetRapidTicks = 0;

static float zetPlayerX = 120.0f;
static uint8_t zetLives = 3;
static uint8_t zetWave = 1;
static uint32_t zetScore = 0;
static uint32_t zetBestScore = 0;
static uint8_t zetShotCd = 0;
static uint8_t zetEnemyShotCd = 28;
static uint8_t zetHitFlash = 0;
static uint32_t zetTickCount = 0;

bool zetPaused = false;
bool zetGameOver = false;
unsigned long zetLastTickMs = 0;

static int16_t zetaShieldOriginX(uint8_t sIdx) {
  static const int16_t CENTERS[ZET_SHIELD_COUNT] = { 46, 120, 194 };
  return (int16_t)(CENTERS[sIdx] - (ZET_SHIELD_COLS * ZET_SHIELD_CELL) / 2);
}

static void zetaInitShields() {
  for (uint8_t s = 0; s < ZET_SHIELD_COUNT; s++) {
    for (uint8_t r = 0; r < ZET_SHIELD_ROWS; r++) {
      for (uint8_t c = 0; c < ZET_SHIELD_COLS; c++) {
        bool archCut = (r == 2 && c >= 1 && c <= 3);
        bool cornerCut = (r == 0 && (c == 0 || c == ZET_SHIELD_COLS - 1));
        zetShields[s][r][c] = (archCut || cornerCut) ? 0 : 2;
      }
    }
  }
}

static void zetaLoadWave(uint8_t wave) {
  zetAliveCount = 0;
  for (uint8_t r = 0; r < ZET_ROWS; r++) {
    uint8_t kind = (r == 0) ? 3 : ((r == 1) ? 2 : 1);
    for (uint8_t c = 0; c < ZET_COLS; c++) {
      zetAliens[r][c] = kind;
      zetAliveCount++;
    }
  }
  zetFleetX = 24.0f;
  zetFleetY = (float)(60 + ((wave > 1) ? ((wave - 1) * 4) : 0));
  if (zetFleetY > 78.0f) zetFleetY = 78.0f;
  zetFleetDir = 1;
  zetAnimFrame = 0;
  zetMarchCd = 14;
  zetUfoActive = false;
  zetEnemyShotCd = 24;
  for (uint8_t i = 0; i < ZET_MAX_PBULLETS; i++) zetPBullets[i].active = false;
  for (uint8_t i = 0; i < ZET_MAX_EBULLETS; i++) zetEBullets[i].active = false;
}

void zetaInvadersResetGame() {
  stopGameSfx();
  zetScore = 0;
  zetWave = 1;
  zetLives = 3;
  zetPlayerX = 120.0f;
  zetShotCd = 0;
  zetRapidTicks = 0;
  zetHitFlash = 0;
  zetTickCount = 0;
  zetPaused = false;
  zetGameOver = false;
  zetaInitShields();
  zetaLoadWave(1);
  zetLastTickMs = millis();
}

static bool zetaFirePlayerShot() {
  if (zetPaused || zetGameOver || zetShotCd > 0) return false;
  for (uint8_t i = 0; i < ZET_MAX_PBULLETS; i++) {
    if (!zetPBullets[i].active) {
      zetPBullets[i].active = true;
      zetPBullets[i].x = zetPlayerX;
      zetPBullets[i].y = (float)(ZET_PLAYER_Y - 7);
      zetPBullets[i].vy = -4.6f;
      zetShotCd = (zetRapidTicks > 0) ? 4 : 8;
      playGameSfx(SFX_ZET_SHOOT);
      return true;
    }
  }
  return false;
}

static bool zetaBulletHitShield(float bx, float by) {
  for (uint8_t s = 0; s < ZET_SHIELD_COUNT; s++) {
    int16_t ox = zetaShieldOriginX(s);
    int16_t oy = ZET_SHIELD_Y;
    if (bx >= ox && bx < ox + ZET_SHIELD_COLS * ZET_SHIELD_CELL &&
        by >= oy && by < oy + ZET_SHIELD_ROWS * ZET_SHIELD_CELL) {
      int16_t sc = (int16_t)((bx - ox) / ZET_SHIELD_CELL);
      int16_t sr = (int16_t)((by - oy) / ZET_SHIELD_CELL);
      if (sr >= 0 && sr < ZET_SHIELD_ROWS && sc >= 0 && sc < ZET_SHIELD_COLS) {
        if (zetShields[s][sr][sc] > 0) {
          zetShields[s][sr][sc]--;
          return true;
        }
      }
    }
  }
  return false;
}

static void zetaSpawnEnemyShot() {
  int8_t slot = -1;
  for (uint8_t i = 0; i < ZET_MAX_EBULLETS; i++) {
    if (!zetEBullets[i].active) {
      slot = (int8_t)i;
      break;
    }
  }
  if (slot < 0) return;

  uint8_t cols[ZET_COLS];
  uint8_t colCount = 0;
  for (uint8_t c = 0; c < ZET_COLS; c++) {
    for (int8_t r = ZET_ROWS - 1; r >= 0; r--) {
      if (zetAliens[r][c] > 0) {
        cols[colCount++] = c;
        break;
      }
    }
  }
  if (colCount == 0) return;

  uint8_t pickCol = cols[(uint8_t)(esp_random() % colCount)];
  int8_t shooterRow = -1;
  for (int8_t r = ZET_ROWS - 1; r >= 0; r--) {
    if (zetAliens[r][pickCol] > 0) {
      shooterRow = r;
      break;
    }
  }
  if (shooterRow < 0) return;

  zetEBullets[slot].active = true;
  zetEBullets[slot].x = zetFleetX + pickCol * ZET_ALIEN_GAP_X + ZET_ALIEN_W * 0.5f;
  zetEBullets[slot].y = zetFleetY + shooterRow * ZET_ALIEN_GAP_Y + ZET_ALIEN_H + 1.0f;
  zetEBullets[slot].vy = 2.4f + (zetWave - 1) * 0.25f;
  if (zetEBullets[slot].vy > 4.2f) zetEBullets[slot].vy = 4.2f;
}

static void drawZetaAlienSprite(int16_t x, int16_t y, uint8_t kind, uint8_t frame) {
  if (kind == 3) {
    // Zetan Commander (bulbous head + glowing amber visor + tentacles)
    uint16_t col = ZET_COL_AMBER;
    canvas.fillRoundRect(x + 3, y, 12, 7, 3, col);
    canvas.fillRect(x + 5, y + 2, 3, 2, ZET_COL_BG);
    canvas.fillRect(x + 10, y + 2, 3, 2, ZET_COL_BG);
    canvas.fillRect(x + 6, y + 7, 6, 2, col);
    if (frame == 0) {
      canvas.drawLine(x + 3, y + 7, x + 1, y + 10, col);
      canvas.drawLine(x + 14, y + 7, x + 16, y + 10, col);
    } else {
      canvas.drawLine(x + 4, y + 7, x + 6, y + 10, col);
      canvas.drawLine(x + 13, y + 7, x + 11, y + 10, col);
    }
  } else if (kind == 2) {
    // Zetan Saucer (domed UFO disc with pulsing portholes)
    uint16_t col = ZET_COL_BRIGHT;
    canvas.fillRoundRect(x + 5, y + 1, 8, 4, 2, col);
    canvas.fillRoundRect(x + 1, y + 4, 16, 4, 2, col);
    uint16_t dotCol = (frame == 0) ? ZET_COL_BG : ZET_COL_AMBER;
    canvas.fillRect(x + 4, y + 5, 2, 2, dotCol);
    canvas.fillRect(x + 8, y + 5, 2, 2, ZET_COL_BG);
    canvas.fillRect(x + 12, y + 5, 2, 2, dotCol);
    if (frame == 0) {
      canvas.fillRect(x + 3, y + 8, 2, 2, ZET_COL_MID);
      canvas.fillRect(x + 13, y + 8, 2, 2, ZET_COL_MID);
    } else {
      canvas.fillRect(x + 6, y + 8, 2, 2, ZET_COL_MID);
      canvas.fillRect(x + 10, y + 8, 2, 2, ZET_COL_MID);
    }
  } else {
    // Zetan Drone (classic alien head + splayed legs)
    uint16_t col = ZET_COL_MID;
    canvas.fillRoundRect(x + 4, y + 1, 10, 6, 2, col);
    canvas.fillRect(x + 6, y + 3, 2, 2, ZET_COL_BG);
    canvas.fillRect(x + 10, y + 3, 2, 2, ZET_COL_BG);
    if (frame == 0) {
      canvas.drawLine(x + 4, y + 7, x + 2, y + 10, ZET_COL_BRIGHT);
      canvas.drawLine(x + 13, y + 7, x + 15, y + 10, ZET_COL_BRIGHT);
      canvas.drawPixel(x + 5, y, ZET_COL_BRIGHT);
      canvas.drawPixel(x + 12, y, ZET_COL_BRIGHT);
    } else {
      canvas.drawLine(x + 5, y + 7, x + 7, y + 10, ZET_COL_BRIGHT);
      canvas.drawLine(x + 12, y + 7, x + 10, y + 10, ZET_COL_BRIGHT);
      canvas.drawPixel(x + 3, y, ZET_COL_BRIGHT);
      canvas.drawPixel(x + 14, y, ZET_COL_BRIGHT);
    }
  }
}

void drawZetaInvadersScreen() {
  canvas.fillScreen(ZET_COL_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right RST button
  canvas.fillRoundRect(198, 3, 38, 22, 5, ZET_COL_PANEL);
  canvas.drawRoundRect(198, 3, 38, 22, 5, ZET_COL_MID);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(ZET_COL_BRIGHT, ZET_COL_PANEL);
  canvas.drawString("RST", 217, 14);

  // Pip-Boy HUD strip
  canvas.fillRoundRect(6, 30, 228, 15, 4, ZET_COL_PANEL);
  canvas.drawRoundRect(6, 30, 228, 15, 4, ZET_COL_MID);
  char hudBuf[48];
  snprintf(hudBuf, sizeof(hudBuf), "SCR:%lu  W:%u  LV:%u%s",
           (unsigned long)zetScore, (unsigned)zetWave, (unsigned)zetLives,
           (zetRapidTicks > 0) ? " RF!" : "");
  canvas.setTextColor((zetRapidTicks > 0) ? ZET_COL_AMBER : ZET_COL_BRIGHT, ZET_COL_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // CRT playfield
  uint16_t borderCol = (zetHitFlash > 0) ? ZET_COL_DANGER : ZET_COL_MID;
  canvas.fillRect(ZET_FIELD_X, ZET_FIELD_Y, ZET_FIELD_W, ZET_FIELD_H, ZET_COL_BG);
  for (int16_t sy = ZET_FIELD_Y + 2; sy < ZET_FIELD_Y + ZET_FIELD_H; sy += 4) {
    canvas.drawFastHLine(ZET_FIELD_X + 1, sy, ZET_FIELD_W - 2, ZET_COL_GRID);
  }
  canvas.drawRect(ZET_FIELD_X, ZET_FIELD_Y, ZET_FIELD_W, ZET_FIELD_H, borderCol);

  // Mothership UFO
  if (zetUfoActive) {
    int16_t ux = (int16_t)zetUfoX;
    int16_t uy = ZET_FIELD_Y + 7;
    canvas.fillRoundRect(ux - 11, uy - 2, 22, 6, 3, ZET_COL_AMBER);
    canvas.fillRoundRect(ux - 6, uy - 5, 12, 4, 2, ZET_COL_BRIGHT);
    canvas.fillRect(ux - 7, uy, 3, 2, ZET_COL_BG);
    canvas.fillRect(ux - 1, uy, 3, 2, ZET_COL_DANGER);
    canvas.fillRect(ux + 5, uy, 3, 2, ZET_COL_BG);
  }

  // Zetan fleet
  for (uint8_t r = 0; r < ZET_ROWS; r++) {
    for (uint8_t c = 0; c < ZET_COLS; c++) {
      uint8_t kind = zetAliens[r][c];
      if (kind == 0) continue;
      int16_t ax = (int16_t)(zetFleetX + c * ZET_ALIEN_GAP_X);
      int16_t ay = (int16_t)(zetFleetY + r * ZET_ALIEN_GAP_Y);
      drawZetaAlienSprite(ax, ay, kind, zetAnimFrame);
    }
  }

  // Destructible vault bunkers
  for (uint8_t s = 0; s < ZET_SHIELD_COUNT; s++) {
    int16_t ox = zetaShieldOriginX(s);
    for (uint8_t r = 0; r < ZET_SHIELD_ROWS; r++) {
      for (uint8_t c = 0; c < ZET_SHIELD_COLS; c++) {
        uint8_t hp = zetShields[s][r][c];
        if (hp == 0) continue;
        uint16_t sc = (hp >= 2) ? ZET_COL_MID : ZET_COL_DIM;
        canvas.fillRect(ox + c * ZET_SHIELD_CELL, ZET_SHIELD_Y + r * ZET_SHIELD_CELL,
                        ZET_SHIELD_CELL - 1, ZET_SHIELD_CELL - 1, sc);
      }
    }
  }

  // Player laser cannon
  int16_t px = (int16_t)zetPlayerX;
  uint16_t pCol = (zetHitFlash > 0) ? ZET_COL_DANGER : ZET_COL_BRIGHT;
  canvas.fillRoundRect(px - 9, ZET_PLAYER_Y, 18, 6, 2, pCol);
  canvas.fillRect(px - 5, ZET_PLAYER_Y - 3, 10, 4, pCol);
  canvas.fillRect(px - 1, ZET_PLAYER_Y - 6, 3, 4, ZET_COL_AMBER);
  canvas.drawFastHLine(ZET_FIELD_X + 2, ZET_PLAYER_Y + 8, ZET_FIELD_W - 4, ZET_COL_DIM);

  // Player bolts
  for (uint8_t i = 0; i < ZET_MAX_PBULLETS; i++) {
    if (!zetPBullets[i].active) continue;
    int16_t bx = (int16_t)zetPBullets[i].x;
    int16_t by = (int16_t)zetPBullets[i].y;
    canvas.fillRect(bx - 1, by - 4, 3, 7, ZET_COL_AMBER);
    canvas.drawPixel(bx, by - 4, ZET_COL_WHITE);
  }

  // Enemy plasma bolts
  for (uint8_t i = 0; i < ZET_MAX_EBULLETS; i++) {
    if (!zetEBullets[i].active) continue;
    int16_t bx = (int16_t)zetEBullets[i].x;
    int16_t by = (int16_t)zetEBullets[i].y;
    canvas.drawLine(bx - 1, by - 3, bx + 1, by, ZET_COL_DANGER);
    canvas.drawLine(bx + 1, by, bx - 1, by + 3, ZET_COL_DANGER);
  }

  // Bottom control bar (<, >, FIRE, PAU)
  const char* labels[4] = { "<", ">", "FIRE", zetPaused ? "GO" : "PAU" };
  for (uint8_t b = 0; b < 4; b++) {
    int16_t bx = 6 + b * 58;
    int16_t bw = 54;
    uint16_t bc = (b == 2) ? ZET_COL_AMBER : ZET_COL_MID;
    uint16_t tc = (b == 2) ? ZET_COL_AMBER : ZET_COL_BRIGHT;
    canvas.fillRoundRect(bx, 192, bw, 42, 7, ZET_COL_PANEL);
    canvas.drawRoundRect(bx, 192, bw, 42, 7, bc);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(tc, ZET_COL_PANEL);
    canvas.drawString(labels[b], bx + bw / 2, 213);
  }

  if (zetPaused && !zetGameOver) {
    canvas.fillRoundRect(58, 96, 124, 42, 8, ZET_COL_PANEL);
    canvas.drawRoundRect(58, 96, 124, 42, 8, ZET_COL_AMBER);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ZET_COL_AMBER, ZET_COL_PANEL);
    canvas.drawString("PAUSED", 120, 117);
  }

  if (zetGameOver) {
    canvas.fillRoundRect(34, 80, 172, 98, 9, ZET_COL_PANEL);
    canvas.drawRoundRect(34, 80, 172, 98, 9, ZET_COL_DANGER);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ZET_COL_DANGER, ZET_COL_PANEL);
    canvas.drawString("EARTH FALLEN", 120, 98);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(ZET_COL_BRIGHT, ZET_COL_PANEL);
    char sBuf[40];
    snprintf(sBuf, sizeof(sBuf), "SCORE:%lu  BEST:%lu",
             (unsigned long)zetScore, (unsigned long)zetBestScore);
    canvas.drawString(sBuf, 120, 118);
    snprintf(sBuf, sizeof(sBuf), "WAVE: %u", (unsigned)zetWave);
    canvas.drawString(sBuf, 120, 130);

    canvas.fillRoundRect(68, 144, 104, 24, 6, ZET_COL_MID);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ZET_COL_BG, ZET_COL_MID);
    canvas.drawString("RETRY", 120, 156);
  }

}

void updateZetaInvaders() {
  if (zetPaused || zetGameOver) return;
  unsigned long now = millis();
  if (now - zetLastTickMs < ZET_TICK_MS) return;
  zetLastTickMs = now;
  zetTickCount++;

  if (zetShotCd > 0) zetShotCd--;
  if (zetRapidTicks > 0) zetRapidTicks--;
  if (zetHitFlash > 0) zetHitFlash--;

  // 1. Mothership UFO spawn & movement
  if (zetUfoActive) {
    zetUfoX += (float)zetUfoDir * 1.9f;
    if (zetUfoX < ZET_FIELD_X - 16 || zetUfoX > ZET_FIELD_X + ZET_FIELD_W + 16) {
      zetUfoActive = false;
    }
  } else if (zetTickCount % 220 == 90) {
    zetUfoActive = true;
    zetUfoDir = (esp_random() & 1) ? 1 : -1;
    zetUfoX = (zetUfoDir > 0) ? (float)(ZET_FIELD_X - 10) : (float)(ZET_FIELD_X + ZET_FIELD_W + 10);
  }

  // 2. Player laser bolts
  for (uint8_t i = 0; i < ZET_MAX_PBULLETS; i++) {
    if (!zetPBullets[i].active) continue;
    zetPBullets[i].y += zetPBullets[i].vy;
    if (zetPBullets[i].y < ZET_FIELD_Y + 2) {
      zetPBullets[i].active = false;
      continue;
    }
    if (zetaBulletHitShield(zetPBullets[i].x, zetPBullets[i].y)) {
      zetPBullets[i].active = false;
      continue;
    }
    if (zetUfoActive &&
        fabsf(zetPBullets[i].x - zetUfoX) <= 13.0f &&
        fabsf(zetPBullets[i].y - (ZET_FIELD_Y + 7)) <= 7.0f) {
      zetUfoActive = false;
      zetPBullets[i].active = false;
      zetScore += 150;
      if (zetScore > zetBestScore) zetBestScore = zetScore;
      zetRapidTicks = 120;
      playGameSfx(SFX_ZET_UFO);
      continue;
    }
    bool hit = false;
    for (uint8_t r = 0; r < ZET_ROWS && !hit; r++) {
      for (uint8_t c = 0; c < ZET_COLS && !hit; c++) {
        uint8_t kind = zetAliens[r][c];
        if (kind == 0) continue;
        float ax = zetFleetX + c * ZET_ALIEN_GAP_X;
        float ay = zetFleetY + r * ZET_ALIEN_GAP_Y;
        if (zetPBullets[i].x >= ax - 2.0f && zetPBullets[i].x <= ax + ZET_ALIEN_W + 2.0f &&
            zetPBullets[i].y >= ay - 2.0f && zetPBullets[i].y <= ay + ZET_ALIEN_H + 2.0f) {
          zetAliens[r][c] = 0;
          if (zetAliveCount > 0) zetAliveCount--;
          zetPBullets[i].active = false;
          zetScore += (uint32_t)(kind * 10);
          if (zetScore > zetBestScore) zetBestScore = zetScore;
          playGameSfx(SFX_ZET_HIT);
          hit = true;
        }
      }
    }
  }

  // 3. Wave cleared check
  if (zetAliveCount == 0) {
    zetWave++;
    zetScore += 100;
    if (zetScore > zetBestScore) zetBestScore = zetScore;
    if (zetLives < 5) zetLives++;
    zetaInitShields();
    zetaLoadWave(zetWave);
    playGameSfx(SFX_ZET_WAVE);
    renderCurrentScreen();
    return;
  }

  // 4. Alien fleet march (accelerates as fewer aliens remain)
  if (zetMarchCd > 0) {
    zetMarchCd--;
  } else {
    float minX = 999.0f;
    float maxX = -999.0f;
    float maxY = 0.0f;
    for (uint8_t r = 0; r < ZET_ROWS; r++) {
      for (uint8_t c = 0; c < ZET_COLS; c++) {
        if (zetAliens[r][c] == 0) continue;
        float ax = zetFleetX + c * ZET_ALIEN_GAP_X;
        float ay = zetFleetY + r * ZET_ALIEN_GAP_Y;
        if (ax < minX) minX = ax;
        if (ax + ZET_ALIEN_W > maxX) maxX = ax + ZET_ALIEN_W;
        if (ay + ZET_ALIEN_H > maxY) maxY = ay + ZET_ALIEN_H;
      }
    }

    float stepX = (zetAliveCount <= 6) ? 5.5f : 3.5f;
    bool hitEdge = (zetFleetDir > 0 && maxX + stepX >= ZET_FIELD_X + ZET_FIELD_W - 4) ||
                   (zetFleetDir < 0 && minX - stepX <= ZET_FIELD_X + 4);
    if (hitEdge) {
      zetFleetDir = (int8_t)(-zetFleetDir);
      zetFleetY += 7.0f;
    } else {
      zetFleetX += (float)zetFleetDir * stepX;
    }
    zetAnimFrame ^= 1;

    int16_t cd = (int16_t)(3 + (zetAliveCount / 3) - (zetWave - 1));
    if (cd < 2) cd = 2;
    if (cd > 14) cd = 14;
    zetMarchCd = (uint8_t)cd;

    if (maxY + 7.0f >= (float)(ZET_SHIELD_Y - 2)) {
      zetLives = 0;
      zetGameOver = true;
      playGameSfx(SFX_ZET_GAMEOVER);
      renderCurrentScreen();
      return;
    }
  }

  // 5. Enemy plasma bombs
  if (zetEnemyShotCd > 0) {
    zetEnemyShotCd--;
  } else {
    zetaSpawnEnemyShot();
    int16_t ecd = (int16_t)(28 - zetWave * 3);
    if (ecd < 10) ecd = 10;
    zetEnemyShotCd = (uint8_t)ecd;
  }

  for (uint8_t i = 0; i < ZET_MAX_EBULLETS; i++) {
    if (!zetEBullets[i].active) continue;
    zetEBullets[i].y += zetEBullets[i].vy;
    if (zetEBullets[i].y > ZET_FIELD_Y + ZET_FIELD_H - 2) {
      zetEBullets[i].active = false;
      continue;
    }
    if (zetaBulletHitShield(zetEBullets[i].x, zetEBullets[i].y)) {
      zetEBullets[i].active = false;
      continue;
    }
    if (fabsf(zetEBullets[i].x - zetPlayerX) <= 10.0f &&
        zetEBullets[i].y >= (float)(ZET_PLAYER_Y - 4) &&
        zetEBullets[i].y <= (float)(ZET_PLAYER_Y + 8)) {
      zetEBullets[i].active = false;
      zetHitFlash = 6;
      if (zetLives > 0) zetLives--;
      if (zetLives == 0) {
        zetGameOver = true;
        playGameSfx(SFX_ZET_GAMEOVER);
      } else {
        playGameSfx(SFX_ZET_PLAYER_HIT);
      }
    }
  }

  renderCurrentScreen();
}

void handleZetaInvadersScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (x >= 194 && y <= 34) {
    zetaInvadersResetGame();
    renderCurrentScreen();
    return;
  }
  if (zetGameOver) {
    if (x >= 50 && x <= 190 && y >= 130 && y <= 178) {
      zetaInvadersResetGame();
      renderCurrentScreen();
    }
    return;
  }
  if (y >= ZET_FIELD_Y && y <= ZET_FIELD_Y + ZET_FIELD_H) {
    if (zetPaused) {
      zetPaused = false;
      zetLastTickMs = millis();
      renderCurrentScreen();
      return;
    }
    float target = (float)x;
    if (target < ZET_PLAYER_MIN_X) target = ZET_PLAYER_MIN_X;
    if (target > ZET_PLAYER_MAX_X) target = ZET_PLAYER_MAX_X;
    zetPlayerX = target;
    zetaFirePlayerShot();
    renderCurrentScreen();
    return;
  }
  if (y >= 190) {
    if (x < 62) {
      zetPaused = false;
      zetPlayerX -= 16.0f;
      if (zetPlayerX < ZET_PLAYER_MIN_X) zetPlayerX = ZET_PLAYER_MIN_X;
      renderCurrentScreen();
    } else if (x < 120) {
      zetPaused = false;
      zetPlayerX += 16.0f;
      if (zetPlayerX > ZET_PLAYER_MAX_X) zetPlayerX = ZET_PLAYER_MAX_X;
      renderCurrentScreen();
    } else if (x < 178) {
      zetPaused = false;
      zetaFirePlayerShot();
      renderCurrentScreen();
    } else {
      zetPaused = !zetPaused;
      zetLastTickMs = millis();
      renderCurrentScreen();
    }
  }
}
