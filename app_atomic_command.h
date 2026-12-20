#ifndef APP_ATOMIC_COMMAND_H
#define APP_ATOMIC_COMMAND_H

// ============================================================================
// ATOMIC COMMAND MODULE (FALLOUT 76 PIP-BOY MISSILE DEFENSE MINIGAME)
// Modeled after app_tetris.h / app_space_invaders.h for LILYGO T-Watch S3 Plus (240x240)
// Defend 4 landmarks from incoming ICBMs, MIRV splitters & bombers
// ============================================================================

#define ATC_FIELD_X        6
#define ATC_FIELD_Y        48
#define ATC_FIELD_W        228
#define ATC_FIELD_H        138
#define ATC_GROUND_Y       176
#define ATC_TURRET_X       120
#define ATC_TURRET_Y       172
#define ATC_CITY_COUNT     4
#define ATC_MAX_ENEMIES    8
#define ATC_MAX_SHOTS      4
#define ATC_MAX_BLASTS     8
#define ATC_TICK_MS        36UL

// Pip-Boy phosphor CRT palette (RGB565)
static const uint16_t ATC_CRT_BG      = 0x00A1;
static const uint16_t ATC_CRT_PANEL   = 0x0183;
static const uint16_t ATC_CRT_DIM     = 0x0366;
static const uint16_t ATC_CRT_MID     = 0x0589;
static const uint16_t ATC_CRT_BRIGHT  = 0x1FE8;
static const uint16_t ATC_CRT_AMBER   = 0xFEA0;
static const uint16_t ATC_CRT_DANGER  = 0xF9A6;

struct AtcEnemyMissile {
  bool  active;
  bool  isMirv;
  bool  hasSplit;
  float sx;
  float sy;
  float x;
  float y;
  float vx;
  float vy;
  uint8_t targetCity;
};

struct AtcPlayerMissile {
  bool  active;
  float sx;
  float sy;
  float x;
  float y;
  float tx;
  float ty;
  float vx;
  float vy;
};

struct AtcExplosion {
  bool  active;
  float x;
  float y;
  float radius;
  float maxRadius;
  bool  expanding;
  bool  isHostile;
};

static const int16_t ATC_CITY_X[ATC_CITY_COUNT] = { 30, 74, 166, 210 };

static bool             atcCityAlive[ATC_CITY_COUNT];
static AtcEnemyMissile  atcEnemies[ATC_MAX_ENEMIES];
static AtcPlayerMissile atcShots[ATC_MAX_SHOTS];
static AtcExplosion     atcBlasts[ATC_MAX_BLASTS];

static bool             atcBomberActive = false;
static float            atcBomberX = 0.0f;
static float            atcBomberY = 66.0f;
static int8_t           atcBomberDir = 1;

static float            atcAimX = 120.0f;
static float            atcAimY = 104.0f;
static uint32_t         atcScore = 0;
static uint32_t         atcBestScore = 0;
static uint8_t          atcWave = 1;
static uint8_t          atcAmmo = 18;
static uint8_t          atcWaveRemaining = 10;
static uint16_t         atcSpawnCd = 24;
static uint16_t         atcTickCount = 0;
static bool             atcPaused = false;
static bool             atcGameOver = false;
static uint32_t         lastAtcTickMs = 0;

static uint8_t atomicAliveCityCount() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < ATC_CITY_COUNT; i++) {
    if (atcCityAlive[i]) cnt++;
  }
  return cnt;
}

static uint8_t atomicActiveEnemyCount() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < ATC_MAX_ENEMIES; i++) {
    if (atcEnemies[i].active) cnt++;
  }
  return cnt;
}

static void atomicSpawnExplosion(float x, float y, float maxR, bool isHostile) {
  for (uint8_t i = 0; i < ATC_MAX_BLASTS; i++) {
    if (!atcBlasts[i].active) {
      atcBlasts[i].active = true;
      atcBlasts[i].x = x;
      atcBlasts[i].y = y;
      atcBlasts[i].radius = 3.0f;
      atcBlasts[i].maxRadius = maxR;
      atcBlasts[i].expanding = true;
      atcBlasts[i].isHostile = isHostile;
      return;
    }
  }
}

static void atomicSpawnEnemyAt(float sx, float sy, bool allowMirv) {
  int8_t slot = -1;
  for (uint8_t i = 0; i < ATC_MAX_ENEMIES; i++) {
    if (!atcEnemies[i].active) {
      slot = (int8_t)i;
      break;
    }
  }
  if (slot < 0) return;

  // Pick a surviving landmark as target
  uint8_t aliveIdx[ATC_CITY_COUNT];
  uint8_t aliveCnt = 0;
  for (uint8_t c = 0; c < ATC_CITY_COUNT; c++) {
    if (atcCityAlive[c]) aliveIdx[aliveCnt++] = c;
  }
  if (aliveCnt == 0) return;

  uint8_t targetCity = aliveIdx[esp_random() % aliveCnt];
  float tx = (float)ATC_CITY_X[targetCity];
  float ty = (float)ATC_GROUND_Y;

  float dx = tx - sx;
  float dy = ty - sy;
  float dist = sqrtf(dx * dx + dy * dy);
  if (dist < 1.0f) dist = 1.0f;

  float speed = 0.65f + (float)(atcWave - 1) * 0.12f;
  if (speed > 1.75f) speed = 1.75f;

  atcEnemies[slot].active = true;
  atcEnemies[slot].isMirv = allowMirv && (atcWave >= 2) && ((esp_random() % 4) == 0);
  atcEnemies[slot].hasSplit = false;
  atcEnemies[slot].sx = sx;
  atcEnemies[slot].sy = sy;
  atcEnemies[slot].x = sx;
  atcEnemies[slot].y = sy;
  atcEnemies[slot].vx = (dx / dist) * speed;
  atcEnemies[slot].vy = (dy / dist) * speed;
  atcEnemies[slot].targetCity = targetCity;
}

static void atomicLoadWave(uint8_t wave) {
  for (uint8_t i = 0; i < ATC_MAX_ENEMIES; i++) atcEnemies[i].active = false;
  for (uint8_t i = 0; i < ATC_MAX_SHOTS; i++) atcShots[i].active = false;
  for (uint8_t i = 0; i < ATC_MAX_BLASTS; i++) atcBlasts[i].active = false;
  atcBomberActive = false;
  atcWaveRemaining = (uint8_t)(8 + wave * 2);
  if (atcWaveRemaining > 22) atcWaveRemaining = 22;
  atcAmmo = (uint8_t)(16 + wave * 3);
  if (atcAmmo > 36) atcAmmo = 36;
  atcSpawnCd = 18;
}

void atomicCommandResetGame() {
  for (uint8_t i = 0; i < ATC_CITY_COUNT; i++) {
    atcCityAlive[i] = true;
  }
  atcScore = 0;
  atcWave = 1;
  atcAimX = 120.0f;
  atcAimY = 104.0f;
  atcTickCount = 0;
  atcPaused = false;
  atcGameOver = false;
  atomicLoadWave(1);
  lastAtcTickMs = millis();
}

static void atomicLaunchInterceptor(float tx, float ty) {
  if (atcPaused || atcGameOver || atcAmmo == 0) return;
  if (tx < (float)(ATC_FIELD_X + 8)) tx = (float)(ATC_FIELD_X + 8);
  if (tx > (float)(ATC_FIELD_X + ATC_FIELD_W - 8)) tx = (float)(ATC_FIELD_X + ATC_FIELD_W - 8);
  if (ty < (float)(ATC_FIELD_Y + 8)) ty = (float)(ATC_FIELD_Y + 8);
  if (ty > (float)(ATC_GROUND_Y - 12)) ty = (float)(ATC_GROUND_Y - 12);

  atcAimX = tx;
  atcAimY = ty;

  for (uint8_t i = 0; i < ATC_MAX_SHOTS; i++) {
    if (!atcShots[i].active) {
      float sx = (float)ATC_TURRET_X;
      float sy = (float)ATC_TURRET_Y;
      float dx = tx - sx;
      float dy = ty - sy;
      float dist = sqrtf(dx * dx + dy * dy);
      if (dist < 1.0f) dist = 1.0f;
      float spd = 5.4f;

      atcShots[i].active = true;
      atcShots[i].sx = sx;
      atcShots[i].sy = sy;
      atcShots[i].x = sx;
      atcShots[i].y = sy;
      atcShots[i].tx = tx;
      atcShots[i].ty = ty;
      atcShots[i].vx = (dx / dist) * spd;
      atcShots[i].vy = (dy / dist) * spd;
      atcAmmo--;
      playGameSfx(SFX_ATC_FIRE);
      return;
    }
  }
}

static void atomicStepSimulation() {
  if (atcPaused || atcGameOver) return;
  atcTickCount++;

  // 1. Spawn wave ICBMs
  if (atcWaveRemaining > 0) {
    if (atcSpawnCd > 0) {
      atcSpawnCd--;
    } else {
      float sx = (float)(ATC_FIELD_X + 14 + (int16_t)(esp_random() % (ATC_FIELD_W - 28)));
      atomicSpawnEnemyAt(sx, (float)(ATC_FIELD_Y + 2), true);
      atcWaveRemaining--;
      int16_t baseCd = (int16_t)(44 - (int16_t)(atcWave * 4));
      if (baseCd < 16) baseCd = 16;
      atcSpawnCd = (uint16_t)baseCd;
    }
  }

  // 2. Bomber / Saucer periodic flyover
  if (atcBomberActive) {
    atcBomberX += (float)atcBomberDir * 1.45f;
    if ((atcTickCount % 48) == 0 && atcBomberX > 26.0f && atcBomberX < 214.0f) {
      atomicSpawnEnemyAt(atcBomberX, atcBomberY + 4.0f, false);
    }
    if (atcBomberX < (float)(ATC_FIELD_X - 14) || atcBomberX > (float)(ATC_FIELD_X + ATC_FIELD_W + 14)) {
      atcBomberActive = false;
    }
  } else if ((atcTickCount % 210) == 105 && atcWaveRemaining > 0) {
    atcBomberActive = true;
    atcBomberDir = ((esp_random() & 1) == 0) ? 1 : -1;
    atcBomberX = (atcBomberDir > 0) ? (float)(ATC_FIELD_X - 10) : (float)(ATC_FIELD_X + ATC_FIELD_W + 10);
    atcBomberY = (float)(ATC_FIELD_Y + 14 + (int16_t)(esp_random() % 20));
  }

  // 3. Advance interceptor missiles
  for (uint8_t i = 0; i < ATC_MAX_SHOTS; i++) {
    if (!atcShots[i].active) continue;
    atcShots[i].x += atcShots[i].vx;
    atcShots[i].y += atcShots[i].vy;
    float dx = atcShots[i].tx - atcShots[i].x;
    float dy = atcShots[i].ty - atcShots[i].y;
    if ((dx * dx + dy * dy) <= 36.0f || atcShots[i].y <= atcShots[i].ty) {
      float bx = atcShots[i].tx;
      float by = atcShots[i].ty;
      atcShots[i].active = false;
      atomicSpawnExplosion(bx, by, 19.0f, false);
      playGameSfx(SFX_ATC_EXPLODE);
    }
  }

  // 4. Advance expanding / fading explosions
  for (uint8_t i = 0; i < ATC_MAX_BLASTS; i++) {
    if (!atcBlasts[i].active) continue;
    if (atcBlasts[i].expanding) {
      atcBlasts[i].radius += 1.4f;
      if (atcBlasts[i].radius >= atcBlasts[i].maxRadius) {
        atcBlasts[i].radius = atcBlasts[i].maxRadius;
        atcBlasts[i].expanding = false;
      }
    } else {
      atcBlasts[i].radius -= 1.0f;
      if (atcBlasts[i].radius <= 1.5f) {
        atcBlasts[i].active = false;
      }
    }
  }

  // 5. Check Bomber vs friendly blasts
  if (atcBomberActive) {
    for (uint8_t b = 0; b < ATC_MAX_BLASTS; b++) {
      if (!atcBlasts[b].active || atcBlasts[b].isHostile) continue;
      float dx = atcBomberX - atcBlasts[b].x;
      float dy = atcBomberY - atcBlasts[b].y;
      float r = atcBlasts[b].radius + 7.0f;
      if (dx * dx + dy * dy <= r * r) {
        atcBomberActive = false;
        atcScore += 150;
        if (atcScore > atcBestScore) atcBestScore = atcScore;
        atomicSpawnExplosion(atcBomberX, atcBomberY, 15.0f, false);
        playGameSfx(SFX_ATC_EXPLODE);
        break;
      }
    }
  }

  // 6. Advance enemy warheads & check interceptions / ground impacts
  for (uint8_t i = 0; i < ATC_MAX_ENEMIES; i++) {
    if (!atcEnemies[i].active) continue;
    atcEnemies[i].x += atcEnemies[i].vx;
    atcEnemies[i].y += atcEnemies[i].vy;

    // MIRV split at mid-altitude
    if (atcEnemies[i].isMirv && !atcEnemies[i].hasSplit && atcEnemies[i].y >= 102.0f) {
      atcEnemies[i].hasSplit = true;
      atomicSpawnEnemyAt(atcEnemies[i].x, atcEnemies[i].y, false);
    }

    // Check friendly blast interception
    bool intercepted = false;
    for (uint8_t b = 0; b < ATC_MAX_BLASTS; b++) {
      if (!atcBlasts[b].active || atcBlasts[b].isHostile) continue;
      float dx = atcEnemies[i].x - atcBlasts[b].x;
      float dy = atcEnemies[i].y - atcBlasts[b].y;
      float r = atcBlasts[b].radius + 3.5f;
      if (dx * dx + dy * dy <= r * r) {
        intercepted = true;
        break;
      }
    }

    if (intercepted) {
      float ex = atcEnemies[i].x;
      float ey = atcEnemies[i].y;
      uint32_t pts = atcEnemies[i].isMirv ? 50 : 25;
      atcEnemies[i].active = false;
      atcScore += pts;
      if (atcScore > atcBestScore) atcBestScore = atcScore;
      atomicSpawnExplosion(ex, ey, 12.0f, false);
      playGameSfx(SFX_ATC_EXPLODE);
      continue;
    }

    // Ground / landmark impact
    if (atcEnemies[i].y >= (float)ATC_GROUND_Y) {
      float ix = atcEnemies[i].x;
      atcEnemies[i].active = false;
      atomicSpawnExplosion(ix, (float)ATC_GROUND_Y, 16.0f, true);
      for (uint8_t c = 0; c < ATC_CITY_COUNT; c++) {
        if (atcCityAlive[c] && fabsf(ix - (float)ATC_CITY_X[c]) <= 18.0f) {
          atcCityAlive[c] = false;
          playGameSfx(SFX_ATC_CITY_HIT);
          break;
        }
      }
      if (atomicAliveCityCount() == 0) {
        atcGameOver = true;
        playGameSfx(SFX_ATC_GAMEOVER);
        return;
      }
    }
  }

  // 7. Wave clear check
  if (atcWaveRemaining == 0 && atomicActiveEnemyCount() == 0 && !atcBomberActive) {
    uint8_t aliveC = atomicAliveCityCount();
    atcScore += (uint32_t)aliveC * 50UL + (uint32_t)atcAmmo * 5UL;
    if (atcScore > atcBestScore) atcBestScore = atcScore;
    atcWave++;
    // Rebuild 1 destroyed landmark every 2 waves
    if ((atcWave % 2) == 1 && aliveC < ATC_CITY_COUNT) {
      for (uint8_t c = 0; c < ATC_CITY_COUNT; c++) {
        if (!atcCityAlive[c]) {
          atcCityAlive[c] = true;
          break;
        }
      }
    }
    atomicLoadWave(atcWave);
    playGameSfx(SFX_ATC_WAVE);
  }
}

void updateAtomicCommandGame() {
  if (atcPaused || atcGameOver) return;
  uint32_t now = millis();
  if (now - lastAtcTickMs < ATC_TICK_MS) return;
  lastAtcTickMs = now;
  atomicStepSimulation();
  renderCurrentScreen();
}

static void drawAtomicLandmark(uint8_t idx, int16_t cx, bool alive) {
  int16_t gy = ATC_GROUND_Y;
  if (!alive) {
    // Smoking rubble
    canvas.fillRect(cx - 10, gy - 3, 20, 3, ATC_CRT_DIM);
    canvas.drawPixel(cx - 4, gy - 6, ATC_CRT_AMBER);
    canvas.drawPixel(cx + 3, gy - 8, ATC_CRT_DIM);
    return;
  }
  if (idx == 0) {
    // Statue of Liberty silhouette
    canvas.fillRect(cx - 6, gy - 5, 12, 5, ATC_CRT_MID);
    canvas.fillRect(cx - 3, gy - 14, 6, 9, ATC_CRT_BRIGHT);
    canvas.drawFastVLine(cx + 3, gy - 20, 8, ATC_CRT_BRIGHT);
    canvas.fillCircle(cx + 3, gy - 21, 1, ATC_CRT_AMBER);
  } else if (idx == 1) {
    // Washington Monument obelisk
    canvas.fillRect(cx - 8, gy - 3, 16, 3, ATC_CRT_MID);
    canvas.fillRect(cx - 3, gy - 18, 6, 15, ATC_CRT_BRIGHT);
    canvas.fillTriangle(cx - 3, gy - 18, cx + 3, gy - 18, cx, gy - 23, ATC_CRT_BRIGHT);
  } else if (idx == 2) {
    // Capitol Dome
    canvas.fillRect(cx - 10, gy - 7, 20, 7, ATC_CRT_MID);
    canvas.fillCircle(cx, gy - 8, 6, ATC_CRT_BRIGHT);
    canvas.fillRect(cx - 10, gy - 7, 20, 3, ATC_CRT_BRIGHT);
    canvas.drawFastVLine(cx, gy - 17, 4, ATC_CRT_BRIGHT);
  } else {
    // Golden Gate Bridge
    canvas.drawFastHLine(cx - 12, gy - 6, 25, ATC_CRT_BRIGHT);
    canvas.fillRect(cx - 7, gy - 18, 2, 18, ATC_CRT_BRIGHT);
    canvas.fillRect(cx + 5, gy - 18, 2, 18, ATC_CRT_BRIGHT);
    canvas.drawLine(cx - 12, gy - 6, cx - 7, gy - 17, ATC_CRT_MID);
    canvas.drawLine(cx - 6, gy - 17, cx, gy - 8, ATC_CRT_MID);
    canvas.drawLine(cx, gy - 8, cx + 5, gy - 17, ATC_CRT_MID);
    canvas.drawLine(cx + 6, gy - 17, cx + 12, gy - 6, ATC_CRT_MID);
  }
}

void drawAtomicCommandScreen() {
  canvas.fillScreen(ATC_CRT_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button
  canvas.fillRoundRect(198, 4, 38, 22, 5, ATC_CRT_PANEL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, ATC_CRT_BRIGHT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(ATC_CRT_BRIGHT, ATC_CRT_PANEL);
  canvas.drawString("RST", 217, 15);

  // Compact Pip-Boy HUD bar (y=29..46)
  canvas.fillRoundRect(6, 29, 228, 17, 4, ATC_CRT_PANEL);
  canvas.drawRoundRect(6, 29, 228, 17, 4, ATC_CRT_MID);
  char hudBuf[44];
  snprintf(hudBuf, sizeof(hudBuf), "SCR:%lu  W:%u  AMMO:%u  C:%u",
           (unsigned long)atcScore, (unsigned)atcWave,
           (unsigned)atcAmmo, (unsigned)atomicAliveCityCount());
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor((atcAmmo <= 4) ? ATC_CRT_AMBER : ATC_CRT_BRIGHT, ATC_CRT_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // Sky battleground CRT frame (x=6..234, y=48..186)
  canvas.fillRect(ATC_FIELD_X, ATC_FIELD_Y, ATC_FIELD_W, ATC_FIELD_H, ATC_CRT_BG);
  canvas.drawRect(ATC_FIELD_X, ATC_FIELD_Y, ATC_FIELD_W, ATC_FIELD_H, ATC_CRT_BRIGHT);

  // Subtle radar horizon & ground line
  canvas.drawFastHLine(ATC_FIELD_X + 1, ATC_GROUND_Y, ATC_FIELD_W - 2, ATC_CRT_BRIGHT);
  canvas.fillRect(ATC_FIELD_X + 1, ATC_GROUND_Y + 1, ATC_FIELD_W - 2, 8, ATC_CRT_PANEL);

  // Draw 4 iconic landmarks
  for (uint8_t c = 0; c < ATC_CITY_COUNT; c++) {
    drawAtomicLandmark(c, ATC_CITY_X[c], atcCityAlive[c]);
  }

  // Central Vault-Tec Anti-Ballistic Battery turret
  canvas.fillTriangle(ATC_TURRET_X - 11, ATC_GROUND_Y, ATC_TURRET_X + 11, ATC_GROUND_Y,
                      ATC_TURRET_X, ATC_TURRET_Y - 6, ATC_CRT_BRIGHT);
  canvas.drawLine(ATC_TURRET_X, ATC_TURRET_Y - 5, (int16_t)atcAimX, (int16_t)atcAimY, ATC_CRT_DIM);

  // Draw Bomber / Saucer if active
  if (atcBomberActive) {
    int16_t bx = (int16_t)atcBomberX;
    int16_t by = (int16_t)atcBomberY;
    canvas.fillRoundRect(bx - 8, by - 3, 16, 6, 2, ATC_CRT_AMBER);
    canvas.fillRect(bx - 3, by - 5, 6, 3, ATC_CRT_BRIGHT);
  }

  // Draw incoming enemy ICBM trails + warhead tips
  for (uint8_t i = 0; i < ATC_MAX_ENEMIES; i++) {
    if (!atcEnemies[i].active) continue;
    uint16_t trailCol = atcEnemies[i].isMirv ? ATC_CRT_AMBER : ATC_CRT_DANGER;
    canvas.drawLine((int16_t)atcEnemies[i].sx, (int16_t)atcEnemies[i].sy,
                    (int16_t)atcEnemies[i].x, (int16_t)atcEnemies[i].y, trailCol);
    canvas.fillCircle((int16_t)atcEnemies[i].x, (int16_t)atcEnemies[i].y, 2, 0xFFFF);
  }

  // Draw friendly interceptor trails + target X markers
  for (uint8_t i = 0; i < ATC_MAX_SHOTS; i++) {
    if (!atcShots[i].active) continue;
    canvas.drawLine((int16_t)atcShots[i].sx, (int16_t)atcShots[i].sy,
                    (int16_t)atcShots[i].x, (int16_t)atcShots[i].y, ATC_CRT_BRIGHT);
    canvas.fillCircle((int16_t)atcShots[i].x, (int16_t)atcShots[i].y, 2, 0xFFFF);
    int16_t tx = (int16_t)atcShots[i].tx;
    int16_t ty = (int16_t)atcShots[i].ty;
    canvas.drawLine(tx - 3, ty - 3, tx + 3, ty + 3, ATC_CRT_AMBER);
    canvas.drawLine(tx + 3, ty - 3, tx - 3, ty + 3, ATC_CRT_AMBER);
  }

  // Draw expanding nuclear blast shockwaves
  for (uint8_t i = 0; i < ATC_MAX_BLASTS; i++) {
    if (!atcBlasts[i].active) continue;
    int16_t ex = (int16_t)atcBlasts[i].x;
    int16_t ey = (int16_t)atcBlasts[i].y;
    int16_t r = (int16_t)atcBlasts[i].radius;
    uint16_t outerCol = atcBlasts[i].isHostile ? ATC_CRT_DANGER : ATC_CRT_BRIGHT;
    uint16_t coreCol = atcBlasts[i].isHostile ? ATC_CRT_AMBER : 0xFFFF;
    canvas.drawCircle(ex, ey, r, outerCol);
    if (r > 3) canvas.fillCircle(ex, ey, (int16_t)(r - 2), ATC_CRT_MID);
    if (r > 6) canvas.fillCircle(ex, ey, (int16_t)(r / 2), coreCol);
  }

  // Draw aiming crosshair reticle
  int16_t ax = (int16_t)atcAimX;
  int16_t ay = (int16_t)atcAimY;
  canvas.drawCircle(ax, ay, 6, ATC_CRT_BRIGHT);
  canvas.drawFastHLine(ax - 9, ay, 5, ATC_CRT_BRIGHT);
  canvas.drawFastHLine(ax + 5, ay, 5, ATC_CRT_BRIGHT);
  canvas.drawFastVLine(ax, ay - 9, 5, ATC_CRT_BRIGHT);
  canvas.drawFastVLine(ax, ay + 5, 5, ATC_CRT_BRIGHT);

  // Bottom touch controls (y=192..236): <  >  FIRE  PAU
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  const char* labels[4] = { "<", ">", "FIRE", atcPaused ? "GO" : "PAU" };
  for (int8_t i = 0; i < 4; i++) {
    int16_t bx = (int16_t)(6 + i * 58);
    uint16_t bd = (i == 2) ? ATC_CRT_AMBER : (i == 3 ? ATC_CRT_MID : ATC_CRT_BRIGHT);
    canvas.fillRoundRect(bx, 192, 54, 44, 6, ATC_CRT_PANEL);
    canvas.drawRoundRect(bx, 192, 54, 44, 6, bd);
    canvas.setTextColor(bd, ATC_CRT_PANEL);
    canvas.drawString(labels[i], (int16_t)(bx + 27), 214);
  }

  // Pause overlay
  if (atcPaused && !atcGameOver) {
    canvas.fillRoundRect(46, 86, 148, 66, 8, ATC_CRT_PANEL);
    canvas.drawRoundRect(46, 86, 148, 66, 8, ATC_CRT_AMBER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(ATC_CRT_AMBER, ATC_CRT_PANEL);
    canvas.drawString("PAUSED", 120, 110);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(ATC_CRT_BRIGHT, ATC_CRT_PANEL);
    canvas.drawString("TAP GO TO RESUME", 120, 134);
  }

  // Game Over modal dialog
  if (atcGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, ATC_CRT_PANEL);
    canvas.drawRoundRect(28, 62, 184, 118, 10, ATC_CRT_DANGER);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(ATC_CRT_DANGER, ATC_CRT_PANEL);
    canvas.drawString("Game over", 120, 86);
    char goBuf[36];
    snprintf(goBuf, sizeof(goBuf), "Score:%lu  W:%u", (unsigned long)atcScore, (unsigned)atcWave);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ATC_CRT_BRIGHT, ATC_CRT_PANEL);
    canvas.drawString(goBuf, 120, 112);

    canvas.fillRoundRect(64, 132, 112, 36, 8, ATC_CRT_BRIGHT);
    canvas.drawRoundRect(64, 132, 112, 36, 8, ATC_CRT_BG);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(ATC_CRT_BG, ATC_CRT_BRIGHT);
    canvas.drawString("OK", 120, 150);
  }
}

void handleAtomicCommandScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right RST -> restart
  if (x >= 194 && y <= 34) {
    stopGameSfx();
    atomicCommandResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over modal OK -> restart
  if (atcGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      atomicCommandResetGame();
      renderCurrentScreen();
    }
    return;
  }

  // Direct tap anywhere in the sky launches an interceptor right to (x, y)
  if (y >= ATC_FIELD_Y && y <= ATC_GROUND_Y - 6 && !atcPaused) {
    atomicLaunchInterceptor((float)x, (float)y);
    renderCurrentScreen();
    return;
  }

  // Bottom control bar (y >= 190)
  if (y >= 190) {
    if (x < 62) {
      atcAimX -= 18.0f;
      if (atcAimX < (float)(ATC_FIELD_X + 12)) atcAimX = (float)(ATC_FIELD_X + 12);
    } else if (x < 120) {
      atcAimX += 18.0f;
      if (atcAimX > (float)(ATC_FIELD_X + ATC_FIELD_W - 12)) atcAimX = (float)(ATC_FIELD_X + ATC_FIELD_W - 12);
    } else if (x < 178) {
      if (!atcPaused) {
        atomicLaunchInterceptor(atcAimX, atcAimY);
      }
    } else {
      atcPaused = !atcPaused;
      lastAtcTickMs = millis();
    }
    renderCurrentScreen();
  }
}

#endif // APP_ATOMIC_COMMAND_H
