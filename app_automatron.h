#pragma once
// ============================================================================
// AUTOMATRON APP MODULE (FALLOUT 4/76 PIP-BOY HOLOTAPE EDITION)
// Robotron-style arena survival shooter with Protectrons, Eyebots, Assaultrons
// Extracted into app_automatron.h (100% pure ASCII)
// ============================================================================

#define AUT_FIELD_X          6
#define AUT_FIELD_Y          48
#define AUT_FIELD_W          228
#define AUT_FIELD_H          138

#define AUT_MIN_X            16.0f
#define AUT_MAX_X            224.0f
#define AUT_MIN_Y            58.0f
#define AUT_MAX_Y            176.0f

#define AUT_MAX_ENEMIES      12
#define AUT_MAX_HUMANS       3
#define AUT_MAX_PBULLETS     5
#define AUT_MAX_EBULLETS     4
#define AUT_TICK_MS          45

// Authentic Fallout Pip-Boy phosphor-green CRT palette (RGB565)
#define AUT_COL_BG           0x0101
#define AUT_COL_PANEL        0x0182
#define AUT_COL_GRID         0x0263
#define AUT_COL_DIM          0x0384
#define AUT_COL_MID          0x1E27
#define AUT_COL_BRIGHT       0x4FE8
#define AUT_COL_AMBER        0xFD20
#define AUT_COL_DANGER       0xFB2C
#define AUT_COL_WHITE        0xFFFF

struct AutEnemy {
  bool active;
  uint8_t type;       // 0=Protectron (chaser), 1=Eyebot (orbiter/ranged), 2=Assaultron (charger)
  float x;
  float y;
  float vx;
  float vy;
  uint8_t hp;
  uint8_t actionCd;   // telegraph / charge / fire cooldown
  uint8_t telegraph;  // >0 visual windup warning before shot or dash
};

struct AutHuman {
  bool active;
  float x;
  float y;
  float vx;
  float vy;
};

struct AutBullet {
  bool active;
  float x;
  float y;
  float vx;
  float vy;
};

static AutEnemy autEnemies[AUT_MAX_ENEMIES];
static AutHuman autHumans[AUT_MAX_HUMANS];
static AutBullet autPBullets[AUT_MAX_PBULLETS];
static AutBullet autEBullets[AUT_MAX_EBULLETS];

static float autPlayerX = 120.0f;
static float autPlayerY = 117.0f;
static float autAimDx = 1.0f;
static float autAimDy = 0.0f;
static uint8_t autLives = 3;
static uint8_t autWave = 1;
static uint32_t autScore = 0;
static uint32_t autBestScore = 0;
static uint16_t autRescued = 0;
static uint8_t autShotCd = 0;
static uint8_t autInvulnTicks = 0;
static uint8_t autOverdriveTicks = 0;
static uint8_t autHitFlash = 0;
static uint32_t autTickCount = 0;

bool autPaused = false;
bool autGameOver = false;
unsigned long autLastTickMs = 0;

static void autClearBullets() {
  for (uint8_t i = 0; i < AUT_MAX_PBULLETS; i++) autPBullets[i].active = false;
  for (uint8_t i = 0; i < AUT_MAX_EBULLETS; i++) autEBullets[i].active = false;
}

static uint8_t autCountActiveEnemies() {
  uint8_t cnt = 0;
  for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
    if (autEnemies[i].active) cnt++;
  }
  return cnt;
}

static void autLoadWave(uint8_t wave) {
  autClearBullets();
  autPlayerX = 120.0f;
  autPlayerY = 117.0f;
  autInvulnTicks = 28;
  autShotCd = 0;

  uint8_t total = (uint8_t)(4 + wave);
  if (total > AUT_MAX_ENEMIES) total = AUT_MAX_ENEMIES;

  for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
    autEnemies[i].active = false;
  }

  for (uint8_t i = 0; i < total; i++) {
    // Spawn around arena perimeter at safe distance from center player
    uint8_t edge = i % 4;
    float ex = AUT_MIN_X + 6.0f;
    float ey = AUT_MIN_Y + 6.0f;
    if (edge == 0) {
      ex = AUT_MIN_X + 10.0f + (float)random(0, 188);
      ey = AUT_MIN_Y + 4.0f;
    } else if (edge == 1) {
      ex = AUT_MIN_X + 10.0f + (float)random(0, 188);
      ey = AUT_MAX_Y - 4.0f;
    } else if (edge == 2) {
      ex = AUT_MIN_X + 4.0f;
      ey = AUT_MIN_Y + 10.0f + (float)random(0, 98);
    } else {
      ex = AUT_MAX_X - 4.0f;
      ey = AUT_MIN_Y + 10.0f + (float)random(0, 98);
    }

    uint8_t etype = 0; // Protectron
    if (wave >= 2 && (i % 3 == 1)) etype = 1; // Eyebot
    if (wave >= 3 && (i % 4 == 3)) etype = 2; // Assaultron
    if (wave == 1 && i == total - 1) etype = 1; // Intro Eyebot on wave 1

    autEnemies[i].active = true;
    autEnemies[i].type = etype;
    autEnemies[i].x = ex;
    autEnemies[i].y = ey;
    autEnemies[i].vx = 0.0f;
    autEnemies[i].vy = 0.0f;
    autEnemies[i].hp = (etype == 2) ? 2 : 1;
    autEnemies[i].actionCd = (uint8_t)(24 + (i * 7) % 24);
    autEnemies[i].telegraph = 0;
  }

  // Spawn 2 stranded Vault settlers inside the arena
  uint8_t hCount = (wave >= 3) ? 3 : 2;
  for (uint8_t i = 0; i < AUT_MAX_HUMANS; i++) {
    if (i < hCount) {
      autHumans[i].active = true;
      autHumans[i].x = (i == 0) ? 56.0f : ((i == 1) ? 184.0f : 120.0f);
      autHumans[i].y = (i == 0) ? 84.0f : ((i == 1) ? 148.0f : 74.0f);
      autHumans[i].vx = (i % 2 == 0) ? 0.55f : -0.55f;
      autHumans[i].vy = (i % 2 == 0) ? 0.35f : -0.40f;
    } else {
      autHumans[i].active = false;
    }
  }
}

void automatronResetGame() {
  autScore = 0;
  autWave = 1;
  autLives = 3;
  autRescued = 0;
  autAimDx = 1.0f;
  autAimDy = 0.0f;
  autOverdriveTicks = 0;
  autHitFlash = 0;
  autTickCount = 0;
  autPaused = false;
  autGameOver = false;
  autLoadWave(1);
  autLastTickMs = millis();
}

static bool autFireBulletToward(float dx, float dy) {
  if (autShotCd > 0) return false;
  float len = sqrtf(dx * dx + dy * dy);
  if (len < 0.01f) {
    dx = autAimDx;
    dy = autAimDy;
    len = sqrtf(dx * dx + dy * dy);
    if (len < 0.01f) {
      dx = 1.0f;
      dy = 0.0f;
      len = 1.0f;
    }
  }
  float nx = dx / len;
  float ny = dy / len;
  autAimDx = nx;
  autAimDy = ny;

  uint8_t slotsNeeded = (autOverdriveTicks > 0) ? 2 : 1;
  uint8_t fired = 0;
  for (uint8_t s = 0; s < slotsNeeded; s++) {
    for (uint8_t i = 0; i < AUT_MAX_PBULLETS; i++) {
      if (!autPBullets[i].active) {
        float angleOff = (slotsNeeded == 2) ? ((s == 0) ? -0.14f : 0.14f) : 0.0f;
        float ca = cosf(angleOff);
        float sa = sinf(angleOff);
        float rx = nx * ca - ny * sa;
        float ry = nx * sa + ny * ca;
        autPBullets[i].active = true;
        autPBullets[i].x = autPlayerX + rx * 6.0f;
        autPBullets[i].y = autPlayerY + ry * 6.0f;
        autPBullets[i].vx = rx * 5.8f;
        autPBullets[i].vy = ry * 5.8f;
        fired++;
        break;
      }
    }
  }
  if (fired > 0) {
    autShotCd = (autOverdriveTicks > 0) ? 2 : 4;
    playGameSfx(SFX_AUT_SHOOT);
    return true;
  }
  return false;
}

static bool autFireAutoAim() {
  // Find nearest active robot to auto-aim laser rifle
  float bestD2 = 1e9f;
  float tx = autAimDx;
  float ty = autAimDy;
  bool found = false;
  for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
    if (!autEnemies[i].active) continue;
    float dx = autEnemies[i].x - autPlayerX;
    float dy = autEnemies[i].y - autPlayerY;
    float d2 = dx * dx + dy * dy;
    if (d2 < bestD2) {
      bestD2 = d2;
      tx = dx;
      ty = dy;
      found = true;
    }
  }
  if (!found) {
    tx = autAimDx;
    ty = autAimDy;
  }
  return autFireBulletToward(tx, ty);
}

static void autMovePlayer(float dx, float dy) {
  autPlayerX += dx;
  autPlayerY += dy;
  if (autPlayerX < AUT_MIN_X) autPlayerX = AUT_MIN_X;
  if (autPlayerX > AUT_MAX_X) autPlayerX = AUT_MAX_X;
  if (autPlayerY < AUT_MIN_Y) autPlayerY = AUT_MIN_Y;
  if (autPlayerY > AUT_MAX_Y) autPlayerY = AUT_MAX_Y;
  if (fabsf(dx) > 0.1f || fabsf(dy) > 0.1f) {
    float len = sqrtf(dx * dx + dy * dy);
    autAimDx = dx / len;
    autAimDy = dy / len;
  }
}

static void autSpawnEnemyBolt(float sx, float sy) {
  for (uint8_t i = 0; i < AUT_MAX_EBULLETS; i++) {
    if (!autEBullets[i].active) {
      float dx = autPlayerX - sx;
      float dy = autPlayerY - sy;
      float len = sqrtf(dx * dx + dy * dy);
      if (len < 1.0f) len = 1.0f;
      autEBullets[i].active = true;
      autEBullets[i].x = sx;
      autEBullets[i].y = sy;
      autEBullets[i].vx = (dx / len) * 2.6f;
      autEBullets[i].vy = (dy / len) * 2.6f;
      return;
    }
  }
}

static void autDamagePlayer() {
  if (autInvulnTicks > 0 || autGameOver) return;
  autHitFlash = 7;
  if (autLives > 0) autLives--;
  if (autLives == 0) {
    autGameOver = true;
    if (autScore > autBestScore) autBestScore = autScore;
    playGameSfx(SFX_AUT_GAMEOVER);
  } else {
    autInvulnTicks = 32;
    autPlayerX = 120.0f;
    autPlayerY = 117.0f;
    autClearBullets();
    // Push nearby robots back slightly so respawn is fair
    for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
      if (!autEnemies[i].active) continue;
      float dx = autEnemies[i].x - autPlayerX;
      float dy = autEnemies[i].y - autPlayerY;
      float d = sqrtf(dx * dx + dy * dy);
      if (d < 42.0f) {
        if (d < 1.0f) { dx = 1.0f; dy = 0.0f; d = 1.0f; }
        autEnemies[i].x = autPlayerX + (dx / d) * 46.0f;
        autEnemies[i].y = autPlayerY + (dy / d) * 46.0f;
        if (autEnemies[i].x < AUT_MIN_X) autEnemies[i].x = AUT_MIN_X;
        if (autEnemies[i].x > AUT_MAX_X) autEnemies[i].x = AUT_MAX_X;
        if (autEnemies[i].y < AUT_MIN_Y) autEnemies[i].y = AUT_MIN_Y;
        if (autEnemies[i].y > AUT_MAX_Y) autEnemies[i].y = AUT_MAX_Y;
      }
    }
    playGameSfx(SFX_AUT_PLAYER_HIT);
  }
}

static void drawAutEnemySprite(const AutEnemy& e) {
  int16_t ex = (int16_t)e.x;
  int16_t ey = (int16_t)e.y;
  bool warn = (e.telegraph > 0 && ((autTickCount & 1) == 0));

  if (e.type == 0) {
    // Protectron: blocky dome + dual claws
    uint16_t col = AUT_COL_MID;
    canvas.fillRoundRect(ex - 5, ey - 6, 10, 5, 2, AUT_COL_BRIGHT);
    canvas.fillRect(ex - 3, ey - 4, 6, 2, AUT_COL_BG);
    canvas.fillRect(ex - 6, ey - 1, 12, 6, col);
    canvas.fillRect(ex - 4, ey + 5, 3, 2, AUT_COL_DIM);
    canvas.fillRect(ex + 1, ey + 5, 3, 2, AUT_COL_DIM);
  } else if (e.type == 1) {
    // Eyebot: floating sphere + antenna + glowing lens
    uint16_t col = warn ? AUT_COL_AMBER : AUT_COL_BRIGHT;
    canvas.fillCircle(ex, ey, 5, col);
    canvas.fillCircle(ex, ey, 2, AUT_COL_BG);
    canvas.drawPixel(ex, ey, warn ? AUT_COL_DANGER : AUT_COL_AMBER);
    canvas.drawLine(ex - 2, ey - 5, ex - 5, ey - 8, AUT_COL_MID);
    canvas.drawLine(ex + 2, ey - 5, ex + 5, ey - 8, AUT_COL_MID);
  } else {
    // Assaultron: sleek armored frame + head laser eye
    uint16_t col = warn ? AUT_COL_DANGER : AUT_COL_AMBER;
    canvas.fillTriangle(ex, ey - 7, ex - 6, ey + 2, ex + 6, ey + 2, col);
    canvas.fillRect(ex - 4, ey + 2, 3, 5, AUT_COL_MID);
    canvas.fillRect(ex + 1, ey + 2, 3, 5, AUT_COL_MID);
    canvas.fillRect(ex - 2, ey - 4, 4, 2, (e.hp > 1) ? AUT_COL_WHITE : AUT_COL_DANGER);
  }
}

void drawAutomatronScreen() {
  canvas.fillScreen(AUT_COL_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right RST button
  canvas.fillRoundRect(198, 3, 38, 22, 5, AUT_COL_PANEL);
  canvas.drawRoundRect(198, 3, 38, 22, 5, AUT_COL_MID);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(AUT_COL_BRIGHT, AUT_COL_PANEL);
  canvas.drawString("RST", 217, 14);

  // Pip-Boy HUD strip
  canvas.fillRoundRect(6, 30, 228, 15, 4, AUT_COL_PANEL);
  canvas.drawRoundRect(6, 30, 228, 15, 4, AUT_COL_MID);
  char hudBuf[48];
  snprintf(hudBuf, sizeof(hudBuf), "SCR:%lu  W:%u  LV:%u%s",
           (unsigned long)autScore, (unsigned)autWave, (unsigned)autLives,
           (autOverdriveTicks > 0) ? " OD!" : "");
  canvas.setTextColor((autOverdriveTicks > 0) ? AUT_COL_AMBER : AUT_COL_BRIGHT, AUT_COL_PANEL);
  canvas.drawString(hudBuf, 120, 38);

  // CRT arena playfield
  uint16_t borderCol = (autHitFlash > 0) ? AUT_COL_DANGER : AUT_COL_MID;
  canvas.fillRect(AUT_FIELD_X, AUT_FIELD_Y, AUT_FIELD_W, AUT_FIELD_H, AUT_COL_BG);
  for (int16_t sy = AUT_FIELD_Y + 3; sy < AUT_FIELD_Y + AUT_FIELD_H; sy += 4) {
    canvas.drawFastHLine(AUT_FIELD_X + 1, sy, AUT_FIELD_W - 2, AUT_COL_GRID);
  }
  // Subtle arena crosshairs
  canvas.drawFastVLine(120, AUT_FIELD_Y + 2, AUT_FIELD_H - 4, AUT_COL_PANEL);
  canvas.drawFastHLine(AUT_FIELD_X + 2, 117, AUT_FIELD_W - 4, AUT_COL_PANEL);
  canvas.drawRect(AUT_FIELD_X, AUT_FIELD_Y, AUT_FIELD_W, AUT_FIELD_H, borderCol);

  // Stranded Vault settlers (humans to rescue)
  for (uint8_t i = 0; i < AUT_MAX_HUMANS; i++) {
    if (!autHumans[i].active) continue;
    int16_t hx = (int16_t)autHumans[i].x;
    int16_t hy = (int16_t)autHumans[i].y;
    canvas.fillCircle(hx, hy - 4, 2, AUT_COL_AMBER);
    canvas.fillRect(hx - 2, hy - 1, 5, 5, AUT_COL_AMBER);
    canvas.drawLine(hx - 3, hy, hx + 3, hy, AUT_COL_WHITE);
    canvas.drawPixel(hx - 1, hy + 4, AUT_COL_AMBER);
    canvas.drawPixel(hx + 1, hy + 4, AUT_COL_AMBER);
  }

  // Hostile robots
  for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
    if (!autEnemies[i].active) continue;
    drawAutEnemySprite(autEnemies[i]);
  }

  // Player (Mechanist Hunter)
  bool blinkSkip = (autInvulnTicks > 0 && ((autTickCount & 2) != 0));
  if (!blinkSkip) {
    int16_t px = (int16_t)autPlayerX;
    int16_t py = (int16_t)autPlayerY;
    uint16_t pCol = (autHitFlash > 0) ? AUT_COL_DANGER : AUT_COL_BRIGHT;
    canvas.fillCircle(px, py - 4, 3, AUT_COL_WHITE);
    canvas.fillRoundRect(px - 4, py - 1, 9, 7, 2, pCol);
    // Aim laser barrel indicator
    int16_t bx = px + (int16_t)(autAimDx * 8.0f);
    int16_t by = py + (int16_t)(autAimDy * 8.0f);
    canvas.drawLine(px, py + 1, bx, by, AUT_COL_AMBER);
  }

  // Player laser bolts
  for (uint8_t i = 0; i < AUT_MAX_PBULLETS; i++) {
    if (!autPBullets[i].active) continue;
    int16_t bx = (int16_t)autPBullets[i].x;
    int16_t by = (int16_t)autPBullets[i].y;
    canvas.fillCircle(bx, by, 2, AUT_COL_AMBER);
    canvas.drawPixel(bx, by, AUT_COL_WHITE);
  }

  // Enemy plasma bolts
  for (uint8_t i = 0; i < AUT_MAX_EBULLETS; i++) {
    if (!autEBullets[i].active) continue;
    int16_t bx = (int16_t)autEBullets[i].x;
    int16_t by = (int16_t)autEBullets[i].y;
    canvas.fillCircle(bx, by, 2, AUT_COL_DANGER);
  }

  // Bottom control bar (y = 190..236): [<] [^] [v] [>] [FIRE] [II]
  const int16_t btnY = 191;
  const int16_t btnH = 44;
  struct AutBtn { int16_t x; int16_t w; const char* lbl; uint16_t col; };
  AutBtn btns[6] = {
    { 6,   32, "<",    AUT_COL_BRIGHT },
    { 40,  32, "^",    AUT_COL_BRIGHT },
    { 74,  32, "v",    AUT_COL_BRIGHT },
    { 108, 32, ">",    AUT_COL_BRIGHT },
    { 143, 56, "FIRE", AUT_COL_AMBER  },
    { 202, 32, autPaused ? ">" : "II", AUT_COL_MID }
  };
  for (uint8_t i = 0; i < 6; i++) {
    canvas.fillRoundRect(btns[i].x, btnY, btns[i].w, btnH, 6, AUT_COL_PANEL);
    canvas.drawRoundRect(btns[i].x, btnY, btns[i].w, btnH, 6, btns[i].col);
    canvas.setTextColor(btns[i].col, AUT_COL_PANEL);
    canvas.drawString(btns[i].lbl, btns[i].x + btns[i].w / 2, btnY + btnH / 2);
  }

  // Pause overlay
  if (autPaused && !autGameOver) {
    canvas.fillRoundRect(46, 92, 148, 48, 8, AUT_COL_PANEL);
    canvas.drawRoundRect(46, 92, 148, 48, 8, AUT_COL_BRIGHT);
    canvas.setTextColor(AUT_COL_BRIGHT, AUT_COL_PANEL);
    canvas.drawString("AUTOMATRON PAUSED", 120, 108);
    canvas.setTextColor(AUT_COL_AMBER, AUT_COL_PANEL);
    canvas.drawString("TAP FIELD TO RESUME", 120, 126);
  }

  // Game Over overlay
  if (autGameOver) {
    canvas.fillRoundRect(34, 68, 172, 108, 8, AUT_COL_PANEL);
    canvas.drawRoundRect(34, 68, 172, 108, 8, AUT_COL_DANGER);
    canvas.setTextColor(AUT_COL_DANGER, AUT_COL_PANEL);
    canvas.drawString("ROBOTS OVERRUN!", 120, 84);
    char b1[32], b2[32];
    snprintf(b1, sizeof(b1), "SCORE: %lu  W:%u", (unsigned long)autScore, (unsigned)autWave);
    snprintf(b2, sizeof(b2), "BEST: %lu  SAVED:%u", (unsigned long)autBestScore, (unsigned)autRescued);
    canvas.setTextColor(AUT_COL_BRIGHT, AUT_COL_PANEL);
    canvas.drawString(b1, 120, 104);
    canvas.setTextColor(AUT_COL_AMBER, AUT_COL_PANEL);
    canvas.drawString(b2, 120, 120);
    canvas.fillRoundRect(56, 136, 128, 30, 6, AUT_COL_BG);
    canvas.drawRoundRect(56, 136, 128, 30, 6, AUT_COL_BRIGHT);
    canvas.setTextColor(AUT_COL_BRIGHT, AUT_COL_BG);
    canvas.drawString("PLAY AGAIN", 120, 151);
  }
}

void updateAutomatron() {
  unsigned long now = millis();
  if (now - autLastTickMs < AUT_TICK_MS) return;
  autLastTickMs = now;
  autTickCount++;

  if (autShotCd > 0) autShotCd--;
  if (autInvulnTicks > 0) autInvulnTicks--;
  if (autOverdriveTicks > 0) autOverdriveTicks--;
  if (autHitFlash > 0) autHitFlash--;

  // 1. Update player laser bolts
  for (uint8_t i = 0; i < AUT_MAX_PBULLETS; i++) {
    if (!autPBullets[i].active) continue;
    autPBullets[i].x += autPBullets[i].vx;
    autPBullets[i].y += autPBullets[i].vy;
    if (autPBullets[i].x < AUT_FIELD_X + 2 || autPBullets[i].x > AUT_FIELD_X + AUT_FIELD_W - 2 ||
        autPBullets[i].y < AUT_FIELD_Y + 2 || autPBullets[i].y > AUT_FIELD_Y + AUT_FIELD_H - 2) {
      autPBullets[i].active = false;
      continue;
    }
    for (uint8_t e = 0; e < AUT_MAX_ENEMIES; e++) {
      if (!autEnemies[e].active) continue;
      float dx = autPBullets[i].x - autEnemies[e].x;
      float dy = autPBullets[i].y - autEnemies[e].y;
      if (dx * dx + dy * dy <= 81.0f) {
        autPBullets[i].active = false;
        if (autEnemies[e].hp > 1) {
          autEnemies[e].hp--;
          playGameSfx(SFX_AUT_HIT);
        } else {
          autEnemies[e].active = false;
          uint32_t pts = (autEnemies[e].type == 2) ? 150UL : ((autEnemies[e].type == 1) ? 75UL : 50UL);
          autScore += pts;
          if (autScore > autBestScore) autBestScore = autScore;
          playGameSfx(SFX_AUT_HIT);
        }
        break;
      }
    }
  }

  // 2. Check wave cleared
  if (autCountActiveEnemies() == 0) {
    autScore += 150UL * (uint32_t)autWave;
    if (autScore > autBestScore) autBestScore = autScore;
    autWave++;
    if ((autWave % 2 == 0) && autLives < 3) autLives++;
    autLoadWave(autWave);
    playGameSfx(SFX_AUT_WAVE);
    renderCurrentScreen();
    return;
  }

  // 3. Update stranded humans & check player rescue
  for (uint8_t i = 0; i < AUT_MAX_HUMANS; i++) {
    if (!autHumans[i].active) continue;
    autHumans[i].x += autHumans[i].vx;
    autHumans[i].y += autHumans[i].vy;
    if (autHumans[i].x < AUT_MIN_X + 4.0f || autHumans[i].x > AUT_MAX_X - 4.0f) {
      autHumans[i].vx = -autHumans[i].vx;
    }
    if (autHumans[i].y < AUT_MIN_Y + 4.0f || autHumans[i].y > AUT_MAX_Y - 4.0f) {
      autHumans[i].vy = -autHumans[i].vy;
    }
    float dx = autHumans[i].x - autPlayerX;
    float dy = autHumans[i].y - autPlayerY;
    if (dx * dx + dy * dy <= 144.0f) {
      autHumans[i].active = false;
      autRescued++;
      autScore += 200UL;
      if (autScore > autBestScore) autBestScore = autScore;
      autOverdriveTicks = 85;
      playGameSfx(SFX_AUT_RESCUE);
    }
  }

  // 4. Update hostile robots (3 distinct AI movement policies)
  float speedMul = 1.0f + (float)(autWave - 1) * 0.08f;
  if (speedMul > 1.75f) speedMul = 1.75f;

  for (uint8_t i = 0; i < AUT_MAX_ENEMIES; i++) {
    if (!autEnemies[i].active) continue;
    AutEnemy& e = autEnemies[i];
    float dx = autPlayerX - e.x;
    float dy = autPlayerY - e.y;
    float dist = sqrtf(dx * dx + dy * dy);
    if (dist < 0.5f) dist = 0.5f;
    float nx = dx / dist;
    float ny = dy / dist;

    if (e.type == 0) {
      // Protectron: steady pursuit
      e.x += nx * 0.92f * speedMul;
      e.y += ny * 0.92f * speedMul;
    } else if (e.type == 1) {
      // Eyebot: tangential flanker/orbiter + telegraphed ranged plasma shot
      float tx = -ny;
      float ty = nx;
      float radial = (dist > 56.0f) ? 0.55f : ((dist < 34.0f) ? -0.45f : 0.0f);
      e.x += (nx * radial + tx * 0.95f) * speedMul;
      e.y += (ny * radial + ty * 0.95f) * speedMul;
      if (e.telegraph > 0) {
        e.telegraph--;
        if (e.telegraph == 0) {
          autSpawnEnemyBolt(e.x, e.y);
          e.actionCd = 42;
        }
      } else if (e.actionCd > 0) {
        e.actionCd--;
      } else {
        e.telegraph = 10;
      }
    } else {
      // Assaultron: stalks then telegraphs a fast line-of-sight charge
      if (e.telegraph > 0) {
        e.telegraph--;
        if (e.telegraph == 0) {
          e.vx = nx * 3.1f * speedMul;
          e.vy = ny * 3.1f * speedMul;
          e.actionCd = 16; // dash duration
        }
      } else if (e.actionCd > 0 && (fabsf(e.vx) > 0.1f || fabsf(e.vy) > 0.1f)) {
        e.x += e.vx;
        e.y += e.vy;
        e.actionCd--;
        if (e.actionCd == 0) {
          e.vx = 0.0f;
          e.vy = 0.0f;
          e.actionCd = 34;
        }
      } else {
        e.x += nx * 0.85f * speedMul;
        e.y += ny * 0.85f * speedMul;
        if (e.actionCd > 0) {
          e.actionCd--;
        } else {
          e.telegraph = 12;
        }
      }
    }

    if (e.x < AUT_MIN_X) e.x = AUT_MIN_X;
    if (e.x > AUT_MAX_X) e.x = AUT_MAX_X;
    if (e.y < AUT_MIN_Y) e.y = AUT_MIN_Y;
    if (e.y > AUT_MAX_Y) e.y = AUT_MAX_Y;

    float pdx = e.x - autPlayerX;
    float pdy = e.y - autPlayerY;
    if (pdx * pdx + pdy * pdy <= 100.0f) {
      autDamagePlayer();
    }
  }

  // 5. Update enemy plasma bolts
  for (uint8_t i = 0; i < AUT_MAX_EBULLETS; i++) {
    if (!autEBullets[i].active) continue;
    autEBullets[i].x += autEBullets[i].vx;
    autEBullets[i].y += autEBullets[i].vy;
    if (autEBullets[i].x < AUT_FIELD_X + 2 || autEBullets[i].x > AUT_FIELD_X + AUT_FIELD_W - 2 ||
        autEBullets[i].y < AUT_FIELD_Y + 2 || autEBullets[i].y > AUT_FIELD_Y + AUT_FIELD_H - 2) {
      autEBullets[i].active = false;
      continue;
    }
    float pdx = autEBullets[i].x - autPlayerX;
    float pdy = autEBullets[i].y - autPlayerY;
    if (pdx * pdx + pdy * pdy <= 81.0f) {
      autEBullets[i].active = false;
      autDamagePlayer();
    }
  }

  renderCurrentScreen();
}

void handleAutomatronScreenTap(int16_t x, int16_t y) {
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  if (x >= 194 && y <= 34) {
    automatronResetGame();
    renderCurrentScreen();
    return;
  }
  if (autGameOver) {
    if (x >= 50 && x <= 190 && y >= 130 && y <= 178) {
      automatronResetGame();
      renderCurrentScreen();
    }
    return;
  }
  if (y >= AUT_FIELD_Y && y <= AUT_FIELD_Y + AUT_FIELD_H) {
    if (autPaused) {
      autPaused = false;
      autLastTickMs = millis();
      renderCurrentScreen();
      return;
    }
    // Tap inside arena fires laser toward tapped point and steps subtly toward it
    float dx = (float)x - autPlayerX;
    float dy = (float)y - autPlayerY;
    autFireBulletToward(dx, dy);
    renderCurrentScreen();
    return;
  }
  if (y >= 190) {
    if (x < 39) {
      autPaused = false;
      autMovePlayer(-14.0f, 0.0f);
    } else if (x < 73) {
      autPaused = false;
      autMovePlayer(0.0f, -14.0f);
    } else if (x < 107) {
      autPaused = false;
      autMovePlayer(0.0f, 14.0f);
    } else if (x < 142) {
      autPaused = false;
      autMovePlayer(14.0f, 0.0f);
    } else if (x < 200) {
      autPaused = false;
      autFireAutoAim();
    } else {
      autPaused = !autPaused;
      autLastTickMs = millis();
    }
    renderCurrentScreen();
  }
}
