#ifndef APP_ARKANOID_H
#define APP_ARKANOID_H

// ============================================================================
// ARKANOID MODULE (8x5 BRICK WALL, VAUS PADDLE, POWER-UPS, SCORE & TOUCH UI)
// Modeled after app_tetris.h for LILYGO T-Watch S3 Plus (240x240)
// ============================================================================

#define ARK_BRICK_ROWS   5
#define ARK_BRICK_COLS   8
#define ARK_FIELD_X      6
#define ARK_FIELD_Y      50
#define ARK_FIELD_W      228
#define ARK_FIELD_H      140
#define ARK_PADDLE_Y     179
#define ARK_PADDLE_H     7
#define ARK_TICK_MS      32UL

// Capsule power-up types
#define ARK_CAP_NONE     0
#define ARK_CAP_EXPAND   1
#define ARK_CAP_SLOW     2
#define ARK_CAP_BONUS    3

static const uint16_t ARK_ROW_COLORS[ARK_BRICK_ROWS] = {
  0xBDF7, // Row 0: Silver armor (2 HP)
  0xF800, // Row 1: Red
  0xFD20, // Row 2: Orange
  0x07E0, // Row 3: Green
  0x07FF  // Row 4: Cyan
};

static const uint16_t ARK_ROW_PTS[ARK_BRICK_ROWS] = { 50, 40, 30, 20, 10 };

static uint8_t  arkBricks[ARK_BRICK_ROWS][ARK_BRICK_COLS];
static uint16_t arkBricksLeft = 0;
static float    arkPaddleX = 120.0f;
static float    arkPaddleW = 46.0f;
static float    arkBallX = 120.0f;
static float    arkBallY = 172.0f;
static float    arkBallVx = 2.4f;
static float    arkBallVy = -2.8f;
static bool     arkBallLaunched = false;
static uint8_t  arkCapType = ARK_CAP_NONE;
static float    arkCapX = 0.0f;
static float    arkCapY = 0.0f;
static uint16_t arkExpandTicks = 0;
static uint32_t arkScore = 0;
static uint32_t arkBestScore = 0;
static uint8_t  arkLevel = 1;
static uint8_t  arkLives = 3;
static bool     arkPaused = false;
static bool     arkGameOver = false;
static uint32_t lastArkTickMs = 0;

static void arkanoidResetBallOnPaddle() {
  arkBallLaunched = false;
  arkBallX = arkPaddleX;
  arkBallY = (float)(ARK_PADDLE_Y - 5);
  float spd = 2.5f + (float)(arkLevel - 1) * 0.28f;
  if (spd > 4.2f) spd = 4.2f;
  arkBallVx = ((esp_random() & 1) == 0) ? (spd * 0.72f) : (-spd * 0.72f);
  arkBallVy = -spd;
}

static void arkanoidLoadLevel(uint8_t lvl) {
  arkBricksLeft = 0;
  uint8_t pattern = (uint8_t)((lvl - 1) % 3);
  for (int8_t r = 0; r < ARK_BRICK_ROWS; r++) {
    for (int8_t c = 0; c < ARK_BRICK_COLS; c++) {
      uint8_t hp = 0;
      if (pattern == 0) {
        // Classic full brick wall
        hp = (r == 0) ? 2 : 1;
      } else if (pattern == 1) {
        // V-chevron fortress
        bool keep = (r == 0) || (abs(c - 3) <= (4 - r)) || (abs(c - 4) <= (4 - r));
        if (keep) hp = (r <= 1) ? 2 : 1;
      } else {
        // Twin towers + armor cap
        bool keep = (r == 0) || ((r + c) % 2 == 0) || (c == 0 || c == 7);
        if (keep) hp = (r == 0 || c == 0 || c == 7) ? 2 : 1;
      }
      arkBricks[r][c] = hp;
      if (hp > 0) arkBricksLeft++;
    }
  }
  arkPaddleX = (float)(ARK_FIELD_X + ARK_FIELD_W / 2);
  arkPaddleW = 46.0f;
  arkExpandTicks = 0;
  arkCapType = ARK_CAP_NONE;
  arkanoidResetBallOnPaddle();
}

void arkanoidResetGame() {
  arkScore = 0;
  arkLevel = 1;
  arkLives = 3;
  arkPaused = false;
  arkGameOver = false;
  arkanoidLoadLevel(1);
  lastArkTickMs = millis();
}

static void arkanoidClampPaddle() {
  float halfW = arkPaddleW * 0.5f;
  float minX = (float)ARK_FIELD_X + halfW + 2.0f;
  float maxX = (float)(ARK_FIELD_X + ARK_FIELD_W) - halfW - 2.0f;
  if (arkPaddleX < minX) arkPaddleX = minX;
  if (arkPaddleX > maxX) arkPaddleX = maxX;
  if (!arkBallLaunched) {
    arkBallX = arkPaddleX;
  }
}

static void arkanoidMovePaddle(float dx) {
  if (arkPaused || arkGameOver) return;
  arkPaddleX += dx;
  arkanoidClampPaddle();
  if (!arkBallLaunched) {
    arkBallLaunched = true;
    playGameSfx(SFX_ARK_PADDLE);
  }
}

static void arkanoidSpawnCapsule(float bx, float by) {
  if (arkCapType != ARK_CAP_NONE) return;
  uint32_t roll = esp_random() % 100;
  if (roll < 24) {
    arkCapX = bx;
    arkCapY = by;
    if (roll < 10) arkCapType = ARK_CAP_EXPAND;
    else if (roll < 17) arkCapType = ARK_CAP_SLOW;
    else arkCapType = ARK_CAP_BONUS;
  }
}

static void arkanoidStepPhysics() {
  if (arkPaused || arkGameOver) return;

  // Tick paddle expand timer
  if (arkExpandTicks > 0) {
    arkExpandTicks--;
    if (arkExpandTicks == 0) {
      arkPaddleW = 46.0f;
      arkanoidClampPaddle();
    }
  }

  // Update falling power-up capsule
  if (arkCapType != ARK_CAP_NONE) {
    arkCapY += 2.2f;
    float halfW = arkPaddleW * 0.5f;
    if (arkCapY >= (float)(ARK_PADDLE_Y - 4) && arkCapY <= (float)(ARK_PADDLE_Y + ARK_PADDLE_H + 3) &&
        arkCapX >= (arkPaddleX - halfW - 5.0f) && arkCapX <= (arkPaddleX + halfW + 5.0f)) {
      if (arkCapType == ARK_CAP_EXPAND) {
        arkPaddleW = 66.0f;
        arkExpandTicks = 280;
        arkanoidClampPaddle();
      } else if (arkCapType == ARK_CAP_SLOW) {
        arkBallVx *= 0.80f;
        arkBallVy *= 0.80f;
        if (fabsf(arkBallVy) < 1.8f) arkBallVy = (arkBallVy < 0.0f) ? -1.8f : 1.8f;
      } else if (arkCapType == ARK_CAP_BONUS) {
        arkScore += 100UL;
        if (arkScore > arkBestScore) arkBestScore = arkScore;
      }
      playGameSfx(SFX_ARK_POWERUP);
      arkCapType = ARK_CAP_NONE;
    } else if (arkCapY > (float)(ARK_FIELD_Y + ARK_FIELD_H)) {
      arkCapType = ARK_CAP_NONE;
    }
  }

  if (!arkBallLaunched) {
    arkBallX = arkPaddleX;
    arkBallY = (float)(ARK_PADDLE_Y - 5);
    return;
  }

  // 2 physics substeps per frame to avoid tunneling
  const float ballR = 3.5f;
  const int16_t brickX0 = ARK_FIELD_X + 6;
  const int16_t brickY0 = ARK_FIELD_Y + 8;
  const int16_t brickW = 26;
  const int16_t brickH = 10;
  const int16_t brickGap = 1;

  for (uint8_t step = 0; step < 2; step++) {
    arkBallX += arkBallVx * 0.5f;
    arkBallY += arkBallVy * 0.5f;

    // Left / Right arena walls
    float leftLim = (float)ARK_FIELD_X + ballR + 1.0f;
    float rightLim = (float)(ARK_FIELD_X + ARK_FIELD_W) - ballR - 1.0f;
    if (arkBallX < leftLim) {
      arkBallX = leftLim;
      arkBallVx = fabsf(arkBallVx);
      playGameSfx(SFX_ARK_WALL);
    } else if (arkBallX > rightLim) {
      arkBallX = rightLim;
      arkBallVx = -fabsf(arkBallVx);
      playGameSfx(SFX_ARK_WALL);
    }

    // Top arena wall
    float topLim = (float)ARK_FIELD_Y + ballR + 1.0f;
    if (arkBallY < topLim) {
      arkBallY = topLim;
      arkBallVy = fabsf(arkBallVy);
      playGameSfx(SFX_ARK_WALL);
    }

    // Paddle bounce
    float halfW = arkPaddleW * 0.5f;
    if (arkBallVy > 0.0f &&
        arkBallY + ballR >= (float)ARK_PADDLE_Y &&
        arkBallY - ballR <= (float)(ARK_PADDLE_Y + ARK_PADDLE_H) &&
        arkBallX >= (arkPaddleX - halfW - ballR) &&
        arkBallX <= (arkPaddleX + halfW + ballR)) {
      float rel = (arkBallX - arkPaddleX) / (halfW + 1.0f);
      if (rel < -1.0f) rel = -1.0f;
      if (rel > 1.0f) rel = 1.0f;
      float spd = sqrtf(arkBallVx * arkBallVx + arkBallVy * arkBallVy);
      if (spd < 2.6f) spd = 2.6f;
      if (spd > 4.8f) spd = 4.8f;
      arkBallVx = rel * spd * 0.88f;
      float vyMag = sqrtf(fmaxf(1.5f, spd * spd - arkBallVx * arkBallVx));
      arkBallVy = -vyMag;
      arkBallY = (float)ARK_PADDLE_Y - ballR - 0.5f;
      playGameSfx(SFX_ARK_PADDLE);
    }

    // Brick collisions
    bool hitBrick = false;
    for (int8_t r = 0; r < ARK_BRICK_ROWS && !hitBrick; r++) {
      for (int8_t c = 0; c < ARK_BRICK_COLS && !hitBrick; c++) {
        if (arkBricks[r][c] == 0) continue;
        float bx0 = (float)(brickX0 + c * (brickW + brickGap));
        float by0 = (float)(brickY0 + r * (brickH + brickGap));
        float bx1 = bx0 + (float)brickW;
        float by1 = by0 + (float)brickH;

        float closestX = fmaxf(bx0, fminf(arkBallX, bx1));
        float closestY = fmaxf(by0, fminf(arkBallY, by1));
        float dx = arkBallX - closestX;
        float dy = arkBallY - closestY;
        if (dx * dx + dy * dy <= ballR * ballR) {
          if (fabsf(dx) > fabsf(dy)) {
            arkBallVx = -arkBallVx;
          } else {
            arkBallVy = -arkBallVy;
          }
          arkBricks[r][c]--;
          if (arkBricks[r][c] == 0) {
            if (arkBricksLeft > 0) arkBricksLeft--;
            arkScore += (uint32_t)ARK_ROW_PTS[r] * (uint32_t)arkLevel;
            arkanoidSpawnCapsule((bx0 + bx1) * 0.5f, (by0 + by1) * 0.5f);
          } else {
            arkScore += 15UL;
          }
          if (arkScore > arkBestScore) arkBestScore = arkScore;
          playGameSfx(SFX_ARK_BRICK);
          hitBrick = true;
        }
      }
    }

    // Level cleared?
    if (arkBricksLeft == 0) {
      arkScore += 250UL * (uint32_t)arkLevel;
      if (arkScore > arkBestScore) arkBestScore = arkScore;
      if (arkLevel < 99) arkLevel++;
      playGameSfx(SFX_ARK_WIN);
      arkanoidLoadLevel(arkLevel);
      return;
    }

    // Missed bottom edge
    if (arkBallY - ballR > (float)(ARK_FIELD_Y + ARK_FIELD_H)) {
      playGameSfx(SFX_ARK_LIFE_LOST);
      if (arkLives > 1) {
        arkLives--;
        arkPaddleW = 46.0f;
        arkExpandTicks = 0;
        arkCapType = ARK_CAP_NONE;
        arkanoidResetBallOnPaddle();
      } else {
        arkLives = 0;
        arkGameOver = true;
      }
      return;
    }
  }
}

void updateArkanoidGame() {
  if (arkPaused || arkGameOver) return;
  uint32_t now = millis();
  if (now - lastArkTickMs >= ARK_TICK_MS) {
    lastArkTickMs = now;
    arkanoidStepPhysics();
    renderCurrentScreen();
  }
}

void drawArkanoidScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button (exact Tetris coordinates)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST", 217, 15);

  // Compact HUD strip (y=30..47)
  canvas.fillRoundRect(ARK_FIELD_X, 30, ARK_FIELD_W, 17, 4, COLOR_HEX_FILL);
  canvas.drawRoundRect(ARK_FIELD_X, 30, ARK_FIELD_W, 17, 4, arkPaused ? COLOR_WARN : COLOR_HEX_BORDER);
  canvas.setFont(&fonts::Font0);
  char hudBuf[24];
  canvas.setTextDatum(middle_left);
  snprintf(hudBuf, sizeof(hudBuf), "SC:%lu", (unsigned long)arkScore);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 12, 39);

  canvas.setTextDatum(middle_center);
  snprintf(hudBuf, sizeof(hudBuf), "LV:%u", (unsigned)arkLevel);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(hudBuf, 114, 39);

  // Lives indicator balls + status
  for (uint8_t l = 0; l < 3; l++) {
    int16_t lx = 152 + l * 10;
    if (l < arkLives) {
      canvas.fillCircle(lx, 39, 3, COLOR_GREEN);
    } else {
      canvas.drawCircle(lx, 39, 3, COLOR_HEX_BORDER);
    }
  }
  canvas.setTextDatum(middle_right);
  if (arkPaused) {
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("PAUSE", 230, 39);
  } else if (!arkBallLaunched) {
    canvas.setTextColor(0xFFE0, COLOR_HEX_FILL);
    canvas.drawString("READY", 230, 39);
  } else {
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString("PLAY", 230, 39);
  }

  // Playing field (x=6..234, y=50..190)
  canvas.fillRect(ARK_FIELD_X, ARK_FIELD_Y, ARK_FIELD_W, ARK_FIELD_H, 0x0000);
  canvas.drawRect(ARK_FIELD_X - 1, ARK_FIELD_Y - 1, ARK_FIELD_W + 2, ARK_FIELD_H + 2, COLOR_HEX_BORDER);

  // Subtle metallic grid backdrop
  for (int16_t gx = ARK_FIELD_X + 28; gx < ARK_FIELD_X + ARK_FIELD_W; gx += 28) {
    canvas.drawFastVLine(gx, ARK_FIELD_Y + 1, ARK_FIELD_H - 2, 0x0842);
  }
  for (int16_t gy = ARK_FIELD_Y + 24; gy < ARK_FIELD_Y + ARK_FIELD_H; gy += 24) {
    canvas.drawFastHLine(ARK_FIELD_X + 1, gy, ARK_FIELD_W - 2, 0x0842);
  }

  // Bricks (8x5)
  const int16_t brickX0 = ARK_FIELD_X + 6;
  const int16_t brickY0 = ARK_FIELD_Y + 8;
  const int16_t brickW = 26;
  const int16_t brickH = 10;
  const int16_t brickGap = 1;
  for (int8_t r = 0; r < ARK_BRICK_ROWS; r++) {
    for (int8_t c = 0; c < ARK_BRICK_COLS; c++) {
      uint8_t hp = arkBricks[r][c];
      if (hp == 0) continue;
      int16_t bx = brickX0 + c * (brickW + brickGap);
      int16_t by = brickY0 + r * (brickH + brickGap);
      uint16_t col = ARK_ROW_COLORS[r];
      canvas.fillRect(bx, by, brickW, brickH, col);
      canvas.drawFastHLine(bx, by, brickW, 0xFFFF);
      canvas.drawFastHLine(bx, by + brickH - 1, brickW, 0x2104);
      canvas.drawFastVLine(bx + brickW - 1, by, brickH, 0x2104);
      if (r == 0 && hp == 1) {
        // Cracked silver armor indicator
        canvas.drawLine(bx + 6, by + 2, bx + 13, by + 7, 0x0000);
        canvas.drawLine(bx + 13, by + 7, bx + 20, by + 3, 0x0000);
      }
    }
  }

  // Falling power-up capsule
  if (arkCapType != ARK_CAP_NONE) {
    int16_t cx = (int16_t)arkCapX;
    int16_t cy = (int16_t)arkCapY;
    uint16_t capCol = (arkCapType == ARK_CAP_EXPAND) ? 0x07FF : ((arkCapType == ARK_CAP_SLOW) ? 0x07E0 : 0xFFE0);
    const char* capLbl = (arkCapType == ARK_CAP_EXPAND) ? "E" : ((arkCapType == ARK_CAP_SLOW) ? "S" : "+");
    canvas.fillRoundRect(cx - 8, cy - 4, 16, 9, 4, capCol);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0x0000, capCol);
    canvas.drawString(capLbl, cx, cy);
  }

  // Vaus Paddle
  int16_t pw = (int16_t)arkPaddleW;
  int16_t px = (int16_t)(arkPaddleX - arkPaddleW * 0.5f);
  canvas.fillRoundRect(px, ARK_PADDLE_Y, pw, ARK_PADDLE_H, 3, 0xCE79);
  canvas.fillRoundRect(px, ARK_PADDLE_Y, 6, ARK_PADDLE_H, 2, 0xF800);
  canvas.fillRoundRect(px + pw - 6, ARK_PADDLE_Y, 6, ARK_PADDLE_H, 2, 0xF800);
  canvas.drawFastHLine(px + 6, ARK_PADDLE_Y + 1, pw - 12, 0xFFFF);
  if (arkExpandTicks > 0) {
    canvas.drawRoundRect(px - 1, ARK_PADDLE_Y - 1, pw + 2, ARK_PADDLE_H + 2, 3, 0x07FF);
  }

  // Energy Ball
  int16_t ballIx = (int16_t)arkBallX;
  int16_t ballIy = (int16_t)arkBallY;
  canvas.fillCircle(ballIx, ballIy, 4, 0xFFFF);
  canvas.fillCircle(ballIx - 1, ballIy - 1, 2, 0x07FF);

  // Tap prompt when docked
  if (!arkBallLaunched && !arkGameOver && !arkPaused) {
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, 0x0000);
    canvas.drawString("TAP TO LAUNCH", 120, 152);
  }

  // Bottom 5 control buttons (y=196..236): <<, <, >, >>, Pause
  const int16_t btnY = 196;
  const int16_t btnH = 40;
  for (uint8_t b = 0; b < 5; b++) {
    int16_t bxBtn = 4 + b * 47;
    int16_t bwBtn = 44;
    bool isPauseActive = (b == 4 && arkPaused);
    uint16_t bgCol = isPauseActive ? COLOR_WARN : COLOR_HEX_FILL;
    uint16_t bdCol = isPauseActive ? COLOR_WARN : COLOR_HEX_BORDER;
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
      canvas.fillTriangle(cx + 7, cy, cx - 6, cy - 8, cx - 6, cy + 8, fgCol);
    } else if (b == 3) {
      canvas.fillTriangle(cx + 10, cy, cx + 1, cy - 7, cx + 1, cy + 7, COLOR_ACCENT);
      canvas.fillTriangle(cx, cy, cx - 9, cy - 7, cx - 9, cy + 7, COLOR_ACCENT);
    } else {
      if (arkPaused) {
        canvas.fillTriangle(cx + 7, cy, cx - 5, cy - 7, cx - 5, cy + 7, fgCol);
      } else {
        canvas.fillRect(cx - 6, cy - 7, 4, 14, fgCol);
        canvas.fillRect(cx + 2, cy - 7, 4, 14, fgCol);
      }
    }
  }

  // Game Over modal dialog (exact Tetris pattern)
  if (arkGameOver) {
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, COLOR_RED);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(COLOR_RED, COLOR_TOPBAR);
    canvas.drawString("Game over", 120, 86);
    char goBuf[28];
    snprintf(goBuf, sizeof(goBuf), "Score: %lu", (unsigned long)arkScore);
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

void handleArkanoidScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right Restart button
  if (x >= 194 && y <= 34) {
    arkanoidResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over dialog OK button
  if (arkGameOver) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      arkanoidResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Bottom 5 buttons (y >= 192): <<, <, >, >>, Pause
  if (y >= 192) {
    if (x < 48) {
      arkanoidMovePaddle(-26.0f);
    } else if (x < 96) {
      arkanoidMovePaddle(-13.0f);
    } else if (x < 144) {
      arkanoidMovePaddle(13.0f);
    } else if (x < 192) {
      arkanoidMovePaddle(26.0f);
    } else {
      arkPaused = !arkPaused;
      lastArkTickMs = millis();
    }
    renderCurrentScreen();
    return;
  }
  // Tapping directly on the playing field moves paddle to x and launches ball
  if (y >= ARK_FIELD_Y && y < 192 && !arkPaused) {
    arkPaddleX = (float)x;
    arkanoidClampPaddle();
    if (!arkBallLaunched) {
      arkBallLaunched = true;
      playGameSfx(SFX_ARK_PADDLE);
      lastArkTickMs = millis();
    }
    renderCurrentScreen();
  }
}

#endif // APP_ARKANOID_H
