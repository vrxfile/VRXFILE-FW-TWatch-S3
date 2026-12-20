#ifndef APP_CHECKERS_H
#define APP_CHECKERS_H

// ============================================================================
// CHECKERS MODULE (8x8 DRAUGHTS, MANDATORY JUMPS, MULTI-JUMP, KINGS, AI / 2P)
// ============================================================================

// Piece encoding in checkersBoard[row][col] (dark playable squares: (row + col) % 2 == 1):
//  0 = empty
//  +1 = White man (moves up: row-1), +2 = White king (moves all 4 diagonals)
//  -1 = Black man (moves down: row+1), -2 = Black king (moves all 4 diagonals)

static const uint8_t CHECKERS_STATUS_PLAYING    = 0;
static const uint8_t CHECKERS_STATUS_WHITE_WINS = 1;
static const uint8_t CHECKERS_STATUS_BLACK_WINS = 2;

struct CheckersMove {
  int8_t fr;
  int8_t fc;
  int8_t tr;
  int8_t tc;
  int8_t capR;
  int8_t capC;
  bool   isCapture;
};

int8_t   checkersBoard[8][8];
bool     checkersWhiteTurn   = true;
bool     checkersVsAi        = true;
bool     checkersAiPending   = false;
uint32_t checkersAiStartMs   = 0;
int8_t   checkersSelR        = -1;
int8_t   checkersSelC        = -1;
bool     checkersChainActive = false;
int8_t   checkersLastFromR   = -1;
int8_t   checkersLastFromC   = -1;
int8_t   checkersLastToR     = -1;
int8_t   checkersLastToC     = -1;
uint16_t checkersMoveCount   = 0;
uint8_t  checkersStatus      = CHECKERS_STATUS_PLAYING;

static inline bool checkersInBounds(int8_t r, int8_t c) {
  return (r >= 0 && r < 8 && c >= 0 && c < 8);
}

int16_t checkersGenCapturesForPiece(
  const int8_t b[8][8],
  int8_t r,
  int8_t c,
  CheckersMove *out,
  int16_t maxOut
) {
  int8_t p = b[r][c];
  if (p == 0) return 0;
  bool white = (p > 0);
  bool isKing = (p == 2 || p == -2);
  int16_t count = 0;

  static const int8_t DR[4] = {-1, -1, 1, 1};
  static const int8_t DC[4] = {-1, 1, -1, 1};

  for (uint8_t d = 0; d < 4; d++) {
    if (!isKing) {
      if (white && DR[d] > 0) continue;
      if (!white && DR[d] < 0) continue;
    }
    int8_t mr = (int8_t)(r + DR[d]);
    int8_t mc = (int8_t)(c + DC[d]);
    int8_t lr = (int8_t)(r + DR[d] * 2);
    int8_t lc = (int8_t)(c + DC[d] * 2);
    if (!checkersInBounds(lr, lc)) continue;
    int8_t mid = b[mr][mc];
    bool isEnemy = white ? (mid < 0) : (mid > 0);
    if (isEnemy && b[lr][lc] == 0) {
      if (count < maxOut) {
        out[count++] = {r, c, lr, lc, mr, mc, true};
      }
    }
  }
  return count;
}

int16_t checkersGenLegalMoves(
  const int8_t b[8][8],
  bool white,
  int8_t chainR,
  int8_t chainC,
  CheckersMove *out,
  int16_t maxOut
) {
  int16_t capCount = 0;

  // Multi-jump chain locks moves to the chaining piece's captures only
  if (chainR >= 0 && chainC >= 0) {
    return checkersGenCapturesForPiece(b, chainR, chainC, out, maxOut);
  }

  // First scan for mandatory captures
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0) continue;
      if (white && p < 0) continue;
      if (!white && p > 0) continue;
      capCount += checkersGenCapturesForPiece(b, r, c, out + capCount, (int16_t)(maxOut - capCount));
    }
  }
  if (capCount > 0) {
    return capCount;
  }

  // Otherwise generate quiet diagonal steps
  int16_t quietCount = 0;
  static const int8_t DR[4] = {-1, -1, 1, 1};
  static const int8_t DC[4] = {-1, 1, -1, 1};

  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0) continue;
      if (white && p < 0) continue;
      if (!white && p > 0) continue;
      bool isKing = (p == 2 || p == -2);

      for (uint8_t d = 0; d < 4; d++) {
        if (!isKing) {
          if (white && DR[d] > 0) continue;
          if (!white && DR[d] < 0) continue;
        }
        int8_t tr = (int8_t)(r + DR[d]);
        int8_t tc = (int8_t)(c + DC[d]);
        if (!checkersInBounds(tr, tc)) continue;
        if (b[tr][tc] == 0 && quietCount < maxOut) {
          out[quietCount++] = {r, c, tr, tc, -1, -1, false};
        }
      }
    }
  }
  return quietCount;
}

// Returns true if the moved piece was newly promoted to King on this move
bool checkersApplyMoveRaw(int8_t b[8][8], const CheckersMove &m) {
  int8_t p = b[m.fr][m.fc];
  b[m.tr][m.tc] = p;
  b[m.fr][m.fc] = 0;
  if (m.isCapture && checkersInBounds(m.capR, m.capC)) {
    b[m.capR][m.capC] = 0;
  }
  if (p == 1 && m.tr == 0) {
    b[m.tr][m.tc] = 2;
    return true;
  }
  if (p == -1 && m.tr == 7) {
    b[m.tr][m.tc] = -2;
    return true;
  }
  return false;
}

int32_t checkersEvaluateBoard(const int8_t b[8][8]) {
  int32_t score = 0;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0) continue;
      int32_t centerBonus = (c >= 2 && c <= 5 && r >= 2 && r <= 5) ? 10 : 0;
      if (p == 1) {
        int32_t adv = (int32_t)(7 - r) * 6;
        int32_t back = (r == 7) ? 12 : 0;
        score += 100 + adv + back + centerBonus;
      } else if (p == 2) {
        score += 185 + centerBonus;
      } else if (p == -1) {
        int32_t adv = (int32_t)r * 6;
        int32_t back = (r == 0) ? 12 : 0;
        score -= (100 + adv + back + centerBonus);
      } else if (p == -2) {
        score -= (185 + centerBonus);
      }
    }
  }
  return score;
}

int32_t checkersMinimax(
  const int8_t b[8][8],
  uint8_t depth,
  int32_t alpha,
  int32_t beta,
  bool maximizingWhite,
  int8_t chainR,
  int8_t chainC
) {
  CheckersMove moves[64];
  int16_t n = checkersGenLegalMoves(b, maximizingWhite, chainR, chainC, moves, 64);
  if (n == 0) {
    return maximizingWhite ? (-10000 - (int32_t)depth * 40) : (10000 + (int32_t)depth * 40);
  }
  if (depth == 0) {
    return checkersEvaluateBoard(b);
  }

  if (maximizingWhite) {
    int32_t best = -20000;
    for (int16_t i = 0; i < n; i++) {
      int8_t nb[8][8];
      memcpy(nb, b, sizeof(nb));
      bool promoted = checkersApplyMoveRaw(nb, moves[i]);
      bool nextWhite = false;
      int8_t ncr = -1, ncc = -1;
      uint8_t nextDepth = (uint8_t)(depth - 1);
      if (moves[i].isCapture && !promoted) {
        CheckersMove moreCaps[8];
        if (checkersGenCapturesForPiece(nb, moves[i].tr, moves[i].tc, moreCaps, 8) > 0) {
          nextWhite = true;
          ncr = moves[i].tr;
          ncc = moves[i].tc;
          nextDepth = depth; // finish multi-jump chain without losing search ply
        }
      }
      int32_t val = checkersMinimax(nb, nextDepth, alpha, beta, nextWhite, ncr, ncc);
      if (val > best) best = val;
      if (best > alpha) alpha = best;
      if (beta <= alpha) break;
    }
    return best;
  } else {
    int32_t best = 20000;
    for (int16_t i = 0; i < n; i++) {
      int8_t nb[8][8];
      memcpy(nb, b, sizeof(nb));
      bool promoted = checkersApplyMoveRaw(nb, moves[i]);
      bool nextWhite = true;
      int8_t ncr = -1, ncc = -1;
      uint8_t nextDepth = (uint8_t)(depth - 1);
      if (moves[i].isCapture && !promoted) {
        CheckersMove moreCaps[8];
        if (checkersGenCapturesForPiece(nb, moves[i].tr, moves[i].tc, moreCaps, 8) > 0) {
          nextWhite = false;
          ncr = moves[i].tr;
          ncc = moves[i].tc;
          nextDepth = depth;
        }
      }
      int32_t val = checkersMinimax(nb, nextDepth, alpha, beta, nextWhite, ncr, ncc);
      if (val < best) best = val;
      if (best < beta) beta = best;
      if (beta <= alpha) break;
    }
    return best;
  }
}

void checkersResetGame() {
  memset(checkersBoard, 0, sizeof(checkersBoard));
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      if (((r + c) & 1) == 1) {
        if (r < 3) checkersBoard[r][c] = -1;
        else if (r > 4) checkersBoard[r][c] = 1;
      }
    }
  }
  checkersWhiteTurn   = true;
  checkersAiPending   = false;
  checkersAiStartMs   = 0;
  checkersSelR        = -1;
  checkersSelC        = -1;
  checkersChainActive = false;
  checkersLastFromR   = -1;
  checkersLastFromC   = -1;
  checkersLastToR     = -1;
  checkersLastToC     = -1;
  checkersMoveCount   = 0;
  checkersStatus      = CHECKERS_STATUS_PLAYING;
}

void checkersCommitMove(const CheckersMove &m) {
  bool promoted = checkersApplyMoveRaw(checkersBoard, m);
  checkersLastFromR = m.fr;
  checkersLastFromC = m.fc;
  checkersLastToR   = m.tr;
  checkersLastToC   = m.tc;
  checkersMoveCount++;

  // Check for follow-up jump in a multi-jump chain
  if (m.isCapture && !promoted) {
    CheckersMove moreCaps[8];
    if (checkersGenCapturesForPiece(checkersBoard, m.tr, m.tc, moreCaps, 8) > 0) {
      checkersSelR = m.tr;
      checkersSelC = m.tc;
      checkersChainActive = true;
      playGameSfx(SFX_CHK_CAPTURE);
      if (checkersVsAi && !checkersWhiteTurn) {
        checkersAiPending = true;
        checkersAiStartMs = millis();
      }
      return;
    }
  }

  checkersChainActive = false;
  checkersSelR = -1;
  checkersSelC = -1;
  checkersWhiteTurn = !checkersWhiteTurn;

  // Check if next player has any pieces & legal moves
  CheckersMove nextMoves[64];
  int16_t nextCount = checkersGenLegalMoves(checkersBoard, checkersWhiteTurn, -1, -1, nextMoves, 64);
  if (nextCount == 0) {
    checkersStatus = checkersWhiteTurn ? CHECKERS_STATUS_BLACK_WINS : CHECKERS_STATUS_WHITE_WINS;
    checkersAiPending = false;
    bool playerWon = (checkersStatus == CHECKERS_STATUS_WHITE_WINS) || !checkersVsAi;
    playGameSfx(playerWon ? SFX_CHK_WIN : SFX_CHK_LOSE);
  } else {
    checkersStatus = CHECKERS_STATUS_PLAYING;
    if (promoted) {
      playGameSfx(SFX_CHK_KING);
    } else if (m.isCapture) {
      playGameSfx(SFX_CHK_CAPTURE);
    } else {
      playGameSfx(SFX_CHK_MOVE);
    }
    if (checkersVsAi && !checkersWhiteTurn) {
      checkersAiPending = true;
      checkersAiStartMs = millis();
    } else {
      checkersAiPending = false;
    }
  }
}

void checkersPerformAiStep() {
  if (checkersStatus != CHECKERS_STATUS_PLAYING || checkersWhiteTurn || !checkersVsAi) {
    checkersAiPending = false;
    return;
  }
  int8_t cr = checkersChainActive ? checkersSelR : -1;
  int8_t cc = checkersChainActive ? checkersSelC : -1;
  CheckersMove moves[64];
  int16_t n = checkersGenLegalMoves(checkersBoard, false, cr, cc, moves, 64);
  if (n <= 0) {
    checkersAiPending = false;
    return;
  }

  int16_t bestIdx = 0;
  int32_t bestVal = 20000;
  int32_t alpha = -20000;
  int32_t beta  = 20000;

  for (int16_t i = 0; i < n; i++) {
    int8_t nb[8][8];
    memcpy(nb, checkersBoard, sizeof(nb));
    bool promoted = checkersApplyMoveRaw(nb, moves[i]);
    bool nextWhite = true;
    int8_t ncr = -1, ncc = -1;
    uint8_t depth = 2;
    if (moves[i].isCapture && !promoted) {
      CheckersMove moreCaps[8];
      if (checkersGenCapturesForPiece(nb, moves[i].tr, moves[i].tc, moreCaps, 8) > 0) {
        nextWhite = false;
        ncr = moves[i].tr;
        ncc = moves[i].tc;
        depth = 3;
      }
    }
    int32_t val = checkersMinimax(nb, depth, alpha, beta, nextWhite, ncr, ncc);
    int32_t jitter = (int32_t)((esp_random() % 7) - 3);
    int32_t scored = val + jitter;
    if (scored < bestVal) {
      bestVal = scored;
      bestIdx = i;
    }
    if (val < beta) beta = val;
  }

  checkersAiPending = false;
  checkersCommitMove(moves[bestIdx]);
}

void updateCheckersGame() {
  if (!checkersAiPending || checkersStatus != CHECKERS_STATUS_PLAYING) return;
  if (millis() - checkersAiStartMs >= 260UL) {
    checkersPerformAiStep();
    renderCurrentScreen();
  }
}

void drawCheckersPieceSprite(int8_t piece, int16_t x, int16_t y, int16_t cs) {
  if (piece == 0) return;
  bool isWhite = (piece > 0);
  bool isKing  = (piece == 2 || piece == -2);
  int16_t cx = (int16_t)(x + cs / 2);
  int16_t cy = (int16_t)(y + cs / 2);

  uint16_t bodyCol = isWhite ? 0xF7BE : 0xB8C3;
  uint16_t rimCol  = isWhite ? 0x6B6D : 0xFD60;
  uint16_t innerCol = isWhite ? 0xCE79 : 0x7842;

  // Disc shadow + body + inner bevel ring
  canvas.fillCircle(cx, (int16_t)(cy + 1), 8, 0x0841);
  canvas.fillCircle(cx, cy, 8, bodyCol);
  canvas.drawCircle(cx, cy, 8, rimCol);
  canvas.drawCircle(cx, cy, 5, innerCol);

  if (isKing) {
    // Golden crown emblem in center
    uint16_t crownCol = 0xFFE0;
    canvas.fillTriangle(cx - 4, cy + 2, cx - 4, cy - 3, cx - 1, cy + 1, crownCol);
    canvas.fillTriangle(cx - 2, cy + 2, cx,     cy - 4, cx + 2, cy + 2, crownCol);
    canvas.fillTriangle(cx + 4, cy + 2, cx + 4, cy - 3, cx + 1, cy + 1, crownCol);
    canvas.fillRect(cx - 4, cy + 2, 9, 2, crownCol);
  }
}

void drawCheckersScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button (matching Tetris: x=198..236, y=4..26)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST", 217, 15);

  // 8x8 Checkerboard (bx=12, by=30, cs=22 -> 176x176 px)
  const int16_t bx = 12;
  const int16_t by = 30;
  const int16_t cs = 22;

  canvas.drawRect(bx - 2, by - 2, 8 * cs + 4, 8 * cs + 4, COLOR_HEX_BORDER);
  canvas.drawRect(bx - 1, by - 1, 8 * cs + 2, 8 * cs + 2, COLOR_BG);

  // Compute legal moves & whether capture is mandatory
  CheckersMove legal[64];
  int8_t cr = checkersChainActive ? checkersSelR : -1;
  int8_t cc = checkersChainActive ? checkersSelC : -1;
  int16_t legalCount = (checkersStatus == CHECKERS_STATUS_PLAYING)
    ? checkersGenLegalMoves(checkersBoard, checkersWhiteTurn, cr, cc, legal, 64)
    : 0;
  bool mustJump = (legalCount > 0 && legal[0].isCapture);

  bool legalTarget[8][8];
  bool jumpCapable[8][8];
  memset(legalTarget, 0, sizeof(legalTarget));
  memset(jumpCapable, 0, sizeof(jumpCapable));
  for (int16_t i = 0; i < legalCount; i++) {
    if (legal[i].isCapture) {
      jumpCapable[legal[i].fr][legal[i].fc] = true;
    }
    if (checkersSelR >= 0 && checkersSelC >= 0 &&
        legal[i].fr == checkersSelR && legal[i].fc == checkersSelC) {
      legalTarget[legal[i].tr][legal[i].tc] = true;
    }
  }

  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  for (int8_t r = 0; r < 8; r++) {
    char rBuf[2] = {(char)('8' - r), '\0'};
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(rBuf, 5, (int16_t)(by + r * cs + cs / 2));

    for (int8_t c = 0; c < 8; c++) {
      int16_t sx = (int16_t)(bx + c * cs);
      int16_t sy = (int16_t)(by + r * cs);
      bool darkSq = (((r + c) & 1) == 1);
      uint16_t sqCol = darkSq ? 0x2946 : 0x9CD3;

      if ((r == checkersLastFromR && c == checkersLastFromC) ||
          (r == checkersLastToR && c == checkersLastToC)) {
        sqCol = darkSq ? 0x3A27 : 0xAD75;
      }
      if (r == checkersSelR && c == checkersSelC) {
        sqCol = 0x1B93;
      }

      canvas.fillRect(sx, sy, cs, cs, sqCol);

      if (r == checkersSelR && c == checkersSelC) {
        canvas.drawRect(sx, sy, cs, cs, COLOR_ACCENT);
      } else if (mustJump && jumpCapable[r][c] && !checkersAiPending) {
        canvas.drawRect(sx + 1, sy + 1, cs - 2, cs - 2, COLOR_WARN);
      }

      drawCheckersPieceSprite(checkersBoard[r][c], sx, sy, cs);

      if (legalTarget[r][c]) {
        uint16_t dotCol = mustJump ? COLOR_RED : COLOR_GREEN;
        canvas.fillCircle((int16_t)(sx + cs / 2), (int16_t)(sy + cs / 2), 4, dotCol);
      }
    }
  }

  // Right compact HUD strip (x=192..236, y=30..206)
  // 1. Turn indicator card (y=30..78)
  canvas.fillRoundRect(192, 30, 44, 48, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 30, 44, 48, 6, mustJump ? COLOR_WARN : COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("TURN", 214, 34);
  canvas.fillCircle(214, 54, 8, checkersWhiteTurn ? 0xF7BE : 0xB8C3);
  canvas.drawCircle(214, 54, 8, checkersWhiteTurn ? COLOR_ACCENT : 0xFD60);
  canvas.setTextColor(checkersWhiteTurn ? COLOR_TEXT : COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString(checkersWhiteTurn ? "WHT" : "RED", 214, 66);

  // 2. Remaining discs & kings card (y=83..154)
  uint8_t wCnt = 0, bCnt = 0, wK = 0, bK = 0;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      if (checkersBoard[r][c] > 0) {
        wCnt++;
        if (checkersBoard[r][c] == 2) wK++;
      } else if (checkersBoard[r][c] < 0) {
        bCnt++;
        if (checkersBoard[r][c] == -2) bK++;
      }
    }
  }
  canvas.fillRoundRect(192, 83, 44, 71, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 83, 44, 71, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("LEFT", 214, 88);
  char cntBuf[12];
  snprintf(cntBuf, sizeof(cntBuf), "W:%u", (unsigned)wCnt);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 102);
  snprintf(cntBuf, sizeof(cntBuf), "R:%u", (unsigned)bCnt);
  canvas.setTextColor(COLOR_RED, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 115);
  snprintf(cntBuf, sizeof(cntBuf), "K:%u/%u", (unsigned)wK, (unsigned)bK);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 134);

  // 3. Mode toggle button (AI / 2P) (y=160..206)
  uint16_t modeBd = checkersVsAi ? COLOR_ACCENT : COLOR_GREEN;
  canvas.fillRoundRect(192, 160, 44, 46, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 160, 44, 46, 6, modeBd);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("MODE", 214, 166);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(modeBd, COLOR_HEX_FILL);
  canvas.drawString(checkersVsAi ? "AI" : "2P", 214, 180);

  // Bottom status bar (x=6..234, y=211..237)
  canvas.fillRoundRect(6, 211, 228, 26, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 211, 228, 26, 6, mustJump ? COLOR_WARN : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);

  const char* statusTxt = "WHITE TURN";
  uint16_t statusCol = COLOR_GREEN;
  if (checkersStatus == CHECKERS_STATUS_WHITE_WINS) {
    statusTxt = "WHITE WINS!";
    statusCol = COLOR_GREEN;
  } else if (checkersStatus == CHECKERS_STATUS_BLACK_WINS) {
    statusTxt = "RED WINS!";
    statusCol = COLOR_RED;
  } else if (checkersAiPending) {
    statusTxt = "AI THINKING...";
    statusCol = COLOR_WARN;
  } else if (checkersChainActive) {
    statusTxt = "CHAIN JUMP!";
    statusCol = COLOR_WARN;
  } else if (mustJump) {
    statusTxt = checkersWhiteTurn ? "WHITE MUST JUMP!" : "RED MUST JUMP!";
    statusCol = COLOR_WARN;
  } else {
    statusTxt = checkersWhiteTurn ? "WHITE TURN" : "RED TURN";
    statusCol = checkersWhiteTurn ? COLOR_GREEN : COLOR_RED;
  }
  canvas.setTextColor(statusCol, COLOR_HEX_FILL);
  canvas.drawString(statusTxt, 14, 224);

  char mvBuf[12];
  snprintf(mvBuf, sizeof(mvBuf), "MV:%u", (unsigned)checkersMoveCount);
  canvas.setTextDatum(middle_right);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(mvBuf, 226, 224);

  // Game Over modal dialog (matching Tetris modal style with OK button)
  if (checkersStatus != CHECKERS_STATUS_PLAYING) {
    bool wWon = (checkersStatus == CHECKERS_STATUS_WHITE_WINS);
    uint16_t mCol = wWon ? COLOR_GREEN : COLOR_RED;
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, mCol);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(mCol, COLOR_TOPBAR);
    canvas.drawString(wWon ? "White wins" : "Red wins", 120, 86);
    char goBuf[24];
    snprintf(goBuf, sizeof(goBuf), "Moves: %u", (unsigned)checkersMoveCount);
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

void handleCheckersScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    checkersAiPending = false;
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right RST -> restart game
  if (x >= 194 && y <= 34) {
    stopGameSfx();
    checkersResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over dialog OK -> restart
  if (checkersStatus != CHECKERS_STATUS_PLAYING) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      checkersResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Right panel MODE toggle (AI / 2P)
  if (x >= 190 && x <= 238 && y >= 158 && y <= 208) {
    checkersVsAi = !checkersVsAi;
    checkersAiPending = false;
    if (checkersVsAi && !checkersWhiteTurn && checkersStatus == CHECKERS_STATUS_PLAYING) {
      checkersAiPending = true;
      checkersAiStartMs = millis();
    }
    renderCurrentScreen();
    return;
  }

  if (checkersAiPending) return;

  // Board tap (bx=12..188, by=30..206, cs=22)
  const int16_t bx = 12;
  const int16_t by = 30;
  const int16_t cs = 22;
  if (x >= bx && x < bx + 8 * cs && y >= by && y < by + 8 * cs) {
    int8_t col = (int8_t)((x - bx) / cs);
    int8_t row = (int8_t)((y - by) / cs);
    int8_t cr = checkersChainActive ? checkersSelR : -1;
    int8_t cc = checkersChainActive ? checkersSelC : -1;

    CheckersMove legal[64];
    int16_t n = checkersGenLegalMoves(checkersBoard, checkersWhiteTurn, cr, cc, legal, 64);

    // Try executing a move from currently selected piece to (row, col)
    if (checkersSelR >= 0 && checkersSelC >= 0) {
      for (int16_t i = 0; i < n; i++) {
        if (legal[i].fr == checkersSelR && legal[i].fc == checkersSelC &&
            legal[i].tr == row && legal[i].tc == col) {
          checkersCommitMove(legal[i]);
          renderCurrentScreen();
          return;
        }
      }
      // During multi-jump chain, keep the chaining piece selected
      if (checkersChainActive) {
        return;
      }
      if (row == checkersSelR && col == checkersSelC) {
        checkersSelR = -1;
        checkersSelC = -1;
        renderCurrentScreen();
        return;
      }
    }

    // Select any own piece that has at least one legal move
    bool hasMove = false;
    for (int16_t i = 0; i < n; i++) {
      if (legal[i].fr == row && legal[i].fc == col) {
        hasMove = true;
        break;
      }
    }
    if (hasMove) {
      checkersSelR = row;
      checkersSelC = col;
      playGameSfx(SFX_CHESS_SELECT);
    } else {
      checkersSelR = -1;
      checkersSelC = -1;
    }
    renderCurrentScreen();
  }
}

#endif // APP_CHECKERS_H
