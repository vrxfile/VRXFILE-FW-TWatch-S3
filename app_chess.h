#ifndef APP_CHESS_H
#define APP_CHESS_H

// ============================================================================
// CHESS MODULE (8x8 BOARD, FULL LEGAL RULES, AI / 2P MODE, TOUCH UI)
// ============================================================================

// Piece encoding in chessBoard[row][col] (row 0 = rank 8 / Black, row 7 = rank 1 / White):
//  0 = empty
//  +1 = White Pawn, +2 = White Knight, +3 = White Bishop, +4 = White Rook, +5 = White Queen, +6 = White King
//  -1 = Black Pawn, -2 = Black Knight, -3 = Black Bishop, -4 = Black Rook, -5 = Black Queen, -6 = Black King

static const uint8_t CHESS_STATUS_PLAYING    = 0;
static const uint8_t CHESS_STATUS_WHITE_WINS = 1;
static const uint8_t CHESS_STATUS_BLACK_WINS = 2;
static const uint8_t CHESS_STATUS_STALEMATE  = 3;
static const uint8_t CHESS_STATUS_DRAW       = 4;

static const uint8_t CHESS_FLAG_EP       = 0x01;
static const uint8_t CHESS_FLAG_CASTLE_K = 0x02;
static const uint8_t CHESS_FLAG_CASTLE_Q = 0x04;
static const uint8_t CHESS_FLAG_PROMO_Q  = 0x08;

struct ChessMove {
  int8_t fr;
  int8_t fc;
  int8_t tr;
  int8_t tc;
  uint8_t flags;
};

int8_t   chessBoard[8][8];
bool     chessWhiteTurn     = true;
bool     chessVsAi          = true;
bool     chessAiPending     = false;
uint32_t chessAiStartMs     = 0;
int8_t   chessSelR          = -1;
int8_t   chessSelC          = -1;
int8_t   chessLastFromR     = -1;
int8_t   chessLastFromC     = -1;
int8_t   chessLastToR       = -1;
int8_t   chessLastToC       = -1;
uint8_t  chessCastleFlags   = 0x0F; // bit0=WK, bit1=WQ, bit2=BK, bit3=BQ
int8_t   chessEpR           = -1;
int8_t   chessEpC           = -1;
uint16_t chessMoveCount     = 0;
uint8_t  chessHalfmoveClock = 0;
bool     chessInCheck       = false;
uint8_t  chessStatus        = CHESS_STATUS_PLAYING;
char     chessLastMoveStr[12] = "";

static inline bool chessInBounds(int8_t r, int8_t c) {
  return (r >= 0 && r < 8 && c >= 0 && c < 8);
}

static inline int8_t chessAbsPiece(int8_t p) {
  return (p < 0) ? (int8_t)(-p) : p;
}

static inline bool chessIsWhitePiece(int8_t p) {
  return p > 0;
}

static inline bool chessIsBlackPiece(int8_t p) {
  return p < 0;
}

bool chessFindKing(const int8_t b[8][8], bool white, int8_t &kr, int8_t &kc) {
  int8_t target = white ? 6 : -6;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      if (b[r][c] == target) {
        kr = r;
        kc = c;
        return true;
      }
    }
  }
  return false;
}

bool chessIsSquareAttacked(const int8_t b[8][8], int8_t r, int8_t c, bool byWhite) {
  int8_t pawn = byWhite ? 1 : -1;
  int8_t pRow = byWhite ? (int8_t)(r + 1) : (int8_t)(r - 1);
  if (pRow >= 0 && pRow < 8) {
    if (c > 0 && b[pRow][c - 1] == pawn) return true;
    if (c < 7 && b[pRow][c + 1] == pawn) return true;
  }

  static const int8_t KN_DR[8] = {-2, -2, -1, -1, 1, 1, 2, 2};
  static const int8_t KN_DC[8] = {-1, 1, -2, 2, -2, 2, -1, 1};
  int8_t knight = byWhite ? 2 : -2;
  for (uint8_t i = 0; i < 8; i++) {
    int8_t nr = (int8_t)(r + KN_DR[i]);
    int8_t nc = (int8_t)(c + KN_DC[i]);
    if (chessInBounds(nr, nc) && b[nr][nc] == knight) return true;
  }

  int8_t king = byWhite ? 6 : -6;
  for (int8_t dr = -1; dr <= 1; dr++) {
    for (int8_t dc = -1; dc <= 1; dc++) {
      if (dr == 0 && dc == 0) continue;
      int8_t nr = (int8_t)(r + dr);
      int8_t nc = (int8_t)(c + dc);
      if (chessInBounds(nr, nc) && b[nr][nc] == king) return true;
    }
  }

  // Orthogonal rays: Rook / Queen
  static const int8_t OR_DR[4] = {-1, 1, 0, 0};
  static const int8_t OR_DC[4] = {0, 0, -1, 1};
  int8_t rook = byWhite ? 4 : -4;
  int8_t queen = byWhite ? 5 : -5;
  for (uint8_t d = 0; d < 4; d++) {
    int8_t nr = (int8_t)(r + OR_DR[d]);
    int8_t nc = (int8_t)(c + OR_DC[d]);
    while (chessInBounds(nr, nc)) {
      int8_t p = b[nr][nc];
      if (p != 0) {
        if (p == rook || p == queen) return true;
        break;
      }
      nr = (int8_t)(nr + OR_DR[d]);
      nc = (int8_t)(nc + OR_DC[d]);
    }
  }

  // Diagonal rays: Bishop / Queen
  static const int8_t DG_DR[4] = {-1, -1, 1, 1};
  static const int8_t DG_DC[4] = {-1, 1, -1, 1};
  int8_t bishop = byWhite ? 3 : -3;
  for (uint8_t d = 0; d < 4; d++) {
    int8_t nr = (int8_t)(r + DG_DR[d]);
    int8_t nc = (int8_t)(c + DG_DC[d]);
    while (chessInBounds(nr, nc)) {
      int8_t p = b[nr][nc];
      if (p != 0) {
        if (p == bishop || p == queen) return true;
        break;
      }
      nr = (int8_t)(nr + DG_DR[d]);
      nc = (int8_t)(nc + DG_DC[d]);
    }
  }

  return false;
}

bool chessIsInCheck(const int8_t b[8][8], bool white) {
  int8_t kr = -1, kc = -1;
  if (!chessFindKing(b, white, kr, kc)) return false;
  return chessIsSquareAttacked(b, kr, kc, !white);
}

void chessApplyMoveRaw(int8_t b[8][8], const ChessMove &m, uint8_t &castleFlags, int8_t &epR, int8_t &epC) {
  int8_t p = b[m.fr][m.fc];
  int8_t ap = chessAbsPiece(p);
  bool white = (p > 0);

  // En passant capture removes passed pawn
  if ((m.flags & CHESS_FLAG_EP) && ap == 1) {
    b[m.fr][m.tc] = 0;
  }

  b[m.tr][m.tc] = p;
  b[m.fr][m.fc] = 0;

  // Auto-promote pawn to Queen
  if ((m.flags & CHESS_FLAG_PROMO_Q) || (ap == 1 && (m.tr == 0 || m.tr == 7))) {
    b[m.tr][m.tc] = white ? 5 : -5;
  }

  // Castling rook shift
  if (m.flags & CHESS_FLAG_CASTLE_K) {
    b[m.tr][5] = b[m.tr][7];
    b[m.tr][7] = 0;
  } else if (m.flags & CHESS_FLAG_CASTLE_Q) {
    b[m.tr][3] = b[m.tr][0];
    b[m.tr][0] = 0;
  }

  // Update castling rights
  if (ap == 6) {
    if (white) castleFlags &= (uint8_t)~0x03;
    else       castleFlags &= (uint8_t)~0x0C;
  }
  if ((m.fr == 7 && m.fc == 7) || (m.tr == 7 && m.tc == 7)) castleFlags &= (uint8_t)~0x01;
  if ((m.fr == 7 && m.fc == 0) || (m.tr == 7 && m.tc == 0)) castleFlags &= (uint8_t)~0x02;
  if ((m.fr == 0 && m.fc == 7) || (m.tr == 0 && m.tc == 7)) castleFlags &= (uint8_t)~0x04;
  if ((m.fr == 0 && m.fc == 0) || (m.tr == 0 && m.tc == 0)) castleFlags &= (uint8_t)~0x08;

  // Update en passant square
  if (ap == 1 && (m.tr - m.fr == 2 || m.fr - m.tr == 2)) {
    epR = (int8_t)((m.fr + m.tr) / 2);
    epC = m.fc;
  } else {
    epR = -1;
    epC = -1;
  }
}

void chessPushIfLegal(
  const int8_t b[8][8],
  bool white,
  uint8_t castleFlags,
  int8_t epR,
  int8_t epC,
  const ChessMove &m,
  ChessMove *outMoves,
  int16_t &count,
  int16_t maxMoves
) {
  if (count >= maxMoves) return;
  int8_t tmp[8][8];
  memcpy(tmp, b, sizeof(tmp));
  uint8_t cf = castleFlags;
  int8_t er = epR, ec = epC;
  chessApplyMoveRaw(tmp, m, cf, er, ec);
  if (!chessIsInCheck(tmp, white)) {
    outMoves[count++] = m;
  }
}

int16_t chessGenLegalMoves(
  const int8_t b[8][8],
  bool white,
  uint8_t castleFlags,
  int8_t epR,
  int8_t epC,
  ChessMove *outMoves,
  int16_t maxMoves
) {
  int16_t count = 0;

  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0) continue;
      if (white && p < 0) continue;
      if (!white && p > 0) continue;

      int8_t ap = chessAbsPiece(p);
      if (ap == 1) {
        int8_t dir = white ? -1 : 1;
        int8_t startRow = white ? 6 : 1;
        int8_t promoRow = white ? 0 : 7;
        int8_t nr = (int8_t)(r + dir);

        // 1-step forward
        if (chessInBounds(nr, c) && b[nr][c] == 0) {
          uint8_t fl = (nr == promoRow) ? CHESS_FLAG_PROMO_Q : 0;
          ChessMove m1 = {r, c, nr, c, fl};
          chessPushIfLegal(b, white, castleFlags, epR, epC, m1, outMoves, count, maxMoves);

          // 2-step from start rank
          int8_t nr2 = (int8_t)(r + dir * 2);
          if (r == startRow && chessInBounds(nr2, c) && b[nr2][c] == 0) {
            ChessMove m2 = {r, c, nr2, c, 0};
            chessPushIfLegal(b, white, castleFlags, epR, epC, m2, outMoves, count, maxMoves);
          }
        }
        // Diagonal captures + en passant
        for (int8_t dc = -1; dc <= 1; dc += 2) {
          int8_t nc = (int8_t)(c + dc);
          if (!chessInBounds(nr, nc)) continue;
          int8_t target = b[nr][nc];
          bool isEnemy = white ? (target < 0) : (target > 0);
          if (isEnemy) {
            uint8_t fl = (nr == promoRow) ? CHESS_FLAG_PROMO_Q : 0;
            ChessMove mc = {r, c, nr, nc, fl};
            chessPushIfLegal(b, white, castleFlags, epR, epC, mc, outMoves, count, maxMoves);
          } else if (nr == epR && nc == epC) {
            ChessMove mep = {r, c, nr, nc, CHESS_FLAG_EP};
            chessPushIfLegal(b, white, castleFlags, epR, epC, mep, outMoves, count, maxMoves);
          }
        }
      } else if (ap == 2) {
        static const int8_t KN_DR[8] = {-2, -2, -1, -1, 1, 1, 2, 2};
        static const int8_t KN_DC[8] = {-1, 1, -2, 2, -2, 2, -1, 1};
        for (uint8_t i = 0; i < 8; i++) {
          int8_t nr = (int8_t)(r + KN_DR[i]);
          int8_t nc = (int8_t)(c + KN_DC[i]);
          if (!chessInBounds(nr, nc)) continue;
          int8_t target = b[nr][nc];
          if ((white && target > 0) || (!white && target < 0)) continue;
          ChessMove mn = {r, c, nr, nc, 0};
          chessPushIfLegal(b, white, castleFlags, epR, epC, mn, outMoves, count, maxMoves);
        }
      } else if (ap == 3 || ap == 4 || ap == 5) {
        static const int8_t DIR_DR[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
        static const int8_t DIR_DC[8] = {0, 0, -1, 1, -1, 1, -1, 1};
        uint8_t dStart = (ap == 3) ? 4 : 0;
        uint8_t dEnd   = (ap == 4) ? 4 : 8;
        for (uint8_t d = dStart; d < dEnd; d++) {
          int8_t nr = (int8_t)(r + DIR_DR[d]);
          int8_t nc = (int8_t)(c + DIR_DC[d]);
          while (chessInBounds(nr, nc)) {
            int8_t target = b[nr][nc];
            if ((white && target > 0) || (!white && target < 0)) break;
            ChessMove ms = {r, c, nr, nc, 0};
            chessPushIfLegal(b, white, castleFlags, epR, epC, ms, outMoves, count, maxMoves);
            if (target != 0) break;
            nr = (int8_t)(nr + DIR_DR[d]);
            nc = (int8_t)(nc + DIR_DC[d]);
          }
        }
      } else if (ap == 6) {
        for (int8_t dr = -1; dr <= 1; dr++) {
          for (int8_t dc = -1; dc <= 1; dc++) {
            if (dr == 0 && dc == 0) continue;
            int8_t nr = (int8_t)(r + dr);
            int8_t nc = (int8_t)(c + dc);
            if (!chessInBounds(nr, nc)) continue;
            int8_t target = b[nr][nc];
            if ((white && target > 0) || (!white && target < 0)) continue;
            ChessMove mk = {r, c, nr, nc, 0};
            chessPushIfLegal(b, white, castleFlags, epR, epC, mk, outMoves, count, maxMoves);
          }
        }
        // Castling
        int8_t homeR = white ? 7 : 0;
        uint8_t kBit = white ? 0x01 : 0x04;
        uint8_t qBit = white ? 0x02 : 0x08;
        if (r == homeR && c == 4 && !chessIsSquareAttacked(b, homeR, 4, !white)) {
          if ((castleFlags & kBit) && b[homeR][5] == 0 && b[homeR][6] == 0 &&
              b[homeR][7] == (white ? 4 : -4) &&
              !chessIsSquareAttacked(b, homeR, 5, !white) &&
              !chessIsSquareAttacked(b, homeR, 6, !white)) {
            ChessMove mck = {homeR, 4, homeR, 6, CHESS_FLAG_CASTLE_K};
            chessPushIfLegal(b, white, castleFlags, epR, epC, mck, outMoves, count, maxMoves);
          }
          if ((castleFlags & qBit) && b[homeR][3] == 0 && b[homeR][2] == 0 && b[homeR][1] == 0 &&
              b[homeR][0] == (white ? 4 : -4) &&
              !chessIsSquareAttacked(b, homeR, 3, !white) &&
              !chessIsSquareAttacked(b, homeR, 2, !white)) {
            ChessMove mcq = {homeR, 4, homeR, 2, CHESS_FLAG_CASTLE_Q};
            chessPushIfLegal(b, white, castleFlags, epR, epC, mcq, outMoves, count, maxMoves);
          }
        }
      }
    }
  }
  return count;
}

bool chessIsInsufficientMaterial(const int8_t b[8][8]) {
  uint8_t wMinor = 0, bMinor = 0;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0 || p == 6 || p == -6) continue;
      int8_t ap = chessAbsPiece(p);
      if (ap == 1 || ap == 4 || ap == 5) return false;
      if (p > 0) wMinor++;
      else       bMinor++;
    }
  }
  return (wMinor <= 1 && bMinor <= 1);
}

int32_t chessEvaluateBoard(const int8_t b[8][8]) {
  static const int16_t PIECE_VAL[7] = {0, 100, 320, 330, 500, 900, 20000};
  static const int8_t CENTER_BONUS[8][8] = {
    { 0,  0,  2,  4,  4,  2,  0,  0},
    { 0,  4,  6,  8,  8,  6,  4,  0},
    { 2,  6, 12, 16, 16, 12,  6,  2},
    { 4,  8, 16, 22, 22, 16,  8,  4},
    { 4,  8, 16, 22, 22, 16,  8,  4},
    { 2,  6, 12, 16, 16, 12,  6,  2},
    { 0,  4,  6,  8,  8,  6,  4,  0},
    { 0,  0,  2,  4,  4,  2,  0,  0}
  };
  int32_t score = 0;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      int8_t p = b[r][c];
      if (p == 0) continue;
      int8_t ap = chessAbsPiece(p);
      int32_t val = PIECE_VAL[ap];
      if (ap == 1) {
        int8_t adv = (p > 0) ? (int8_t)(6 - r) : (int8_t)(r - 1);
        val += adv * 8 + (CENTER_BONUS[r][c] / 2);
      } else if (ap == 2 || ap == 3) {
        val += CENTER_BONUS[r][c];
      } else if (ap == 5) {
        val += (CENTER_BONUS[r][c] / 3);
      }
      if (p > 0) score += val;
      else       score -= val;
    }
  }
  return score;
}

int32_t chessMinimax(
  const int8_t b[8][8],
  uint8_t castleFlags,
  int8_t epR,
  int8_t epC,
  uint8_t depth,
  int32_t alpha,
  int32_t beta,
  bool maximizingWhite
) {
  ChessMove moves[128];
  int16_t n = chessGenLegalMoves(b, maximizingWhite, castleFlags, epR, epC, moves, 128);
  if (n == 0) {
    if (chessIsInCheck(b, maximizingWhite)) {
      return maximizingWhite ? (-15000 - (int32_t)depth * 50) : (15000 + (int32_t)depth * 50);
    }
    return 0; // Stalemate
  }
  if (depth == 0) {
    return chessEvaluateBoard(b);
  }

  // Light capture-first ordering for faster alpha-beta pruning
  int16_t capPos = 0;
  for (int16_t i = 0; i < n; i++) {
    if (b[moves[i].tr][moves[i].tc] != 0 || (moves[i].flags & CHESS_FLAG_PROMO_Q)) {
      ChessMove tmpM = moves[capPos];
      moves[capPos] = moves[i];
      moves[i] = tmpM;
      capPos++;
    }
  }

  if (maximizingWhite) {
    int32_t best = -30000;
    for (int16_t i = 0; i < n; i++) {
      int8_t nb[8][8];
      memcpy(nb, b, sizeof(nb));
      uint8_t ncf = castleFlags;
      int8_t ner = epR, nec = epC;
      chessApplyMoveRaw(nb, moves[i], ncf, ner, nec);
      int32_t val = chessMinimax(nb, ncf, ner, nec, (uint8_t)(depth - 1), alpha, beta, false);
      if (val > best) best = val;
      if (best > alpha) alpha = best;
      if (beta <= alpha) break;
    }
    return best;
  } else {
    int32_t best = 30000;
    for (int16_t i = 0; i < n; i++) {
      int8_t nb[8][8];
      memcpy(nb, b, sizeof(nb));
      uint8_t ncf = castleFlags;
      int8_t ner = epR, nec = epC;
      chessApplyMoveRaw(nb, moves[i], ncf, ner, nec);
      int32_t val = chessMinimax(nb, ncf, ner, nec, (uint8_t)(depth - 1), alpha, beta, true);
      if (val < best) best = val;
      if (best < beta) beta = best;
      if (beta <= alpha) break;
    }
    return best;
  }
}

void chessResetGame() {
  static const int8_t BACK_RANK[8] = {4, 2, 3, 5, 6, 3, 2, 4};
  memset(chessBoard, 0, sizeof(chessBoard));
  for (int8_t c = 0; c < 8; c++) {
    chessBoard[0][c] = (int8_t)(-BACK_RANK[c]);
    chessBoard[1][c] = -1;
    chessBoard[6][c] = 1;
    chessBoard[7][c] = BACK_RANK[c];
  }
  chessWhiteTurn     = true;
  chessAiPending     = false;
  chessAiStartMs     = 0;
  chessSelR          = -1;
  chessSelC          = -1;
  chessLastFromR     = -1;
  chessLastFromC     = -1;
  chessLastToR       = -1;
  chessLastToC       = -1;
  chessCastleFlags   = 0x0F;
  chessEpR           = -1;
  chessEpC           = -1;
  chessMoveCount     = 0;
  chessHalfmoveClock = 0;
  chessInCheck       = false;
  chessStatus        = CHESS_STATUS_PLAYING;
  chessLastMoveStr[0] = '\0';
}

void chessCommitMove(const ChessMove &m) {
  int8_t movingP = chessBoard[m.fr][m.fc];
  int8_t capturedP = chessBoard[m.tr][m.tc];
  bool wasCapture = (capturedP != 0) || ((m.flags & CHESS_FLAG_EP) != 0);
  bool wasCastle  = ((m.flags & (CHESS_FLAG_CASTLE_K | CHESS_FLAG_CASTLE_Q)) != 0);
  bool wasPromo   = ((m.flags & CHESS_FLAG_PROMO_Q) != 0) ||
                    (chessAbsPiece(movingP) == 1 && (m.tr == 0 || m.tr == 7));

  // Format compact algebraic notation (e.g., e2-e4 or Nx f6)
  static const char PIECE_CHR[7] = {' ', ' ', 'N', 'B', 'R', 'Q', 'K'};
  int8_t ap = chessAbsPiece(movingP);
  if (m.flags & CHESS_FLAG_CASTLE_K) {
    snprintf(chessLastMoveStr, sizeof(chessLastMoveStr), "O-O");
  } else if (m.flags & CHESS_FLAG_CASTLE_Q) {
    snprintf(chessLastMoveStr, sizeof(chessLastMoveStr), "O-O-O");
  } else if (ap > 1) {
    snprintf(
      chessLastMoveStr,
      sizeof(chessLastMoveStr),
      "%c%c%c%c%c",
      PIECE_CHR[ap],
      (char)('a' + m.fc),
      wasCapture ? 'x' : '-',
      (char)('a' + m.tc),
      (char)('8' - m.tr)
    );
  } else {
    snprintf(
      chessLastMoveStr,
      sizeof(chessLastMoveStr),
      "%c%c%c%c%c",
      (char)('a' + m.fc),
      (char)('8' - m.tr == '8' - m.fr ? ('8' - m.fr) : ('8' - m.fr)),
      wasCapture ? 'x' : '-',
      (char)('a' + m.tc),
      (char)('8' - m.tr)
    );
  }

  chessApplyMoveRaw(chessBoard, m, chessCastleFlags, chessEpR, chessEpC);
  chessLastFromR = m.fr;
  chessLastFromC = m.fc;
  chessLastToR   = m.tr;
  chessLastToC   = m.tc;
  chessSelR      = -1;
  chessSelC      = -1;
  chessMoveCount++;

  if (ap == 1 || wasCapture) chessHalfmoveClock = 0;
  else chessHalfmoveClock++;

  chessWhiteTurn = !chessWhiteTurn;
  chessInCheck   = chessIsInCheck(chessBoard, chessWhiteTurn);

  ChessMove replies[128];
  int16_t replyCount = chessGenLegalMoves(
    chessBoard, chessWhiteTurn, chessCastleFlags, chessEpR, chessEpC, replies, 128
  );
  if (replyCount == 0) {
    if (chessInCheck) {
      chessStatus = chessWhiteTurn ? CHESS_STATUS_BLACK_WINS : CHESS_STATUS_WHITE_WINS;
      bool playerWon = (chessStatus == CHESS_STATUS_WHITE_WINS) || !chessVsAi;
      playGameSfx(playerWon ? SFX_CHESS_WIN : SFX_CHESS_LOSE);
    } else {
      chessStatus = CHESS_STATUS_STALEMATE;
      playGameSfx(SFX_CHESS_LOSE);
    }
    chessAiPending = false;
  } else if (chessIsInsufficientMaterial(chessBoard) || chessHalfmoveClock >= 100) {
    chessStatus = CHESS_STATUS_DRAW;
    chessAiPending = false;
    playGameSfx(SFX_CHESS_LOSE);
  } else {
    chessStatus = CHESS_STATUS_PLAYING;
    if (chessInCheck) {
      playGameSfx(SFX_CHESS_CHECK);
    } else if (wasPromo) {
      playGameSfx(SFX_CHESS_PROMO);
    } else if (wasCastle) {
      playGameSfx(SFX_CHESS_CASTLE);
    } else if (wasCapture) {
      playGameSfx(SFX_CHESS_CAPTURE);
    } else {
      playGameSfx(SFX_CHESS_MOVE);
    }
    if (chessVsAi && !chessWhiteTurn) {
      chessAiPending = true;
      chessAiStartMs = millis();
    } else {
      chessAiPending = false;
    }
  }
}

void chessPerformAiMove() {
  if (chessStatus != CHESS_STATUS_PLAYING || chessWhiteTurn || !chessVsAi) {
    chessAiPending = false;
    return;
  }
  ChessMove moves[128];
  int16_t n = chessGenLegalMoves(chessBoard, false, chessCastleFlags, chessEpR, chessEpC, moves, 128);
  if (n <= 0) {
    chessAiPending = false;
    return;
  }

  int16_t bestIdx = 0;
  int32_t bestVal = 30000;
  int32_t alpha = -30000;
  int32_t beta  = 30000;

  for (int16_t i = 0; i < n; i++) {
    int8_t nb[8][8];
    memcpy(nb, chessBoard, sizeof(nb));
    uint8_t ncf = chessCastleFlags;
    int8_t ner = chessEpR, nec = chessEpC;
    chessApplyMoveRaw(nb, moves[i], ncf, ner, nec);
    // 2-ply search (AI move + White best reply -> evaluate)
    int32_t val = chessMinimax(nb, ncf, ner, nec, 1, alpha, beta, true);
    // Small deterministic tie-breaker jitter so games stay varied
    int32_t jitter = (int32_t)((esp_random() % 7) - 3);
    int32_t scored = val + jitter;
    if (scored < bestVal) {
      bestVal = scored;
      bestIdx = i;
    }
    if (val < beta) beta = val;
  }

  chessAiPending = false;
  chessCommitMove(moves[bestIdx]);
}

void updateChessGame() {
  if (!chessAiPending || chessStatus != CHESS_STATUS_PLAYING) return;
  if (millis() - chessAiStartMs >= 260UL) {
    chessPerformAiMove();
    renderCurrentScreen();
  }
}

void drawChessPieceSprite(int8_t piece, int16_t x, int16_t y, int16_t cs) {
  if (piece == 0) return;
  bool isWhite = (piece > 0);
  int8_t ap = chessAbsPiece(piece);
  int16_t cx = (int16_t)(x + cs / 2);
  int16_t by = (int16_t)(y + cs - 3);

  uint16_t fillCol = isWhite ? 0xFFFF : 0x10A2;
  uint16_t edgeCol = isWhite ? 0x18E3 : 0xFDE0;

  if (ap == 1) {
    // Pawn: base + tapered stem + round head
    canvas.fillRect(cx - 5, by - 2, 11, 3, fillCol);
    canvas.drawRect(cx - 5, by - 2, 11, 3, edgeCol);
    canvas.fillTriangle(cx - 4, by - 2, cx + 4, by - 2, cx, by - 9, fillCol);
    canvas.drawLine(cx - 4, by - 2, cx, by - 9, edgeCol);
    canvas.drawLine(cx + 4, by - 2, cx, by - 9, edgeCol);
    canvas.fillCircle(cx, by - 11, 3, fillCol);
    canvas.drawCircle(cx, by - 11, 3, edgeCol);
  } else if (ap == 2) {
    // Knight: plinth + horse neck/head profile + ear
    canvas.fillRect(cx - 6, by - 2, 13, 3, fillCol);
    canvas.drawRect(cx - 6, by - 2, 13, 3, edgeCol);
    canvas.fillTriangle(cx - 4, by - 2, cx + 5, by - 2, cx + 2, by - 13, fillCol);
    canvas.fillTriangle(cx + 2, by - 13, cx - 5, by - 9, cx + 3, by - 6, fillCol);
    canvas.fillRect(cx - 5, by - 10, 4, 3, fillCol);
    canvas.drawLine(cx - 4, by - 2, cx - 2, by - 8, edgeCol);
    canvas.drawLine(cx - 2, by - 8, cx - 5, by - 8, edgeCol);
    canvas.drawLine(cx - 5, by - 8, cx - 5, by - 10, edgeCol);
    canvas.drawLine(cx - 5, by - 10, cx + 1, by - 14, edgeCol);
    canvas.drawLine(cx + 1, by - 14, cx + 5, by - 2, edgeCol);
    canvas.drawPixel(cx - 2, by - 10, edgeCol);
  } else if (ap == 3) {
    // Bishop: base + mitre diamond + finial dot
    canvas.fillRect(cx - 6, by - 2, 13, 3, fillCol);
    canvas.drawRect(cx - 6, by - 2, 13, 3, edgeCol);
    canvas.fillTriangle(cx - 4, by - 2, cx + 4, by - 2, cx, by - 14, fillCol);
    canvas.drawTriangle(cx - 4, by - 2, cx + 4, by - 2, cx, by - 14, edgeCol);
    canvas.fillCircle(cx, by - 15, 2, fillCol);
    canvas.drawCircle(cx, by - 15, 2, edgeCol);
    canvas.drawLine(cx - 2, by - 9, cx + 2, by - 6, edgeCol);
  } else if (ap == 4) {
    // Rook: base + tower body + 3 crenellations
    canvas.fillRect(cx - 6, by - 2, 13, 3, fillCol);
    canvas.drawRect(cx - 6, by - 2, 13, 3, edgeCol);
    canvas.fillRect(cx - 4, by - 11, 9, 9, fillCol);
    canvas.drawRect(cx - 4, by - 11, 9, 9, edgeCol);
    canvas.fillRect(cx - 6, by - 14, 13, 4, fillCol);
    canvas.drawRect(cx - 6, by - 14, 13, 4, edgeCol);
    canvas.drawFastVLine(cx - 2, by - 14, 2, edgeCol);
    canvas.drawFastVLine(cx + 2, by - 14, 2, edgeCol);
  } else if (ap == 5) {
    // Queen: base + flared gown + 3-point crown with pearls
    canvas.fillRect(cx - 6, by - 2, 13, 3, fillCol);
    canvas.drawRect(cx - 6, by - 2, 13, 3, edgeCol);
    canvas.fillTriangle(cx - 5, by - 2, cx + 5, by - 2, cx - 6, by - 12, fillCol);
    canvas.fillTriangle(cx - 5, by - 2, cx + 5, by - 2, cx + 6, by - 12, fillCol);
    canvas.fillTriangle(cx - 4, by - 2, cx + 4, by - 2, cx, by - 14, fillCol);
    canvas.drawLine(cx - 5, by - 2, cx - 6, by - 12, edgeCol);
    canvas.drawLine(cx + 5, by - 2, cx + 6, by - 12, edgeCol);
    canvas.drawLine(cx - 6, by - 12, cx - 2, by - 7, edgeCol);
    canvas.drawLine(cx - 2, by - 7, cx, by - 14, edgeCol);
    canvas.drawLine(cx, by - 14, cx + 2, by - 7, edgeCol);
    canvas.drawLine(cx + 2, by - 7, cx + 6, by - 12, edgeCol);
    canvas.fillCircle(cx - 6, by - 13, 1, edgeCol);
    canvas.fillCircle(cx,     by - 15, 1, edgeCol);
    canvas.fillCircle(cx + 6, by - 13, 1, edgeCol);
  } else if (ap == 6) {
    // King: base + sturdy crown + cross on top
    canvas.fillRect(cx - 6, by - 2, 13, 3, fillCol);
    canvas.drawRect(cx - 6, by - 2, 13, 3, edgeCol);
    canvas.fillRect(cx - 5, by - 10, 11, 8, fillCol);
    canvas.drawRect(cx - 5, by - 10, 11, 8, edgeCol);
    canvas.drawFastVLine(cx, by - 16, 6, edgeCol);
    canvas.drawFastHLine(cx - 3, by - 14, 7, edgeCol);
    canvas.drawPixel(cx, by - 15, fillCol);
    canvas.drawFastHLine(cx - 2, by - 14, 5, fillCol);
  }
}

void drawChessScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  // Top-right Restart button (identical placement to Tetris: x=198..236, y=4..26)
  canvas.fillRoundRect(198, 4, 38, 22, 5, COLOR_HEX_FILL);
  canvas.drawRoundRect(198, 4, 38, 22, 5, COLOR_ACCENT);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString("RST", 217, 15);

  // 8x8 Chessboard (bx=12, by=30, cs=22 -> 176x176 px, x=12..188, y=30..206)
  const int16_t bx = 12;
  const int16_t by = 30;
  const int16_t cs = 22;

  canvas.drawRect(bx - 2, by - 2, 8 * cs + 4, 8 * cs + 4, COLOR_HEX_BORDER);
  canvas.drawRect(bx - 1, by - 1, 8 * cs + 2, 8 * cs + 2, COLOR_BG);

  // Precompute legal targets for currently selected piece
  bool legalTarget[8][8];
  memset(legalTarget, 0, sizeof(legalTarget));
  if (chessSelR >= 0 && chessSelC >= 0 && chessStatus == CHESS_STATUS_PLAYING) {
    ChessMove legal[128];
    int16_t n = chessGenLegalMoves(
      chessBoard, chessWhiteTurn, chessCastleFlags, chessEpR, chessEpC, legal, 128
    );
    for (int16_t i = 0; i < n; i++) {
      if (legal[i].fr == chessSelR && legal[i].fc == chessSelC) {
        legalTarget[legal[i].tr][legal[i].tc] = true;
      }
    }
  }

  int8_t checkKr = -1, checkKc = -1;
  if (chessInCheck) {
    chessFindKing(chessBoard, chessWhiteTurn, checkKr, checkKc);
  }

  // Board squares + rank labels + pieces
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font0);
  for (int8_t r = 0; r < 8; r++) {
    // Left rank digit (8..1)
    char rBuf[2] = {(char)('8' - r), '\0'};
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(rBuf, 5, (int16_t)(by + r * cs + cs / 2));

    for (int8_t c = 0; c < 8; c++) {
      int16_t sx = (int16_t)(bx + c * cs);
      int16_t sy = (int16_t)(by + r * cs);
      bool lightSq = (((r + c) & 1) == 0);
      uint16_t sqCol = lightSq ? 0x9CF3 : 0x2987;

      if ((r == chessLastFromR && c == chessLastFromC) ||
          (r == chessLastToR && c == chessLastToC)) {
        sqCol = lightSq ? 0xB5D1 : 0x3A68;
      }
      if (r == chessSelR && c == chessSelC) {
        sqCol = 0x1B93;
      }
      if (chessInCheck && r == checkKr && c == checkKc) {
        sqCol = 0x9082;
      }

      canvas.fillRect(sx, sy, cs, cs, sqCol);

      if (r == chessSelR && c == chessSelC) {
        canvas.drawRect(sx, sy, cs, cs, COLOR_ACCENT);
      }

      drawChessPieceSprite(chessBoard[r][c], sx, sy, cs);

      if (legalTarget[r][c]) {
        if (chessBoard[r][c] == 0) {
          canvas.fillCircle((int16_t)(sx + cs / 2), (int16_t)(sy + cs / 2), 3, COLOR_GREEN);
        } else {
          canvas.drawRect(sx + 1, sy + 1, cs - 2, cs - 2, COLOR_RED);
          canvas.drawRect(sx + 2, sy + 2, cs - 4, cs - 4, COLOR_RED);
        }
      }
    }
  }

  // Right compact HUD strip (x=192..236, width=44, y=30..206)
  // 1. Turn indicator card (y=30..78)
  canvas.fillRoundRect(192, 30, 44, 48, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 30, 44, 48, 6, chessInCheck ? COLOR_RED : COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("TURN", 214, 34);
  canvas.fillCircle(214, 54, 8, chessWhiteTurn ? 0xFFFF : 0x10A2);
  canvas.drawCircle(214, 54, 8, chessWhiteTurn ? COLOR_ACCENT : 0xFDE0);
  canvas.setTextColor(chessWhiteTurn ? COLOR_TEXT : COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(chessWhiteTurn ? "WHT" : "BLK", 214, 66);

  // 2. Piece counts & move counter card (y=83..154)
  uint8_t wCnt = 0, bCnt = 0;
  for (int8_t r = 0; r < 8; r++) {
    for (int8_t c = 0; c < 8; c++) {
      if (chessBoard[r][c] > 0) wCnt++;
      else if (chessBoard[r][c] < 0) bCnt++;
    }
  }
  canvas.fillRoundRect(192, 83, 44, 71, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 83, 44, 71, 6, COLOR_HEX_BORDER);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("PCS", 214, 88);
  char cntBuf[12];
  snprintf(cntBuf, sizeof(cntBuf), "W:%u", (unsigned)wCnt);
  canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 102);
  snprintf(cntBuf, sizeof(cntBuf), "B:%u", (unsigned)bCnt);
  canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 115);
  snprintf(cntBuf, sizeof(cntBuf), "M:%u", (unsigned)((chessMoveCount + 1) / 2));
  canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
  canvas.drawString(cntBuf, 214, 134);

  // 3. Mode toggle button (AI / 2P) (y=160..206)
  uint16_t modeBd = chessVsAi ? COLOR_ACCENT : COLOR_GREEN;
  canvas.fillRoundRect(192, 160, 44, 46, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(192, 160, 44, 46, 6, modeBd);
  canvas.setTextDatum(top_center);
  canvas.setFont(&fonts::Font0);
  canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
  canvas.drawString("MODE", 214, 166);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(modeBd, COLOR_HEX_FILL);
  canvas.drawString(chessVsAi ? "AI" : "2P", 214, 180);

  // Bottom status bar (x=6..234, y=211..237)
  canvas.fillRoundRect(6, 211, 228, 26, 6, COLOR_HEX_FILL);
  canvas.drawRoundRect(6, 211, 228, 26, 6, chessInCheck ? COLOR_RED : COLOR_HEX_BORDER);
  canvas.setTextDatum(middle_left);
  canvas.setFont(&fonts::Font0);

  const char* statusTxt = "WHITE TURN";
  uint16_t statusCol = COLOR_GREEN;
  if (chessStatus == CHESS_STATUS_WHITE_WINS) {
    statusTxt = "CHECKMATE: WHITE";
    statusCol = COLOR_GREEN;
  } else if (chessStatus == CHESS_STATUS_BLACK_WINS) {
    statusTxt = "CHECKMATE: BLACK";
    statusCol = COLOR_RED;
  } else if (chessStatus == CHESS_STATUS_STALEMATE) {
    statusTxt = "DRAW: STALEMATE";
    statusCol = COLOR_WARN;
  } else if (chessStatus == CHESS_STATUS_DRAW) {
    statusTxt = "DRAW: MATERIAL";
    statusCol = COLOR_WARN;
  } else if (chessAiPending) {
    statusTxt = "AI THINKING...";
    statusCol = COLOR_WARN;
  } else if (chessInCheck) {
    statusTxt = chessWhiteTurn ? "WHITE IN CHECK!" : "BLACK IN CHECK!";
    statusCol = COLOR_RED;
  } else {
    statusTxt = chessWhiteTurn ? "WHITE TURN" : "BLACK TURN";
    statusCol = chessWhiteTurn ? COLOR_GREEN : COLOR_WARN;
  }
  canvas.setTextColor(statusCol, COLOR_HEX_FILL);
  canvas.drawString(statusTxt, 14, 224);

  if (chessLastMoveStr[0] != '\0') {
    canvas.setTextDatum(middle_right);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString(chessLastMoveStr, 226, 224);
  }

  // Game Over modal dialog (matching Tetris modal style with OK button)
  if (chessStatus != CHESS_STATUS_PLAYING) {
    uint16_t mCol = (chessStatus == CHESS_STATUS_WHITE_WINS) ? COLOR_GREEN
                  : (chessStatus == CHESS_STATUS_BLACK_WINS) ? COLOR_RED : COLOR_WARN;
    canvas.fillRoundRect(28, 62, 184, 118, 10, COLOR_TOPBAR);
    canvas.drawRoundRect(28, 62, 184, 118, 10, mCol);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(mCol, COLOR_TOPBAR);
    if (chessStatus == CHESS_STATUS_WHITE_WINS) {
      canvas.drawString("White wins", 120, 86);
    } else if (chessStatus == CHESS_STATUS_BLACK_WINS) {
      canvas.drawString("Black wins", 120, 86);
    } else {
      canvas.drawString("Draw", 120, 86);
    }
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_TEXT, COLOR_TOPBAR);
    if (chessStatus == CHESS_STATUS_STALEMATE) {
      canvas.drawString("Stalemate", 120, 112);
    } else if (chessStatus == CHESS_STATUS_DRAW) {
      canvas.drawString("Insufficient mat.", 120, 112);
    } else {
      canvas.drawString("Checkmate", 120, 112);
    }

    canvas.fillRoundRect(64, 132, 112, 36, 8, COLOR_GREEN);
    canvas.drawRoundRect(64, 132, 112, 36, 8, COLOR_TEXT);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_BG, COLOR_GREEN);
    canvas.drawString("OK", 120, 150);
  }
}

void handleChessScreenTap(int16_t x, int16_t y) {
  // Top-left X -> return to main menu
  if (x <= 44 && y <= 34) {
    chessAiPending = false;
    stopGameSfx();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }
  // Top-right RST -> restart game
  if (x >= 194 && y <= 34) {
    stopGameSfx();
    chessResetGame();
    renderCurrentScreen();
    return;
  }
  // Game Over modal OK -> restart
  if (chessStatus != CHESS_STATUS_PLAYING) {
    if (x >= 50 && x <= 190 && y >= 124 && y <= 178) {
      chessResetGame();
      renderCurrentScreen();
    }
    return;
  }
  // Right panel MODE toggle (AI / 2P)
  if (x >= 190 && x <= 238 && y >= 158 && y <= 208) {
    chessVsAi = !chessVsAi;
    chessAiPending = false;
    if (chessVsAi && !chessWhiteTurn && chessStatus == CHESS_STATUS_PLAYING) {
      chessAiPending = true;
      chessAiStartMs = millis();
    }
    renderCurrentScreen();
    return;
  }

  // Ignore board taps while AI is thinking
  if (chessAiPending) return;

  // Board tap (bx=12..188, by=30..206, cs=22)
  const int16_t bx = 12;
  const int16_t by = 30;
  const int16_t cs = 22;
  if (x >= bx && x < bx + 8 * cs && y >= by && y < by + 8 * cs) {
    int8_t col = (int8_t)((x - bx) / cs);
    int8_t row = (int8_t)((y - by) / cs);
    int8_t tappedPiece = chessBoard[row][col];
    bool isOwn = chessWhiteTurn ? (tappedPiece > 0) : (tappedPiece < 0);

    // If a piece is already selected, try executing legal move to (row, col)
    if (chessSelR >= 0 && chessSelC >= 0) {
      if (row == chessSelR && col == chessSelC) {
        chessSelR = -1;
        chessSelC = -1;
        renderCurrentScreen();
        return;
      }
      ChessMove legal[128];
      int16_t n = chessGenLegalMoves(
        chessBoard, chessWhiteTurn, chessCastleFlags, chessEpR, chessEpC, legal, 128
      );
      for (int16_t i = 0; i < n; i++) {
        if (legal[i].fr == chessSelR && legal[i].fc == chessSelC &&
            legal[i].tr == row && legal[i].tc == col) {
          chessCommitMove(legal[i]);
          renderCurrentScreen();
          return;
        }
      }
    }

    // Otherwise select own piece (or clear selection)
    if (isOwn) {
      chessSelR = row;
      chessSelC = col;
      playGameSfx(SFX_CHESS_SELECT);
    } else {
      chessSelR = -1;
      chessSelC = -1;
    }
    renderCurrentScreen();
  }
}

#endif // APP_CHESS_H
