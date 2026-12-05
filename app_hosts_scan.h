#ifndef APP_HOSTS_SCAN_H
#define APP_HOSTS_SCAN_H

// ============================================================================
// HOSTS SCAN MODULE (LWIP SUBNET ARP SCANNER, NETBIOS/TCP PROBE & TOUCH UI)
// ============================================================================

// Quick NetBIOS NBSTAT query (UDP 137) to resolve host network name
bool queryNetbiosHostName(const uint8_t ip[4], char* outName, size_t outLen) {
  if (outLen < 2) return false;
  outName[0] = '\0';

  static const uint8_t nbQuery[50] = {
    0xA2, 0x48, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x20, 0x43, 0x4B, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41,
    0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41,
    0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x41, 0x00, 0x00, 0x21,
    0x00, 0x01
  };

  WiFiUDP udp;
  if (!udp.begin(0)) return false;

  IPAddress target(ip[0], ip[1], ip[2], ip[3]);
  udp.beginPacket(target, 137);
  udp.write(nbQuery, sizeof(nbQuery));
  udp.endPacket();

  uint32_t t0 = millis();
  while ((millis() - t0) < 90UL) {
    int pktLen = udp.parsePacket();
    if (pktLen >= 75) {
      uint8_t buf[128];
      int r = udp.read(buf, (pktLen < (int)sizeof(buf)) ? pktLen : (int)sizeof(buf));
      if (r >= 75 && buf[56] > 0) {
        size_t pos = 0;
        for (int i = 0; i < 15 && pos + 1 < outLen; i++) {
          char ch = (char)buf[57 + i];
          if (ch >= 33 && ch <= 126) {
            outName[pos++] = ch;
          } else if (ch == ' ' && pos > 0) {
            break;
          }
        }
        outName[pos] = '\0';
        udp.stop();
        return (pos > 0);
      }
    }
    delay(2);
  }
  udp.stop();
  return false;
}

// Add discovered subnet host (with duplicate guard and OUI vendor lookup)
void addLanHostEntry(const uint8_t ip[4], const uint8_t mac[6], bool isGw, bool isSelf, int16_t rttMs) {
  if (lanHostCount >= HOSTS_SCAN_MAX) return;
  for (int16_t i = 0; i < lanHostCount; i++) {
    if (memcmp(lanHosts[i].ip, ip, 4) == 0) return;
  }

  LanHostEntry& h = lanHosts[lanHostCount];
  memset(&h, 0, sizeof(LanHostEntry));
  memcpy(h.ip, ip, 4);
  memcpy(h.mac, mac, 6);
  snprintf(h.ipStr, sizeof(h.ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  snprintf(h.macStr, sizeof(h.macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  strncpy(h.vendor, lookupOuiVendor(mac), sizeof(h.vendor) - 1);
  h.isGateway     = isGw;
  h.isSelf        = isSelf;
  h.rttMs         = rttMs;
  h.detailsProbed = isSelf;
  strncpy(h.openPorts, isSelf ? "Local Watch" : "Not probed", sizeof(h.openPorts) - 1);

  if (isSelf) {
    strncpy(h.name, "T-Watch S3 (Self)", sizeof(h.name) - 1);
    strncpy(h.role, "This Watch", sizeof(h.role) - 1);
  } else if (isGw) {
    if (strcmp(h.vendor, "Unknown") != 0) {
      snprintf(h.name, sizeof(h.name), "%s Router", h.vendor);
    } else {
      strncpy(h.name, "Gateway Router", sizeof(h.name) - 1);
    }
    strncpy(h.role, "Gateway", sizeof(h.role) - 1);
  } else {
    if (strcmp(h.vendor, "Unknown") != 0) {
      snprintf(h.name, sizeof(h.name), "%s-%u", h.vendor, (unsigned)ip[3]);
    } else {
      snprintf(h.name, sizeof(h.name), "Host-%u", (unsigned)ip[3]);
    }
    strncpy(h.role, "LAN Host", sizeof(h.role) - 1);
  }
  lanHostCount++;
}

// Sort hosts by last IP octet (gateway and own watch pinned at top)
void sortLanHosts() {
  for (int16_t i = 0; i < lanHostCount - 1; i++) {
    for (int16_t j = i + 1; j < lanHostCount; j++) {
      uint16_t keyI = lanHosts[i].isGateway ? 0 : (lanHosts[i].isSelf ? 1 : (uint16_t)(10 + lanHosts[i].ip[3]));
      uint16_t keyJ = lanHosts[j].isGateway ? 0 : (lanHosts[j].isSelf ? 1 : (uint16_t)(10 + lanHosts[j].ip[3]));
      if (keyJ < keyI) {
        LanHostEntry tmp = lanHosts[i];
        lanHosts[i] = lanHosts[j];
        lanHosts[j] = tmp;
      }
    }
  }
}

// Stop active host scan
void stopHostsScan() {
  hostsScanRunning    = false;
  hostsScanWaitingArp = false;
}

// Start non-blocking ARP scan of current Wi-Fi subnet
void startHostsScan() {
  stopHostsScan();
  lanHostCount      = 0;
  hostsScrollOffset = 0;
  hostsSelectedIdx  = -1;

  if (WiFi.status() != WL_CONNECTED) {
    hostsView = HOSTS_VIEW_NO_WIFI;
    hostsSubnetLabel[0] = '\0';
    return;
  }

  IPAddress localIp = WiFi.localIP();
  IPAddress gwIp    = WiFi.gatewayIP();
  hostsScanNetPrefix[0] = localIp[0];
  hostsScanNetPrefix[1] = localIp[1];
  hostsScanNetPrefix[2] = localIp[2];
  snprintf(hostsSubnetLabel, sizeof(hostsSubnetLabel), "%u.%u.%u.0/24",
           localIp[0], localIp[1], localIp[2]);

  // Add our own watch to the discovered hosts list
  uint8_t selfIp[4]  = { localIp[0], localIp[1], localIp[2], localIp[3] };
  uint8_t selfMac[6] = { 0 };
  WiFi.macAddress(selfMac);
  addLanHostEntry(selfIp, selfMac, false, true, 0);

  // Try reading gateway immediately from current lwIP ARP table
  if (gwIp[0] != 0) {
    ip4_addr_t gwAddr;
    IP4_ADDR(&gwAddr, gwIp[0], gwIp[1], gwIp[2], gwIp[3]);
    struct eth_addr* ethRet = NULL;
    const ip4_addr_t* ipRet = NULL;
    int8_t found = -1;
    uint8_t gwMac[6] = {0};
#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
    LOCK_TCPIP_CORE();
#endif
    if (netif_default != NULL && netif_default->hwaddr_len == 6) {
      found = etharp_find_addr(netif_default, &gwAddr, &ethRet, &ipRet);
      if (found >= 0 && ethRet != NULL) {
        memcpy(gwMac, ethRet->addr, 6);
      }
    }
#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
    UNLOCK_TCPIP_CORE();
#endif
    if (found >= 0) {
      uint8_t gwBytes[4] = { gwIp[0], gwIp[1], gwIp[2], gwIp[3] };
      addLanHostEntry(gwBytes, gwMac, true, false, 2);
    }
  }

  hostsScanNextHost   = 1;
  hostsScanBatchStart = 1;
  hostsScanBatchCount = 0;
  hostsScanWaitingArp = false;
  hostsScanRunning    = true;
  hostsView           = HOSTS_VIEW_SCANNING;
}

// Incremental subnet ARP scan step (batches of 6 IPs to avoid overflowing lwIP ARP table)
void updateHostsScan() {
  if (!hostsScanRunning || currentScreen != SCREEN_HOSTS_SCAN) return;

  if (WiFi.status() != WL_CONNECTED) {
    stopHostsScan();
    hostsView = HOSTS_VIEW_NO_WIFI;
    renderCurrentScreen();
    return;
  }

  uint32_t now = millis();
  IPAddress localIp = WiFi.localIP();
  IPAddress gwIp    = WiFi.gatewayIP();

  if (!hostsScanWaitingArp) {
    if (hostsScanNextHost > 254) {
      sortLanHosts();
      hostsScanRunning = false;
      hostsView = HOSTS_VIEW_LIST;
      renderCurrentScreen();
      return;
    }

    hostsScanBatchStart = hostsScanNextHost;
    hostsScanBatchCount = 0;

#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
    LOCK_TCPIP_CORE();
#endif
    if (netif_default != NULL && netif_default->hwaddr_len == 6) {
      while (hostsScanNextHost <= 254 && hostsScanBatchCount < HOSTS_ARP_BATCH_SIZE) {
        uint8_t hOct = (uint8_t)hostsScanNextHost;
        hostsScanNextHost++;
        hostsScanBatchCount++;
        if (hOct == localIp[3]) continue;
        ip4_addr_t targetIp;
        IP4_ADDR(&targetIp, hostsScanNetPrefix[0], hostsScanNetPrefix[1], hostsScanNetPrefix[2], hOct);
        etharp_request(netif_default, &targetIp);
      }
    } else {
      hostsScanNextHost = 255;
    }
#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
    UNLOCK_TCPIP_CORE();
#endif

    hostsScanWaitingArp  = true;
    hostsScanBatchSentMs = now;
    renderCurrentScreen();
    return;
  }

  // Wait 45 ms for ARP replies from the current batch of 6 addresses
  if ((now - hostsScanBatchSentMs) < 45UL) return;

  uint8_t foundIps[HOSTS_ARP_BATCH_SIZE][4];
  uint8_t foundMacs[HOSTS_ARP_BATCH_SIZE][6];
  uint8_t foundCnt = 0;

#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
  LOCK_TCPIP_CORE();
#endif
  if (netif_default != NULL && netif_default->hwaddr_len == 6) {
    for (uint8_t k = 0; k < hostsScanBatchCount; k++) {
      uint16_t hostVal = (uint16_t)(hostsScanBatchStart + k);
      if (hostVal > 254 || hostVal == localIp[3]) continue;
      ip4_addr_t targetIp;
      IP4_ADDR(&targetIp, hostsScanNetPrefix[0], hostsScanNetPrefix[1], hostsScanNetPrefix[2], (uint8_t)hostVal);
      struct eth_addr* ethRet = NULL;
      const ip4_addr_t* ipRet = NULL;
      if (etharp_find_addr(netif_default, &targetIp, &ethRet, &ipRet) >= 0 && ethRet != NULL) {
        if (foundCnt < HOSTS_ARP_BATCH_SIZE) {
          foundIps[foundCnt][0] = hostsScanNetPrefix[0];
          foundIps[foundCnt][1] = hostsScanNetPrefix[1];
          foundIps[foundCnt][2] = hostsScanNetPrefix[2];
          foundIps[foundCnt][3] = (uint8_t)hostVal;
          memcpy(foundMacs[foundCnt], ethRet->addr, 6);
          foundCnt++;
        }
      }
    }
  }
#if defined(LWIP_TCPIP_CORE_LOCKING) && LWIP_TCPIP_CORE_LOCKING
  UNLOCK_TCPIP_CORE();
#endif

  int16_t approxRtt = (int16_t)(now - hostsScanBatchSentMs);
  if (approxRtt > 45) approxRtt = 45;
  for (uint8_t f = 0; f < foundCnt; f++) {
    bool isGw = (foundIps[f][0] == gwIp[0] && foundIps[f][1] == gwIp[1] &&
                 foundIps[f][2] == gwIp[2] && foundIps[f][3] == gwIp[3]);
    addLanHostEntry(foundIps[f], foundMacs[f], isGw, false, approxRtt);
  }

  hostsScanWaitingArp = false;
  if (hostsScanNextHost > 254) {
    sortLanHosts();
    hostsScanRunning = false;
    hostsView = HOSTS_VIEW_LIST;
  }
  renderCurrentScreen();
}

// Query NetBIOS name and common TCP ports of selected host when opening detail card
void probeSelectedHostDetails(int16_t idx) {
  if (idx < 0 || idx >= lanHostCount) return;
  LanHostEntry& h = lanHosts[idx];
  if (h.detailsProbed || h.isSelf || WiFi.status() != WL_CONNECTED) return;

  char nbName[24];
  if (queryNetbiosHostName(h.ip, nbName, sizeof(nbName))) {
    strncpy(h.name, nbName, sizeof(h.name) - 1);
    h.name[sizeof(h.name) - 1] = '\0';
  }

  static const uint16_t probePorts[5] = { 80, 443, 22, 53, 8080 };
  IPAddress ip(h.ip[0], h.ip[1], h.ip[2], h.ip[3]);
  char portBuf[24] = "";
  int16_t bestRtt = -1;

  for (uint8_t p = 0; p < 5; p++) {
    WiFiClient cli;
    uint32_t t0 = millis();
    if (cli.connect(ip, probePorts[p], 65)) {
      int16_t dt = (int16_t)(millis() - t0);
      if (bestRtt < 0 || dt < bestRtt) bestRtt = dt;
      cli.stop();
      char tmp[8];
      snprintf(tmp, sizeof(tmp), "%s%u", (portBuf[0] != '\0') ? "," : "", (unsigned)probePorts[p]);
      if (strlen(portBuf) + strlen(tmp) < sizeof(portBuf)) {
        strcat(portBuf, tmp);
      }
    }
  }

  if (bestRtt >= 0) h.rttMs = bestRtt;
  if (portBuf[0] != '\0') {
    strncpy(h.openPorts, portBuf, sizeof(h.openPorts) - 1);
  } else {
    strncpy(h.openPorts, "None (22/53/80/443)", sizeof(h.openPorts) - 1);
  }
  h.detailsProbed = true;
}

// Draw Hosts scan screen
void drawHostsScanScreen() {
  canvas.fillScreen(COLOR_BG);
  drawTopStatusBar();
  drawTopLeftCloseIcon();

  if (hostsView == HOSTS_VIEW_NO_WIFI) {
    canvas.fillRoundRect(10, 46, 220, 174, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(10, 46, 220, 174, 8, COLOR_WARN);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_WARN, COLOR_HEX_FILL);
    canvas.drawString("Hosts scan", 120, 82);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString("Wi-Fi not connected", 120, 120);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("Connect to Wi-Fi network first", 120, 152);
    canvas.drawString("Press X to return to menu", 120, 174);
    return;
  }

  if (hostsView == HOSTS_VIEW_SCANNING) {
    uint16_t done = (hostsScanNextHost > 1) ? (uint16_t)(hostsScanNextHost - 1) : 0;
    if (done > 254) done = 254;
    uint8_t pct = (uint8_t)(((uint32_t)done * 100UL) / 254UL);

    canvas.fillRoundRect(10, 46, 220, 174, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(10, 46, 220, 174, 8, COLOR_ACCENT);

    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(COLOR_ACCENT, COLOR_HEX_FILL);
    canvas.drawString("Scanning subnet...", 120, 74);

    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(COLOR_TEXT, COLOR_HEX_FILL);
    canvas.drawString(hostsSubnetLabel, 120, 100);

    // ARP scan progress bar
    int16_t barX = 24, barY = 122, barW = 192, barH = 14;
    canvas.fillRoundRect(barX, barY, barW, barH, 4, COLOR_BG);
    canvas.drawRoundRect(barX, barY, barW, barH, 4, COLOR_HEX_BORDER);
    int16_t fillW = (int16_t)(((uint32_t)pct * (uint32_t)(barW - 2)) / 100UL);
    if (fillW > 0) {
      canvas.fillRoundRect(barX + 1, barY + 1, fillW, barH - 2, 3, COLOR_ACCENT);
    }

    char statBuf[32];
    snprintf(statBuf, sizeof(statBuf), "%u%% (%u/254)  Found: %d",
             (unsigned)pct, (unsigned)done, (int)lanHostCount);
    canvas.setTextColor(COLOR_GREEN, COLOR_HEX_FILL);
    canvas.drawString(statBuf, 120, 156);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
    canvas.drawString("Press X to cancel", 120, 186);
    return;
  }

  if (hostsView == HOSTS_VIEW_LIST) {
    drawTopRightRescanIcon();

    // Scroll triangle buttons on top-right and bottom-right
    bool canUp = (hostsScrollOffset > 0);
    uint16_t upCol = canUp ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 34, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 34, 34, 44, 6, upCol);
    canvas.fillTriangle(217, 46, 207, 64, 227, 64, upCol);

    bool canDown = (hostsScrollOffset + HOSTS_VISIBLE_ROWS < lanHostCount);
    uint16_t downCol = canDown ? COLOR_ACCENT : COLOR_HEX_BORDER;
    canvas.fillRoundRect(200, 190, 34, 44, 6, COLOR_HEX_FILL);
    canvas.drawRoundRect(200, 190, 34, 44, 6, downCol);
    canvas.fillTriangle(217, 222, 207, 204, 227, 204, downCol);

    char cntBuf[16];
    snprintf(cntBuf, sizeof(cntBuf), "%d/%d",
             (lanHostCount > 0) ? (int)(hostsScrollOffset + 1) : 0, (int)lanHostCount);
    canvas.setFont(&fonts::Font0);
    canvas.setTextDatum(middle_center);
    canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
    canvas.drawString(cntBuf, 217, 134);

    if (lanHostCount == 0) {
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_BG);
      canvas.drawString("No hosts found", 100, 134);
      return;
    }

    for (int16_t row = 0; row < HOSTS_VISIBLE_ROWS; row++) {
      int16_t idx = hostsScrollOffset + row;
      if (idx >= lanHostCount) break;
      const LanHostEntry& h = lanHosts[idx];
      int16_t ry = (int16_t)(34 + row * 41);
      uint16_t fillCol = (h.isGateway || h.isSelf) ? COLOR_HEX_ACTIVE : COLOR_HEX_FILL;
      uint16_t bordCol = h.isGateway ? COLOR_WARN : (h.isSelf ? COLOR_GREEN : COLOR_ACCENT);

      canvas.fillRoundRect(6, ry, 188, 37, 5, fillCol);
      canvas.drawRoundRect(6, ry, 188, 37, 5, bordCol);

      char nameCut[22];
      strncpy(nameCut, h.name, 20);
      nameCut[20] = '\0';
      canvas.setTextDatum(top_left);
      canvas.setFont(&fonts::Font2);
      canvas.setTextColor(h.isGateway ? COLOR_WARN : (h.isSelf ? COLOR_GREEN : COLOR_TEXT), fillCol);
      canvas.drawString(nameCut, 12, ry + 3);

      canvas.setFont(&fonts::Font0);
      canvas.setTextColor(COLOR_ACCENT, fillCol);
      canvas.drawString(h.ipStr, 12, ry + 23);

      canvas.setTextDatum(top_right);
      canvas.setTextColor(COLOR_SUBTEXT, fillCol);
      canvas.drawString(h.role, 188, ry + 23);
    }
    return;
  }

  // HOSTS_VIEW_DETAIL: basic information about selected network host
  if (hostsSelectedIdx >= 0 && hostsSelectedIdx < lanHostCount) {
    const LanHostEntry& h = lanHosts[hostsSelectedIdx];
    canvas.fillRoundRect(8, 33, 224, 151, 8, COLOR_HEX_FILL);
    canvas.drawRoundRect(8, 33, 224, 151, 8, h.isGateway ? COLOR_WARN : COLOR_ACCENT);

    canvas.setTextDatum(top_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(h.isGateway ? COLOR_WARN : COLOR_ACCENT, COLOR_HEX_FILL);
    char titleCut[22];
    strncpy(titleCut, h.name, 20);
    titleCut[20] = '\0';
    canvas.drawString(titleCut, 120, 39);
    canvas.drawFastHLine(16, 58, 208, COLOR_HEX_BORDER);

    const char* labels[6] = { "IP:", "MAC:", "Vendor:", "Role:", "RTT:", "Ports:" };
    char rttBuf[16];
    snprintf(rttBuf, sizeof(rttBuf), "%d ms", (int)h.rttMs);
    const char* vals[6] = { h.ipStr, h.macStr, h.vendor, h.role, rttBuf, h.openPorts };

    canvas.setFont(&fonts::Font0);
    for (uint8_t r = 0; r < 6; r++) {
      int16_t ly = (int16_t)(66 + r * 19);
      canvas.setTextDatum(top_left);
      canvas.setTextColor(COLOR_SUBTEXT, COLOR_HEX_FILL);
      canvas.drawString(labels[r], 16, ly);

      canvas.setTextDatum(top_right);
      canvas.setTextColor((r == 0) ? COLOR_ACCENT : ((r == 2) ? COLOR_GREEN : COLOR_TEXT), COLOR_HEX_FILL);
      canvas.drawString(vals[r], 224, ly);
    }
  }

  // OK button to return to hosts list
  canvas.fillRoundRect(56, 192, 128, 40, 8, COLOR_HEX_ACTIVE);
  canvas.drawRoundRect(56, 192, 128, 40, 8, COLOR_GREEN);
  canvas.setTextDatum(middle_center);
  canvas.setFont(&fonts::Font2);
  canvas.setTextColor(COLOR_GREEN, COLOR_HEX_ACTIVE);
  canvas.drawString("OK", 120, 212);
}

// Handle touch events on Hosts scan screen
void handleHostsScanScreenTap(int16_t x, int16_t y) {
  // Top-left X -> stop scan and return to main menu
  if (x <= 44 && y <= 34) {
    stopHostsScan();
    currentScreen = SCREEN_MAIN_MENU;
    renderCurrentScreen();
    return;
  }

  if (hostsView == HOSTS_VIEW_LIST) {
    // Rescan button in top-right corner
    if (x >= 196 && y <= 34) {
      startHostsScan();
      renderCurrentScreen();
      return;
    }
    // Scroll up (top-right triangle)
    if (x >= 196 && y >= 32 && y <= 94) {
      if (hostsScrollOffset > 0) {
        hostsScrollOffset--;
        renderCurrentScreen();
      }
      return;
    }
    // Scroll down (bottom-right triangle)
    if (x >= 196 && y >= 178 && y <= 239) {
      if (hostsScrollOffset + HOSTS_VISIBLE_ROWS < lanHostCount) {
        hostsScrollOffset++;
        renderCurrentScreen();
      }
      return;
    }
    // Select host -> probe details and show host info
    if (x >= 4 && x <= 195 && y >= 34 && y < 34 + HOSTS_VISIBLE_ROWS * 41) {
      int16_t row = (int16_t)((y - 34) / 41);
      int16_t idx = (int16_t)(hostsScrollOffset + row);
      if (idx >= 0 && idx < lanHostCount) {
        hostsSelectedIdx = idx;
        probeSelectedHostDetails(idx);
        hostsView = HOSTS_VIEW_DETAIL;
        renderCurrentScreen();
      }
      return;
    }
  } else if (hostsView == HOSTS_VIEW_DETAIL) {
    if (x >= 52 && x <= 188 && y >= 186 && y <= 236) {
      hostsView = HOSTS_VIEW_LIST;
      hostsSelectedIdx = -1;
      renderCurrentScreen();
      return;
    }
  }
}

#endif // APP_HOSTS_SCAN_H
