#include "ThermometerRenderer.h"

#include <GfxRenderer.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "fontIds.h"

namespace thermometer_ui {
namespace {

// 7-segment bitmasks:
//   bit 0 = top (a)
//   bit 1 = top-right (b)
//   bit 2 = bottom-right (c)
//   bit 3 = bottom (d)
//   bit 4 = bottom-left (e)
//   bit 5 = top-left (f)
//   bit 6 = middle (g)
uint8_t digitMask(char c) {
  switch (c) {
    case '0': return 0b0111111;
    case '1': return 0b0000110;
    case '2': return 0b1011011;
    case '3': return 0b1001111;
    case '4': return 0b1100110;
    case '5': return 0b1101101;
    case '6': return 0b1111101;
    case '7': return 0b0000111;
    case '8': return 0b1111111;
    case '9': return 0b1101111;
    case '-': return 0b1000000;
    case 'F': return 0b1110001;
    case 'C': return 0b0111001;
    default: return 0;
  }
}

int glyphWidth(char c, int digitW, int stroke) {
  if (c == '.') return stroke + 6;
  if (c == 'o') return stroke * 2 + 8;  // degree ring
  if (c == '%') return digitW * 3 / 4;
  if (c == '-') return digitW * 2 / 3;
  if (c == '1') return digitW * 5 / 8;
  return digitW;
}

int measureBigString(const char* text, int digitW, int stroke, int gap) {
  int total = 0;
  const size_t len = std::strlen(text);
  for (size_t i = 0; i < len; ++i) {
    total += glyphWidth(text[i], digitW, stroke);
    if (i + 1 < len) total += gap;
  }
  return total;
}

void drawSevenSegChar(const GfxRenderer& r, char c, int x, int y, int w, int h, int t) {
  const int rad = std::max(2, t / 3);
  const int midY = y + (h - t) / 2;
  const int halfH = (h - t) / 2;

  if (c == '.') {
    r.fillRoundedRect(x + 2, y + h - t - 1, t + 1, t + 1, rad, Color::Black);
    return;
  }

  if (c == 'o') {
    // Crisp hollow degree ring aligned near top
    const int d = std::max(14, t * 2 + 6);
    const int ringT = std::max(3, t / 2);
    r.fillRoundedRect(x + 2, y + 2, d, d, d / 2, Color::Black);
    r.fillRoundedRect(x + 2 + ringT, y + 2 + ringT, d - ringT * 2, d - ringT * 2, (d - ringT * 2) / 2, Color::White);
    return;
  }

  if (c == '%') {
    const int cw = glyphWidth('%', w, t);
    const int ring = std::max(10, t + 6);
    const int inner = std::max(4, ring - std::max(3, t / 2) * 2);
    const int inset = (ring - inner) / 2;
    r.fillRoundedRect(x, y + 2, ring, ring, ring / 2, Color::Black);
    r.fillRoundedRect(x + inset, y + 2 + inset, inner, inner, inner / 2, Color::White);

    r.fillRoundedRect(x + cw - ring, y + h - ring - 2, ring, ring, ring / 2, Color::Black);
    r.fillRoundedRect(x + cw - ring + inset, y + h - ring - 2 + inset, inner, inner, inner / 2, Color::White);

    r.drawLine(x + cw - 3, y + 4, x + 3, y + h - 4, std::max(3, t * 2 / 3), true);
    return;
  }

  if (c == '1') {
    const int cw = glyphWidth('1', w, t);
    const int rx = x + cw - t;
    r.fillRoundedRect(rx, y, t, h, rad, Color::Black);
    return;
  }

  if (c == '-') {
    const int cw = glyphWidth('-', w, t);
    r.fillRoundedRect(x + 2, midY, cw - 4, t, rad, Color::Black);
    return;
  }

  const uint8_t mask = digitMask(c);
  if (mask == 0) return;

  const int hInset = std::max(1, t / 4);
  const int vGap = std::max(1, t / 5);

  if (mask & 0b0000001) {  // top
    r.fillRoundedRect(x + hInset, y, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0000010) {  // top-right
    r.fillRoundedRect(x + w - t, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b0000100) {  // bottom-right
    r.fillRoundedRect(x + w - t, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0001000) {  // bottom
    r.fillRoundedRect(x + hInset, y + h - t, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0010000) {  // bottom-left
    r.fillRoundedRect(x, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0100000) {  // top-left
    r.fillRoundedRect(x, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b1000000) {  // middle
    r.fillRoundedRect(x + hInset, midY, w - hInset * 2, t, rad, Color::Black);
  }
}

void drawBigStringCentered(const GfxRenderer& r, int centerX, int y, const char* text, int digitW, int digitH,
                           int stroke, int gap) {
  const int totalW = measureBigString(text, digitW, stroke, gap);
  int x = centerX - totalW / 2;
  const size_t len = std::strlen(text);
  for (size_t i = 0; i < len; ++i) {
    drawSevenSegChar(r, text[i], x, y, digitW, digitH, stroke);
    x += glyphWidth(text[i], digitW, stroke) + gap;
  }
}

void drawTextCenteredInBox(const GfxRenderer& r, int fontId, EpdFontFamily::Style style, int boxX, int boxY, int boxW,
                           int boxH, const char* text, bool black) {
  const int textW = r.getTextWidth(fontId, text, style);
  const int ascender = r.getFontAscenderSize(fontId);
  int inkH = ascender * 3 / 4;
  const auto it = r.getFontMap().find(fontId);
  if (it != r.getFontMap().end()) {
    if (const auto g = it->second.getGlyph('0', style)) {
      inkH = static_cast<int>(g->height);
    }
  }
  const int textX = boxX + (boxW - textW) / 2;
  // Baseline lands at textY + ascender; center [baseline - inkH .. baseline] in [boxY .. boxY + boxH].
  const int textY = boxY + (boxH + inkH) / 2 - ascender;
  r.drawText(fontId, textX, textY, text, black, style);
}

void formatUpdatedText(const SwitchBotReading& reading, const ThermometerViewConfig& cfg, char* buf, size_t cap) {
  if (!reading.valid) {
    std::snprintf(buf, cap, "Listening for SwitchBot BLE...");
    return;
  }

  if (reading.updatedEpoch >= 1704067200) {
    const time_t t = static_cast<time_t>(reading.updatedEpoch);
    struct tm tmLocal {};
    localtime_r(&t, &tmLocal);
    if (cfg.clockFormat == 1) {
      int hour12 = tmLocal.tm_hour % 12;
      if (hour12 == 0) hour12 = 12;
      const char* ampm = tmLocal.tm_hour >= 12 ? "PM" : "AM";
      std::snprintf(buf, cap, "%s %d:%02d %s", cfg.isCachedReading ? "Last seen" : "Updated", hour12, tmLocal.tm_min,
                    ampm);
    } else {
      std::snprintf(buf, cap, "%s %02d:%02d", cfg.isCachedReading ? "Last seen" : "Updated", tmLocal.tm_hour,
                    tmLocal.tm_min);
    }
    return;
  }

  if (!cfg.isScreensaver && cfg.nowMs >= reading.updatedAtMs && reading.updatedAtMs > 0) {
    const uint32_t ageSec = (cfg.nowMs - reading.updatedAtMs) / 1000;
    if (ageSec < 5) {
      std::snprintf(buf, cap, "Updated just now");
    } else if (ageSec < 60) {
      std::snprintf(buf, cap, "Updated %lus ago", static_cast<unsigned long>(ageSec));
    } else {
      std::snprintf(buf, cap, "Updated %lum %lus ago", static_cast<unsigned long>(ageSec / 60),
                    static_cast<unsigned long>(ageSec % 60));
    }
    return;
  }

  std::snprintf(buf, cap, "%s", cfg.isCachedReading ? "Showing last known reading" : "Updated via BLE");
}

void drawDottedHLine(const GfxRenderer& r, int x0, int x1, int y, int step = 6) {
  for (int x = x0; x <= x1; x += step) {
    r.drawPixel(x, y, true);
  }
}

void drawDottedVLine(const GfxRenderer& r, int x, int y0, int y1, int step = 6) {
  for (int y = y0; y <= y1; y += step) {
    r.drawPixel(x, y, true);
  }
}

void drawHistoryChart12h(const GfxRenderer& renderer, int cardX, int cardY, int cardW, int cardH,
                         const SwitchBotReading& reading, const ThermometerViewConfig& cfg) {
  renderer.drawRoundedRect(cardX, cardY, cardW, cardH, 2, 16, true);

  const int headerY = cardY + 12;
  renderer.drawText(UI_10_FONT_ID, cardX + 16, headerY, "LAST 12H", true, EpdFontFamily::BOLD);

  const int plotX = cardX + 54;
  const int plotW = cardW - 70;
  const int plotY = cardY + 42;
  const int plotH = 104;

  const SwitchBotTempHistory12h* hist = cfg.history12h;
  const bool macMatches =
      hist != nullptr && hist->mac[0] != '\0' &&
      (!reading.valid || reading.mac[0] == '\0' || std::strcmp(hist->mac, reading.mac) == 0);

  int validCount = 0;
  float minV = 1000.0f;
  float maxV = -1000.0f;
  if (macMatches) {
    for (int i = 0; i < kChartBucketCount; ++i) {
      if (hist->tempTenthsC[i] == kChartEmptySample) continue;
      const float tc = static_cast<float>(hist->tempTenthsC[i]) * 0.1f;
      const float v = cfg.useCelsius ? tc : (tc * 9.0f / 5.0f + 32.0f);
      if (v < minV) minV = v;
      if (v > maxV) maxV = v;
      ++validCount;
    }
  }

  // Subtle dotted grid lines (horizontal: top/mid/bottom, vertical: -9h/-6h/-3h)
  drawDottedHLine(renderer, plotX, plotX + plotW, plotY, 6);
  drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH / 2, 6);
  drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH, 4);
  drawDottedVLine(renderer, plotX + plotW / 4, plotY, plotY + plotH, 6);
  drawDottedVLine(renderer, plotX + plotW / 2, plotY, plotY + plotH, 6);
  drawDottedVLine(renderer, plotX + (plotW * 3) / 4, plotY, plotY + plotH, 6);

  // Bottom X-axis labels
  const int xLabelY = plotY + plotH + 10;
  renderer.drawText(SMALL_FONT_ID, plotX, xLabelY, "-12h", true, EpdFontFamily::REGULAR);
  const int midLblW = renderer.getTextWidth(SMALL_FONT_ID, "-6h", EpdFontFamily::REGULAR);
  renderer.drawText(SMALL_FONT_ID, plotX + (plotW - midLblW) / 2, xLabelY, "-6h", true, EpdFontFamily::REGULAR);
  const int nowLblW = renderer.getTextWidth(SMALL_FONT_ID, "Now", EpdFontFamily::REGULAR);
  renderer.drawText(SMALL_FONT_ID, plotX + plotW - nowLblW, xLabelY, "Now", true, EpdFontFamily::REGULAR);

  if (validCount == 0) {
    renderer.drawCenteredText(UI_10_FONT_ID, plotY + 28, "Collecting 12h history...", true, EpdFontFamily::REGULAR);
    renderer.drawCenteredText(SMALL_FONT_ID, plotY + 58, "Plug USB to load sensor history", true,
                              EpdFontFamily::REGULAR);
    return;
  }

  // Range summary in top-right of chart card
  char rangeBuf[40];
  std::snprintf(rangeBuf, sizeof(rangeBuf), "L %.1f°  H %.1f°", minV, maxV);
  const int rangeW = renderer.getTextWidth(SMALL_FONT_ID, rangeBuf, EpdFontFamily::REGULAR);
  renderer.drawText(SMALL_FONT_ID, cardX + cardW - 16 - rangeW, headerY + 2, rangeBuf, true, EpdFontFamily::REGULAR);

  // Clean integer Y-axis bounds with minimum 2° span and even range for clean midpoint tick
  float yMin = std::floor(minV - 0.3f);
  float yMax = std::ceil(maxV + 0.3f);
  if (yMax - yMin < 2.0f) {
    const float mid = 0.5f * (minV + maxV);
    yMin = std::floor(mid - 1.0f);
    yMax = std::ceil(mid + 1.0f);
  }
  if ((static_cast<int>(std::lround(yMax - yMin)) & 1) != 0) {
    yMax += 1.0f;
  }
  const float ySpan = std::max(2.0f, yMax - yMin);

  const int yTicks[3] = {static_cast<int>(std::lround(yMax)),
                         static_cast<int>(std::lround(0.5f * (yMin + yMax))),
                         static_cast<int>(std::lround(yMin))};
  const int yTickPos[3] = {plotY, plotY + plotH / 2, plotY + plotH};
  const int smallAsc = renderer.getFontAscenderSize(SMALL_FONT_ID);
  for (int t = 0; t < 3; ++t) {
    char tBuf[12];
    std::snprintf(tBuf, sizeof(tBuf), "%d°", yTicks[t]);
    const int tw = renderer.getTextWidth(SMALL_FONT_ID, tBuf, EpdFontFamily::REGULAR);
    const int ty = yTickPos[t] - smallAsc / 2 - 2;
    renderer.drawText(SMALL_FONT_ID, plotX - 8 - tw, ty, tBuf, true, EpdFontFamily::REGULAR);
  }

  // Plot connected temperature curve (connect gaps up to 30 min = 3 buckets)
  int prevIdx = -1;
  int prevX = 0;
  int prevY = 0;
  bool prevConnected = false;
  int lastX = -1;
  int lastY = -1;

  for (int i = 0; i < kChartBucketCount; ++i) {
    if (hist->tempTenthsC[i] == kChartEmptySample) continue;
    const float tc = static_cast<float>(hist->tempTenthsC[i]) * 0.1f;
    const float v = cfg.useCelsius ? tc : (tc * 9.0f / 5.0f + 32.0f);

    const int px = plotX + (i * plotW) / (kChartBucketCount - 1);
    const float norm = std::max(0.0f, std::min(1.0f, (v - yMin) / ySpan));
    const int py = plotY + plotH - static_cast<int>(std::lround(norm * static_cast<float>(plotH)));

    if (prevIdx >= 0 && (i - prevIdx) <= 3) {
      renderer.drawLine(prevX, prevY, px, py, 3, true);
      prevConnected = true;
    } else {
      if (prevIdx >= 0 && !prevConnected) {
        renderer.fillRoundedRect(prevX - 2, prevY - 2, 5, 5, 2, Color::Black);
      }
      prevConnected = false;
    }

    prevIdx = i;
    prevX = px;
    prevY = py;
    lastX = px;
    lastY = py;
  }

  // Highlight latest sample point
  if (lastX >= 0) {
    renderer.fillRoundedRect(lastX - 4, lastY - 4, 9, 9, 4, Color::Black);
  }
  if (validCount == 1) {
    renderer.drawText(SMALL_FONT_ID, plotX + 12, plotY + plotH / 2 - 8, "Building 12h trend...", true,
                      EpdFontFamily::REGULAR);
  }
}

}  // namespace

void renderDashboard(const GfxRenderer& renderer, const SwitchBotReading& reading, const ThermometerViewConfig& cfg) {
  renderer.clearScreen();

  const int W = renderer.getScreenWidth();
  const int H = renderer.getScreenHeight();
  const int padX = 28;
  const int contentW = W - padX * 2;
  const int centerX = W / 2;

  // --- Top Header Bar ---
  const int headerY = 22;
  renderer.drawText(UI_12_FONT_ID, padX, headerY, "SWITCHBOT", true, EpdFontFamily::BOLD);

  char modeBadge[24];
  if (cfg.isScreensaver) {
    if (cfg.refreshMinutes >= 60 && (cfg.refreshMinutes % 60 == 0)) {
      std::snprintf(modeBadge, sizeof(modeBadge), "SLEEP %uh", static_cast<unsigned>(cfg.refreshMinutes / 60));
    } else {
      std::snprintf(modeBadge, sizeof(modeBadge), "SLEEP %um", static_cast<unsigned>(cfg.refreshMinutes));
    }
  } else {
    std::snprintf(modeBadge, sizeof(modeBadge), "LIVE");
  }

  int rightEdge = W - padX;
  if (cfg.deviceBatteryPct >= 0) {
    char batBuf[16];
    std::snprintf(batBuf, sizeof(batBuf), "X4 %d%%", cfg.deviceBatteryPct);
    const int batW = renderer.getTextWidth(UI_10_FONT_ID, batBuf);
    renderer.drawText(UI_10_FONT_ID, rightEdge - batW, headerY + 3, batBuf, true, EpdFontFamily::REGULAR);
    rightEdge -= batW + 14;
  }

  const int badgeTextW = renderer.getTextWidth(SMALL_FONT_ID, modeBadge, EpdFontFamily::BOLD);
  const int badgeW = badgeTextW + 20;
  const int badgeH = 26;
  const int badgeX = rightEdge - badgeW;
  const int badgeY = headerY;
  renderer.fillRoundedRect(badgeX, badgeY, badgeW, badgeH, badgeH / 2, Color::Black);
  drawTextCenteredInBox(renderer, SMALL_FONT_ID, EpdFontFamily::BOLD, badgeX, badgeY, badgeW, badgeH, modeBadge, false);

  renderer.drawLine(padX, headerY + 34, W - padX, headerY + 34, 2, true);

  // --- Hero Temperature Card (no redundant unit subtitle) ---
  const int heroY = 70;
  const int heroH = 222;
  renderer.drawRoundedRect(padX, heroY, contentW, heroH, 2, 18, true);

  if (reading.valid) {
    const float primary = cfg.useCelsius ? reading.tempC : reading.tempF();
    const float secondary = cfg.useCelsius ? reading.tempF() : reading.tempC;

    char bigTemp[20];
    std::snprintf(bigTemp, sizeof(bigTemp), "%.1fo%c", primary, cfg.useCelsius ? 'C' : 'F');

    const int len = static_cast<int>(std::strlen(bigTemp));
    const int digitW = (len >= 7) ? 50 : (len == 6 ? 58 : 66);
    const int digitH = (len >= 7) ? 98 : (len == 6 ? 112 : 120);
    const int stroke = (len >= 7) ? 11 : 13;
    const int gap = (len >= 7) ? 10 : 12;

    const int bigY = heroY + 24 + (120 - digitH) / 2;
    drawBigStringCentered(renderer, centerX, bigY, bigTemp, digitW, digitH, stroke, gap);

    // Subtle alternate-unit capsule underneath (optically centered)
    char altBuf[32];
    std::snprintf(altBuf, sizeof(altBuf), "%.1f °%c", secondary, cfg.useCelsius ? 'F' : 'C');
    const int altW = renderer.getTextWidth(UI_12_FONT_ID, altBuf, EpdFontFamily::REGULAR);
    const int pillW = altW + 40;
    const int pillH = 38;
    const int pillX = centerX - pillW / 2;
    const int pillY = heroY + heroH - pillH - 18;
    renderer.drawRoundedRect(pillX, pillY, pillW, pillH, 1, pillH / 2, true);
    drawTextCenteredInBox(renderer, UI_12_FONT_ID, EpdFontFamily::REGULAR, pillX, pillY, pillW, pillH, altBuf, true);
  } else {
    renderer.drawCenteredText(UI_12_FONT_ID, heroY + 84, "Scanning for SwitchBot...", true, EpdFontFamily::BOLD);
    renderer.drawCenteredText(UI_10_FONT_ID, heroY + 122, "Waiting for BLE broadcast (W3400010)", true,
                              EpdFontFamily::REGULAR);
  }

  // --- Metric Cards Row (Humidity & Sensor Battery) ---
  const int cardGap = 18;
  const int cardY = heroY + heroH + 16;
  const int cardH = 128;
  const int cardW = (contentW - cardGap) / 2;

  // Left card: Humidity
  renderer.drawRoundedRect(padX, cardY, cardW, cardH, 2, 16, true);
  const char* humTitle = "HUMIDITY";
  const int humTitleW = renderer.getTextWidth(UI_10_FONT_ID, humTitle, EpdFontFamily::BOLD);
  renderer.drawText(UI_10_FONT_ID, padX + (cardW - humTitleW) / 2, cardY + 14, humTitle, true, EpdFontFamily::BOLD);

  if (reading.valid) {
    char humBuf[12];
    std::snprintf(humBuf, sizeof(humBuf), "%u%%", static_cast<unsigned>(reading.humidity));
    drawBigStringCentered(renderer, padX + cardW / 2, cardY + 50, humBuf, 30, 54, 7, 7);
  } else {
    drawBigStringCentered(renderer, padX + cardW / 2, cardY + 50, "--", 30, 54, 7, 7);
  }

  // Right card: Sensor Battery
  const int rightCardX = padX + cardW + cardGap;
  renderer.drawRoundedRect(rightCardX, cardY, cardW, cardH, 2, 16, true);
  const char* batTitle = "SENSOR BAT";
  const int batTitleW = renderer.getTextWidth(UI_10_FONT_ID, batTitle, EpdFontFamily::BOLD);
  renderer.drawText(UI_10_FONT_ID, rightCardX + (cardW - batTitleW) / 2, cardY + 14, batTitle, true,
                    EpdFontFamily::BOLD);

  if (reading.valid && reading.hasBattery) {
    char sbatBuf[12];
    std::snprintf(sbatBuf, sizeof(sbatBuf), "%u%%", static_cast<unsigned>(reading.battery));
    const int bw = (reading.battery >= 100) ? 26 : 30;
    drawBigStringCentered(renderer, rightCardX + cardW / 2, cardY + 50, sbatBuf, bw, 54, 6, 6);
  } else {
    drawBigStringCentered(renderer, rightCardX + cardW / 2, cardY + 50, "--", 30, 54, 7, 7);
  }

  // --- 12-Hour Temperature History Chart ---
  const int chartY = cardY + cardH + 16;
  const int chartH = 184;
  drawHistoryChart12h(renderer, padX, chartY, contentW, chartH, reading, cfg);

  // --- Compact Sensor Metadata Footer Card ---
  const int infoY = chartY + chartH + 14;
  const int infoH = 86;
  renderer.drawRoundedRect(padX, infoY, contentW, infoH, 1, 14, true);

  const bool hasThirdLine = (cfg.syncLine && cfg.syncLine[0] != '\0') || (cfg.sensorCount > 1 && !cfg.isScreensaver);

  char line1[80];
  if (reading.valid && reading.mac[0] != '\0') {
    if (cfg.sensorCount > 1) {
      std::snprintf(line1, sizeof(line1), "Sensor %d/%d  •  %s", cfg.sensorIndex + 1, cfg.sensorCount, reading.mac);
    } else if (reading.rssi != 0) {
      std::snprintf(line1, sizeof(line1), "Sensor %s  •  %d dBm", reading.mac, static_cast<int>(reading.rssi));
    } else {
      std::snprintf(line1, sizeof(line1), "Sensor %s", reading.mac);
    }
  } else {
    std::snprintf(line1, sizeof(line1), "SwitchBot Outdoor Meter (BLE)");
  }

  char line2[80];
  formatUpdatedText(reading, cfg, line2, sizeof(line2));
  if (reading.valid && reading.rssi != 0 && cfg.sensorCount > 1) {
    char tmp[80];
    std::snprintf(tmp, sizeof(tmp), "%s  •  %d dBm", line2, static_cast<int>(reading.rssi));
    std::strncpy(line2, tmp, sizeof(line2) - 1);
    line2[sizeof(line2) - 1] = '\0';
  }

  if (hasThirdLine) {
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 8, line1, true, EpdFontFamily::BOLD);
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 34, line2, true, EpdFontFamily::REGULAR);
    if (cfg.syncLine && cfg.syncLine[0] != '\0') {
      renderer.drawCenteredText(SMALL_FONT_ID, infoY + 62, cfg.syncLine, true, EpdFontFamily::BOLD);
    } else {
      renderer.drawCenteredText(SMALL_FONT_ID, infoY + 62, "Use Up / Down to switch sensor", true,
                                EpdFontFamily::REGULAR);
    }
  } else {
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 16, line1, true, EpdFontFamily::BOLD);
    renderer.drawCenteredText(UI_10_FONT_ID, infoY + 48, line2, true, EpdFontFamily::REGULAR);
  }

  // --- Bottom Hint (Screensaver Mode) ---
  if (cfg.isScreensaver) {
    char hint[72];
    if (cfg.refreshMinutes == 60) {
      std::snprintf(hint, sizeof(hint), "Auto-updates every hour  •  Press Power to wake");
    } else if (cfg.refreshMinutes > 60 && (cfg.refreshMinutes % 60 == 0)) {
      std::snprintf(hint, sizeof(hint), "Auto-updates every %u hours  •  Press Power to wake",
                    static_cast<unsigned>(cfg.refreshMinutes / 60));
    } else {
      std::snprintf(hint, sizeof(hint), "Auto-updates every %u min  •  Press Power to wake",
                    static_cast<unsigned>(cfg.refreshMinutes));
    }
    renderer.drawCenteredText(UI_10_FONT_ID, H - 42, hint, true, EpdFontFamily::REGULAR);
  }
}

}  // namespace thermometer_ui
