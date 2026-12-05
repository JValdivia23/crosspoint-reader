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
  if (c == '.') return stroke + 5;
  if (c == 'o') return std::max(10, stroke * 2 + 4);  // degree ring
  if (c == '%') return digitW * 3 / 4;
  if (c == '-') return digitW * 2 / 3;
  if (c == '1') return stroke + 6;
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
    const int d = std::max(10, t * 2 + 4);
    const int ringT = std::max(2, t / 2);
    r.fillRoundedRect(x, y + 1, d, d, d / 2, Color::Black);
    r.fillRoundedRect(x + ringT, y + 1 + ringT, d - ringT * 2, d - ringT * 2, (d - ringT * 2) / 2, Color::White);
    return;
  }

  if (c == '1') {
    const int cw = glyphWidth('1', w, t);
    const int rx = x + (cw - t) / 2;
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

  if (mask & 0b0000001) {
    r.fillRoundedRect(x + hInset, y, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0000010) {
    r.fillRoundedRect(x + w - t, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b0000100) {
    r.fillRoundedRect(x + w - t, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0001000) {
    r.fillRoundedRect(x + hInset, y + h - t, w - hInset * 2, t, rad, Color::Black);
  }
  if (mask & 0b0010000) {
    r.fillRoundedRect(x, midY + vGap, t, h - (midY - y) - vGap, rad, Color::Black);
  }
  if (mask & 0b0100000) {
    r.fillRoundedRect(x, y + vGap, t, halfH - vGap + t / 2, rad, Color::Black);
  }
  if (mask & 0b1000000) {
    r.fillRoundedRect(x + hInset, midY, w - hInset * 2, t, rad, Color::Black);
  }
}

void drawBigStringAt(const GfxRenderer& r, int x, int y, const char* text, int digitW, int digitH, int stroke,
                     int gap) {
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
  const int textY = boxY + (boxH + inkH) / 2 - ascender;
  r.drawText(fontId, textX, textY, text, black, style);
}

// Psychrometric helpers (Magnus-Tetens / Alduchov-Eskridge).
float calcDewPointC(float tempC, uint8_t humidityPct) {
  const float rh = std::max(1.0f, std::min(100.0f, static_cast<float>(humidityPct)));
  const float gamma = std::log(rh / 100.0f) + (17.67f * tempC) / (tempC + 243.5f);
  return (243.5f * gamma) / (17.67f - gamma);
}

float calcAbsHumidityGm3(float tempC, uint8_t humidityPct) {
  const float rh = std::max(0.0f, std::min(100.0f, static_cast<float>(humidityPct)));
  const float es = 6.112f * std::exp((17.67f * tempC) / (tempC + 243.5f));
  return (es * rh * 2.1674f) / (273.15f + tempC);
}

float cToDisplay(float tc, bool useCelsius) { return useCelsius ? tc : (tc * 9.0f / 5.0f + 32.0f); }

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

void drawDashedLineCarry(const GfxRenderer& r, int x0, int y0, int x1, int y1, float& phase, int dashLen = 8,
                         int gapLen = 5, int thickness = 2) {
  const float dx = static_cast<float>(x1 - x0);
  const float dy = static_cast<float>(y1 - y0);
  const float dist = std::hypot(dx, dy);
  if (dist < 0.5f) return;

  const float period = static_cast<float>(dashLen + gapLen);
  const float ux = dx / dist;
  const float uy = dy / dist;

  float t = 0.0f;
  while (t < dist) {
    const float mod = std::fmod(phase, period);
    const bool drawing = mod < static_cast<float>(dashLen);
    const float segRem = drawing ? (static_cast<float>(dashLen) - mod) : (period - mod);
    const float step = std::min(segRem, dist - t);

    if (drawing && step >= 0.8f) {
      const int sx0 = static_cast<int>(std::lround(x0 + ux * t));
      const int sy0 = static_cast<int>(std::lround(y0 + uy * t));
      const int sx1 = static_cast<int>(std::lround(x0 + ux * (t + step)));
      const int sy1 = static_cast<int>(std::lround(y0 + uy * (t + step)));
      r.drawLine(sx0, sy0, sx1, sy1, thickness, true);
    }

    t += step;
    phase = std::fmod(phase + step, period);
  }
}

void drawHollowDot(const GfxRenderer& r, int cx, int cy, int outerR = 4) {
  const int outerD = outerR * 2 + 1;
  const int innerR = std::max(1, outerR - 2);
  const int innerD = innerR * 2 + 1;
  r.fillRoundedRect(cx - outerR, cy - outerR, outerD, outerD, outerR, Color::Black);
  r.fillRoundedRect(cx - innerR, cy - innerR, innerD, innerD, innerR, Color::White);
}

void formatShortMac4(const char* mac, char out[5]) {
  out[0] = '\0';
  if (!mac) return;
  const size_t len = std::strlen(mac);
  // MAC format "AA:BB:CC:DD:EE:FF" -> take last 4 hex chars "EEFF"
  if (len >= 5 && mac[len - 3] == ':') {
    out[0] = mac[len - 5];
    out[1] = mac[len - 4];
    out[2] = mac[len - 2];
    out[3] = mac[len - 1];
    out[4] = '\0';
  }
}

void drawSensorCard(const GfxRenderer& r, int cardX, int cardY, int cardW, int cardH, const char* microTag,
                    bool isDashedSeries, const SwitchBotReading& reading, bool isPrimary,
                    const ThermometerViewConfig& cfg) {
  r.drawRoundedRect(cardX, cardY, cardW, cardH, 2, 16, true);

  // Subtle vertical divider separating Big Temp (left) and Weather Telemetry (right)
  const int dividerX = cardX + 276;
  drawDottedVLine(r, dividerX, cardY + 14, cardY + cardH - 14, 4);

  const int leftX0 = cardX + 10;
  const int leftW = dividerX - leftX0 - 8;  // ~258 px

  // Right column coordinates (used both for live metrics and waiting state)
  const int colX = dividerX + 12;
  const int colRight = cardX + cardW - 12;
  const int colW = colRight - colX;  // ~132 px
  const int rowY0 = cardY + 16;
  const int rowPitch = 33;

  // Draw IN / OUT tag (with matching solid/dashed cue) on Row 0 of the right column,
  // directly above RH and next to the alternate-unit temperature — freeing the full
  // height of the left side for an even larger main temperature!
  int tagEndX = colX;
  if (microTag && microTag[0] != '\0') {
    const int tagY = rowY0 + 3;
    if (isDashedSeries) {
      r.drawLine(colX, tagY + 8, colX + 4, tagY + 8, 2, true);
      r.drawLine(colX + 7, tagY + 8, colX + 11, tagY + 8, 2, true);
    } else {
      r.drawLine(colX, tagY + 8, colX + 11, tagY + 8, 3, true);
    }
    const int textX = colX + 15;
    r.drawText(SMALL_FONT_ID, textX, tagY, microTag, true, EpdFontFamily::BOLD);
    tagEndX = textX + r.getTextWidth(SMALL_FONT_ID, microTag, EpdFontFamily::BOLD);
  }

  if (reading.valid) {
    float primaryVal = cfg.useCelsius ? reading.tempC : reading.tempF();
    if (std::fabs(primaryVal) < 0.05f) primaryVal = 0.0f;

    char numBuf[16];
    std::snprintf(numBuf, sizeof(numBuf), "%.1f", primaryVal);
    char unitBuf[4];
    std::snprintf(unitBuf, sizeof(unitBuf), "o%c", cfg.useCelsius ? 'C' : 'F');

    // Full-height 7-segment main temperature (no corner label above it!)
    int digitW = 54;
    int digitH = 122;
    int stroke = 13;
    int gap = 8;
    int uDigitW = 24;
    int uDigitH = 42;
    int uStroke = 6;
    int uGap = 3;
    int sepGap = 6;

    const int numLen = static_cast<int>(std::strlen(numBuf));
    if (numLen >= 5) {
      digitW = 44;
      digitH = 108;
      stroke = 11;
      gap = 6;
      uDigitW = 20;
      uDigitH = 36;
      uStroke = 5;
      uGap = 3;
      sepGap = 5;
    }

    int numW = measureBigString(numBuf, digitW, stroke, gap);
    int unitW = measureBigString(unitBuf, uDigitW, uStroke, uGap);
    while (numW + sepGap + unitW > leftW - 4 && digitW > 30) {
      digitW -= 2;
      digitH -= 4;
      stroke = std::max(7, digitW / 4);
      gap = std::max(4, gap - 1);
      numW = measureBigString(numBuf, digitW, stroke, gap);
    }

    const int totalW = numW + sepGap + unitW;
    const int startX = leftX0 + (leftW - totalW) / 2;
    const int bigY = cardY + (cardH - digitH) / 2;

    drawBigStringAt(r, startX, bigY, numBuf, digitW, digitH, stroke, gap);
    drawBigStringAt(r, startX + numW + sepGap, bigY + 4, unitBuf, uDigitW, uDigitH, uStroke, uGap);

    // --- Right Telemetry Column: Row 0 = IN/OUT + Alt Temp, Rows 1-3 = RH, DP, AH ---
    float altVal = cfg.useCelsius ? reading.tempF() : reading.tempC;
    if (std::fabs(altVal) < 0.05f) altVal = 0.0f;
    const float dpC = calcDewPointC(reading.tempC, reading.humidity);
    float dpVal = cToDisplay(dpC, cfg.useCelsius);
    if (std::fabs(dpVal) < 0.05f) dpVal = 0.0f;
    const float ahVal = calcAbsHumidityGm3(reading.tempC, reading.humidity);

    char altStr[20];
    std::snprintf(altStr, sizeof(altStr), "%.1f°%c", altVal, cfg.useCelsius ? 'F' : 'C');
    char rhStr[12];
    std::snprintf(rhStr, sizeof(rhStr), "%u%%", static_cast<unsigned>(reading.humidity));
    char dpStr[16];
    std::snprintf(dpStr, sizeof(dpStr), "%.0f°%c", dpVal, cfg.useCelsius ? 'C' : 'F');
    char ahStr[20];
    std::snprintf(ahStr, sizeof(ahStr), "%.1f g/m³", ahVal);

    // Row 0 right side: Alternate-unit temperature next to IN/OUT
    int altFont = UI_10_FONT_ID;
    int altW = r.getTextWidth(altFont, altStr, EpdFontFamily::BOLD);
    if (tagEndX + 6 + altW > colRight) {
      altFont = SMALL_FONT_ID;
      altW = r.getTextWidth(altFont, altStr, EpdFontFamily::BOLD);
    }
    const int altY = (altFont == SMALL_FONT_ID) ? (rowY0 + 3) : rowY0;
    r.drawText(altFont, colRight - altW, altY, altStr, true, EpdFontFamily::BOLD);
    drawDottedHLine(r, colX, colRight, rowY0 + 25, 5);

    auto drawMetricRow = [&](int rowIdx, const char* label, const char* val, bool preferSmallVal) {
      const int y = rowY0 + rowIdx * rowPitch;
      r.drawText(SMALL_FONT_ID, colX, y + 3, label, true, EpdFontFamily::REGULAR);
      const int labelW = r.getTextWidth(SMALL_FONT_ID, label, EpdFontFamily::REGULAR);
      int valFont = preferSmallVal ? SMALL_FONT_ID : UI_10_FONT_ID;
      int valW = r.getTextWidth(valFont, val, EpdFontFamily::BOLD);
      if (labelW + 6 + valW > colW) {
        valFont = SMALL_FONT_ID;
        valW = r.getTextWidth(valFont, val, EpdFontFamily::BOLD);
      }
      const int valY = (valFont == SMALL_FONT_ID) ? (y + 3) : y;
      r.drawText(valFont, colRight - valW, valY, val, true, EpdFontFamily::BOLD);
    };

    drawMetricRow(1, "RH", rhStr, false);
    drawMetricRow(2, "DP", dpStr, false);
    drawMetricRow(3, "AH", ahStr, true);
  } else {
    // Waiting / Out of range placeholder
    const char* dash = "--.-";
    const int dw = 48;
    const int dh = 104;
    const int st = 11;
    const int gp = 7;
    const int w = measureBigString(dash, dw, st, gp);
    drawBigStringAt(r, leftX0 + (leftW - w) / 2, cardY + (cardH - dh) / 2, dash, dw, dh, st, gp);

    drawDottedHLine(r, colX, colRight, rowY0 + 25, 5);
    const char* msg1 = isPrimary ? "Scanning" : "Waiting";
    const char* msg2 = isPrimary ? "for BLE..." : "for sensor";
    drawTextCenteredInBox(r, SMALL_FONT_ID, EpdFontFamily::BOLD, colX, cardY + 62, colW, 20, msg1, true);
    drawTextCenteredInBox(r, SMALL_FONT_ID, EpdFontFamily::REGULAR, colX, cardY + 88, colW, 20, msg2, true);
  }
}

struct AxisBand {
  float minV = 0.0f;
  float maxV = 2.0f;
  int topY = 0;
  int height = 0;

  int mapY(float v) const {
    const float span = std::max(0.5f, maxV - minV);
    const float norm = std::max(0.0f, std::min(1.0f, (v - minV) / span));
    return topY + height - static_cast<int>(std::lround(norm * static_cast<float>(height)));
  }
};

void computeCleanBounds(float lo, float hi, float& outMin, float& outMax, bool forceEvenSpan) {
  float yMin = std::floor(lo - 0.4f);
  float yMax = std::ceil(hi + 0.4f);
  if (yMax - yMin < 2.0f) {
    const float mid = 0.5f * (lo + hi);
    yMin = std::floor(mid - 1.0f);
    yMax = std::ceil(mid + 1.0f);
  }
  if (forceEvenSpan && (static_cast<int>(std::lround(yMax - yMin)) & 1) != 0) {
    yMax += 1.0f;
  }
  outMin = yMin;
  outMax = yMax;
}

void drawYTick(const GfxRenderer& r, int plotX, int yPos, int tickVal) {
  char tBuf[12];
  std::snprintf(tBuf, sizeof(tBuf), "%d°", tickVal);
  const int tw = r.getTextWidth(SMALL_FONT_ID, tBuf, EpdFontFamily::REGULAR);
  const int smallAsc = r.getFontAscenderSize(SMALL_FONT_ID);
  const int ty = yPos - smallAsc / 2 - 2;
  r.drawText(SMALL_FONT_ID, plotX - 7 - tw, ty, tBuf, true, EpdFontFamily::REGULAR);
}

void drawHistoryChart12hDual(const GfxRenderer& renderer, int cardX, int cardY, int cardW, int cardH,
                             const SwitchBotReading& primary, const SwitchBotReading& secondary,
                             const ThermometerViewConfig& cfg) {
  renderer.drawRoundedRect(cardX, cardY, cardW, cardH, 2, 16, true);

  const int headerY = cardY + 11;
  renderer.drawText(UI_10_FONT_ID, cardX + 14, headerY, "LAST 12H", true, EpdFontFamily::BOLD);

  const SwitchBotTempHistory12h* h0 = cfg.historyPrimary;
  const SwitchBotTempHistory12h* h1 = cfg.historySecondary;

  const bool h0Ok = h0 != nullptr && h0->mac[0] != '\0' && h0->latestBucket > 0 &&
                    (!primary.valid || primary.mac[0] == '\0' || std::strcmp(h0->mac, primary.mac) == 0);
  const bool h1Ok = h1 != nullptr && h1->mac[0] != '\0' && h1->latestBucket > 0 &&
                    (!secondary.valid || secondary.mac[0] == '\0' || std::strcmp(h1->mac, secondary.mac) == 0) &&
                    (!h0Ok || std::strcmp(h0->mac, h1->mac) != 0);

  // Build time-aligned 72-bucket arrays in display units using a shared reference bucket.
  int64_t refBucket = 0;
  if (h0Ok && h0->latestBucket > refBucket) refBucket = h0->latestBucket;
  if (h1Ok && h1->latestBucket > refBucket) refBucket = h1->latestBucket;

  bool hasVal[2][kChartBucketCount]{};
  float vals[2][kChartBucketCount]{};
  int counts[2] = {0, 0};
  float mins[2] = {1000.0f, 1000.0f};
  float maxs[2] = {-1000.0f, -1000.0f};

  const SwitchBotTempHistory12h* hists[2] = {h0Ok ? h0 : nullptr, h1Ok ? h1 : nullptr};
  for (int s = 0; s < 2; ++s) {
    if (!hists[s] || refBucket <= 0) continue;
    for (int i = 0; i < kChartBucketCount; ++i) {
      if (hists[s]->tempTenthsC[i] == kChartEmptySample) continue;
      const int64_t sampleBucket = hists[s]->latestBucket - (kChartBucketCount - 1 - i);
      const int64_t age = refBucket - sampleBucket;
      if (age < 0 || age >= kChartBucketCount) continue;
      const int xSlot = kChartBucketCount - 1 - static_cast<int>(age);
      const float tc = static_cast<float>(hists[s]->tempTenthsC[i]) * 0.1f;
      const float v = cToDisplay(tc, cfg.useCelsius);
      hasVal[s][xSlot] = true;
      vals[s][xSlot] = v;
      if (v < mins[s]) mins[s] = v;
      if (v > maxs[s]) maxs[s] = v;
      ++counts[s];
    }
  }

  // Compact legend in top-right of chart card
  int legRight = cardX + cardW - 14;
  if (counts[1] > 0 || secondary.valid) {
    const int outW = renderer.getTextWidth(SMALL_FONT_ID, "Out", EpdFontFamily::REGULAR);
    renderer.drawText(SMALL_FONT_ID, legRight - outW, headerY + 2, "Out", true, EpdFontFamily::REGULAR);
    legRight -= outW + 6;
    renderer.drawLine(legRight - 14, headerY + 10, legRight - 9, headerY + 10, 2, true);
    renderer.drawLine(legRight - 5, headerY + 10, legRight, headerY + 10, 2, true);
    legRight -= 26;
  }
  {
    const int inW = renderer.getTextWidth(SMALL_FONT_ID, "In", EpdFontFamily::REGULAR);
    renderer.drawText(SMALL_FONT_ID, legRight - inW, headerY + 2, "In", true, EpdFontFamily::REGULAR);
    legRight -= inW + 6;
    renderer.drawLine(legRight - 14, headerY + 10, legRight, headerY + 10, 3, true);
  }

  const int plotX = cardX + 48;
  const int plotW = cardW - 62;
  const int plotY = cardY + 50;
  const int plotH = cardH - 84;  // ~186 px in a 270px card (clean gap under "LAST 12H")

  // Bottom X-axis labels
  const int xLabelY = plotY + plotH + 9;
  renderer.drawText(SMALL_FONT_ID, plotX, xLabelY, "-12h", true, EpdFontFamily::REGULAR);
  const int midLblW = renderer.getTextWidth(SMALL_FONT_ID, "-6h", EpdFontFamily::REGULAR);
  renderer.drawText(SMALL_FONT_ID, plotX + (plotW - midLblW) / 2, xLabelY, "-6h", true, EpdFontFamily::REGULAR);
  const int nowLblW = renderer.getTextWidth(SMALL_FONT_ID, "Now", EpdFontFamily::REGULAR);
  renderer.drawText(SMALL_FONT_ID, plotX + plotW - nowLblW, xLabelY, "Now", true, EpdFontFamily::REGULAR);

  if (counts[0] == 0 && counts[1] == 0) {
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH / 2, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH, 4);
    renderer.drawCenteredText(UI_10_FONT_ID, plotY + plotH / 2 - 22, "Collecting 12h history...", true,
                              EpdFontFamily::REGULAR);
    renderer.drawCenteredText(SMALL_FONT_ID, plotY + plotH / 2 + 10, "Plug USB to sync sensor history", true,
                              EpdFontFamily::REGULAR);
    return;
  }

  // Decide between Broken Y-Axis (when there's a large empty vertical gap between the 2 series)
  // and Continuous Y-Axis (when only 1 series exists or the 2 series are close/overlapping).
  bool useBrokenAxis = false;
  int upperSeries = 0;
  int lowerSeries = 1;
  AxisBand bandUpper{};
  AxisBand bandLower{};
  int breakTopY = 0;
  int breakH = 22;

  if (counts[0] > 0 && counts[1] > 0) {
    float min0 = 0.0f, max0 = 0.0f, min1 = 0.0f, max1 = 0.0f;
    computeCleanBounds(mins[0], maxs[0], min0, max0, false);
    computeCleanBounds(mins[1], maxs[1], min1, max1, false);

    float gap = 0.0f;
    float fullSpan = 1.0f;
    if (min0 > max1) {
      upperSeries = 0;
      lowerSeries = 1;
      gap = min0 - max1;
      fullSpan = max0 - min1;
    } else if (min1 > max0) {
      upperSeries = 1;
      lowerSeries = 0;
      gap = min1 - max0;
      fullSpan = max1 - min0;
    }

    if (gap >= 4.0f && gap >= 0.30f * fullSpan) {
      useBrokenAxis = true;
      const float hiMin = (upperSeries == 0) ? min0 : min1;
      const float hiMax = (upperSeries == 0) ? max0 : max1;
      const float loMin = (lowerSeries == 0) ? min0 : min1;
      const float loMax = (lowerSeries == 0) ? max0 : max1;

      const int usableH = plotH - breakH;
      const float hiSpan = std::max(2.0f, hiMax - hiMin);
      const float loSpan = std::max(2.0f, loMax - loMin);
      const float hiFrac = std::max(0.42f, std::min(0.58f, hiSpan / (hiSpan + loSpan)));
      const int hiH = static_cast<int>(std::lround(static_cast<float>(usableH) * hiFrac));
      const int loH = usableH - hiH;

      bandUpper.minV = hiMin;
      bandUpper.maxV = hiMax;
      bandUpper.topY = plotY;
      bandUpper.height = hiH;

      breakTopY = plotY + hiH;

      bandLower.minV = loMin;
      bandLower.maxV = loMax;
      bandLower.topY = breakTopY + breakH;
      bandLower.height = loH;
    }
  }

  AxisBand continuousBand{};
  if (!useBrokenAxis) {
    float gMin = 1000.0f;
    float gMax = -1000.0f;
    for (int s = 0; s < 2; ++s) {
      if (counts[s] > 0) {
        if (mins[s] < gMin) gMin = mins[s];
        if (maxs[s] > gMax) gMax = maxs[s];
      }
    }
    computeCleanBounds(gMin, gMax, continuousBand.minV, continuousBand.maxV, true);
    continuousBand.topY = plotY;
    continuousBand.height = plotH;
  }

  // Draw gridlines, Y-axis spine, Y-ticks, and (if active) the clean `//` axis-break strip.
  if (useBrokenAxis) {
    // Upper band grid
    drawDottedHLine(renderer, plotX, plotX + plotW, bandUpper.topY, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, bandUpper.topY + bandUpper.height / 2, 10);
    drawDottedHLine(renderer, plotX, plotX + plotW, bandUpper.topY + bandUpper.height, 6);

    // Lower band grid
    drawDottedHLine(renderer, plotX, plotX + plotW, bandLower.topY, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, bandLower.topY + bandLower.height / 2, 10);
    drawDottedHLine(renderer, plotX, plotX + plotW, bandLower.topY + bandLower.height, 4);

    // Vertical grid lines interrupted cleanly across the axis break!
    for (int q = 1; q <= 3; ++q) {
      const int vx = plotX + (plotW * q) / 4;
      drawDottedVLine(renderer, vx, bandUpper.topY, bandUpper.topY + bandUpper.height, 6);
      drawDottedVLine(renderer, vx, bandLower.topY, bandLower.topY + bandLower.height, 6);
    }

    // Left Y-axis spine with classic diagonal `//` break marks
    renderer.drawLine(plotX, bandUpper.topY, plotX, breakTopY + 3, 1, true);
    renderer.drawLine(plotX, bandLower.topY - 3, plotX, bandLower.topY + bandLower.height, 1, true);

    const int breakMidY = breakTopY + breakH / 2;
    renderer.drawLine(plotX - 6, breakMidY - 1, plotX + 6, breakMidY - 7, 2, true);
    renderer.drawLine(plotX - 6, breakMidY + 7, plotX + 6, breakMidY + 1, 2, true);

    // Subtle wide-spaced dashed break cue across the plot gap
    for (int x = plotX + 12; x < plotX + plotW - 6; x += 14) {
      renderer.drawLine(x, breakMidY, std::min(x + 5, plotX + plotW), breakMidY, 1, true);
    }

    // 4 clean Y-axis tick labels
    drawYTick(renderer, plotX, bandUpper.topY, static_cast<int>(std::lround(bandUpper.maxV)));
    drawYTick(renderer, plotX, bandUpper.topY + bandUpper.height - 2, static_cast<int>(std::lround(bandUpper.minV)));
    drawYTick(renderer, plotX, bandLower.topY + 2, static_cast<int>(std::lround(bandLower.maxV)));
    drawYTick(renderer, plotX, bandLower.topY + bandLower.height, static_cast<int>(std::lround(bandLower.minV)));
  } else {
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH / 2, 6);
    drawDottedHLine(renderer, plotX, plotX + plotW, plotY + plotH, 4);
    for (int q = 1; q <= 3; ++q) {
      drawDottedVLine(renderer, plotX + (plotW * q) / 4, plotY, plotY + plotH, 6);
    }

    const int yMidVal = static_cast<int>(std::lround(0.5f * (continuousBand.minV + continuousBand.maxV)));
    drawYTick(renderer, plotX, plotY, static_cast<int>(std::lround(continuousBand.maxV)));
    drawYTick(renderer, plotX, plotY + plotH / 2, yMidVal);
    drawYTick(renderer, plotX, plotY + plotH, static_cast<int>(std::lround(continuousBand.minV)));
  }

  // Plot both series: Series 1 (Outdoor, dashed) first, then Series 0 (Indoor, solid) on top.
  const int drawOrder[2] = {1, 0};
  for (int ord = 0; ord < 2; ++ord) {
    const int s = drawOrder[ord];
    if (counts[s] == 0) continue;

    const AxisBand& band = useBrokenAxis ? ((s == upperSeries) ? bandUpper : bandLower) : continuousBand;
    const bool dashed = (s == 1);

    int prevIdx = -1;
    int prevX = 0;
    int prevY = 0;
    bool prevConnected = false;
    int lastX = -1;
    int lastY = -1;
    float dashPhase = 0.0f;

    for (int i = 0; i < kChartBucketCount; ++i) {
      if (!hasVal[s][i]) continue;
      const int px = plotX + (i * plotW) / (kChartBucketCount - 1);
      const int py = band.mapY(vals[s][i]);

      if (prevIdx >= 0 && (i - prevIdx) <= 3) {
        if (dashed) {
          drawDashedLineCarry(renderer, prevX, prevY, px, py, dashPhase, 8, 5, 2);
        } else {
          renderer.drawLine(prevX, prevY, px, py, 3, true);
        }
        prevConnected = true;
      } else {
        if (prevIdx >= 0 && !prevConnected) {
          if (dashed) {
            drawHollowDot(renderer, prevX, prevY, 3);
          } else {
            renderer.fillRoundedRect(prevX - 2, prevY - 2, 5, 5, 2, Color::Black);
          }
        }
        dashPhase = 0.0f;
        prevConnected = false;
      }

      prevIdx = i;
      prevX = px;
      prevY = py;
      lastX = px;
      lastY = py;
    }

    if (lastX >= 0) {
      if (dashed) {
        drawHollowDot(renderer, lastX, lastY, 4);
      } else {
        renderer.fillRoundedRect(lastX - 4, lastY - 4, 9, 9, 4, Color::Black);
      }
    }
  }
}

void formatCompactUpdated(const SwitchBotReading& primary, const SwitchBotReading& secondary,
                          const ThermometerViewConfig& cfg, char* buf, size_t cap) {
  const bool anyValid = primary.valid || secondary.valid;
  if (!anyValid) {
    std::snprintf(buf, cap, "Scanning BLE...");
    return;
  }

  int64_t bestEpoch = 0;
  if (primary.valid && primary.updatedEpoch >= 1704067200) bestEpoch = primary.updatedEpoch;
  if (secondary.valid && secondary.updatedEpoch >= 1704067200 && secondary.updatedEpoch > bestEpoch) {
    bestEpoch = secondary.updatedEpoch;
  }

  const bool allCached =
      (!primary.valid || cfg.isCachedPrimary) && (!secondary.valid || cfg.isCachedSecondary);

  if (bestEpoch >= 1704067200) {
    const time_t t = static_cast<time_t>(bestEpoch);
    struct tm tmLocal {};
    localtime_r(&t, &tmLocal);
    if (cfg.clockFormat == 1) {
      int hour12 = tmLocal.tm_hour % 12;
      if (hour12 == 0) hour12 = 12;
      const char* ampm = tmLocal.tm_hour >= 12 ? "PM" : "AM";
      std::snprintf(buf, cap, "%s %d:%02d %s", allCached ? "Cached" : "Synced", hour12, tmLocal.tm_min, ampm);
    } else {
      std::snprintf(buf, cap, "%s %02d:%02d", allCached ? "Cached" : "Synced", tmLocal.tm_hour, tmLocal.tm_min);
    }
    return;
  }

  uint32_t latestMs = 0;
  if (primary.valid && primary.updatedAtMs > latestMs) latestMs = primary.updatedAtMs;
  if (secondary.valid && secondary.updatedAtMs > latestMs) latestMs = secondary.updatedAtMs;
  if (!cfg.isScreensaver && latestMs > 0 && cfg.nowMs >= latestMs) {
    const uint32_t ageSec = (cfg.nowMs - latestMs) / 1000;
    if (ageSec < 5) {
      std::snprintf(buf, cap, "Synced now");
    } else if (ageSec < 60) {
      std::snprintf(buf, cap, "Synced %lus ago", static_cast<unsigned long>(ageSec));
    } else {
      std::snprintf(buf, cap, "Synced %lum ago", static_cast<unsigned long>(ageSec / 60));
    }
    return;
  }

  std::snprintf(buf, cap, "%s", allCached ? "Cached" : "Synced");
}

}  // namespace

void renderDashboard(const GfxRenderer& renderer, const SwitchBotReading& primary, const SwitchBotReading& secondary,
                     const ThermometerViewConfig& cfg) {
  renderer.clearScreen();

  const int W = renderer.getScreenWidth();
  const int H = renderer.getScreenHeight();
  const int padX = 24;
  const int contentW = W - padX * 2;  // 432 px on 480-wide portrait

  // --- Top Header Bar ---
  const int headerY = 18;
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
    rightEdge -= batW + 12;
  }

  const int badgeTextW = renderer.getTextWidth(SMALL_FONT_ID, modeBadge, EpdFontFamily::BOLD);
  const int badgeW = badgeTextW + 18;
  const int badgeH = 26;
  const int badgeX = rightEdge - badgeW;
  const int badgeY = headerY;
  renderer.fillRoundedRect(badgeX, badgeY, badgeW, badgeH, badgeH / 2, Color::Black);
  drawTextCenteredInBox(renderer, SMALL_FONT_ID, EpdFontFamily::BOLD, badgeX, badgeY, badgeW, badgeH, modeBadge, false);

  renderer.drawLine(padX, headerY + 34, W - padX, headerY + 34, 2, true);

  // --- Block 1: Primary SwitchBot (Indoor) ---
  const int card1Y = 64;
  const int cardH = 158;
  drawSensorCard(renderer, padX, card1Y, contentW, cardH, "IN", /*isDashedSeries=*/false, primary, true, cfg);

  // --- Block 2: Secondary SwitchBot (Outdoor) ---
  const int card2Y = card1Y + cardH + 12;  // 234
  drawSensorCard(renderer, padX, card2Y, contentW, cardH, "OUT", /*isDashedSeries=*/true, secondary, false, cfg);

  // --- Block 3: Combined 12-Hour Temperature History (with Auto Broken Y-Axis) ---
  const int chartY = card2Y + cardH + 12;  // 404
  const int chartH = 270;
  drawHistoryChart12hDual(renderer, padX, chartY, contentW, chartH, primary, secondary, cfg);

  // --- Minimalistic Bottom Info Box (Battery + Last Sync, no MAC clutter) ---
  const int infoY = chartY + chartH + 12;  // 686
  const int infoH = 56;
  renderer.drawRoundedRect(padX, infoY, contentW, infoH, 1, 12, true);

  char id0[5] = "";
  char id1[5] = "";
  if (primary.valid) formatShortMac4(primary.mac, id0);
  if (secondary.valid) formatShortMac4(secondary.mac, id1);

  char batPart[56] = "";
  const bool hasBat0 = primary.valid && primary.hasBattery;
  const bool hasBat1 = secondary.valid && secondary.hasBattery;
  if (hasBat0 && hasBat1) {
    if (id0[0] && id1[0]) {
      std::snprintf(batPart, sizeof(batPart), "In(%s) %u%% · Out(%s) %u%%", id0,
                    static_cast<unsigned>(primary.battery), id1, static_cast<unsigned>(secondary.battery));
    } else {
      std::snprintf(batPart, sizeof(batPart), "In %u%% · Out %u%%", static_cast<unsigned>(primary.battery),
                    static_cast<unsigned>(secondary.battery));
    }
  } else if (hasBat0) {
    if (id0[0]) {
      std::snprintf(batPart, sizeof(batPart), "In(%s) %u%%", id0, static_cast<unsigned>(primary.battery));
    } else {
      std::snprintf(batPart, sizeof(batPart), "Bat %u%%", static_cast<unsigned>(primary.battery));
    }
  } else if (hasBat1) {
    if (id1[0]) {
      std::snprintf(batPart, sizeof(batPart), "Out(%s) %u%%", id1, static_cast<unsigned>(secondary.battery));
    } else {
      std::snprintf(batPart, sizeof(batPart), "Out %u%%", static_cast<unsigned>(secondary.battery));
    }
  }

  char timePart[40] = "";
  formatCompactUpdated(primary, secondary, cfg, timePart, sizeof(timePart));

  char mainLine[104];
  if (batPart[0] != '\0') {
    std::snprintf(mainLine, sizeof(mainLine), "%s  •  %s", batPart, timePart);
  } else {
    std::snprintf(mainLine, sizeof(mainLine), "%s", timePart);
  }

  const bool hasSyncLine = (cfg.syncLine != nullptr && cfg.syncLine[0] != '\0');
  const int mainW = renderer.getTextWidth(UI_10_FONT_ID, mainLine, hasSyncLine ? EpdFontFamily::BOLD : EpdFontFamily::REGULAR);
  const int mainFont = (mainW > contentW - 16) ? SMALL_FONT_ID : UI_10_FONT_ID;
  if (hasSyncLine) {
    renderer.drawCenteredText(mainFont, infoY + (mainFont == SMALL_FONT_ID ? 9 : 6), mainLine, true,
                              EpdFontFamily::BOLD);
    renderer.drawCenteredText(SMALL_FONT_ID, infoY + 32, cfg.syncLine, true, EpdFontFamily::REGULAR);
  } else {
    drawTextCenteredInBox(renderer, mainFont, EpdFontFamily::REGULAR, padX, infoY, contentW, infoH, mainLine, true);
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
    renderer.drawCenteredText(SMALL_FONT_ID, H - 36, hint, true, EpdFontFamily::REGULAR);
  }
}

}  // namespace thermometer_ui
