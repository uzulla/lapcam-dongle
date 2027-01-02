// Picks the few values the dongle needs out of the JSON answers of lapcam's web API
// (lapcam device/lapcam: /api/status, /api/record, /api/recordings, /api/recordings/settings).
// Not a JSON parser: lapcam writes compact JSON with a fixed member order inside each object,
// and a key with its quotes ("running":) cannot show up inside a string value, where the quotes
// would be escaped. No ESP-IDF in here, so the host tests can use it (test/host/test_cam.cpp).
#pragma once

#include <stddef.h>
#include <string.h>

namespace camjson {

struct Span {
  const char* begin;  // nullptr: not found
  const char* end;
};

// The inside of the object that follows `key` (given with its quotes, colon and brace:
// "\"relay\":{"), up to its closing brace or the end of the text when that is cut off.
inline Span section(const char* json, const char* key) {
  const char* p = strstr(json, key);
  if (!p) return {nullptr, nullptr};
  p += strlen(key);
  const char* q = p;
  int depth = 1;
  bool inString = false;
  for (; *q; q++) {
    if (inString) {
      if (*q == '\\' && q[1]) q++;
      else if (*q == '"') inString = false;
    } else if (*q == '"') {
      inString = true;
    } else if (*q == '{') {
      depth++;
    } else if (*q == '}' && --depth == 0) {
      break;
    }
  }
  return {p, q};
}

inline Span whole(const char* json) { return {json, json + strlen(json)}; }

// The true/false after `key` (with its quotes and colon: "\"running\":") inside the span:
// 1, 0, or -1 when it is not there.
inline int boolIn(Span s, const char* key) {
  if (!s.begin) return -1;
  const size_t k = strlen(key);
  for (const char* p = s.begin; p + k < s.end; p++) {
    if (memcmp(p, key, k) != 0) continue;
    if (p[k] == 't') return 1;
    if (p[k] == 'f') return 0;
    return -1;
  }
  return -1;
}

// The text of "error":"..." (what lapcam answers when it refuses), for a console line: the
// escapes are undone, anything below a space becomes a space. False when there is none.
inline bool errorText(const char* json, char* out, size_t size) {
  static const char kKey[] = "\"error\":\"";
  const char* p = strstr(json, kKey);
  if (!p || !size) return false;
  p += sizeof(kKey) - 1;
  size_t n = 0;
  for (; *p && *p != '"' && n + 1 < size; p++) {
    char c = *p;
    if (c == '\\' && p[1]) {
      c = *++p;
      if (c == 'n' || c == 't' || c == 'r') c = ' ';
      if (c == 'u') c = '?';  // \u00XX: not worth decoding here (the 4 digits stay)
    }
    out[n++] = static_cast<unsigned char>(c) < ' ' ? ' ' : c;
  }
  out[n] = '\0';
  return n > 0;
}

// Finds "settings":{"autostart":true|false in a text that comes in pieces (the answer of
// /api/recordings lists every file on the card before it, and does not fit in memory).
struct AutostartScan {
  int value = -1;  // 1, 0, or -1 while not seen
  void feed(const char* data, size_t len) {
    static const char kPattern[] = "\"settings\":{\"autostart\":";
    for (size_t i = 0; i < len && value < 0; i++) {
      const char c = data[i];
      if (matched == sizeof(kPattern) - 1) {
        if (c == 't') value = 1;
        else if (c == 'f') value = 0;
        matched = 0;
      }
      else if (c == kPattern[matched]) matched++;
      else matched = c == kPattern[0] ? 1 : 0;
    }
  }

 private:
  size_t matched = 0;
};

}  // namespace camjson
