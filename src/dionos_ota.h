#pragma once
#include <Arduino.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <NetworkClientSecure.h>

struct OtaConfig {
  const char *latestApi;
  const char *binUrl;
  const char *fwVersion;
};

static inline String dionosNormalizeVer(String v) {
  v.trim();
  if (v.startsWith("v") || v.startsWith("V")) v.remove(0, 1);
  return v;
}

static inline String dionosFetchLatestTag(NetworkClientSecure &client, const char *apiUrl) {
  HTTPClient http;
  http.setTimeout(6000);
  http.addHeader("User-Agent", "DIONOS-Orion-Watch");
  if (!http.begin(client, apiUrl)) return "";
  int code = http.GET();
  String tag;
  if (code == 200) {
    String payload = http.getString();
    int p = payload.indexOf("\"tag_name\"");
    if (p >= 0) {
      int q1 = payload.indexOf('"', payload.indexOf(':', p) + 1);
      int q2 = q1 >= 0 ? payload.indexOf('"', q1 + 1) : -1;
      if (q1 >= 0 && q2 > q1) tag = payload.substring(q1 + 1, q2);
    }
  }
  http.end();
  return tag;
}
