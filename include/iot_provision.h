#pragma once
#include <Arduino.h>

inline String readLine(uint32_t timeoutMs = 0) {
  String line;
  uint32_t start = millis();

  while (timeoutMs == 0 || millis() - start < timeoutMs) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        line.trim();
        return line;
      }
      if (line.length() < 96) line += c;
    }
    delay(5);
  }
  return "";
}

inline String ask(const char *prompt) {
  Serial.print(prompt);
  Serial.print(" ");
  String answer = readLine();
  Serial.println();
  return answer;
}

inline String cleanHost(String host) {
  host.trim();
  if (host.startsWith("mqtts://")) host = host.substring(8);
  int colon = host.indexOf(':');
  if (colon >= 0) host = host.substring(0, colon);
  int slash = host.indexOf('/');
  if (slash >= 0) host = host.substring(0, slash);
  return host;
}
