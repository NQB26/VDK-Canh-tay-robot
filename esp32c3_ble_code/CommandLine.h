#pragma once
#include <stdint.h>
#include <string.h>

// USART1 on STM32F411 holds 79 printable characters plus the NUL terminator.
struct Command {
  char text[80];
  uint32_t received;
  bool joystick() const { return strncmp(text, "J,", 2) == 0; }
  bool stop() const { return strcmp(text, "STOP") == 0; }
  bool release() const { return strcmp(text, "J,0,0,0,0") == 0; }
};

// BLE write boundaries are independent of the CR/LF-delimited UART protocol.
class CommandLine {
  Command line{};
  size_t used = 0;
  bool invalid = false;
public:
  void reset() { used = 0; invalid = false; }

  template<class Send>
  void receive(const uint8_t *bytes, size_t size, uint32_t now, Send send) {
    // STOP is always sent in its own write by the web UI. It must work
    // even if a longer command was interrupted halfway through.
    if (size >= 5 && !memcmp(bytes, "STOP", 4) &&
        (bytes[4] == '\n' || bytes[4] == '\r')) reset();
    if (used && uint32_t(now - line.received) > 400) invalid = true;
    line.received = now;
    for (size_t i = 0; i < size; ++i) {
      uint8_t b = bytes[i];
      if (b == '\r' || b == '\n') {
        if (used && !invalid) {
          line.text[used] = 0;
          send(line);
        } else if (invalid) {
          send(Command{"STOP", now}); // never execute a truncated prefix
        }
        reset();
      } else if (b < 32 || b > 126 || used >= sizeof(line.text) - 1) {
        invalid = true;
      } else if (!invalid) {
        line.text[used++] = (b >= 'a' && b <= 'z') ? b - 'a' + 'A' : b;
      }
    }
  }
};
