#include <Arduino.h>
#include <atomic>
#include "CommandLine.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLESecurity.h>

#define UART_BAUD 9600
#define UART_RX   4
#define UART_TX   5
#define PASSKEY   191106

#define LED_PIN        7
#define LED_ACTIVE_LOW 0      // 0: LED sáng khi chân ở mức cao; đổi thành 1 nếu LED sáng khi chân ở mức thấp
#define BLINK_MS       100

BLECharacteristic *ch;
std::atomic<bool> connected{false};
static QueueHandle_t commands;
static CommandLine parser; // Only used from BLE callbacks.
static std::atomic<bool> stopRequested{false};

static void requestStop() {
  xQueueReset(commands);
  stopRequested = true;
}

static void enqueueCommand(const Command &cmd) {
  if (cmd.stop()) {
    requestStop();
    return;
  }
  if (cmd.release()) xQueueReset(commands);
  if (xQueueSend(commands, &cmd, 0) != pdTRUE) requestStop();
}

// STM32 ignores new RX bytes while replying to a previous line at 9600 8N1.
// Keep the BLE callbacks non-blocking. The loop is the only UART writer.
static void pumpUart() {
  static uint32_t readyAt = 0;
  static bool retryStop = false;
  const uint32_t now = millis();
  const bool busy = int32_t(now - readyAt) < 0;
  if (stopRequested.exchange(false)) {
    Serial1.print("STOP\n");
    // A busy STM32 may miss this STOP. Repeat once after the reply window.
    retryStop = busy;
    if (!busy || uint32_t(readyAt - now) < 60) readyAt = now + 60;
    return;
  }
  if (busy) return;
  if (retryStop) {
    retryStop = false;
    Serial1.print("STOP\n");
    readyAt = now + 60;
    return;
  }
  if (!connected) return;
  Command cmd;
  if (xQueueReceive(commands, &cmd, 0) != pdTRUE) return;
  if (uint32_t(now - cmd.received) > (cmd.joystick() ? 120U : 450U)) {
    requestStop();
    return;
  }
  if (stopRequested || !connected) return;
  Serial1.print(cmd.text);
  Serial1.write('\n');
  uint32_t gap = cmd.joystick() ? 25 : 95;
  if (!strcmp(cmd.text, "STATUS")) gap = 190;
  if (!strcmp(cmd.text, "HELP")) gap = 400;
  readyAt = now + gap;
}

void ledWrite(bool on) { digitalWrite(LED_PIN, (on ^ LED_ACTIVE_LOW) ? HIGH : LOW); }

void ledUpdate() {
  static uint32_t t = 0;
  static bool state = false;
  if (connected) { ledWrite(true); return; }          // đã kết nối: sáng ổn định
  if (millis() - t >= BLINK_MS) {                     // chưa kết nối: nhấp nháy
    t = millis();
    state = !state;
    ledWrite(state);
  }
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { connected = true; }
  void onDisconnect(BLEServer *s) override {
    connected = false;
    parser.reset();
    requestStop();
    s->startAdvertising();
  }
};

class WriteCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();
    if (connected) parser.receive((const uint8_t *)v.c_str(), v.length(), millis(), enqueueCommand);
  }
};

uint8_t buf[20];
size_t n = 0;
uint32_t lastByte = 0;

void flushToBle() {
  if (n && connected) { ch->setValue(buf, n); ch->notify(); }
  n = 0;
}

void setup() {
  commands = xQueueCreate(4, sizeof(Command));
  if (!commands) abort();
  pinMode(LED_PIN, OUTPUT);
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX, UART_TX);

  BLEDevice::init("RobotArm");

  // Bảo mật: PIN cố định, ghép nối có MITM + bonding + Secure Connections
  BLESecurity *sec = new BLESecurity();
  sec->setPassKey(true, PASSKEY);          // true = PIN cố định
  sec->setCapability(ESP_IO_CAP_OUT);      // ESP32 "hiển thị" PIN, máy điện thoại/PC nhập
  sec->setAuthenticationMode(true, true, true);   // bonding, MITM, secure connection

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());

  BLEService *svc = server->createService(BLEUUID("FFE0"));
  ch = svc->createCharacteristic(
      BLEUUID("FFE1"),
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_NOTIFY
#ifdef CONFIG_NIMBLE_ENABLED
      | BLECharacteristic::PROPERTY_READ_ENC | BLECharacteristic::PROPERTY_WRITE_ENC
#endif
  );

  // Bắt buộc liên kết đã mã hoá mới được đọc/ghi
#ifdef CONFIG_BLUEDROID_ENABLED
  ch->setAccessPermissions(ESP_GATT_PERM_READ_ENCRYPTED | ESP_GATT_PERM_WRITE_ENCRYPTED);
  ch->addDescriptor(new BLE2902());
#endif
  ch->setCallbacks(new WriteCb());
  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLEUUID("FFE0"));
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void loop() {
  ledUpdate();
  pumpUart();
  while (Serial1.available()) {
    buf[n++] = Serial1.read();
    lastByte = millis();
    if (n == sizeof(buf) || buf[n-1] == '\n') flushToBle();
  }
  if (n && millis() - lastByte > 5) flushToBle();
}
