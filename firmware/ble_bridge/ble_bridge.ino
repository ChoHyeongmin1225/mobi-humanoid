// XIAO ESP32S3 BLE 브리지(SPEC 6장) — 폰(BLE GATT) ↔ OpenCR(UART 1 Mbps)를 그대로 잇는다. 판단은 하지 않는다:
// 하트비트 감시와 안전 동작은 OpenCR이 하므로 이 보드가 멈춰도 로봇은 걷기를 멈추고 선다.
//   폰 → cmd 특성(Write Without Response): 프레임 [ver][type][seq u16][payload] → 앞에 0xAA 0x55 + 길이, 뒤에 CRC-16을 붙여 UART로
//   UART → STATE는 state 특성 Notify, EVENT는 event 특성 Indicate, INFO는 info 특성의 값으로
// 번호·UUID는 protocol/ble.yaml에서 만든 src/gen/proto_gen.h. UART 틀과 CRC는 펌웨어 코어의 것(src/core/proto.cpp)을 같이 쓴다.
// 빌드: Arduino IDE(보드 'XIAO_ESP32S3', 라이브러리 NimBLE-Arduino). 이 PC에는 컴파일러가 없어 컴파일·실물 확인은 단계 5(스케치 README).
// 본딩: 처음 붙은 폰과 본딩하고, 그 뒤로는 본딩한 폰만 받는다. USB-C 시리얼에 'unbond'를 보내면 본딩을 지운다(SPEC 6장).
#include <NimBLEDevice.h>

#include "src/core/dxl2.h"     // dxl_crc16
#include "src/core/proto.h"    // frame_pack
#include "src/gen/proto_gen.h"

static const int PIN_UART_TX = D6;   // 허브 P2: XIAO D6(TX) → OpenCR RX, D7(RX) ← OpenCR TX (docs/assembly/hub.yaml)
static const int PIN_UART_RX = D7;

static NimBLECharacteristic *chState, *chEvent, *chInfo;
static uint8_t rx[2 * (PROTO_MAX_FRAME + 12)];
static uint16_t rxLen = 0;

class CmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    const std::string v = c->getValue();   // [ver][type][seq][payload]
    if (v.size() < 4 || v.size() > PROTO_MAX_FRAME || (uint8_t)v[0] != PROTO_VERSION) return;
    uint8_t out[PROTO_MAX_FRAME + 12];
    const uint16_t seq = (uint16_t)((uint8_t)v[2] | ((uint8_t)v[3] << 8));
    const uint16_t n = fw::frame_pack(out, (uint8_t)v[1], seq, (const uint8_t*)v.data() + 4, (uint8_t)(v.size() - 4));
    Serial1.write(out, n);
  }
};

class ServerCallbacks : public NimBLEServerCallbacks {
  void onDisconnect(NimBLEServer* s) override { NimBLEDevice::startAdvertising(); }
};

static void forward(const uint8_t* frame, uint8_t n) {   // OpenCR에서 온 프레임 하나([ver][type][seq][payload])
  const uint8_t type = frame[1];
  if (type == MSG_STATE) {
    chState->setValue(frame, n);
    chState->notify();
  } else if (type == MSG_EVENT) {
    chEvent->setValue(frame, n);
    chEvent->indicate();
  } else if (type == MSG_INFO) {
    chInfo->setValue(frame, n);
  }
}

static void pollUart() {
  while (Serial1.available() && rxLen < sizeof(rx)) rx[rxLen++] = (uint8_t)Serial1.read();
  for (;;) {
    uint16_t i = 0;
    while (i + 1 < rxLen && !(rx[i] == PROTO_SYNC0 && rx[i + 1] == PROTO_SYNC1)) i++;
    if (i) {
      memmove(rx, rx + i, rxLen - i);
      rxLen -= i;
    }
    if (rxLen < 3) return;
    if (!(rx[0] == PROTO_SYNC0 && rx[1] == PROTO_SYNC1)) { rxLen = 0; return; }
    const uint8_t fl = rx[2];
    if (fl < 4 || fl > PROTO_MAX_FRAME) {   // 길이가 말이 안 된다 — 동기 바이트를 버리고 다시 찾는다
      rx[0] = 0;
      continue;
    }
    const uint16_t total = (uint16_t)(3 + fl + 2);
    if (rxLen < total) return;
    const uint16_t crc = (uint16_t)(rx[3 + fl] | (rx[4 + fl] << 8));
    if (fw::dxl_crc16(0, rx + 3, fl) == crc && rx[3] == PROTO_VERSION) forward(rx + 3, fl);
    memmove(rx, rx + total, rxLen - total);
    rxLen -= total;
  }
}

void setup() {
  Serial.begin(115200);                                       // USB-C: 본딩 초기화 명령
  Serial1.begin(PROTO_UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  char name[32];
  snprintf(name, sizeof(name), "%s-%02X%02X", BLE_NAME_PREFIX, mac[4], mac[5]);   // <프로젝트명>-<MAC 끝 4자리>
  NimBLEDevice::init(name);
  NimBLEDevice::setMTU(BLE_MTU);
  NimBLEDevice::setSecurityAuth(true, false, true);           // 본딩, MITM 없음(입력 장치가 없다), 보안 연결
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  NimBLEService* svc = server->createService(BLE_UUID_SERVICE);
  NimBLECharacteristic* cmd = svc->createCharacteristic(BLE_UUID_CMD, NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE_ENC);
  cmd->setCallbacks(new CmdCallbacks());
  chState = svc->createCharacteristic(BLE_UUID_STATE, NIMBLE_PROPERTY::NOTIFY);
  chEvent = svc->createCharacteristic(BLE_UUID_EVENT, NIMBLE_PROPERTY::INDICATE);
  chInfo = svc->createCharacteristic(BLE_UUID_INFO, NIMBLE_PROPERTY::READ);
  svc->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_UUID_SERVICE);
  if (NimBLEDevice::getNumBonds() > 0) adv->setScanFilter(true, true);   // 본딩한 폰만 받는다(화이트리스트)
  for (int i = 0; i < NimBLEDevice::getNumBonds(); i++) NimBLEDevice::whiteListAdd(NimBLEDevice::getBondedAddress(i));
  adv->start();
}

void loop() {
  pollUart();
  if (Serial.available()) {                                   // 'unbond' + 줄바꿈: 본딩을 지우고 다시 켠다
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s == "unbond") {
      NimBLEDevice::deleteAllBonds();
      Serial.println("bonds cleared");
      delay(100);
      ESP.restart();
    }
  }
}
