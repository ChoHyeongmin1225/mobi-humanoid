// XIAO ESP32S3 BLE 브리지(SPEC 6장) — 폰(BLE GATT) ↔ OpenCR(UART 1 Mbps)를 그대로 잇는다. 판단은 하지 않는다:
// 하트비트 감시와 안전 동작은 OpenCR이 하므로 이 보드가 멈춰도 로봇은 걷기를 멈추고 선다.
//   폰 → cmd 특성(Write Without Response): 프레임 [ver][type][seq u16][payload] → 앞에 0xAA 0x55 + 길이, 뒤에 CRC-16을 붙여 UART로
//   UART → STATE는 state 특성 Notify, EVENT는 event 특성 Indicate, INFO는 info 특성의 값으로
// 번호·UUID는 protocol/ble.yaml에서 만든 src/gen/proto_gen.h. UART 틀과 CRC는 펌웨어 코어의 것(src/core/proto.cpp)을 같이 쓴다.
// 빌드: Arduino IDE(보드 'XIAO_ESP32S3', 보드 패키지 esp32 4.0.0 이상 — 패키지에 든 BLE 라이브러리(BLE.h, NimBLE 기반)를 쓴다. 따로 받을 라이브러리 없음)
//       또는 `bash firmware/build_sketches.sh`(arduino-cli, esp32 4.0.0으로 컴파일 확인 — 2026-11-26). 실물 확인은 단계 5(firmware/README.md의 확인 목록).
//       NimBLE-Arduino 2.5.2는 esp32 4.0.0에서 라이브러리 안이 컴파일되지 않아 쓰지 않는다(2026-11-26 확인).
// 본딩(SPEC 6장): 처음 붙은 폰과 본딩하고, 그 뒤로는 본딩한 폰만 받는다. USB-C 시리얼에 'unbond'를 보내면 본딩을 지운다.
//   붙으면 이쪽에서 암호화를 청하고(처음이면 본딩), 암호화가 끝난 뒤에 본딩한 폰이면 '믿는 연결'로 삼는다. 믿는 연결이 아니면 명령을 버리고
//   상태도 보내지 않으며, 다른 폰이 본딩을 시도하면 그 본딩을 지우고 끊는다. 10초 안에 암호화가 안 되면 끊는다.
#include <BLE.h>
#include <esp_mac.h>

#include "src/core/dxl2.h"     // dxl_crc16
#include "src/core/proto.h"    // frame_pack
#include "src/gen/proto_gen.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 4
#error "보드 패키지 esp32 4.0.0 이상이 필요하다(패키지의 BLE 라이브러리 BLE.h를 쓴다)"
#endif

static const int PIN_UART_TX = D6;   // 허브 P2: XIAO D6(TX) → OpenCR RX, D7(RX) ← OpenCR TX (docs/assembly/hub.yaml)
static const int PIN_UART_RX = D7;
static const uint32_t AUTH_TIMEOUT_MS = 10000;
static const int KNOWN_MAX = 3;      // 보드 패키지의 본딩 칸 수(CONFIG_BT_NIMBLE_MAX_BONDS)와 같게

static BLEServer server;
static BLECharacteristic chState, chEvent, chInfo;
static BTAddress known[KNOWN_MAX];           // 본딩한 폰(켤 때 읽고, 처음 본딩하면 더한다)
static int knownN = 0;
static volatile bool trusted = false;        // 지금 연결이 본딩한 폰이고 암호화됐다
static volatile bool connected = false;
static volatile uint16_t connHandle = 0;
static volatile uint32_t tConnect = 0;
static uint8_t rx[2 * (PROTO_MAX_FRAME + 12)];
static uint16_t rxLen = 0;

static bool isKnown(const BTAddress& a) {
  for (int i = 0; i < knownN; i++)
    if (known[i] == a) return true;
  return false;
}

static void onCmdWrite(BLECharacteristic& c, const BLEConnInfo& conn) {
  (void)conn;
  if (!trusted) return;
  size_t len = 0;
  const uint8_t* d = c.getValue(&len);       // [ver][type][seq][payload]
  if (!d || len < 4 || len > PROTO_MAX_FRAME || d[0] != PROTO_VERSION) return;
  uint8_t out[PROTO_MAX_FRAME + 12];
  const uint16_t seq = (uint16_t)(d[2] | (d[3] << 8));
  const uint16_t n = fw::frame_pack(out, d[1], seq, d + 4, (uint8_t)(len - 4));
  Serial1.write(out, n);
}

static void onConnect(BLEServer& s, const BLEConnInfo& conn) {
  (void)s;
  trusted = false;
  connHandle = conn.getHandle();
  tConnect = millis();
  connected = true;
  BLE.getSecurity().startSecurity(conn.getHandle());   // 암호화를 이쪽에서 청한다(처음 붙는 폰이면 본딩으로 이어진다)
}

static void onDisconnect(BLEServer& s, const BLEConnInfo& conn, uint8_t reason) {
  (void)s; (void)conn; (void)reason;
  connected = false;
  trusted = false;                             // 광고는 라이브러리가 다시 켠다(advertiseOnDisconnect)
}

static void onAuthDone(const BLEConnInfo& conn, bool success) {
  bool ok = success && conn.isEncrypted();
  const BTAddress peer = conn.getIdAddress();
  if (ok && knownN > 0 && !isKnown(peer)) {    // 본딩한 폰이 이미 있는데 다른 폰이다 — 방금 생긴 본딩을 지우고 끊는다
    BLE.getSecurity().deleteBond(peer);
    ok = false;
  }
  if (ok && knownN == 0 && conn.isBonded()) known[knownN++] = peer;   // 처음 붙은 폰
  if (ok && !isKnown(peer)) ok = false;        // 본딩 없이 암호화만 된 연결은 받지 않는다
  trusted = ok;
  if (!ok) server.disconnect(conn.getHandle());
}

static void forward(const uint8_t* frame, uint8_t n) {   // OpenCR에서 온 프레임 하나([ver][type][seq][payload])
  const uint8_t type = frame[1];
  if (type == MSG_INFO) {                      // 읽기 값으로 둔다(읽으려면 암호화가 있어야 한다)
    chInfo.setValue(frame, n);
    return;
  }
  if (!trusted) return;
  if (type == MSG_STATE) chState.notify(frame, n);
  else if (type == MSG_EVENT) chEvent.indicate(frame, n);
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
  if (!BLE.begin(name)) {
    Serial.println("BLE init failed");
    return;
  }
  BLE.setMTU(BLE_MTU);
  BLESecurity sec = BLE.getSecurity();
  sec.setIOCapability(BLEIOCapability::NoInputNoOutput);      // 입력 장치가 없다(Just Works)
  sec.setAuthenticationMode(true, false, true);               // 본딩, MITM 없음, 보안 연결
  sec.onAuthenticationComplete(onAuthDone);
  for (const BTAddress& a : sec.getBondedDevices())
    if (knownN < KNOWN_MAX) known[knownN++] = a;
  server = BLE.createServer();
  server.onConnect(onConnect);
  server.onDisconnect(onDisconnect);
  server.advertiseOnDisconnect(true);
  BLEService svc = server.createService(BLEUUID(BLE_UUID_SERVICE));
  BLECharacteristic cmd = svc.createCharacteristic(BLEUUID(BLE_UUID_CMD), BLEProperty::WriteNR, BLEPermission::WriteEncrypted);
  cmd.onWrite(onCmdWrite);
  chState = svc.createCharacteristic(BLEUUID(BLE_UUID_STATE), BLEProperty::Notify, BLEPermission::None);
  chEvent = svc.createCharacteristic(BLEUUID(BLE_UUID_EVENT), BLEProperty::Indicate, BLEPermission::None);
  chInfo = svc.createCharacteristic(BLEUUID(BLE_UUID_INFO), BLEProperty::Read, BLEPermission::ReadEncrypted);
  server.start();
  BLEAdvertising adv = BLE.getAdvertising();                  // 광고 = 서비스 UUID(128비트), 스캔 응답 = 이름
  adv.addServiceUUID(BLEUUID(BLE_UUID_SERVICE));
  adv.setName(name);
  adv.setScanResponse(true);
  adv.start();
}

void loop() {
  pollUart();
  if (connected && !trusted && millis() - tConnect > AUTH_TIMEOUT_MS) {   // 암호화(본딩)가 안 된 연결은 오래 두지 않는다
    connected = false;
    server.disconnect(connHandle);
  }
  if (Serial.available()) {                                   // 'unbond' + 줄바꿈: 본딩을 지우고 다시 켠다
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s == "unbond") {
      BLE.getSecurity().deleteAllBonds();
      Serial.println("bonds cleared");
      delay(100);
      ESP.restart();
    }
  }
}
