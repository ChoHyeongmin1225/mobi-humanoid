// OpenCR 1.0 펌웨어 — 하드웨어와 맞닿는 얇은 층(HAL)만 여기 있고, 제어는 모두 펌웨어 코어(src/core — PC의 SIL에서 시험한 그 코드)가 한다.
//   서보 버스: OpenCR의 DYNAMIXEL TTL 포트(Serial3, 방향 핀) 2 Mbps      IMU: 보드의 MPU9250/ICM-20648(OpenCR IMU 라이브러리의 원시값)
//   BLE 브리지: UART2(Serial4) 1 Mbps                                    스위치·버튼·OFF 핀: GPIO(firmware/config.yaml pins — 배선할 때 확인)
// 빌드: Arduino IDE(보드 'OpenCR Board'). 이 PC에는 컴파일러가 없어 컴파일·실물 확인은 단계 5(스케치 README의 확인 목록).
#include <EEPROM.h>
#include <IMU.h>

#include "src/core/robot.h"
#include "src/gen/config_data.h"

static cIMU imuDev;
static float gyroSum[3], accSum[3];
static uint16_t imuN = 0;

// IMU 원시값의 눈금(OpenCR IMU 라이브러리: 자이로 ±2000 °/s = 16.4 LSB/(°/s), 가속도계 ±2 g = 16384 LSB/g) — 단계 5에서 확인
static const float GYRO_LSB = (1.0f / 16.4f) * 0.01745329252f;   // → rad/s
static const float ACC_LSB = 9.81f / 16384.0f;                    // → m/s²

struct HalOpenCR : fw::Hal {
  uint32_t micros() override { return ::micros(); }

  void bus_write(const uint8_t* p, uint16_t n) override {
    digitalWrite(BDPIN_DXL_DIR, HIGH);        // 반이중: 보내는 동안만 High
    Serial3.write(p, n);
    Serial3.flush();
    digitalWrite(BDPIN_DXL_DIR, LOW);
  }
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t timeout_us) override {
    const uint32_t t0 = ::micros();
    uint16_t k = 0;
    while (k < n) {
      if (Serial3.available()) p[k++] = (uint8_t)Serial3.read();
      else if (::micros() - t0 > timeout_us) break;
    }
    return k;
  }
  void bus_baud(uint32_t bps) override { Serial3.begin(bps); }

  bool imu_read(float gyro[3], float accel[3]) override {   // 지난번 읽은 뒤의 평균(loop()에서 1 kHz쯤으로 모은다)
    if (!imuN) return false;
    for (int i = 0; i < 3; i++) {
      gyro[i] = gyroSum[i] / imuN;
      accel[i] = accSum[i] / imuN;
      gyroSum[i] = accSum[i] = 0.0f;
    }
    imuN = 0;
    return true;
  }

  // 폰 명령은 BLE 브리지(UART2)와 USB 시리얼(PC 시험 도구 bench/phone_tool.py) 두 곳에서 같은 틀로 받고, 상태는 두 곳에 같이 낸다
  uint16_t link_read(uint8_t* p, uint16_t n) override {
    uint16_t k = 0;
    while (k < n && Serial4.available()) p[k++] = (uint8_t)Serial4.read();
    while (k < n && Serial.available()) p[k++] = (uint8_t)Serial.read();
    return k;
  }
  void link_write(const uint8_t* p, uint16_t n) override {
    Serial4.write(p, n);
    if (Serial) Serial.write(p, n);
  }

  bool phone_present() override { return digitalRead(PIN_PHONE_SWITCH) == LOW; }   // 스위치가 닫히면(폰이 누르면) GND
  bool power_button() override { return digitalRead(PIN_BUTTON_SENSE) == LOW; }    // 누르는 동안 다이오드 한 개 전압(Low)
  void power_off(bool high) override { digitalWrite(PIN_POWER_OFF, high ? HIGH : LOW); }
  uint8_t flag_get() override { return EEPROM.read(0); }
  void flag_set(uint8_t v) override {
    if (EEPROM.read(0) != v) EEPROM.write(0, v);
  }
};

static HalOpenCR hal;
static fw::Robot robot(hal);

void setup() {
  pinMode(PIN_POWER_OFF, OUTPUT);
  digitalWrite(PIN_POWER_OFF, LOW);           // 가장 먼저 OFF 핀을 Low로(설명서 4-5 메모 4)
  pinMode(PIN_BUTTON_SENSE, INPUT_PULLUP);
  pinMode(PIN_PHONE_SWITCH, INPUT_PULLUP);
  pinMode(BDPIN_DXL_DIR, OUTPUT);
  digitalWrite(BDPIN_DXL_DIR, LOW);
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);       // 서보 전원
  Serial4.begin(PROTO_UART_BAUD);
  Serial.begin(PROTO_UART_BAUD);                // USB 시리얼(속도 값은 뜻이 없다)
  imuDev.begin();
  delay(300);                                 // 서보가 켜질 때까지
}

void loop() {
  static uint32_t tImu = 0;
  const uint32_t now = ::micros();
  if (now - tImu >= 1000) {                   // IMU는 1 ms마다 읽어 평균을 낸다(가속도계의 속도 변화를 놓치지 않게)
    tImu = now;
    imuDev.update();
    // 칩의 축 → 기판(STEP) 축: 같은 방향이라고 놓았다(단계 5에서 확인 — 다르면 여기서 부호·순서를 바꾼다)
    for (int i = 0; i < 3; i++) {
      gyroSum[i] += imuDev.gyroRaw[i] * GYRO_LSB;
      accSum[i] += imuDev.accRaw[i] * ACC_LSB;
    }
    imuN++;
  }
  robot.loop();
}
