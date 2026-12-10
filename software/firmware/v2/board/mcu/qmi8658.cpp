// QMI8658A 드라이버(I2C). 레지스터 번호 · 비트는 데이터시트 Rev A의 표 22(설정) · 5.9절(되살리기)에서.
#include "qmi8658.h"

#include <Arduino.h>
#include <Wire.h>
#include <zephyr/kernel.h>

#include "board_config.h"

namespace {

// 레지스터
const uint8_t R_WHO_AM_I = 0x00;   // 0x05가 나와야 한다
const uint8_t R_CTRL1 = 0x02;      // 비트 6 주소 자동 증가 · 비트 5 빅 엔디언 · 비트 0 내부 발진기 끄기
const uint8_t R_CTRL2 = 0x03;      // 가속도계: 비트 6:4 범위 · 3:0 출력 빈도
const uint8_t R_CTRL3 = 0x04;      // 자이로: 비트 6:4 범위 · 3:0 출력 빈도
const uint8_t R_CTRL5 = 0x06;      // 저역 통과: 자이로 비트 6:5 모드 · 4 켬, 가속도계 비트 2:1 모드 · 0 켬
const uint8_t R_CTRL7 = 0x08;      // 비트 1 자이로 켬 · 비트 0 가속도계 켬
const uint8_t R_STATUS0 = 0x2E;    // 비트 1 자이로 새 값 · 비트 0 가속도계 새 값. 0x2E~0x40을 한 번에 읽는다
const uint8_t R_RESET_DONE = 0x4D; // 되살리기가 끝나면 0x80
const uint8_t R_RESET = 0x60;      // 0xB0을 쓰면 되살린다
const uint8_t BURST = 0x40 - R_STATUS0 + 1;   // STATUS0 · STATUS1 · 시각 3 · 온도 2 · 가속도 6 · 자이로 6

// 설정 값
const uint8_t CTRL1 = 0x40;        // 주소 자동 증가, 리틀 엔디언, 발진기 켬
const uint8_t CTRL2 = 0x24;        // ±8 g(010) · 448.4 Hz(0100 — 6축일 때)
const uint8_t CTRL3 = 0x64;        // ±1024 °/s(110) · 448.4 Hz(0100)
const uint8_t CTRL5 = 0x77;        // 두 저역 통과 모두 모드 11(출력 빈도의 13.37% ≈ 60 Hz) — 평균을 다시 내니 지연이 적은 쪽
const uint8_t CTRL7 = 0x03;        // 가속도계 + 자이로
const float ACC_LSB = 9.80665f / 4096.0f;              // ±8 g: 4,096 LSB/g → m/s²
const float GYRO_LSB = 0.01745329252f / 32.0f;          // ±1024 °/s: 32 LSB/(°/s) → rad/s

struct Acc {
  float g[3] = {0, 0, 0}, a[3] = {0, 0, 0};
  uint32_t n = 0;
};
Acc acc;
struct k_spinlock acc_lock;

bool wr(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool rd(uint8_t addr, uint8_t reg, uint8_t* p, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if ((uint8_t)Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) p[i] = (uint8_t)Wire.read();
  return true;
}

int16_t le16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

}  // namespace

bool QmiImu::begin() {
  n_init++;
  addr = 0;
  Wire.begin();
  Wire.setClock(MOBI_IMU_I2C_HZ);
  k_msleep(20);                                    // 켠 뒤 15 ms 안에는 읽지 않는다(데이터시트 3.3절)
  const uint8_t cand[2] = {0x6A, 0x6B};
  uint8_t who = 0, a = 0;
  for (uint8_t i = 0; i < 2 && !a; i++)
    if (rd(cand[i], R_WHO_AM_I, &who, 1) && who == 0x05) a = cand[i];
  if (!a) return false;
  if (!wr(a, R_RESET, 0xB0)) return false;         // MCU만 다시 켜진 경우에도 칩을 처음 상태로
  k_msleep(20);
  uint8_t done = 0;
  if (!rd(a, R_RESET_DONE, &done, 1) || done != 0x80) return false;
  if (!wr(a, R_CTRL1, CTRL1) || !wr(a, R_CTRL2, CTRL2) || !wr(a, R_CTRL3, CTRL3) || !wr(a, R_CTRL5, CTRL5) ||
      !wr(a, R_CTRL7, CTRL7))
    return false;
  uint8_t back[6];
  if (!rd(a, R_CTRL1, back, 6) || back[0] != CTRL1 || back[1] != CTRL2 || back[2] != CTRL3 || back[4] != CTRL5) return false;
  k_msleep(200);                                   // 자이로가 켜지는 데 150 ms + 3/ODR(데이터시트 표 8)
  addr = a;
  return true;
}

bool QmiImu::poll() {
  if (!addr) return false;
  uint8_t b[BURST];
  if (!rd(addr, R_STATUS0, b, BURST)) {
    n_err++;
    return false;
  }
  if ((b[0] & 0x03) == 0) return true;             // 새 값 없음
  const uint8_t* ac = b + 7;                       // 0x35
  const uint8_t* gy = b + 13;                      // 0x3B
  float g[3], a[3];
  bool zero = true;
  for (int i = 0; i < 3; i++) {
    const int16_t ra = le16(ac + 2 * i), rg = le16(gy + 2 * i);
    if (ra || rg) zero = false;
    a[i] = ra * ACC_LSB;
    g[i] = rg * GYRO_LSB;
  }
  if (zero) {                                      // 여섯 축이 모두 0 — 칩이 되살려진 것으로 본다
    n_err++;
    return false;
  }
  k_spinlock_key_t key = k_spin_lock(&acc_lock);
  for (int i = 0; i < 3; i++) {
    acc.g[i] += g[i];
    acc.a[i] += a[i];
  }
  acc.n++;
  k_spin_unlock(&acc_lock, key);
  n_samples++;
  return true;
}

bool QmiImu::take(float gyro[3], float accel[3]) {
  Acc s;
  k_spinlock_key_t key = k_spin_lock(&acc_lock);
  s = acc;
  acc = Acc();
  k_spin_unlock(&acc_lock, key);
  if (!s.n) return false;
  const float k = 1.0f / (float)s.n;
  for (int i = 0; i < 3; i++) {
    gyro[i] = s.g[i] * k;
    accel[i] = s.a[i] * k;
  }
  return true;
}

// ---------------------------------------------------------------- 스레드
static K_THREAD_STACK_DEFINE(imu_stack, 2048);
static struct k_thread imu_thread;

static void imu_entry(void* p, void*, void*) {
  QmiImu* imu = static_cast<QmiImu*>(p);
  int fails = 0;
  for (;;) {
    if (!imu->addr) {
      if (!imu->begin()) {
        k_msleep(500);
        continue;
      }
      fails = 0;
    }
    if (imu->poll()) fails = 0;
    else if (++fails >= 5) imu->addr = 0;          // 다섯 번 잇달아 실패 — 다시 찾고 설정한다
    k_usleep(MOBI_IMU_POLL_US);
  }
}

void imu_thread_start(QmiImu* imu) {
  k_thread_create(&imu_thread, imu_stack, K_THREAD_STACK_SIZEOF(imu_stack), imu_entry, imu, nullptr, nullptr,
                  MOBI_PRIO_IMU, 0, K_NO_WAIT);
}
