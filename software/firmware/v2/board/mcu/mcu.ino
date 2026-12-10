// Mobi v2 — Arduino UNO Q의 마이크로컨트롤러(STM32U585, Zephyr) 프로그램.
// 펌웨어 코어 전체(src/core — PC에서 시험한 그 코드, 걷기 정책 포함)를 여기서 돌린다. 이 파일과 옆의 파일들은 하드웨어와 맞닿는 층(HAL)과 스레드뿐이다.
//   서보 버스: Serial1(D0 · D1) 1 Mbps — 구동 보드가 한 줄 버스로 바꾼다     IMU: QMI8658A(Wire, D20 · D21)
//   폰: 리눅스 쪽 다리(board/linux/bridge.py)와 Bridge RPC — 'mobi_rx'(받기) · 'mobi_tx'(보내기)    store: 플래시 storage_partition
// 빌드: bash software/firmware/v2/board/build.sh [--dev]   (FQBN arduino:zephyr:unoq — board/README.md)
// 실물로 확인한 것은 없다 — board/README.md의 확인 목록을 차례로 본다.
#include <Arduino_RouterBridge.h>

#include "board_config.h"
#include "hal_unoq.h"
#include "src/core/robot.h"

static HalUnoQ hal;
static fw2::Robot robot(hal);

// ---------------------------------------------------------------- 정책 한 걸음의 시간(실물에서 재는 값)
struct PolicyTime {
  uint32_t n = 0, min_us = 0, max_us = 0, avg_us = 0;
};
static PolicyTime pol_time;

// 켤 때, 서보에 힘을 넣기 전에 정책을 20번 돌려 잰다(입력은 서기 자세 · 명령 0). 직전 행동은 지운다
static void measure_policy() {
  float gyro[3] = {0, 0, 0}, grav[3] = {0, 0, -1}, cmd[3] = {0, 0, 0};
  float q[fw2::NJ], qd[fw2::NJ], ges[fw2::NG], out[fw2::NA];
  for (int j = 0; j < fw2::NJ; j++) {
    q[j] = fw2::POL_DEFAULT[j];
    qd[j] = 0.0f;
  }
  for (int i = 0; i < fw2::NG; i++) ges[i] = fw2::POL_DEFAULT[fw2::POL_GES_J[i]];
  uint32_t sum = 0, lo = 0xFFFFFFFFu, hi = 0;
  const int N = 20;
  for (int k = 0; k < N; k++) {
    const uint32_t t0 = micros();
    robot.pol.step(gyro, grav, q, qd, cmd, ges, out);
    const uint32_t dt = micros() - t0;
    sum += dt;
    if (dt < lo) lo = dt;
    if (dt > hi) hi = dt;
  }
  robot.pol.reset();
  pol_time.n = N;
  pol_time.min_us = lo;
  pol_time.max_us = hi;
  pol_time.avg_us = sum / N;
}

// ---------------------------------------------------------------- 제어 스레드
#ifdef FW_DEV
struct CycleStats {                    // 서보 읽기 시작 → 목표 쓰기 끝(µs), 정책을 돈 주기만
  uint32_t n = 0, max_us = 0, sum_us = 0;
};
static CycleStats cyc_stats;           // 제어 스레드가 쓰고 loop()가 읽는다(값이 조금 어긋나도 괜찮은 표시용)
static volatile bool want_zero_tilt = false;
#endif

static K_THREAD_STACK_DEFINE(control_stack, 8192);
static struct k_thread control_thread;

static void control_entry(void*, void*, void*) {
  hal.begin_bus();
  measure_policy();
  for (;;) {
#ifdef FW_DEV
    if (want_zero_tilt) {
      want_zero_tilt = false;
      robot.dev_zero_tilt();
    }
    const uint32_t np = robot.dev.n_policy;
#endif
    if (robot.loop()) {
#ifdef FW_DEV
      if (robot.dev.wrote && robot.dev.n_policy != np) {
        const uint32_t d = robot.dev.t_write - robot.dev.t_read;
        cyc_stats.n++;
        cyc_stats.sum_us += d;
        if (d > cyc_stats.max_us) cyc_stats.max_us = d;
      }
#endif
      continue;
    }
    // 다음 주기까지 잔다(0.3 ms 앞에서 깨어 나머지는 loop()가 맞춘다)
    const int32_t left = (int32_t)(robot.t_next - (uint32_t)micros());
    if (left > 500) k_usleep(left - 300);
    else k_yield();
  }
}

// ---------------------------------------------------------------- 리눅스 쪽 다리
struct BinOut {                        // 바이트를 msgpack bin 하나로(복사 없이)
  const uint8_t* d;
  size_t n;
  void to_msgpack(MsgPack::Packer& p) const { p.pack(d, n); }
};

// 받기 스레드에서 불린다 — 고리에 넣기만 한다(여기서 Bridge · Serial을 부르지 않는다)
static void on_rx(MsgPack::bin_t<uint8_t> b) { hal.link_in.push(b.data(), (uint32_t)b.size()); }

#ifdef FW_DEV
static void on_zero_tilt() { want_zero_tilt = true; }
#endif

static bool bridge_ok = false;

void setup() {
  hal.store.begin();
  imu_thread_start(&hal.imu);
  // 제어는 리눅스를 기다리지 않는다(다리가 늦거나 끊겨도 코어가 살아 있음 끊김으로 서게 한다)
  k_thread_create(&control_thread, control_stack, K_THREAD_STACK_SIZEOF(control_stack), control_entry, nullptr, nullptr,
                  nullptr, MOBI_PRIO_CONTROL, 0, K_NO_WAIT);
  bridge_ok = Bridge.begin();
  if (bridge_ok) {
    Bridge.provide(MOBI_RPC_RX, on_rx);
#ifdef FW_DEV
    Bridge.provide(MOBI_RPC_ZERO, on_zero_tilt);
#endif
  }
  Serial.begin(115200);                // 'Serial' = 브리지의 Monitor(리눅스 쪽 콘솔)
  asm volatile("nop");                 // setup() 끝의 꼬리 호출이 짧은 분기로 바뀌지 않게(적재기가 못 푼다 — board/README.md 확인 12)
}

static uint32_t t_print = 0;

void loop() {
  // 코어가 낸 바이트를 리눅스로(128바이트씩 — 다리 쪽이 틀을 다시 맞춘다)
  uint8_t buf[128];
  for (int k = 0; k < 8; k++) {
    const uint32_t n = hal.link_out.pop(buf, sizeof(buf));
    if (!n) break;
    if (bridge_ok) Bridge.notify(MOBI_RPC_TX, BinOut{buf, n});
  }
  // 5초마다 상태 한 줄(정책 한 걸음의 시간은 켤 때 잰 값)
  if (millis() - t_print >= 5000) {
    t_print = millis();
    Serial.print("mobi pol_us avg/min/max ");
    Serial.print(pol_time.avg_us);
    Serial.print('/');
    Serial.print(pol_time.min_us);
    Serial.print('/');
    Serial.print(pol_time.max_us);
    Serial.print(" cycles ");
    Serial.print(robot.cycle);
    Serial.print(" overruns ");
    Serial.print(robot.overruns);
    Serial.print(" mode ");
    Serial.print(robot.mode());
    Serial.print(" servos missing 0x");
    Serial.print(robot.servos.missing, HEX);
    Serial.print(" imu n/err ");
    Serial.print(hal.imu.n_samples);
    Serial.print('/');
    Serial.print(hal.imu.n_err);
    Serial.print(" link drop ");
    Serial.print(hal.link_out.dropped);
#ifdef FW_DEV
    if (cyc_stats.n) {
      Serial.print(" read->write avg/max ");
      Serial.print(cyc_stats.sum_us / cyc_stats.n);
      Serial.print('/');
      Serial.print(cyc_stats.max_us);
    }
#endif
    Serial.println();
  }
  delay(2);
}
