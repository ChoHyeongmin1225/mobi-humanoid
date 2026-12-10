// 구동 보드의 IMU QMI8658A(I2C) — 따로 도는 스레드가 새 값을 모으고, 제어 주기가 '지난번 뒤의 평균'을 가져간다.
// 레지스터 값은 QST의 QMI8658A 데이터시트(Rev A) 5.3절 표 22에서 읽었다(board/README.md에 출처).
#pragma once
#include <stdint.h>

struct QmiImu {
  uint8_t addr = 0;            // 찾은 주소(0 = 아직 없음)
  uint32_t n_init = 0, n_err = 0, n_samples = 0;

  bool begin();                // 찾고 · 칩을 되살리고(soft reset) · 설정한다. 실패하면 false
  bool poll();                 // 새 값이 있으면 읽어 모은다(IMU 스레드에서). 읽기가 실패하면 false
  // 지난번 부른 뒤의 평균 — 각속도 rad/s, 가속도 m/s²(칩 좌표). 모인 것이 없으면 false
  bool take(float gyro[3], float accel[3]);
};

// IMU 스레드: 찾기 · 설정을 되풀이하다가 MOBI_IMU_POLL_US마다 읽는다(실패가 이어지면 다시 설정)
void imu_thread_start(QmiImu* imu);
