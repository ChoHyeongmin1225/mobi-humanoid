// fw2::Hal의 UNO Q 마이크로컨트롤러판: 서보 버스 = Serial1(D0 · D1), IMU = QMI8658A(Wire), 폰 = 리눅스 쪽 다리(Bridge RPC), store = 플래시.
// 스레드: 제어(코어의 loop) · IMU 모으기 · 브리지 라이브러리의 받기 스레드 · loop()(리눅스로 보내기). 사이는 잠금 없는 고리로만 잇는다.
#pragma once
#include <Arduino.h>
#include <zephyr/kernel.h>

#include "board_config.h"
#include "qmi8658.h"
#include "ring.h"
#include "src/core/hal.h"
#include "store_flash.h"

struct HalUnoQ : fw2::Hal {
  QmiImu imu;
  FlashStore store;
  ByteRing<1024> link_in;      // 리눅스 → 코어(받기 스레드가 넣고, 제어 스레드가 뺀다)
  ByteRing<2048> link_out;     // 코어 → 리눅스(제어 스레드가 넣고, loop()가 빼서 보낸다)
  uint32_t n_bus_tx = 0, n_bus_rx = 0;

  void begin_bus() {
    Serial1.begin(MOBI_BUS_BAUD);
#if MOBI_BUS_FIFO
    uart_fifo_on();
#endif
#if MOBI_BUS_DIR_PIN >= 0
    pinMode(MOBI_BUS_DIR_PIN, OUTPUT);
    digitalWrite(MOBI_BUS_DIR_PIN, LOW);
#endif
  }

  uint32_t micros() override { return (uint32_t)::micros(); }

  void bus_write(const uint8_t* p, uint16_t n) override {
#if MOBI_BUS_DIR_PIN >= 0
    digitalWrite(MOBI_BUS_DIR_PIN, HIGH);
#endif
    Serial1.write(p, n);
    Serial1.flush();                           // 마지막 비트까지 나간 뒤에 돌아온다(받는 쪽으로 돌리기 전에)
#if MOBI_BUS_DIR_PIN >= 0
    digitalWrite(MOBI_BUS_DIR_PIN, LOW);
#endif
    n_bus_tx += n;
  }

  // 온 만큼 읽고, 모자라면 timeout_us까지 기다린다. 남은 시간이 길면 잠깐씩 잠들어 IMU 스레드에 자리를 준다
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t timeout_us) override {
    const uint32_t t0 = micros();
    uint16_t k = 0;
    for (;;) {
      while (k < n && Serial1.available() > 0) p[k++] = (uint8_t)Serial1.read();
      if (k >= n) break;
      const uint32_t used = micros() - t0;
      if (used >= timeout_us) break;
      if (timeout_us - used > 600 && k == 0) k_usleep(100);   // 아직 아무것도 안 왔다(서보가 답을 준비하는 중)
    }
    n_bus_rx += k;
    return k;
  }

  bool imu_read(float gyro[3], float accel[3]) override { return imu.take(gyro, accel); }

  uint16_t link_read(uint8_t* p, uint16_t n) override { return (uint16_t)link_in.pop(p, n); }
  void link_write(const uint8_t* p, uint16_t n) override { link_out.push(p, n); }

  bool store_read(uint8_t* p, uint16_t n) override { return store.read(p, n); }
  void store_write(const uint8_t* p, uint16_t n) override { store.write(p, n); }

 private:
  // USART1의 하드웨어 FIFO를 켠다: CR1의 FIFOEN(비트 29)은 UE(비트 0)가 꺼진 동안에만 바꿀 수 있다(STM32U5 참조 설명서 RM0456의 USART 장)
  void uart_fifo_on() {
    volatile uint32_t* cr1 = reinterpret_cast<volatile uint32_t*>(DT_REG_ADDR(DT_NODELABEL(usart1)));   // CR1은 오프셋 0
    const unsigned key = irq_lock();
    const uint32_t v = *cr1;
    *cr1 = v & ~1u;                            // UE 끔
    *cr1 = (v & ~1u) | (1u << 29);             // FIFOEN
    *cr1 = v | (1u << 29);                     // UE 다시 켬
    irq_unlock(key);
  }
};
