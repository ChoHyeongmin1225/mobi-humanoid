#include "imu.h"

#include <string.h>

namespace fw2 {

static V3 unit_or_down(V3 v) {
  const float n = norm(v);
  return n > 1e-9f ? (1.0f / n) * v : V3{0, 0, -1};
}

uint16_t crc16(const uint8_t* p, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) {
    c ^= (uint16_t)(p[i] << 8);
    for (int b = 0; b < 8; b++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

void Imu::init() {
  tau = IMU_ATT_TAU_S;
  gate = IMU_ACCEL_GATE;
  mount = eye3();
  zero_begin();
  zon = false;
  clear_zero();   // remake · reset까지
}

void Imu::clear_zero() {
  bias[0] = bias[1] = bias[2] = 0.0f;
  roll0 = pitch0 = 0.0f;
  have = 0;
  remake();
  reset();
}

void Imu::reset() {
  w[0] = w[1] = w[2] = 0.0f;
  g[0] = g[1] = 0.0f;
  g[2] = -1.0f;
  fmag = IMU_G;
  ready = false;
}

void Imu::remake() { A = mul(rot_rp(roll0, pitch0), mount); }

bool Imu::set_mount(const float m[9]) {
  M3 R;
  for (int i = 0; i < 9; i++) R.m[i / 3][i % 3] = m[i];
  for (int i = 0; i < 3; i++)   // 행끼리 직교 · 길이 1
    for (int j = 0; j < 3; j++) {
      const float d = R.m[i][0] * R.m[j][0] + R.m[i][1] * R.m[j][1] + R.m[i][2] * R.m[j][2];
      if (fabsf(d - (i == j ? 1.0f : 0.0f)) > 1e-3f) return false;
    }
  const V3 r0 = {R.m[0][0], R.m[0][1], R.m[0][2]}, r1 = {R.m[1][0], R.m[1][1], R.m[1][2]}, r2 = {R.m[2][0], R.m[2][1], R.m[2][2]};
  if (dot(cross(r0, r1), r2) < 0.0f) return false;   // 거울상은 회전이 아니다
  mount = R;
  roll0 = pitch0 = 0.0f;   // 기울기 보정은 달린 방향 위에서 잰 값이라 지운다
  have &= (uint8_t)~2u;
  remake();
  reset();
  return true;
}

void Imu::update(const float* gyro_board, const float* accel_board, float dt) {
  if (zon && zn < IMU_ZERO_MAX_N) {   // 영점 표본(보드 좌표 그대로)
    for (int i = 0; i < 3; i++) {
      const float a = gyro_board[i], b = accel_board[i];
      if (zn == 0) {
        zg_lo[i] = zg_hi[i] = a;
        za_lo[i] = za_hi[i] = b;
      }
      zg_sum[i] += a;
      za_sum[i] += b;
      zg_lo[i] = a < zg_lo[i] ? a : zg_lo[i];
      zg_hi[i] = a > zg_hi[i] ? a : zg_hi[i];
      za_lo[i] = b < za_lo[i] ? b : za_lo[i];
      za_hi[i] = b > za_hi[i] ? b : za_hi[i];
    }
    zn++;
  }
  const V3 wv = mul(A, v3(gyro_board) - v3(bias));
  const V3 f = mul(A, v3(accel_board));   // 가만히 있으면 위쪽으로 +9.81
  put(wv, w);
  fmag = norm(f);
  if (!ready) {
    if (fmag > 1.0f) {
      put(unit_or_down(-1.0f * f), g);
      ready = true;
    }
    return;
  }
  V3 gv = v3(g);
  gv = unit_or_down(gv + dt * cross(gv, wv));   // 몸통이 돌면 몸통에서 본 중력 방향은 반대로 돈다: dg/dt = g × ω
  if (fabsf(fmag - IMU_G) < gate * IMU_G) gv = unit_or_down(gv + (dt / tau) * (unit_or_down(-1.0f * f) - gv));
  put(gv, g);
}

void Imu::zero_begin() {
  zn = 0;
  for (int i = 0; i < 3; i++) zg_sum[i] = za_sum[i] = zg_lo[i] = zg_hi[i] = za_lo[i] = za_hi[i] = 0.0f;
  zon = true;
}

bool Imu::still() const {
  for (int i = 0; i < 3; i++)
    if (zg_hi[i] - zg_lo[i] > IMU_STILL_GYRO || za_hi[i] - za_lo[i] > IMU_STILL_ACCEL) return false;
  const V3 a = (1.0f / (float)zn) * v3(za_sum);
  return fabsf(norm(a) - IMU_G) < IMU_ZERO_ACCEL_TOL * IMU_G;
}

int Imu::zero_gyro() {
  if (!zon || zn < IMU_ZERO_MIN_N) return IMU_ZERO_FEW;
  if (!still()) return IMU_ZERO_MOVING;
  const V3 b = (1.0f / (float)zn) * v3(zg_sum);
  if (norm(b) > IMU_ZERO_MAX_BIAS) return IMU_ZERO_RANGE;
  put(b, bias);
  have |= 1u;
  return IMU_ZERO_OK;
}

int Imu::zero_tilt() {
  if (!zon || zn < IMU_ZERO_MIN_N) return IMU_ZERO_FEW;
  if (!still()) return IMU_ZERO_MOVING;
  const V3 d = unit_or_down(-1.0f * mul(mount, (1.0f / (float)zn) * v3(za_sum)));   // 달린 방향만 거친 아래 방향
  const float r = atan2f(-d.y, -d.z), p = asinf(clampf(d.x, -1.0f, 1.0f));
  if (acosf(clampf(-d.z, -1.0f, 1.0f)) > IMU_ZERO_MAX_TILT) return IMU_ZERO_RANGE;
  roll0 = r;
  pitch0 = p;
  have |= 2u;
  remake();
  reset();
  return IMU_ZERO_OK;
}

int Imu::save(uint8_t* p, int n) const {
  if (n < IMU_BLOB_SIZE) return 0;
  p[0] = 'I';
  p[1] = 'M';
  p[2] = IMU_BLOB_VERSION;
  p[3] = have;
  memcpy(p + 4, bias, 12);
  memcpy(p + 16, &roll0, 4);
  memcpy(p + 20, &pitch0, 4);
  const uint16_t c = crc16(p, 24);
  p[24] = (uint8_t)(c & 0xFF);
  p[25] = (uint8_t)(c >> 8);
  return IMU_BLOB_SIZE;
}

bool Imu::load(const uint8_t* p, int n) {
  if (n < IMU_BLOB_SIZE || p[0] != 'I' || p[1] != 'M' || p[2] != IMU_BLOB_VERSION || (p[3] & ~3u)) return false;
  if (crc16(p, 24) != (uint16_t)(p[24] | (p[25] << 8))) return false;
  float b[3], r, q;
  memcpy(b, p + 4, 12);
  memcpy(&r, p + 16, 4);
  memcpy(&q, p + 20, 4);
  const float bn = norm(v3(b));
  if (!(bn <= IMU_ZERO_MAX_BIAS) || !(fabsf(r) <= IMU_ZERO_MAX_TILT) || !(fabsf(q) <= IMU_ZERO_MAX_TILT)) return false;   // NaN도 여기서 걸린다
  for (int i = 0; i < 3; i++) bias[i] = (p[3] & 1u) ? b[i] : 0.0f;
  roll0 = (p[3] & 2u) ? r : 0.0f;
  pitch0 = (p[3] & 2u) ? q : 0.0f;
  have = p[3];
  remake();
  reset();
  return true;
}

}  // namespace fw2
