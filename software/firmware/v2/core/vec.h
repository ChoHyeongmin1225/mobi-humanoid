// 작은 벡터 · 행렬 계산(float) — v1(software/firmware/core/vec.h)에서 IMU가 쓰는 것만 옮겼다. 힙 · 예외 · OS를 쓰지 않는다.
#pragma once
#include <math.h>

namespace fw2 {

struct V3 {
  float x, y, z;
};
inline V3 v3(const float* p) { return {p[0], p[1], p[2]}; }
inline void put(V3 v, float* p) {
  p[0] = v.x;
  p[1] = v.y;
  p[2] = v.z;
}
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(float s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float norm(V3 a) { return sqrtf(dot(a, a)); }
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// 3×3 행렬(행 우선). v' = R v
struct M3 {
  float m[3][3];
};
inline M3 eye3() { return {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }
inline V3 mul(const M3& R, V3 v) {
  return {R.m[0][0] * v.x + R.m[0][1] * v.y + R.m[0][2] * v.z, R.m[1][0] * v.x + R.m[1][1] * v.y + R.m[1][2] * v.z,
          R.m[2][0] * v.x + R.m[2][1] * v.y + R.m[2][2] * v.z};
}
inline M3 mul(const M3& A, const M3& B) {
  M3 C;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) C.m[i][j] = A.m[i][0] * B.m[0][j] + A.m[i][1] * B.m[1][j] + A.m[i][2] * B.m[2][j];
  return C;
}
// 몸이 보는 쪽 기준의 몸통 자세: Ry(pitch) · Rx(roll). 몸통 좌표의 아래 방향 g를 이것으로 돌리면 (0, 0, −1)
inline M3 rot_rp(float roll, float pitch) {
  float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
  return {{{cp, sp * sr, sp * cr}, {0.0f, cr, -sr}, {-sp, cp * sr, cp * cr}}};
}

}  // namespace fw2
