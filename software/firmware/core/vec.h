// 작은 벡터·행렬 계산(float). 펌웨어 코어는 힙·예외·OS를 쓰지 않는다.
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>

namespace fw {

struct V3 {
  float x, y, z;
};
inline V3 v3(const float* p) { return {p[0], p[1], p[2]}; }
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(float s, V3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// 3×3 행렬(행 우선). 열 = 축.
struct M3 {
  float m[3][3];
};
inline M3 eye3() { return {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }
inline V3 mul(const M3& R, V3 v) {
  return {R.m[0][0] * v.x + R.m[0][1] * v.y + R.m[0][2] * v.z, R.m[1][0] * v.x + R.m[1][1] * v.y + R.m[1][2] * v.z,
          R.m[2][0] * v.x + R.m[2][1] * v.y + R.m[2][2] * v.z};
}
inline V3 mul_t(const M3& R, V3 v) {  // Rᵀ v
  return {R.m[0][0] * v.x + R.m[1][0] * v.y + R.m[2][0] * v.z, R.m[0][1] * v.x + R.m[1][1] * v.y + R.m[2][1] * v.z,
          R.m[0][2] * v.x + R.m[1][2] * v.y + R.m[2][2] * v.z};
}
inline M3 mul(const M3& A, const M3& B) {
  M3 C;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) C.m[i][j] = A.m[i][0] * B.m[0][j] + A.m[i][1] * B.m[1][j] + A.m[i][2] * B.m[2][j];
  return C;
}
// 단위 축 둘레로 q(rad) 도는 회전(로드리게스).
inline M3 rot_axis(V3 a, float q) {
  float c = cosf(q), s = sinf(q), t = 1.0f - c;
  return {{{c + t * a.x * a.x, t * a.x * a.y - s * a.z, t * a.x * a.z + s * a.y},
           {t * a.x * a.y + s * a.z, c + t * a.y * a.y, t * a.y * a.z - s * a.x},
           {t * a.x * a.z - s * a.y, t * a.y * a.z + s * a.x, c + t * a.z * a.z}}};
}
// 몸이 보는 쪽 기준의 몸통 자세: Ry(pitch) · Rx(roll).
inline M3 rot_rp(float roll, float pitch) {
  float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
  return {{{cp, sp * sr, sp * cr}, {0.0f, cr, -sr}, {-sp, cp * sr, cp * cr}}};
}
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

}  // namespace fw
