#include "monitor.h"

namespace fw {

static const float EPS = 1e-6f;
static const float RAD2DEG = 57.29577951308232f;

struct Obb {
  V3 c;
  M3 R;  // 열 = 상자 축
  V3 h;
};

// 상자 둘을 margin/2씩 부풀려 겹치는가(분리축 15개 — sim/collision/obb.py sat_overlap과 같은 식).
static bool overlap(const Obb& A, const Obb& B, float margin) {
  const float ha[3] = {A.h.x + 0.5f * margin, A.h.y + 0.5f * margin, A.h.z + 0.5f * margin};
  const float hb[3] = {B.h.x + 0.5f * margin, B.h.y + 0.5f * margin, B.h.z + 0.5f * margin};
  const V3 d = B.c - A.c;
  float R[3][3], AR[3][3], t[3];
  for (int i = 0; i < 3; i++) {
    t[i] = A.R.m[0][i] * d.x + A.R.m[1][i] * d.y + A.R.m[2][i] * d.z;
    for (int j = 0; j < 3; j++) {
      R[i][j] = A.R.m[0][i] * B.R.m[0][j] + A.R.m[1][i] * B.R.m[1][j] + A.R.m[2][i] * B.R.m[2][j];
      AR[i][j] = fabsf(R[i][j]) + EPS;
    }
  }
  for (int i = 0; i < 3; i++)
    if (fabsf(t[i]) > ha[i] + AR[i][0] * hb[0] + AR[i][1] * hb[1] + AR[i][2] * hb[2]) return false;
  for (int j = 0; j < 3; j++) {
    const float tb = R[0][j] * t[0] + R[1][j] * t[1] + R[2][j] * t[2];
    if (fabsf(tb) > AR[0][j] * ha[0] + AR[1][j] * ha[1] + AR[2][j] * ha[2] + hb[j]) return false;
  }
  for (int i = 0; i < 3; i++) {
    const int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
    for (int j = 0; j < 3; j++) {
      const int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
      const float ra = ha[i1] * AR[i2][j] + ha[i2] * AR[i1][j];
      const float rb = hb[j1] * AR[i][j2] + hb[j2] * AR[i][j1];
      if (fabsf(t[i2] * R[i1][j] - t[i1] * R[i2][j]) > ra + rb) return false;
    }
  }
  return true;
}

static Obb fine_world(const Monitor& mon, int link, int k) {
  Obb o;
  o.c = mon.lp[link] + mul(mon.lR[link], v3(MON_OBB_C[k]));
  const float* r = MON_ROT[MON_OBB_ROT[k]];
  const M3 Rl = {{{r[0], r[1], r[2]}, {r[3], r[4], r[5]}, {r[6], r[7], r[8]}}};
  o.R = MON_OBB_ROT[k] ? mul(mon.lR[link], Rl) : mon.lR[link];
  o.h = v3(MON_OBB_H[k]);
  return o;
}

int Monitor::check(const float* q) {
  coarse_tests = fine_tests = 0;
  for (int l = 0; l < MON_NLINK; l++) {
    const int j = MON_LINK_JOINT[l];
    if (j < 0) continue;
    const float deg = q[j] * RAD2DEG;
    if (deg < MON_RANGE_LO[l] - 1e-3f || deg > MON_RANGE_HI[l] + 1e-3f) return MON_OUT_OF_RANGE;
  }
  for (int l = 0; l < MON_NLINK; l++) {
    const int pa = MON_LINK_PARENT[l];
    if (pa < 0) {
      lp[l] = {0, 0, 0};
      lR[l] = eye3();
      continue;
    }
    const int j = MON_LINK_JOINT[l];
    lp[l] = lp[pa] + mul(lR[pa], v3(MON_LINK_ORIGIN[l]));
    lR[l] = j < 0 ? lR[pa] : mul(lR[pa], rot_axis(v3(MON_LINK_AXIS[l]), q[j]));
  }
  for (int k = 0; k < MON_NPAIR; k++) {
    const int a = MON_PAIR_A[k], b = MON_PAIR_B[k];
    const float mg = MON_PAIR_MARGIN[k];
    const int la = MON_BOX_LINK[a], lb = MON_BOX_LINK[b];
    Obb A, B;
    A.c = lp[la] + mul(lR[la], v3(MON_BOX_C[a]));
    B.c = lp[lb] + mul(lR[lb], v3(MON_BOX_C[b]));
    A.h = v3(MON_BOX_H[a]);
    B.h = v3(MON_BOX_H[b]);
    // 먼저 감싸는 공으로 거른다: 부풀린 상자는 반지름 |h| + (√3/2)·여유인 공 안에 있다 — 공끼리 떨어져 있으면 상자도 떨어져 있다
    const V3 d = B.c - A.c;
    const float reach = sqrtf(dot(A.h, A.h)) + sqrtf(dot(B.h, B.h)) + 1.7320508f * mg + 0.01f;
    if (dot(d, d) > reach * reach) continue;
    A.R = lR[la];
    B.R = lR[lb];
    coarse_tests++;
    if (!overlap(A, B, mg)) continue;
    for (int ea = MON_BOX_EL[a]; ea < MON_BOX_EL[a + 1]; ea++) {
      for (int eb = MON_BOX_EL[b]; eb < MON_BOX_EL[b + 1]; eb++) {
        bool all_and = true;
        for (int x = MON_EL_AND[ea][0]; x < MON_EL_AND[ea][1] && all_and; x++) {
          const Obb X = fine_world(*this, la, x);
          for (int y = MON_EL_AND[eb][0]; y < MON_EL_AND[eb][1]; y++) {
            fine_tests++;
            if (!overlap(X, fine_world(*this, lb, y), mg)) {
              all_and = false;
              break;
            }
          }
        }
        if (!all_and) continue;
        for (int x = MON_EL_UN[ea][0]; x < MON_EL_UN[ea][1]; x++) {
          const Obb X = fine_world(*this, la, x);
          for (int y = MON_EL_UN[eb][0]; y < MON_EL_UN[eb][1]; y++) {
            fine_tests++;
            if (overlap(X, fine_world(*this, lb, y), mg)) return k;
          }
        }
      }
    }
  }
  return MON_OK;
}

}  // namespace fw
