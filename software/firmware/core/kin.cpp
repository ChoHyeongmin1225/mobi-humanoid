#include "kin.h"

namespace fw {

void Kin::update(const float* q, const float* qd, const M3& Rroot, V3 w_body) {
  p[0] = {0, 0, 0};
  R[0] = Rroot;
  w[0] = mul(Rroot, w_body);
  v[0] = {0, 0, 0};
  float msum = 0.0f;
  V3 mc = {0, 0, 0}, mv = {0, 0, 0};
  for (int b = 0; b < KIN_NB; b++) {
    if (b > 0) {  // 부모가 먼저 나오게 번호가 매겨져 있다
      const int pa = KIN_PARENT[b], j = KIN_JOINT[b];
      const V3 off = {KIN_POS[b][0], KIN_POS[b][1], KIN_POS[b][2]};
      const V3 ax = {KIN_AXIS[b][0], KIN_AXIS[b][1], KIN_AXIS[b][2]};
      p[b] = p[pa] + mul(R[pa], off);
      R[b] = mul(R[pa], rot_axis(ax, q[j]));
      w[b] = w[pa] + qd[j] * mul(R[b], ax);
      v[b] = v[pa] + cross(w[pa], p[b] - p[pa]);
    }
    const V3 c = point(b, {KIN_COM[b][0], KIN_COM[b][1], KIN_COM[b][2]});
    const V3 vc = point_vel(b, c);
    const float m = KIN_MASS[b];
    msum += m;
    mc = mc + m * c;
    mv = mv + m * vc;
  }
  com = (1.0f / msum) * mc;
  vcom = (1.0f / msum) * mv;
}

}  // namespace fw
