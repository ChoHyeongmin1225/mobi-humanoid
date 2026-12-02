#include "estimator.h"

namespace fw {

CapEstimator::CapEstimator() : om(EST_OMEGA), sigma(EST_STANCE_SIGMA), sigma_v(EST_STANCE_SIGMA_V), tau(EST_VEL_TAU) { reset(); }

void CapEstimator::reset() {
  first = true;
  vi[0] = vi[1] = v[0] = v[1] = 0.0f;
  for (int i = 0; i < FW_NJ; i++) q_prev[i] = 0.0f;
}

static inline float expneg(float x) { return expf(-(x < 50.0f ? x : 50.0f)); }

void CapEstimator::update(const float* q, float roll, float pitch, const float* gyro, const float* dv_imu, float* cap) {
  float qd[FW_NJ];
  for (int i = 0; i < FW_NJ; i++) {
    qd[i] = first ? 0.0f : (q[i] - q_prev[i]) / dt;
    q_prev[i] = q[i];
  }
  const M3 Rb = rot_rp(roll, pitch);
  const V3 wb = {gyro[0], gyro[1], gyro[2]};
  kin.update(q, qd, Rb, wb);
  // IMU 자리의 속도 가운데 몸이 도는 몫(몸통 원점이 멈춰 있다고 놓은 모델에서)
  const V3 pim = kin.point(0, {EST_IMU_POS[0], EST_IMU_POS[1], EST_IMU_POS[2]});
  const V3 vi0 = kin.point_vel(0, pim);
  float vb[2][2], hs[2];
  for (int s = 0; s < 2; s++) {
    const int b = EST_FOOT_BODY[s];
    V3 low = {0, 0, 0};
    float zmin = 1e9f;
    for (int k = 0; k < EST_NPTS; k++) {
      const V3 pw = kin.point(b, {EST_SOLE_PTS[s][k][0], EST_SOLE_PTS[s][k][1], EST_SOLE_PTS[s][k][2]});
      if (pw.z < zmin) {
        zmin = pw.z;
        low = pw;
      }
    }
    hs[s] = zmin;
    const V3 vp = kin.point_vel(b, low);
    vb[s][0] = vi0.x - vp.x;  // 접촉점이 멈춰 있다면 IMU 자리의 속도
    vb[s][1] = vi0.y - vp.y;
  }
  const float rel[2] = {kin.vcom.x - vi0.x, kin.vcom.y - vi0.y};  // IMU 자리에 대한 무게중심의 속도
  // 지난 속도를 지금 몸이 보는 쪽으로 돌리고, 가속도계가 잰 변화만큼 미리 옮긴다
  const float dyaw = mul(Rb, wb).z * dt;
  const float cy = cosf(dyaw), sy = sinf(dyaw);
  float pred[2] = {cy * vi[0] + sy * vi[1], -sy * vi[0] + cy * vi[1]};
  if (dv_imu) {
    pred[0] += dv_imu[0];
    pred[1] += dv_imu[1];
  }
  const float h0 = hs[0] < hs[1] ? hs[0] : hs[1];
  const float sg = sigma > 1e-6f ? sigma : 1e-6f;
  float w[2];
  for (int s = 0; s < 2; s++) {
    w[s] = expneg((hs[s] - h0) / sg);
    if (sigma_v > 0.0f && !first) {
      const float ex = vb[s][0] - pred[0], ey = vb[s][1] - pred[1];
      w[s] *= expneg((ex * ex + ey * ey) / (2.0f * sigma_v * sigma_v));
    }
  }
  float tot = w[0] + w[1];
  if (tot < 1e-6f) {  // 두 발 다 맞지 않는다(미끄러짐·튐) — 높이만으로
    for (int s = 0; s < 2; s++) w[s] = expneg((hs[s] - h0) / sg);
    tot = w[0] + w[1];
  }
  const float wl = w[0] / tot;
  const float vleg[2] = {wl * vb[0][0] + (1.0f - wl) * vb[1][0], wl * vb[0][1] + (1.0f - wl) * vb[1][1]};
  const float a = dt / (tau + dt);
  for (int k = 0; k < 2; k++) {
    vi[k] = pred[k] + a * (vleg[k] - pred[k]);
    v[k] = vi[k] + rel[k];
  }
  w_left = wl;
  foot_dz = hs[0] - hs[1];
  first = false;
  const float xi[2] = {kin.com.x + v[0] / om, kin.com.y + v[1] / om};
  for (int s = 0; s < 2; s++) {
    const V3 so = kin.point(EST_FOOT_BODY[s], {EST_SOLE_SITE[s][0], EST_SOLE_SITE[s][1], EST_SOLE_SITE[s][2]});
    cap[2 * s] = xi[0] - so.x;
    cap[2 * s + 1] = xi[1] - so.y;
  }
}

}  // namespace fw
