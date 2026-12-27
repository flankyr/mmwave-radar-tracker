// Host-side check of the display unit's Kalman tracker.
//
// kfPredictAxis / kfUpdateAxis / kfInit / kfStep below are copied
// from cyd-display/src/main.cpp (only change: hypotf -> std::hypot). They
// run here on a simulated walk sampled
// at the LD2450's measured frame rate (11.5 frames/s), with Gaussian
// measurement noise. The program prints CSV: t, truth, raw measurement and
// filtered estimate for both axes.
//
// Build and run:
//   g++ -O2 -std=c++17 kf_sim.cpp -o kf_sim && ./kf_sim > walk.csv
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>

template <typename T> static T constrain(T v, T lo, T hi) { return std::min(std::max(v, lo), hi); }

// ---- copied from cyd-display/src/main.cpp ---------------------------------
static constexpr float KF_MEAS_MM = 120.0f;
static constexpr float KF_ACC     = 1500.0f;
static constexpr float KF_VMAX    = 4000.0f;

struct Track {
    float x = 0, y = 0, vx = 0, vy = 0;
    float Px[3] = {0, 0, 0}, Py[3] = {0, 0, 0};
    uint32_t tMeas = 0;
};

static void kfPredictAxis(float& p, float& v, float* P, float dt) {
    p += v * dt;
    float q = KF_ACC * KF_ACC, dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    float P00 = P[0] + 2 * dt * P[1] + dt2 * P[2] + q * dt4 / 4;
    float P01 = P[1] + dt * P[2] + q * dt3 / 2;
    float P11 = P[2] + q * dt2;
    P[0] = P00; P[1] = P01; P[2] = P11;
}

static void kfUpdateAxis(float& p, float& v, float* P, float z) {
    float S  = P[0] + KF_MEAS_MM * KF_MEAS_MM;
    float K0 = P[0] / S, K1 = P[1] / S;
    float e  = z - p;
    p += K0 * e;
    v += K1 * e;
    float P00 = (1 - K0) * P[0];
    float P01 = (1 - K0) * P[1];
    float P11 = P[2] - K1 * P[1];
    P[0] = P00; P[1] = P01; P[2] = P11;
}

static void kfInit(Track& t, float x, float y, uint32_t now) {
    t.x = x; t.y = y; t.vx = 0; t.vy = 0;
    float r2 = KF_MEAS_MM * KF_MEAS_MM, v2 = 1000.0f * 1000.0f;
    t.Px[0] = r2; t.Px[1] = 0; t.Px[2] = v2;
    t.Py[0] = r2; t.Py[1] = 0; t.Py[2] = v2;
    t.tMeas = now;
}

static void kfStep(Track& t, float zx, float zy, uint32_t now) {
    float dt = constrain((now - t.tMeas) / 1000.0f, 0.01f, 0.5f);
    kfPredictAxis(t.x, t.vx, t.Px, dt);
    kfPredictAxis(t.y, t.vy, t.Py, dt);
    kfUpdateAxis(t.x, t.vx, t.Px, zx);
    kfUpdateAxis(t.y, t.vy, t.Py, zy);
    float s = std::hypot(t.vx, t.vy);
    if (s > KF_VMAX) { t.vx *= KF_VMAX / s; t.vy *= KF_VMAX / s; }
    t.tMeas = now;
}
// ---- end of copied code ----------------------------------------------------

// Ground truth: a person walks in from the left edge of the fan, crosses
// toward the radar at 1.2 m/s, pauses briefly, then walks off to the right.
static void truth(float t, float& x, float& y) {
    const float ax = -2600, ay = 5200;            // start (mm)
    const float bx = -300,  by = 2000;            // turn point
    const float cx = 2400,  cy = 3400;            // exit
    const float v = 1200;                          // mm/s
    float l1 = std::hypot(bx - ax, by - ay), t1 = l1 / v;
    float tPause = 1.0f;
    float l2 = std::hypot(cx - bx, cy - by), t2 = l2 / v;
    if (t < t1) { float f = t / t1; x = ax + f * (bx - ax); y = ay + f * (by - ay); return; }
    if (t < t1 + tPause) { x = bx; y = by; return; }
    float f = std::min((t - t1 - tPause) / t2, 1.0f);
    x = bx + f * (cx - bx); y = by + f * (cy - by);
}

int main() {
    std::mt19937 rng(7);
    std::normal_distribution<float> noise(0.0f, KF_MEAS_MM);
    const float fps = 11.5f;
    Track tr;
    bool init = false;
    std::printf("t_s,true_x,true_y,raw_x,raw_y,kf_x,kf_y,kf_vx,kf_vy\n");
    for (int i = 0; i < int(fps * 8.0f); ++i) {
        float t = i / fps;
        uint32_t now = uint32_t(t * 1000.0f);
        float tx, ty;
        truth(t, tx, ty);
        float zx = tx + noise(rng), zy = ty + noise(rng);
        if (!init) { kfInit(tr, zx, zy, now); init = true; }
        else kfStep(tr, zx, zy, now);
        std::printf("%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                    t, tx, ty, zx, zy, tr.x, tr.y, tr.vx, tr.vy);
    }
    return 0;
}
