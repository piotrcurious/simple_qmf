#include <Arduino.h>
#include <math.h>
#include <string.h>

// =========================
// User-tunable parameters
// =========================
static constexpr int   SAMPLE_RATE_HZ  = 2000;
static constexpr int   FILTER_LEN      = 63;     // odd length recommended
static constexpr float LOWPASS_CUTOFF  = 0.25f;  // crossover at fs/4
static constexpr float GEGEN_LAMBDA    = 1.25f;  // Gegenbauer shape parameter

// Basis degrees used for the fitted window: 0,2,4,6
static constexpr int BASIS_COUNT       = 4;
static constexpr int FIT_SAMPLES        = 48;

// =========================
// Internal state
// =========================
static float g_windowCoeff[BASIS_COUNT];
static float g_h0[FILTER_LEN];
static float g_h1[FILTER_LEN];
static float g_delay[FILTER_LEN];

static int   g_wr = 0;
static float g_t = 0.0f;
static uint32_t last_micros = 0;

// ============================================================
// Basic math helpers
// ============================================================
static constexpr float PI_F = 3.14159265358979323846f;

static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

// ============================================================
// Gegenbauer polynomial C_n^lambda(x)
// Recurrence:
//   C_0 = 1
//   C_1 = 2*lambda*x
//   n*C_n = 2*(n+lambda-1)*x*C_{n-1} - (n+2*lambda-2)*C_{n-2}
// ============================================================
static float gegenbauerC(int n, float lambda, float x) {
  if (n == 0) return 1.0f;
  if (n == 1) return 2.0f * lambda * x;

  float c_nm2 = 1.0f;
  float c_nm1 = 2.0f * lambda * x;

  for (int k = 2; k <= n; ++k) {
    float kk = (float)k;
    float c_n = (2.0f * (kk + lambda - 1.0f) * x * c_nm1
                - (kk + 2.0f * lambda - 2.0f) * c_nm2) / kk;
    c_nm2 = c_nm1;
    c_nm1 = c_n;
  }
  return c_nm1;
}

// ============================================================
// Solve small linear system A*x=b with Gaussian elimination
// n <= BASIS_COUNT
// ============================================================
static bool solveLinearSystem(float A[BASIS_COUNT][BASIS_COUNT],
                              float b[BASIS_COUNT],
                              float x[BASIS_COUNT],
                              int n) {
  for (int col = 0; col < n; ++col) {
    // Pivot
    int pivot = col;
    float best = fabsf(A[col][col]);
    for (int row = col + 1; row < n; ++row) {
      float v = fabsf(A[row][col]);
      if (v > best) {
        best = v;
        pivot = row;
      }
    }

    if (best < 1e-12f) {
      return false;
    }

    if (pivot != col) {
      for (int k = 0; k < n; ++k) {
        float tmp = A[col][k];
        A[col][k] = A[pivot][k];
        A[pivot][k] = tmp;
      }
      float tb = b[col];
      b[col] = b[pivot];
      b[pivot] = tb;
    }

    float diag = A[col][col];
    for (int k = col; k < n; ++k) {
      A[col][k] /= diag;
    }
    b[col] /= diag;

    for (int row = 0; row < n; ++row) {
      if (row == col) continue;
      float factor = A[row][col];
      if (factor == 0.0f) continue;

      for (int k = col; k < n; ++k) {
        A[row][k] -= factor * A[col][k];
      }
      b[row] -= factor * b[col];
    }
  }

  for (int i = 0; i < n; ++i) {
    x[i] = b[i];
  }
  return true;
}

// ============================================================
// Fit a smooth symmetric window in an even Gegenbauer basis.
// We approximate a Hann-like target window:
//   target(u) = 0.5 * (1 + cos(pi*u)), u in [-1, 1]
// using basis terms C_0, C_2, C_4, C_6.
// This is a simple polynomial-transform style fit.
// ============================================================
static void designGegenbauerWindow(float coeff[BASIS_COUNT]) {
  float AtA[BASIS_COUNT][BASIS_COUNT] = {};
  float Atb[BASIS_COUNT] = {};

  for (int s = 0; s < FIT_SAMPLES; ++s) {
    float u = -1.0f + 2.0f * (float)s / (float)(FIT_SAMPLES - 1);
    float target = 0.5f * (1.0f + cosf(PI_F * u)); // 1 in center, 0 at edges

    float phi[BASIS_COUNT];
    for (int k = 0; k < BASIS_COUNT; ++k) {
      int degree = 2 * k;
      phi[k] = gegenbauerC(degree, GEGEN_LAMBDA, u);
    }

    for (int i = 0; i < BASIS_COUNT; ++i) {
      Atb[i] += phi[i] * target;
      for (int j = 0; j < BASIS_COUNT; ++j) {
        AtA[i][j] += phi[i] * phi[j];
      }
    }
  }

  // Tiny regularization to avoid badly conditioned cases
  for (int i = 0; i < BASIS_COUNT; ++i) {
    AtA[i][i] += 1e-6f;
  }

  float sol[BASIS_COUNT] = {};
  if (!solveLinearSystem(AtA, Atb, sol, BASIS_COUNT)) {
    // Fallback: plain Hann-like shape in basis coefficient 0 only
    for (int i = 0; i < BASIS_COUNT; ++i) coeff[i] = 0.0f;
    coeff[0] = 1.0f;
    return;
  }

  // Normalize so window(0)=1
  float w0 = 0.0f;
  for (int k = 0; k < BASIS_COUNT; ++k) {
    int degree = 2 * k;
    w0 += sol[k] * gegenbauerC(degree, GEGEN_LAMBDA, 0.0f);
  }
  if (fabsf(w0) < 1e-12f) w0 = 1.0f;

  for (int k = 0; k < BASIS_COUNT; ++k) {
    coeff[k] = sol[k] / w0;
  }
}

// Evaluate fitted window on x in [-1, 1]
static float evalWindow(float x) {
  x = clampf(x, -1.0f, 1.0f);

  float w = 0.0f;
  for (int k = 0; k < BASIS_COUNT; ++k) {
    int degree = 2 * k;
    w += g_windowCoeff[k] * gegenbauerC(degree, GEGEN_LAMBDA, x);
  }

  // Keep it non-negative for safety in this educational example
  if (w < 0.0f) w = 0.0f;
  return w;
}

// ============================================================
// Design low-pass prototype:
//   h0[n] = 2*fc*sinc(2*fc*(n-mid)) * window(n)
// where sinc(z) = sin(pi*z)/(pi*z)
// ============================================================
static void designLowpass(float cutoff, float h0[FILTER_LEN]) {
  const int mid = (FILTER_LEN - 1) / 2;
  float sum = 0.0f;

  for (int n = 0; n < FILTER_LEN; ++n) {
    float m = (float)(n - mid);
    float x = 2.0f * (float)n / (float)(FILTER_LEN - 1) - 1.0f;
    float w = evalWindow(x);

    float ideal;
    if (fabsf(m) < 1e-12f) {
      ideal = 2.0f * cutoff;
    } else {
      ideal = sinf(2.0f * PI_F * cutoff * m) / (PI_F * m);
    }

    h0[n] = ideal * w;
    sum += h0[n];
  }

  // Normalize DC gain to 1
  if (fabsf(sum) < 1e-12f) sum = 1.0f;
  for (int n = 0; n < FILTER_LEN; ++n) {
    h0[n] /= sum;
  }
}

// Standard QMF mirror:
//   h1[n] = (-1)^n * h0[L-1-n]
static void designQMF(const float h0[FILTER_LEN], float h1[FILTER_LEN]) {
  for (int n = 0; n < FILTER_LEN; ++n) {
    float s = (n & 1) ? -1.0f : 1.0f;
    h1[n] = s * h0[FILTER_LEN - 1 - n];
  }
}

// ============================================================
// Push one sample, perform analysis on every sample.
// ============================================================
static void qmfProcessSample(float x, float &low, float &high) {
  g_delay[g_wr] = x;
  g_wr = (g_wr + 1) % FILTER_LEN;

  float y0 = 0.0f;
  float y1 = 0.0f;

  int idx = g_wr;
  for (int i = 0; i < FILTER_LEN; ++i) {
    float s = g_delay[idx];
    y0 += g_h0[i] * s;
    y1 += g_h1[i] * s;
    idx = (idx + 1) % FILTER_LEN;
  }

  low = y0;
  high = y1;
}

// ============================================================
// Setup
// ============================================================
void setup() {
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  analogReadResolution(8);

  memset(g_delay, 0, sizeof(g_delay));

  designGegenbauerWindow(g_windowCoeff);
  designLowpass(LOWPASS_CUTOFF, g_h0);
  designQMF(g_h0, g_h1);
}

// ============================================================
// Loop
// ============================================================
void loop() {
  uint32_t now = micros();
  if (now - last_micros < 1000000 / SAMPLE_RATE_HZ) return;
  last_micros = now;

  float x = (float)analogRead(A1) - 128.0f;

  float low, high;
  qmfProcessSample(x, low, high);

  // Since DC gain is normalized to 1, the output low/high is roughly +/- 128.
  // Translate to 0..255
  int out_lp = constrain((int)(low + 128.5f), 0, 255);
  int out_hp = constrain((int)(high + 128.5f), 0, 255);

  analogWrite(9, out_lp);
  analogWrite(10, out_hp);
}
