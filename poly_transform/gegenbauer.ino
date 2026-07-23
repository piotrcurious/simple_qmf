#include <Arduino.h>
#include <math.h>

// =========================
// User-tunable parameters
// =========================
static constexpr int   SAMPLE_RATE_HZ  = 48000;
static constexpr int   FILTER_LEN      = 63;     // odd length recommended
static constexpr float LOWPASS_CUTOFF  = 0.18f;  // normalized to Nyquist=0.5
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
static bool  g_phase = false;   // decimate by 2
static float g_t = 0.0f;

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
// Push one sample, perform analysis every 2 samples.
// Returns true when low/high outputs are ready.
// ============================================================
static bool qmfProcessSample(float x, float &low, float &high) {
  g_delay[g_wr] = x;
  g_wr = (g_wr + 1) % FILTER_LEN;

  g_phase = !g_phase;
  if (!g_phase) {
    return false; // decimate by 2
  }

  float y0 = 0.0f;
  float y1 = 0.0f;

  int idx = g_wr;
  for (int i = 0; i < FILTER_LEN; ++i) {
    idx = (idx - 1 + FILTER_LEN) % FILTER_LEN;
    float s = g_delay[idx];
    y0 += g_h0[i] * s;
    y1 += g_h1[i] * s;
  }

  low = y0;
  high = y1;
  return true;
}

// ============================================================
// Demo signal: two tones, one below cutoff, one above
// Replace with your ADC / I2S input later.
// ============================================================
static float demoSignal() {
  const float f1 = 800.0f;   // should mostly appear in low band
  const float f2 = 7200.0f;  // should mostly appear in high band

  float x = 0.75f * sinf(2.0f * PI_F * f1 * g_t)
          + 0.35f * sinf(2.0f * PI_F * f2 * g_t);

  g_t += 1.0f / (float)SAMPLE_RATE_HZ;
  if (g_t >= 1.0f) g_t -= 1.0f;
  return x;
}

// ============================================================
// Setup
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  memset(g_delay, 0, sizeof(g_delay));

  designGegenbauerWindow(g_windowCoeff);
  designLowpass(LOWPASS_CUTOFF, g_h0);
  designQMF(g_h0, g_h1);

  Serial.println();
  Serial.println("Gegenbauer-shaped QMF demo");
  Serial.println("Lowpass coefficients:");
  for (int i = 0; i < FILTER_LEN; ++i) {
    Serial.printf("%d: %.8f\n", i, g_h0[i]);
  }

  Serial.println("Highpass coefficients:");
  for (int i = 0; i < FILTER_LEN; ++i) {
    Serial.printf("%d: %.8f\n", i, g_h1[i]);
  }

  Serial.println("Running demo signal...");
}

// ============================================================
// Loop: generate signal, split into low/high subbands,
// and print band energies once per second.
// ============================================================
void loop() {
  static uint32_t lastReportMs = 0;
  static double lowEnergy = 0.0;
  static double highEnergy = 0.0;
  static uint32_t outCount = 0;

  float x = demoSignal();

  float low, high;
  if (qmfProcessSample(x, low, high)) {
    lowEnergy += (double)low * (double)low;
    highEnergy += (double)high * (double)high;
    outCount++;
  }

  uint32_t now = millis();
  if (now - lastReportMs >= 1000) {
    lastReportMs = now;

    if (outCount > 0) {
      double lowRms = sqrt(lowEnergy / (double)outCount);
      double highRms = sqrt(highEnergy / (double)outCount);

      Serial.printf("Low RMS:  %.6f | High RMS: %.6f | out=%lu\n",
                    lowRms, highRms, (unsigned long)outCount);
    } else {
      Serial.println("No output yet.");
    }

    lowEnergy = 0.0;
    highEnergy = 0.0;
    outCount = 0;
  }
}
