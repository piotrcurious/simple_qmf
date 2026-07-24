# Gegenbauer Polynomial QMF Filter Design & Optimization

This directory contains an educational and highly optimized implementation of **Gegenbauer polynomial-based Quadrature Mirror Filters (QMF)** for Arduino platforms. This method demonstrates how orthogonal polynomial bases can be used to fit custom, sharp band-splitting windows to achieve high spectral isolation with minimal ripple.

---

## 1. Benefits of the Gegenbauer Polynomial Method

**Gegenbauer (or Ultraspherical) polynomials**, denoted as $C_n^\lambda(x)$, are a class of orthogonal polynomials that generalize Legendre ($\lambda = 0.5$) and Chebyshev ($\lambda = 0, 1$) polynomials.

Using Gegenbauer polynomials for window fitting in FIR filter design offers several unique advantages:

1. **Tunable Shape Control ($\lambda$)**: The parameter $\lambda$ serves as a continuous tuning knob. Lower values of $\lambda$ yield sharper main lobes (narrower transition bands), while higher values reduce side-lobe levels (greater stop-band attenuation).
2. **Gauss-Gegenbauer / Chebyshev Nodes**: By evaluating the fitting grid at Chebyshev nodes of the first kind instead of equally spaced samples, we avoid Runge-like oscillations and edge-fitting instability.
3. **Weighted Least-Squares (WLS) Approximation**: We use the exact Gegenbauer orthogonality weight $W(u) = (1 - u^2)^{\lambda - 1/2}$ to formulate the least-squares optimization:
   $$\min \int_{-1}^{1} (w_{\text{target}}(u) - w(u))^2 (1 - u^2)^{\lambda - \frac{1}{2}} du$$
   This yields extremely fast polynomial convergence and minimized stopband ripple.
4. **Symmetry & Phase Linearity**: Windowed-sinc filters constructed with Gegenbauer windows preserve exact linear phase, which is essential for low-distortion audio crossovers and subband coding.

---

## 2. Implementation Details

### Window Fitting & Filter Design
1. **Basis Evaluation**: We evaluate even-degree Gegenbauer terms $C_0^\lambda(u), C_2^\lambda(u), \dots, C_{2(B-1)}^\lambda(u)$ over $u \in (-1, 1)$.
2. **Dynamic Scaling of Basis Count**: The number of polynomial basis terms scales dynamically based on filter length $N$:
   $$\text{basis\_count} = \max(4, \lfloor\sqrt{N}\rfloor + 1)$$
   This prevents underfitting/overfitting automatically.
3. **Prototype Lowpass ($H_0$)**:
   $$h_0[n] = 2 f_c \operatorname{sinc}(2 f_c(n - D)) \cdot w[n]$$
   where $w[n]$ is the smooth, non-clipped fitted Gegenbauer window.
4. **QMF Complementary Highpass ($H_1$)**:
   $$h_1[n] = (-1)^n \cdot h_0[n]$$
   Since $h_0$ is symmetric, this forms a classic mirror filter pair.

### Optimization on Arduino
* **`gegenbauer.ino`**: Demonstrates the baseline floating-point implementation. It performs full filter convolution at runtime.
* **`gegenbauer_optimized.ino`**: Optimizes the FIR filter convolution for 8-bit AVR microcontrollers using:
  * **16-bit Fixed-Point Math**: Coefficients are scaled by $2^{15} = 32768$. Accumulations are done using 32-bit registers (`int32_t`) to prevent overflow. Safe quantization clipping is used to prevent integer overflow.
  * **Power-of-Two Masking**: Uses an SRAM circular buffer of size `128` (since the filter length $N=63$) and masks indexing with `& 127` to eliminate slower modulo divisions.
  * **Rounding Bit-Shifts**: Restores scale to 8-bit PWM using rounding rather than truncation:
    $$\text{out} = \frac{y + 16384}{32768} + 128 \implies ((y + 16384) \gg 15) + 128$$

---

## 3. Usage Instructions

### Step 1: Generate Customized Filter Coefficients
Run the generator script with your preferred parameters:
```bash
python3 poly_transform/generate_gegenbauer_coefficients.py \
    --N 63 \
    --cutoff 0.25 \
    --lambda_param 1.25 \
    --target "hann" \
    --output_header "poly_transform/gegenbauer_coeffs.h" \
    --output_plot "poly_transform/gegenbauer_response.png"
```

**Parameters**:
- `--N`: Filter length (must be odd).
- `--cutoff`: Normalized cutoff frequency (0.25 represents $f_s/4$, the crossover frequency).
- `--lambda_param`: Gegenbauer parameter $\lambda$ (must be strictly $> -0.5$).
- `--basis_count`: Optional user override for the number of polynomial terms.
- `--target`: Base window shape (`hann`, `hamming`, `blackman`).

### Step 2: Compile & Test in Mock Environment
Execute the test runner to automatically compile and verify the sketches:
```bash
python3 test_runner.py
```
This produces unique analysis plots and tracks the computational cycle counts and reconstruction SNR across different signal types (Sweep, White Noise, Impulse, Multitone).

---

## 4. Visualizing Response & Reconstruction Quality

The generated plot **`gegenbauer_response.png`** contains four sub-figures:
1. **Window Approximation**: Compares the target window shape against the Gegenbauer polynomial fit using Weighted Least Squares over Chebyshev nodes.
2. **Frequency Response (dB)**: Visualizes the extremely sharp band split between $H_0$ (lowpass) and $H_1$ (highpass).
3. **QMF Reconstruction Distortion & Aliasing**:
   - **Power Complementarity**: Shows the transfer function magnitude $|H_0(e^{j\omega})|^2 + |H_1(e^{j\omega})|^2$ (ideal = $0\text{ dB}$).
   - **Aliasing Transfer**: Plots the alias transfer function $H_0(\omega) H_0(\omega+\pi) + H_1(\omega) H_1(\omega+\pi)$, which verifies alias-free performance in stopbands.
4. **Impulse Response**: Displays the actual coefficients $h_0[n]$ and $h_1[n]$ used in the Arduino sketches.

![Gegenbauer Response Plot](gegenbauer_response.png)
