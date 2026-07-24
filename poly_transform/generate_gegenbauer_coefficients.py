import numpy as np
import matplotlib.pyplot as plt
import argparse
import os

# ==============================================================================
# Helper functions
# ==============================================================================

def gegenbauer_c(n, lmb, x):
    """
    Evaluate Gegenbauer polynomial C_n^lambda(x) at x using recurrence.
    """
    if n == 0:
        return np.ones_like(x) if isinstance(x, np.ndarray) else 1.0
    if n == 1:
        return 2.0 * lmb * x

    c_nm2 = np.ones_like(x) if isinstance(x, np.ndarray) else 1.0
    c_nm1 = 2.0 * lmb * x

    for k in range(2, n + 1):
        c_n = (2.0 * (k + lmb - 1.0) * x * c_nm1 - (k + 2.0 * lmb - 2.0) * c_nm2) / k
        c_nm2 = c_nm1
        c_nm1 = c_n
    return c_nm1

def fit_gegenbauer_window(basis_count, lmb, fit_samples=100, target_type='hann'):
    """
    Fit even Gegenbauer basis terms C_0, C_2, ..., C_{2*(B-1)} to a target window.
    """
    u = np.linspace(-1, 1, fit_samples)

    if target_type == 'hann':
        target = 0.5 * (1.0 + np.cos(np.pi * u))
    elif target_type == 'hamming':
        target = 0.54 + 0.46 * np.cos(np.pi * u)
    elif target_type == 'blackman':
        target = 0.42 + 0.5 * np.cos(np.pi * u) + 0.08 * np.cos(2.0 * np.pi * u)
    else:
        target = 0.5 * (1.0 + np.cos(np.pi * u))  # Fallback

    A = np.zeros((fit_samples, basis_count))
    for k in range(basis_count):
        degree = 2 * k
        A[:, k] = gegenbauer_c(degree, lmb, u)

    # Solve least-squares system A * coeff = target
    coeff, _, _, _ = np.linalg.lstsq(A, target, rcond=None)

    # Normalize so window is 1.0 at center (u = 0)
    w0 = 0.0
    for k in range(basis_count):
        degree = 2 * k
        w0 += coeff[k] * gegenbauer_c(degree, lmb, 0.0)

    if np.abs(w0) < 1e-12:
        w0 = 1.0
    coeff /= w0

    return coeff, u, target

def eval_gegenbauer_window(coeff, lmb, x):
    """
    Evaluate fitted Gegenbauer window at x in [-1, 1].
    """
    w = np.zeros_like(x) if isinstance(x, np.ndarray) else 0.0
    for k, c in enumerate(coeff):
        degree = 2 * k
        w += c * gegenbauer_c(degree, lmb, x)
    # Clip negative values
    if isinstance(w, np.ndarray):
        w[w < 0.0] = 0.0
    else:
        if w < 0.0: w = 0.0
    return w

def design_gegenbauer_filters(N, cutoff, lmb, coeff):
    """
    Design Lowpass (h0) and Highpass (h1) QMF filters using fitted window.
    """
    mid = (N - 1) / 2.0
    h0 = np.zeros(N)

    for n in range(N):
        m = n - mid
        x = 2.0 * n / (N - 1) - 1.0
        w = eval_gegenbauer_window(coeff, lmb, x)

        if np.abs(m) < 1e-12:
            ideal = 2.0 * cutoff
        else:
            ideal = np.sin(2.0 * np.pi * cutoff * m) / (np.pi * m)
        h0[n] = ideal * w

    # Normalize h0 so DC gain = 1 (or sum of h0 = 1)
    h0 /= np.sum(h0)

    # Mirror to get h1: h1[n] = (-1)^n * h0[N-1-n]
    h1 = np.zeros(N)
    for n in range(N):
        sign = -1.0 if (n % 2 != 0) else 1.0
        h1[n] = sign * h0[N - 1 - n]

    return h0, h1

# ==============================================================================
# Main Generation
# ==============================================================================

def main():
    parser = argparse.ArgumentParser(description="Gegenbauer Polynomial QMF Filter Design & Code Generator")
    parser.add_argument("--N", type=int, default=63, help="Filter length (odd recommended)")
    parser.add_argument("--cutoff", type=float, default=0.25, help="Normalized low-pass cutoff (0.0 to 0.5, fs/4 = 0.25)")
    parser.add_argument("--lambda_param", type=float, default=1.25, help="Gegenbauer shape parameter (lambda > -0.5)")
    parser.add_argument("--basis_count", type=int, default=4, help="Number of even Gegenbauer basis terms")
    parser.add_argument("--target", type=str, default="hann", choices=["hann", "hamming", "blackman"], help="Target window shape")
    parser.add_argument("--output_header", type=str, default="gegenbauer_coeffs.h", help="Path to generate the Arduino include header file")
    parser.add_argument("--output_plot", type=str, default="gegenbauer_response.png", help="Path to generate response visualization plot")

    args = parser.parse_args()

    if args.N % 2 == 0:
        print("Warning: QMF with odd length (symmetrical) allows perfect/sharp band splits, but filter length N should ideally be odd.")

    # 1. Fit Window
    win_coeffs, u, target_win = fit_gegenbauer_window(args.basis_count, args.lambda_param, target_type=args.target)

    # 2. Design Filters
    h0, h1 = design_gegenbauer_filters(args.N, args.cutoff, args.lambda_param, win_coeffs)

    # 3. Scale for Fixed-Point (16-bit)
    h0_fixed = np.round(h0 * 32768.0).astype(int)
    h1_fixed = np.round(h1 * 32768.0).astype(int)

    # 4. Generate C++ / Arduino Header
    header_content = f"""// Auto-generated Gegenbauer QMF Coefficients Header
// Designed using Gegenbauer Polynomial-Transform Fit
// Parameters:
//   Filter Length (N): {args.N}
//   Cutoff Frequency: {args.cutoff} (normalized to Nyquist=0.5)
//   Gegenbauer Lambda: {args.lambda_param}
//   Basis Count: {args.basis_count}
//   Target Window Type: {args.target}

#ifndef GEGENBAUER_COEFFS_H
#define GEGENBAUER_COEFFS_H

#include <Arduino.h>

#define GEG_N {args.N}
#define GEG_SAMPLING_RATE 2000

// Float filter coefficients
const float h_geg_float[GEG_N] = {{
    {", ".join(f"{val:.8f}f" for val in h0)}
}};

const float g_geg_float[GEG_N] = {{
    {", ".join(f"{val:.8f}f" for val in h1)}
}};

// 16-bit fixed point coefficients (scaled by 2^15 = 32768)
const int16_t h_geg_fixed[GEG_N] PROGMEM = {{
    {", ".join(str(val) for val in h0_fixed)}
}};

const int16_t g_geg_fixed[GEG_N] PROGMEM = {{
    {", ".join(str(val) for val in h1_fixed)}
}};

#endif // GEGENBAUER_COEFFS_H
"""

    header_dir = os.path.dirname(args.output_header)
    if header_dir and not os.path.exists(header_dir):
        os.makedirs(header_dir, exist_ok=True)

    with open(args.output_header, "w") as f:
        f.write(header_content)
    print(f"Successfully generated Arduino coefficients header at: {args.output_header}")

    # 5. Compute Frequency Responses & Reconstruction Quality
    n_fft = 2048
    omega = np.linspace(0, np.pi, n_fft)
    f_normalized = omega / (2.0 * np.pi) # 0 to 0.5 (Nyquist)

    # Compute Z-transforms
    H0_z = np.zeros(n_fft, dtype=complex)
    H1_z = np.zeros(n_fft, dtype=complex)
    for n in range(args.N):
        z_term = np.exp(-1j * omega * n)
        H0_z += h0[n] * z_term
        H1_z += h1[n] * z_term

    mag_h0 = np.abs(H0_z)
    mag_h1 = np.abs(H1_z)

    # QMF Reconstruction: T(z) = 0.5 * (H0(z)H0(1/z) + H1(z)H1(1/z)) etc.
    # For magnitude response transfer, perfect reconstruction means |H0(e^{jw})|^2 + |H1(e^{jw})|^2 = 1 (or constant).
    reconstruction = (mag_h0**2 + mag_h1**2)
    recon_db = 10 * np.log10(reconstruction + 1e-15)

    # 6. Generate Plot
    plt.figure(figsize=(14, 10))

    # Plot 1: Window Approximation
    plt.subplot(2, 2, 1)
    fitted_win = eval_gegenbauer_window(win_coeffs, args.lambda_param, u)
    plt.plot(u, target_win, 'r--', label=f'Target ({args.target.capitalize()})', linewidth=2)
    plt.plot(u, fitted_win, 'b-', label='Gegenbauer Fitted Window', linewidth=2)
    plt.title(f"Window Fitting using {args.basis_count} Gegenbauer Polynomials (Lambda={args.lambda_param})")
    plt.xlabel("u")
    plt.ylabel("Weight")
    plt.grid(True)
    plt.legend()

    # Plot 2: Lowpass & Highpass Responses (dB)
    plt.subplot(2, 2, 2)
    plt.plot(f_normalized, 20 * np.log10(mag_h0 + 1e-12), 'b-', label='H0 (Lowpass)', linewidth=2)
    plt.plot(f_normalized, 20 * np.log10(mag_h1 + 1e-12), 'r-', label='H1 (Highpass)', linewidth=2)
    plt.axvline(args.cutoff, color='g', linestyle=':', label=f'Cutoff = {args.cutoff}')
    plt.title(f"Frequency Response of Designed Filters (N={args.N})")
    plt.xlabel("Normalized Frequency (Cycles/Sample)")
    plt.ylabel("Magnitude (dB)")
    plt.ylim(-80, 5)
    plt.grid(True)
    plt.legend()

    # Plot 3: QMF Magnitude Distortion (Reconstruction Quality)
    plt.subplot(2, 2, 3)
    plt.plot(f_normalized, recon_db, 'g-', label='$|H_0|^2 + |H_1|^2$', linewidth=2)
    plt.axhline(0, color='r', linestyle='--', alpha=0.5)
    plt.title("QMF Reconstruction Distortion $|H_0(e^{j\\omega})|^2 + |H_1(e^{j\\omega})|^2$")
    plt.xlabel("Normalized Frequency")
    plt.ylabel("Magnitude (dB)")
    plt.ylim(-5, 5)
    plt.grid(True)
    plt.legend()

    # Plot 4: Filter Coefficients Impulse Responses
    plt.subplot(2, 2, 4)
    plt.stem(range(args.N), h0, linefmt='b-', markerfmt='bo', basefmt='r-', label='h0[n]')
    plt.stem(range(args.N), h1, linefmt='r--', markerfmt='rx', basefmt='r-', label='h1[n]')
    plt.title("Filter Coefficients (Impulse Response)")
    plt.xlabel("n")
    plt.ylabel("Amplitude")
    plt.grid(True)
    plt.legend()

    plt.tight_layout()
    plt.savefig(args.output_plot, dpi=150)
    plt.close()
    print(f"Successfully generated transfer function and window plots at: {args.output_plot}")

if __name__ == "__main__":
    main()
