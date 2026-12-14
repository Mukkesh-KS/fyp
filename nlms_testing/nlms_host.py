

"""
Host script for STM32F446RE adaptive noise canceller (improved NLMS / RLS).
 
  pip install pyserial numpy scipy matplotlib
  python nlms_host.py --primary voice_plus_buzz.wav --reference buzz_only.wav --port COM17 --check
 
  primary   = contact mic recording (voice + mechanical buzz)
  reference = buzz-only recording (must be recorded at the SAME TIME)
 
  --algo nlms  (default) your MATLAB NLMS + voice protection (step size is
               switched by a double-talk detector); file is streamed twice
  --algo rls   alternative, no tuning needed, slightly lower with voice leakage


  python nlms_host.py --primary noisy_input.wav --reference buzz_only.wav --port COM17 --algo nlms --mu 0.25 --thr 8.0 --passes 4 --check
"""
import argparse
import struct
from math import gcd
 
import numpy as np
import serial
import matplotlib.pyplot as plt
from scipy.io import wavfile
from scipy.signal import resample_poly
 
FS = 16000
FRAME = 256
CMD_DATA = b"\xA5"
CMD_RESET = b"\xA6"
NLMS_LEN, RLS_LEN = 128, 16      # Must match main.c 
 
def load_wav(path):
    sr, x = wavfile.read(path)
    if x.dtype == np.int16:
        x = x.astype(np.float32) / 32768.0
    elif x.dtype == np.int32:
        x = x.astype(np.float32) / 2147483648.0
    elif x.dtype == np.uint8:
        x = (x.astype(np.float32) - 128.0) / 128.0
    else:
        x = x.astype(np.float32)
    if x.ndim > 1:
        x = x.mean(axis=1)
    if sr != FS:
        g = gcd(sr, FS)
        x = resample_poly(x, FS // g, sr // g).astype(np.float32)
    return x
 
 
def nlms_numpy(d, x, mu, thr, passes, L=NLMS_LEN, eps=1e-8, af=0.01, drift=1.0003, mu_lo=0.0005):
    """PC copy of the firmware's NLMS with double-talk protection."""
    W = np.zeros(L); X = np.zeros(L); e = np.zeros(len(d)); Pe = 1.0; Pf = 1.0
    for _ in range(passes):
        for n in range(len(d)):
            X[1:] = X[:-1]; X[0] = x[n]
            e[n] = d[n] - W @ X
            Pe = (1 - af) * Pe + af * e[n] * e[n]
            if Pe < Pf: Pf = Pe
            else:       Pf *= drift
            m = mu if Pe < thr * Pf else mu_lo
            W += (m * e[n] / (X @ X + eps)) * X
    return e
 
 
def rls_numpy(d, x, lam, passes, L=RLS_LEN):
    W = np.zeros(L); X = np.zeros(L); P = np.eye(L) * 100.0; e = np.zeros(len(d))
    for _ in range(passes):
        for n in range(len(d)):
            X[1:] = X[:-1]; X[0] = x[n]
            Px = P @ X
            k = Px / (lam + X @ Px)
            e[n] = d[n] - W @ X
            W += k * e[n]
            P = (P - np.outer(k, Px)) / lam
            P = (P + P.T) / 2
    return e
 
 
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--primary", required=True)
    ap.add_argument("--reference", required=True)
    ap.add_argument("--port", required=True, help="e.g. COM17")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--algo", choices=["rls", "nlms"], default="nlms")
    ap.add_argument("--mu", type=float, default=0.1, help="NLMS fast step size")
    ap.add_argument("--thr", type=float, default=1.5, help="NLMS voice-detector threshold")
    ap.add_argument("--lam", type=float, default=0.9999, help="RLS forgetting factor")
    ap.add_argument("--passes", type=int, default=None, help="times the file is streamed (default 2 for nlms, 1 for rls)")
    ap.add_argument("--secs", type=float, default=5.0)
    ap.add_argument("--check", action="store_true", help="also run the same filter on the PC and compare")
    a = ap.parse_args()
    passes = a.passes or (2 if a.algo == "nlms" else 1)
 
    d = load_wav(a.primary)
    x = load_wav(a.reference)
    n = min(len(d), len(x), int(a.secs * FS))
    n -= n % FRAME
    d, x = d[:n], x[:n]
 
    peak = max(np.abs(d).max(), np.abs(x).max(), 1e-9)      # common scale keeps mic ratio
    d16 = np.round(d * (0.9 / peak) * 32767).astype(np.int16)
    x16 = np.round(x * (0.9 / peak) * 32767).astype(np.int16)
    t = np.arange(n) / FS
 
    ser = serial.Serial(a.port, a.baud, timeout=5)
    ser.reset_input_buffer()
    ser.write(CMD_RESET + bytes([0 if a.algo == "nlms" else 1]) + struct.pack("<ff", a.mu, a.thr if a.algo == "nlms" else a.lam))
    if ser.read(1) != b"\x06":
        raise RuntimeError("No ACK from STM32 - check COM port and that the NEW firmware is flashed (press RESET)")
 
    out = np.zeros(n, dtype=np.int16)
    frames = n // FRAME
    inter = np.empty(2 * FRAME, dtype="<i2")
    for p in range(passes):
        for i in range(frames):
            s = slice(i * FRAME, (i + 1) * FRAME)
            inter[0::2] = d16[s]
            inter[1::2] = x16[s]
            ser.write(CMD_DATA + inter.tobytes())
            resp = ser.read(2 * FRAME)
            if len(resp) != 2 * FRAME:
                raise RuntimeError(f"Timeout at frame {i}/{frames}")
            out[s] = np.frombuffer(resp, dtype="<i2")
            if i % 20 == 0:
                print(f"{a.algo.upper()} pass {p + 1}/{passes}  frame {i}/{frames}", end="\r")
    ser.close()
    print("\nDone.")
 
    cleaned = out.astype(np.float32) / 32768.0
    noisy = d16.astype(np.float32) / 32768.0
    ref = x16.astype(np.float32) / 32768.0
 
    wavfile.write("noisy_input.wav", FS, d16)
    wavfile.write("cleaned_stm32.wav", FS, out)
 
    if a.check:
        pc = nlms_numpy(noisy, ref, a.mu, a.thr, passes) if a.algo == "nlms" else rls_numpy(noisy, ref, a.lam, passes)
        print(f"Max |PC - STM32| difference: {np.max(np.abs(pc - cleaned)):.5f}")
 
    # How much buzz is still in the signal? = share of the power that the best
    # 32-tap filter can still predict from the reference mic.
    def buzz_left(sig):
        A = np.zeros((n, 32), dtype=np.float32)
        for k in range(32):
            A[k:, k] = ref[:n - k]
        w = np.linalg.lstsq(A, sig, rcond=None)[0]
        return 10 * np.log10(max(np.sum((A @ w) ** 2), 1e-12) / max(np.sum(sig ** 2), 1e-12))
    print(f"Buzz share of the signal power: {buzz_left(noisy):6.1f} dB before  ->  {buzz_left(cleaned):6.1f} dB after")
 
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True, sharey=True)
    ax[0].plot(t, noisy, color="tab:red");     ax[0].set_title("Graph 1: Input audio 1 - contact mic (voice + mechanical buzz)")
    ax[1].plot(t, ref, color="tab:orange");    ax[1].set_title("Graph 2: Input audio 2 - reference mic (mechanical buzz only)")
    ax[2].plot(t, cleaned, color="tab:green"); ax[2].set_title(f"Graph 3: Final audio after {a.algo.upper()} (STM32 output)")
    ax[2].set_xlabel("Time (s)")
    for k in ax:
        k.grid(True); k.set_ylabel("Amplitude")
    plt.tight_layout()
    plt.savefig("nlms_result_3graphs.png", dpi=150)
    print("Saved: nlms_result_3graphs.png, noisy_input.wav, cleaned_stm32.wav")
    plt.show()
 
 
if __name__ == "__main__":
    main()
 
