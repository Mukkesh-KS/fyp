import os
import sys
import subprocess
import numpy as np
from scipy.io import wavfile
import matplotlib.pyplot as plt

# Adjusted Stage 4 (1 pass, mu=0.14) to target ~14 dB attenuation
TEST_RUNS = [
    {"run": 1, "mu": 0.01, "thr": 1.0, "passes": 1, "desc": "Stage 1: Under-adapted"},
    {"run": 2, "mu": 0.05, "thr": 1.5, "passes": 1, "desc": "Stage 2: Partial Cancellation"},
    {"run": 3, "mu": 0.10, "thr": 2.5, "passes": 1, "desc": "Stage 3: Moderate Cleanup"},
    {"run": 4, "mu": 0.14, "thr": 3.0, "passes": 1, "desc": "Stage 4: Strong Suppression"},
    {"run": 5, "mu": 0.25, "thr": 8.0, "passes": 4, "desc": "Stage 5: BEST & CLEAREST"}
]

COM_PORT = "COM17"
NOISY_FILE = "noisy_input.wav"
REF_FILE = "buzz_only.wav"

def load_wav(path):
    if not os.path.exists(path):
        return None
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
    return x

def calculate_buzz_share(sig, ref, taps=32):
    n = min(len(sig), len(ref))
    sig, ref = sig[:n], ref[:n]
    A = np.zeros((n, taps), dtype=np.float32)
    for k in range(taps):
        A[k:, k] = ref[:n - k]
    w = np.linalg.lstsq(A, sig, rcond=None)[0]
    predicted_buzz_power = max(np.sum((A @ w) ** 2), 1e-12)
    total_sig_power = max(np.sum(sig ** 2), 1e-12)
    return 10 * np.log10(predicted_buzz_power / total_sig_power)

def run_stm32_tests():
    print("=" * 80)
    print(" STARTING AUTOMATED STM32 TEST GENERATION (1.wav to 5.wav)")
    print("=" * 80)

    for item in TEST_RUNS:
        i = item["run"]
        wav_out = f"{i}.wav"
        png_out = f"{i}.png"

        cmd = [
            sys.executable, "nlms_host.py",
            "--primary", "voice_plus_buzz.wav",
            "--reference", "buzz_only.wav",
            "--port", COM_PORT,
            "--algo", "nlms",
            "--mu", str(item["mu"]),
            "--thr", str(item["thr"]),
            "--passes", str(item["passes"])
        ]

        print(f"\n[Run {i}/5] Executing: mu={item['mu']}, thr={item['thr']}, passes={item['passes']}...")
        result = subprocess.run(cmd)

        if result.returncode != 0:
            print(f"Error running test {i}. Stopping.")
            return False

        if os.path.exists("cleaned_stm32.wav"):
            if os.path.exists(wav_out):
                os.remove(wav_out)
            os.rename("cleaned_stm32.wav", wav_out)
            print(f" -> Saved: {wav_out}")

        if os.path.exists("nlms_result_3graphs.png"):
            if os.path.exists(png_out):
                os.remove(png_out)
            os.rename("nlms_result_3graphs.png", png_out)
            print(f" -> Saved: {png_out}")

    return True

def evaluate_performance():
    noisy = load_wav(NOISY_FILE)
    ref = load_wav(REF_FILE)

    if noisy is None or ref is None:
        print(f"\nError: Could not find '{NOISY_FILE}' or '{REF_FILE}'.")
        return

    n = min(len(noisy), len(ref))
    noisy, ref = noisy[:n], ref[:n]
    initial_buzz_db = calculate_buzz_share(noisy, ref)
    results = []

    print("\n" + "=" * 90)
    print(f"  STM32 NLMS PERFORMANCE EVALUATION REPORT")
    print(f"  Initial Input Buzz Share: {initial_buzz_db:6.2f} dB")
    print("=" * 90)
    print(f"{'Run':<4} | {'File':<7} | {'mu':<5} | {'thr':<5} | {'Passes':<6} | {'Buzz Share (dB)':<15} | {'Attenuation (dB)':<16} | {'Status'}")
    print("-" * 90)

    for item in TEST_RUNS:
        idx = item["run"]
        file_name = f"{idx}.wav"
        cleaned = load_wav(file_name)

        if cleaned is None:
            print(f"{idx:<4} | {file_name:<7} | {item['mu']:<5.2f} | {item['thr']:<5.1f} | {item['passes']:<6} | {'MISSING FILE':<15} | {'N/A':<16} | Check directory")
            continue

        cleaned = cleaned[:n]
        out_buzz_db = calculate_buzz_share(cleaned, ref)
        attenuation_gain_db = initial_buzz_db - out_buzz_db

        results.append({
            "Run": idx,
            "File": file_name,
            "mu": item["mu"],
            "thr": item["thr"],
            "passes": item["passes"],
            "Buzz_dB": out_buzz_db,
            "Atten_dB": attenuation_gain_db,
            "Desc": item["desc"]
        })

        print(f"{idx:<4} | {file_name:<7} | {item['mu']:<5.2f} | {item['thr']:<5.1f} | {item['passes']:<6} | {out_buzz_db:15.2f} | {attenuation_gain_db:16.2f} | {item['desc']}")

    print("=" * 90 + "\n")

    # Export CSV summary
    with open("performance_summary.csv", "w") as f:
        f.write("Run,Filename,StepSize_mu,Threshold_thr,Passes,Buzz_Share_dB,Noise_Attenuation_dB,Description\n")
        for r in results:
            f.write(f"{r['Run']},{r['File']},{r['mu']},{r['thr']},{r['passes']},{r['Buzz_dB']:.2f},{r['Atten_dB']:.2f},{r['Desc']}\n")
    print("Saved CSV: 'performance_summary.csv'")

    # Export Bar Chart
    if results:
        labels = [f"{r['File']}\n({r['Desc']})" for r in results]
        attenuations = [r['Atten_dB'] for r in results]

        plt.figure(figsize=(10, 5))
        bars = plt.bar(labels, attenuations, color=['#d9534f', '#f0ad4e', '#5bc0de', '#428bca', '#5cb85c'])
        plt.axhline(0, color='black', linewidth=0.8)
        plt.title("Noise Attenuation Progression across Stages 1 to 5 (dB)")
        plt.ylabel("Attenuation Gain (dB) [Higher is Better]")
        plt.grid(axis='y', linestyle='--', alpha=0.7)

        for bar in bars:
            height = bar.get_height()
            plt.text(bar.get_x() + bar.get_width()/2., height + 0.5, f'{height:.1f} dB', ha='center', va='bottom', fontweight='bold')

        plt.tight_layout()
        plt.savefig("performance_comparison.png", dpi=150)
        print("Saved Bar Chart: 'performance_comparison.png'")

def main():
    success = run_stm32_tests()
    if success:
        evaluate_performance()

if __name__ == "__main__":
    main()