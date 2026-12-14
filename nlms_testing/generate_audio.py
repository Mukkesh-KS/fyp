"""Generates two synthetic 16 kHz WAV files:
   voice_plus_buzz.wav : contact/transducer mic  = voice + mechanical buzz
   buzz_only.wav       : external reference mic  = mechanical buzz only
"""
import numpy as np
from scipy.io import wavfile
from scipy.signal import lfilter, butter

FS, DUR = 16000, 5
N = FS * DUR
t = np.arange(N) / FS
rng = np.random.default_rng(1)

# ---------- 1. Speech-like voice (vowel sequence, moving pitch) ----------
vowels = {  # F1, F2, F3 (Hz)
    "a": (750, 1200, 2500), "e": (500, 1800, 2500), "i": (300, 2200, 3000),
    "o": (500, 900, 2400),  "u": (320, 800, 2300)}
seq = ["a", "e", "i", "o", "u", "a"]
seg = DUR / len(seq)
f0 = 140 + 30 * np.sin(2 * np.pi * 0.7 * t) + 10 * np.sin(2 * np.pi * 2.3 * t)
phase = 2 * np.pi * np.cumsum(f0) / FS
env = np.zeros(N)
formants = np.zeros((N, 3))
for i, v in enumerate(seq):
    s, e = int(i * seg * FS), int((i + 1) * seg * FS)
    formants[s:e] = vowels[v]
    tt = np.linspace(0, 1, e - s)
    env[s:e] = np.clip(np.sin(np.pi * tt) ** 0.5 * 1.2, 0, 1) * (tt > 0.05) * (tt < 0.92)
env = lfilter(*butter(2, 20 / (FS / 2)), env)          # smooth syllable envelope
voice = np.zeros(N)
for k in range(1, 40):
    fk = k * f0
    amp = np.zeros(N)
    for j, bw in zip(range(3), (90, 110, 150)):
        amp += np.exp(-0.5 * ((fk - formants[:, j]) / bw) ** 2) * (1.0, 0.7, 0.4)[j]
    voice += amp * np.sin(k * phase) / k ** 0.5 * (fk < 4000)
voice *= env
voice = voice / np.max(np.abs(voice)) * 0.5

# ---------- 2. Mechanical buzz (transducer / motor) ----------
fb = 95 * (1 + 0.002 * np.sin(2 * np.pi * 3 * t))       # slight speed wobble
pb = 2 * np.pi * np.cumsum(fb) / FS
buzz = np.zeros(N)
for k in range(1, 40):
    buzz += np.sin(k * pb + rng.uniform(0, 2 * np.pi)) / k ** 0.8
buzz += 0.4 * np.sin(2 * np.pi * 350 * t) + 0.25 * np.sin(2 * np.pi * 1210 * t)   # motor whine
noise = lfilter(*butter(2, [200 / (FS / 2), 3000 / (FS / 2)], "band"), rng.standard_normal(N))
buzz += 0.5 * noise / np.std(noise)
buzz = buzz / np.max(np.abs(buzz)) * 0.6

# ---------- 3. Reference mic: buzz only ----------
reference = buzz + 0.01 * rng.standard_normal(N)

# ---------- 4. Contact mic: voice + buzz through a different path ----------
path = np.zeros(12)
path[4], path[6], path[9] = 0.8, 0.25, -0.1               # delay + attenuation + small echo
buzz_at_contact = lfilter(path, 1, buzz) * 0.7 + 0.02 * rng.standard_normal(N)
contact = voice + buzz_at_contact

def save(name, x, peak=0.9):
    wavfile.write(name, FS, np.round(x * peak * 32767 / max(np.abs(x).max(), 1e-9)).astype(np.int16))

# same scale for both mics so relative levels stay natural
g = 0.9 / max(np.abs(contact).max(), np.abs(reference).max())
wavfile.write("/mnt/user-data/outputs/voice_plus_buzz.wav", FS, np.round(contact * g * 32767).astype(np.int16))
wavfile.write("/mnt/user-data/outputs/buzz_only.wav", FS, np.round(reference * g * 32767).astype(np.int16))
wavfile.write("/mnt/user-data/outputs/original_voice_ground_truth.wav", FS, np.round(voice * g * 32767).astype(np.int16))

# ---------- 5. Quick NLMS check ----------
def nlms(d, x, L=32, mu=0.01, eps=1e-8):
    W = np.zeros(L); X = np.zeros(L); e = np.zeros(len(d))
    for n in range(len(d)):
        X[1:] = X[:-1]; X[0] = x[n]
        e[n] = d[n] - W @ X
        W += mu * e[n] / (X @ X + eps) * X
    return e
def snr(v, y): return 10 * np.log10(np.sum(v**2) / np.sum((y - v)**2))
print(f"SNR before: {snr(voice, contact):.2f} dB")
for mu in (0.01, 0.05, 0.1):
    print(f"mu={mu}: SNR after {snr(voice, nlms(contact, reference, mu=mu)):.2f} dB")
