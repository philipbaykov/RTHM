#!/usr/bin/env python3
"""
Live FFT viewer for Rhythm-ECG windows streamed over the ESP32 console UART.

Same serial protocol and settings as ecg_viewer.py (imported from it, so keep
both files in the same folder; SERIAL_PORT / BAUD_RATE are set there).

For every complete window:
  top    - the ECG window (uV), with RR markers and motion shading as in ecg_viewer.py
  bottom - single-sided amplitude spectrum of the whole window, in dBuV

Spectrum choices:
  * FFT length   : next power of two >= window length (zero-padded)
  * Taper        : Hamming over the real samples (before padding)
  * Baseline     : none (the DC offset appears as a 0 Hz spike)
  * Amplitude    : 2*|X[k]| / sum(window), i.e. corrected for the taper's coherent
                   gain, so a sinusoid of amplitude A uV reads 20*log10(A) dBuV
                   (DC and Nyquist bins are not doubled)
  * Frequency    : 0 to 62.5 Hz (Nyquist at 125 Hz), linear
  * Y axis       : fixed between windows: top = largest component above 0.5 Hz
                   seen so far + 10 dB, 80 dB span

Requires: pip install pyserial matplotlib numpy
"""

import queue
import sys
import threading
import time

import matplotlib.pyplot as plt
import numpy as np

from ecg_viewer import (BAUD_RATE, CLASS_INFO, SERIAL_PORT, UV_PER_COUNT,
                        serial_reader)

# ----------------------------------------------------------------------------
DB_SPAN = 80.0            # dB shown below the top of the y axis
DB_HEADROOM = 10.0        # dB above the largest non-DC component seen so far
SCALE_IGNORE_BELOW_HZ = 0.5   # bins below this don't set the y scale (DC spike)
ECG_YLIM_UV = 2000        # time-domain panel limits, as in ecg_viewer.py
# ----------------------------------------------------------------------------


def amplitude_spectrum_db(samples_uv, fs):
    """Hamming-windowed, zero-padded single-sided amplitude spectrum in dBuV."""
    x = np.asarray(samples_uv, dtype=float)
    n = len(x)
    n_fft = 1 << int(np.ceil(np.log2(max(n, 2))))
    w = np.hamming(n)
    spec = np.fft.rfft(x * w, n=n_fft)
    amp = np.abs(spec) / np.sum(w)          # coherent-gain correction
    amp[1:] *= 2.0                           # single-sided
    if n_fft % 2 == 0:
        amp[-1] /= 2.0                       # Nyquist bin is not mirrored
    freqs = np.fft.rfftfreq(n_fft, d=1.0 / fs)
    return freqs, 20.0 * np.log10(np.maximum(amp, 1e-6)), n_fft


def main():
    out_q = queue.Queue()
    stop_evt = threading.Event()
    threading.Thread(target=serial_reader, args=(SERIAL_PORT, BAUD_RATE, out_q, stop_evt),
                     daemon=True).start()

    plt.ion()
    fig, (ax_t, ax_f) = plt.subplots(2, 1, figsize=(12, 8), gridspec_kw={"height_ratios": [1, 1.3]})
    (ecg_line,) = ax_t.plot([], [], lw=0.8, color="black")
    ax_t.set_xlabel("Time in window (s)")
    ax_t.set_ylabel("ECG (µV)")
    ax_t.set_ylim(-ECG_YLIM_UV, ECG_YLIM_UV)
    ax_t.grid(True, alpha=0.3)
    title = ax_t.set_title("Waiting for first window…")

    (fft_line,) = ax_f.plot([], [], lw=0.8, color="tab:blue")
    ax_f.set_xlabel("Frequency (Hz)")
    ax_f.set_ylabel("Amplitude (dBµV)")
    ax_f.set_xlim(0, 62.5)
    ax_f.grid(True, alpha=0.3)
    fft_info = ax_f.set_title("", fontsize=9)

    status = fig.text(0.01, 0.005, "", fontsize=8, color="gray")
    fig.tight_layout(rect=(0, 0.02, 1, 1), h_pad=3.0)
    artists = []
    db_top = None          # running top of the fixed y axis

    try:
        while plt.fignum_exists(fig.number):
            try:
                while True:
                    kind, payload = out_q.get_nowait()
                    if kind in ("error", "status"):
                        status.set_text(payload if kind == "status" else f"Serial error: {payload}")
                        print(payload, file=sys.stderr if kind == "error" else sys.stdout)
                    elif kind == "eep":
                        print(f"Window {payload['win']}: EEPROM {payload['device']}")
                    elif kind == "window":
                        w = payload
                        fs = w["fs"]
                        y_uv = np.asarray(w["samples"], dtype=float) * UV_PER_COUNT

                        # --- time domain (DC removed for display only, as in ecg_viewer.py)
                        t = np.arange(len(y_uv)) / fs
                        ecg_line.set_data(t, y_uv - np.median(y_uv))
                        ax_t.set_xlim(0, max(t[-1], 1.0))
                        for a in artists:
                            a.remove()
                        artists.clear()
                        for a, b in w.get("motion_spans", []):
                            artists.append(ax_t.axvspan(a / fs, b / fs, color="tab:orange",
                                                        alpha=0.25, lw=0, zorder=1))
                        if w["rr_marks"]:
                            artists.append(ax_t.vlines([m[0] / fs for m in w["rr_marks"]], 0, 1,
                                                       transform=ax_t.get_xaxis_transform(),
                                                       colors="red", lw=0.6, alpha=0.6, zorder=3))
                        if w["rri_marks"]:
                            artists.append(ax_t.vlines([m[0] / fs for m in w["rri_marks"]], 0, 1,
                                                       transform=ax_t.get_xaxis_transform(),
                                                       colors="green", lw=1.0, alpha=0.8, zorder=4))

                        # --- spectrum of the whole window (raw: no baseline removal)
                        freqs, db, n_fft = amplitude_spectrum_db(y_uv, fs)
                        fft_line.set_data(freqs, db)
                        above = freqs >= SCALE_IGNORE_BELOW_HZ
                        peak = float(np.max(db[above])) if np.any(above) else float(np.max(db))
                        if db_top is None or peak + DB_HEADROOM > db_top:
                            db_top = peak + DB_HEADROOM
                        ax_f.set_ylim(db_top - DB_SPAN, db_top)

                        label, colour = CLASS_INFO.get(w["code"], ("Unknown", "gray"))
                        title.set_text(f"Window {w['win']}  |  {label}  |  SVM score {w['score']:.3f}  |  "
                                       f"{len(y_uv)} samples ({len(y_uv) / fs:.1f} s)")
                        title.set_color(colour)
                        fft_info.set_text(
                            f"N_FFT = {n_fft} ({len(y_uv)} samples + {n_fft - len(y_uv)} zeros)  |  "
                            f"bin spacing {fs / n_fft:.4f} Hz  |  resolution ~{1.3 * fs / len(y_uv):.3f} Hz "
                            f"(Hamming)  |  no baseline removal")
                        status.set_text(time.strftime("Updated %H:%M:%S"))
            except queue.Empty:
                pass
            plt.pause(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()


if __name__ == "__main__":
    main()
