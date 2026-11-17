#!/usr/bin/env python3
"""
Live viewer for Rhythm-ECG windows streamed over the ESP32 console UART.

Protocol (lines starting with '#'; everything else is ignored/echoed):
    #WIN,<win>,<code 0/1/2>,<svm_score>,<fs_hz>,<n_samples>
    #ECG,<win>,<n_in_line>,<raw>,<raw>,...
    #RR,<win>,<n_in_line>,<offset>,<rr_ms>,...   (raw RR interrupts -> red; offset in samples)
    #RRI,<win>,<n_in_line>,<offset>,<rr_ms>,...  (motion-interpolated beats -> green)
    #MOT,<win>,<n_spans>,<start>,<end>,...       (accelerometer over threshold -> shaded;
                                                  sample offsets [start, end))
    #END,<win>

Requires: pip install pyserial matplotlib numpy
"""

import queue
import sys
import threading
import time

import matplotlib.pyplot as plt
import numpy as np
import serial

# ----------------------------------------------------------------------------
SERIAL_PORT = "/dev/cu.usbserial-02E4C9F0"    
BAUD_RATE = 115200          # must match the ESP32 console baud (ignored on native USB)
ECHO_NON_PACKET_LINES = False   # True = also print ESP_LOG / debug lines to this terminal

# MAX30003: LSB = Vref / (2^17 * gain) = 1 V / (131072 * 40) ~= 0.1907 uV
UV_PER_COUNT = 1e6 / (131072 * 40)

SHOW_RR_MARKERS = True     # red vertical line at each MAX30003 RR interrupt
SHOW_RR_LABELS = True      # annotate each marker with the RTOR interval (ms)
SHOW_INTERP_MARKERS = True # green vertical line at each motion-interpolated beat
SHOW_MOTION_REGIONS = True # shade spans where the accelerometer was over threshold
MOTION_COLOUR = "tab:orange"
RR_MARK_OFFSET_S = 0.0     # shift markers (s); e.g. negative to compensate detector latency
# ----------------------------------------------------------------------------

CLASS_INFO = {
    0: ("No AFib detected", "tab:green"),
    1: ("Possible AFib", "tab:red"),
    2: ("Inconclusive (poor quality or motion)", "tab:orange"),
}


def serial_reader(port, baud, out_q, stop_evt):
    """Background thread: parse packet lines and push complete windows to out_q."""
    current = None  # dict for the window being assembled
    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except serial.SerialException as exc:
        out_q.put(("error", str(exc)))
        return
    out_q.put(("status", f"Connected to {port} @ {baud}"))

    with ser:
        while not stop_evt.is_set():
            try:
                raw = ser.readline()
            except serial.SerialException as exc:
                out_q.put(("error", str(exc)))
                return
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()

            if not line.startswith("#"):
                if ECHO_NON_PACKET_LINES and line:
                    print(line)
                continue

            parts = line.split(",")
            tag = parts[0]
            try:
                if tag == "#WIN" and len(parts) == 6:
                    current = {
                        "win": int(parts[1]),
                        "code": int(parts[2]),
                        "score": float(parts[3]),
                        "fs": int(parts[4]),
                        "expected": int(parts[5]),
                        "samples": [],
                        "rr_marks": [],      # raw RR interrupts: (sample_offset, rr_ms)
                        "rri_marks": [],     # interpolated beats:  (sample_offset, rr_ms)
                        "motion_spans": [],  # (start_offset, end_offset) in samples
                        "rr_bad": False,
                        "bad": False,
                    }
                elif tag == "#ECG" and current is not None:
                    win, n = int(parts[1]), int(parts[2])
                    vals = [int(v) for v in parts[3:]]
                    if win != current["win"] or len(vals) != n:
                        current["bad"] = True   # corrupted/interleaved line
                    else:
                        current["samples"].extend(vals)
                elif tag in ("#RR", "#RRI") and current is not None:
                    win, n = int(parts[1]), int(parts[2])
                    vals = [int(v) for v in parts[3:]]
                    if win != current["win"] or len(vals) != 2 * n:
                        current["rr_bad"] = True  # keep the ECG, just flag markers
                    else:
                        key = "rr_marks" if tag == "#RR" else "rri_marks"
                        current[key].extend(zip(vals[0::2], vals[1::2]))
                elif tag == "#MOT" and current is not None:
                    win, n = int(parts[1]), int(parts[2])
                    vals = [int(v) for v in parts[3:]]
                    if win != current["win"] or len(vals) != 2 * n:
                        current["rr_bad"] = True
                    else:
                        current["motion_spans"].extend(zip(vals[0::2], vals[1::2]))
                elif tag == "#END" and current is not None:
                    if int(parts[1]) == current["win"]:
                        w, current = current, None
                        n_got = len(w["samples"])
                        if w["bad"] or n_got != w["expected"]:
                            out_q.put(("status",
                                       f"Window {w['win']} dropped "
                                       f"(got {n_got}/{w['expected']} samples"
                                       f"{', corrupted line' if w['bad'] else ''})"))
                        else:
                            out_q.put(("window", w))
            except (ValueError, IndexError):
                if current is not None:
                    if tag in ("#RR", "#RRI", "#MOT"):
                        current["rr_bad"] = True
                    else:
                        current["bad"] = True   # garbled line; window fails its count check


def main():
    out_q = queue.Queue()
    stop_evt = threading.Event()
    t = threading.Thread(target=serial_reader,
                         args=(SERIAL_PORT, BAUD_RATE, out_q, stop_evt), daemon=True)
    t.start()

    plt.ion()
    fig, ax = plt.subplots(figsize=(12, 5))
    (line,) = ax.plot([], [], lw=0.8, color="black")
    ax.set_xlabel("Time in window (s)")
    ax.set_ylabel("ECG (\u00b5V)")
    ax.grid(True, alpha=0.3)
    title = ax.set_title("Waiting for first window\u2026")
    status = fig.text(0.01, 0.01, "", fontsize=8, color="gray")
    if SHOW_MOTION_REGIONS:
        fig.text(0.99, 0.01, "shaded = accelerometer over threshold", fontsize=8,
                 color=MOTION_COLOUR, ha="right")
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    rr_artists = []   # marker collection + labels from the previous window

    try:
        while plt.fignum_exists(fig.number):
            try:
                while True:
                    kind, payload = out_q.get_nowait()
                    if kind == "error":
                        status.set_text(f"Serial error: {payload}")
                        print(f"Serial error: {payload}", file=sys.stderr)
                    elif kind == "status":
                        status.set_text(payload)
                        print(payload)
                    elif kind == "window":
                        w = payload
                        y = np.asarray(w["samples"], dtype=float) * UV_PER_COUNT
                        y -= np.median(y)                      # remove DC offset for display
                        x = np.arange(len(y)) / w["fs"]
                        label, colour = CLASS_INFO.get(w["code"], ("Unknown", "gray"))
                        line.set_data(x, y)
                        ax.relim()
                        #ax.autoscale_view()
                        ax.set_ylim(-2000, 2000)
                        ax.set_xlim(0, max(x[-1], 1.0))

                        for a in rr_artists:
                            a.remove()
                        rr_artists.clear()
                        marks = w["rr_marks"]
                        if SHOW_RR_MARKERS and marks:
                            mx = np.array([m[0] for m in marks]) / w["fs"] + RR_MARK_OFFSET_S
                            # x in data coords, y spans the full axes height
                            rr_artists.append(ax.vlines(
                                mx, 0, 1, transform=ax.get_xaxis_transform(),
                                colors="red", lw=0.8, alpha=0.8, zorder=3))
                            if SHOW_RR_LABELS:
                                for xm, (_, rr_ms) in zip(mx, marks):
                                    rr_artists.append(ax.text(
                                        xm, 0.99, f"{rr_ms}" if rr_ms else "?",
                                        transform=ax.get_xaxis_transform(),
                                        rotation=90, ha="right", va="top",
                                        fontsize=6, color="red"))

                        spans = w["motion_spans"]
                        motion_s = sum(b - a for a, b in spans) / w["fs"]
                        if SHOW_MOTION_REGIONS:
                            for a, b in spans:
                                rr_artists.append(ax.axvspan(
                                    a / w["fs"], b / w["fs"], color=MOTION_COLOUR,
                                    alpha=0.25, lw=0, zorder=1))
                                rr_artists.append(ax.text(
                                    (a + b) / 2 / w["fs"], 0.5, "motion",
                                    transform=ax.get_xaxis_transform(), ha="center",
                                    va="center", rotation=90, fontsize=7,
                                    color=MOTION_COLOUR, alpha=0.9))

                        imarks = w["rri_marks"]
                        if SHOW_INTERP_MARKERS and imarks:
                            ix = np.array([m[0] for m in imarks]) / w["fs"] + RR_MARK_OFFSET_S
                            rr_artists.append(ax.vlines(
                                ix, 0, 1, transform=ax.get_xaxis_transform(),
                                colors="green", lw=1.4, alpha=0.9, zorder=4))
                            if SHOW_RR_LABELS:  # bottom edge, so they don't collide with red labels
                                for xm, (_, rr_ms) in zip(ix, imarks):
                                    rr_artists.append(ax.text(
                                        xm, 0.01, f"{rr_ms}",
                                        transform=ax.get_xaxis_transform(),
                                        rotation=90, ha="right", va="bottom",
                                        fontsize=6, color="green"))

                        title.set_text(
                            f"Window {w['win']}  |  {label}  |  SVM score "
                            f"{w['score']:.3f}  |  {len(y)} samples ({x[-1]:.1f} s)"
                            f"  |  {len(marks)} RR marks"
                            + (f", {len(imarks)} interpolated" if imarks else "")
                            + (f"  |  motion {motion_s:.0f} s" if spans else ""))
                        title.set_color(colour)
                        status.set_text(
                            time.strftime("Updated %H:%M:%S")
                            + ("  (RR marker line corrupted)" if w["rr_bad"] else ""))
            except queue.Empty:
                pass
            plt.pause(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()


if __name__ == "__main__":
    main()