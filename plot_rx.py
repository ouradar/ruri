#!/usr/bin/env python3
"""
Plot rx_samples.bin written by trxd.

File layout (complex64, little-endian), one block per pulse:
    pulse 0: [ch0: prt_samps][ch1: prt_samps] ... [chN-1: prt_samps]
    pulse 1: ...
so it reshapes to (num_pulses, num_channels, prt_samps).

prt_samps defaults to round(prt * rate), the same integer math trxd uses
(rate = master_clock_rate / decimation = 125e6 / 64, prt = 1 ms -> 1953).

Usage:
    python3 plot_rx.py                      # show plots
    python3 plot_rx.py -o rx.png            # save instead of showing
    python3 plot_rx.py --pulse 3            # A-scope of pulse 3
"""

import argparse

import numpy as np
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description="Plot rx_samples.bin from trxd")
    parser.add_argument("file", nargs="?", default="rx_samples.bin", help="input file")
    parser.add_argument("--channels", type=int, default=2, help="number of channels")
    parser.add_argument("--rate", type=float, default=125e6 / 64, help="RX sample rate (S/s)")
    parser.add_argument("--prt-samps", type=int, default=1324, help="override samples per PRT")
    parser.add_argument("--pulse", type=int, default=0, help="pulse to show in the A-scope")
    parser.add_argument("-o", "--output", default=None, help="save figure to this file")
    args = parser.parse_args()

    prt_samps = args.prt_samps or int(round(args.prt * args.rate))
    samples = np.fromfile(args.file, dtype=np.complex64)

    block = args.channels * prt_samps
    if samples.size % block:
        raise SystemExit(
            f"{args.file}: {samples.size} samples is not a whole number of "
            f"{args.channels} x {prt_samps} pulses; check --channels / --rate / --prt-samps"
        )
    data = samples.reshape(-1, args.channels, prt_samps)
    num_pulses = data.shape[0]
    print(f"{args.file}: {num_pulses} pulses x {args.channels} channels x {prt_samps} samples")

    if not 0 <= args.pulse < num_pulses:
        raise SystemExit(f"--pulse must be in [0, {num_pulses - 1}]")

    t_us = np.arange(prt_samps) / args.rate * 1e6  # time since pulse start (us)
    power_db = 20 * np.log10(np.abs(data) + 1e-12)  # dB full scale (1.0 = 0 dBFS)

    fig, axes = plt.subplots(3, args.channels, figsize=(6 * args.channels, 10),
                             squeeze=False, constrained_layout=True)
    for c in range(args.channels):
        x = data[args.pulse, c]

        # I/Q of one pulse
        ax = axes[0, c]
        ax.plot(t_us, x.real, lw=0.8, label="I")
        ax.plot(t_us, x.imag, lw=0.8, label="Q")
        ax.plot(t_us, np.abs(x), lw=0.8, label="A")
        ax.set_title(f"Ch {c}: I/Q, pulse {args.pulse}")
        ax.set_xlabel("Time since pulse (us)")
        ax.set_ylabel("Amplitude (FS)")
        ax.legend(loc="upper right")
        ax.grid(True, alpha=0.3)

        # A-scope: power vs time of one pulse
        ax = axes[1, c]
        ax.plot(t_us, power_db[args.pulse, c], lw=0.8)
        ax.set_title(f"Ch {c}: power, pulse {args.pulse}")
        ax.set_ylim(-100, 0)
        ax.set_xlabel("Time since pulse (us)")
        ax.set_ylabel("Power (dBFS)")
        ax.grid(True, alpha=0.3)

        # Pulse vs time image of all pulses
        ax = axes[2, c]
        im = ax.imshow(power_db[:, c], aspect="auto", origin="lower", cmap="viridis",
                       extent=[t_us[0], t_us[-1], -0.5, num_pulses - 0.5],
                       vmin=-100, vmax=0)
        ax.set_title(f"Ch {c}: power, all pulses")
        ax.set_xlabel("Time since pulse (us)")
        ax.set_ylabel("Pulse")
        fig.colorbar(im, ax=ax, label="dBFS")

    if args.output:
        fig.savefig(args.output, dpi=120)
        print(f"Saved {args.output}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
