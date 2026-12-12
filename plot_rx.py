#!/usr/bin/env python3
"""
Plot data/rx_samples.bin written by trxd.

File layout (complex64, little-endian), one block per pulse:
    pulse 0: [ch0: prt_samps][ch1: prt_samps] ... [chN-1: prt_samps]
    pulse 1: ...
so it reshapes to (num_pulses, num_channels, prt_samps).

prt_samps defaults to round(prt * rate), the same integer math trxd uses
(rate = master_clock_rate / decimation = 125e6 / 64, prt = 1 ms -> 1953).

Usage:
    python3 plot_rx.py                      # show plots
    python3 plot_rx.py -o rx.png            # save instead of showing
    python3 plot_rx.py -o                   # save as data/xy_YYYYMMDD_hhmmss.png
    python3 plot_rx.py --pulse 3            # A-scope of pulse 3
"""

import blib
import argparse
import datetime

import numpy as np
import matplotlib.pyplot as plt

blib.useTheme("dark")

def main():
    parser = argparse.ArgumentParser(description="Plot data/rx_samples.bin from trxd")
    parser.add_argument("file", nargs="?", default="data/rx_samples.bin", help="input file")
    parser.add_argument("--verbose", "-v", action="count", default=0, help="increase verbosity")
    parser.add_argument("--pulse", type=int, default=2, help="pulse to show in the A-scope")
    parser.add_argument("-o", "--output", nargs="?", const="", default=None,
                        help="save figure to this file instead of showing it "
                             "(no name: data/xy_YYYYMMDD_hhmmss.png)")
    args = parser.parse_args()

    # Read the header
    with open(args.file, "rb") as f:
        num_channels = int(np.fromfile(f, dtype=np.int64, count=1)[0])
        prt_samps = int(np.fromfile(f, dtype=np.int64, count=1)[0])
        samples = np.fromfile(f, dtype=np.complex64)

    block = num_channels * prt_samps
    if samples.size % block:
        raise SystemExit(
            f"{args.file}: {samples.size} samples is not a whole number of "
            f"{num_channels} x {prt_samps} pulses; check --channels / --rate / --prt-samps"
        )
    data = samples.reshape(-1, num_channels, prt_samps)
    num_pulses = data.shape[0]
    print(f"{args.file}: {num_pulses} pulses x {num_channels} channels x {prt_samps} samples")

    if not 0 <= args.pulse < num_pulses:
        raise SystemExit(f"--pulse must be in [0, {num_pulses - 1}]")

    n = np.arange(prt_samps)
    power_db = 20 * np.log10(np.abs(data) + 1e-12)  # dB full scale (1.0 = 0 dBFS)
    phase_deg = np.degrees(np.angle(data))           # -180 to 180 deg

    # Pixels = inches x dpi, so 16 x 9 in at 100 dpi gives a 1600 x 900 canvas
    fig, axes = plt.subplots(4, num_channels, figsize=(16, 9), dpi=100,
                             squeeze=False, constrained_layout=True)
    for c in range(num_channels):
        x = data[args.pulse, c]

        # I/Q of one pulse
        ax = axes[0, c]
        ax.plot(n, x.real, label="I")
        ax.plot(n, x.imag, label="Q")
        ax.plot(n, np.abs(x), label="A")
        ax.set_title(f"Ch {c}: I/Q: Pulse {args.pulse}")
        ax.set_xlabel("Gate Index")
        ax.set_ylabel("Amplitude (FS)")
        ax.legend(loc="upper right", ncol=3, framealpha=0.5)
        ax.grid()

        # A-scope: power vs time of one pulse
        ax = axes[1, c]
        ax.plot(n, power_db[args.pulse, c])
        ax.set_title(f"Ch {c}: Power: Pulse {args.pulse}")
        ax.set_ylim(-100, 0)
        ax.set_xlabel("Gate Index")
        ax.set_ylabel("Power (dBFS)")
        ax.grid()

        # Pulse vs time image of the phase of all pulses. The phase wraps at
        # +/-180 deg, so use a cyclic colormap: both ends are the same color.
        ax = axes[2, c]
        im = ax.imshow(phase_deg[:, c], aspect="auto", origin="lower", cmap="twilight",
                       extent=[0, prt_samps - 1, -0.5, num_pulses - 0.5],
                       vmin=-180, vmax=180, interpolation='nearest')
        ax.set_title(f"Ch {c}: Phase: All pulses")
        ax.set_xlabel("Gate Index")
        ax.set_ylabel("Pulse")
        fig.colorbar(im, ax=ax, label="deg", ticks=np.arange(-180, 181, 90))

        # Pulse vs time image of all pulses
        ax = axes[3, c]
        im = ax.imshow(power_db[:, c], aspect="auto", origin="lower", cmap="viridis",
                       extent=[0, prt_samps - 1, -0.5, num_pulses - 0.5],
                       vmin=-100, vmax=0, interpolation='nearest')
        ax.set_title(f"Ch {c}: Power: All pulses")
        ax.set_xlabel("Gate Index")
        ax.set_ylabel("Pulse")
        fig.colorbar(im, ax=ax, label="dBFS")

    if args.output is not None:
        if not args.output:
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            args.output = f"data/xy_{stamp}.png"
        # Save at the figure dpi (100) and without cropping, so the PNG is 1600 x 900
        # whatever savefig.dpi or savefig.bbox the theme sets
        # (bbox_inches=None would fall back to the theme; the full figure box does not)
        fig.savefig(args.output, dpi="figure", bbox_inches=fig.bbox_inches)
        print(f"Saved {args.output}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
