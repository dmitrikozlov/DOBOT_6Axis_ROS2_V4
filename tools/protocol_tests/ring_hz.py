#!/usr/bin/env python3
"""The frequency the arm rings at after each stop: the value for servo_shaper_hz.

Reads a session: the controller's feed as rec_ports.py records it
(<session>/ports/realtime.csv) and the flange camera's IMU (<session>/imu.csv,
from imu_record.py or the camera node's imu_csv), both on this computer's
monotonic clock. A stop is the end of a move that some
joint's target speed (above 1 deg/s) carried at least 0.5 deg; its ringing is
the acceleration 0.1-1.6 s after it, cut at the next move, and its frequency
the peak of that window's spectrum between 3 and 15 Hz. Record moves streamed
without the shaper (servo_shaper_hz 0), stopping where the arm works: the
frequency moves with the pose (5.9 Hz at the bench's survey poses, 7.0-8.1 Hz
at its approaches and home, 2026-12-07).

The suggestion is halfway between the lowest and the highest frequency of the
stops that ring at least a quarter as strongly as the strongest: a ZVD shaper
leaves under ~5 % of the ringing over +-15 % of its frequency.

    python3 ring_hz.py SESSION
"""
import argparse
import csv
import os

import numpy as np

from compare_lines import band_rms


def peak_hz(t, x, lo=3.0, hi=15.0):
    """The peak of the summed power spectrum of x (samples x axes) between lo and hi Hz."""
    dt = np.median(np.diff(t))
    grid = np.arange(t[0], t[-1], dt)
    x = np.stack([np.interp(grid, t, c) for c in x.T], 1)
    x = (x - x.mean(0)) * np.hanning(len(grid))[:, None]
    n = 16 * len(grid)   # zero-padded: the peak between the window's frequency bins
    f = np.fft.rfftfreq(n, dt)
    power = (np.abs(np.fft.rfft(x, n, axis=0)) ** 2).sum(1)
    band = (f >= lo) & (f <= hi)
    return f[band][np.argmax(power[band])]


def stops(t, q, qd):
    """(stop index, next move's start index or None) for each move."""
    moving = np.abs(qd).max(axis=1) > 1.0
    edges = np.flatnonzero(np.diff(moving.astype(int))) + 1
    starts = [i for i in edges if moving[i]]
    out = []
    for a in starts:
        later = [i for i in edges if i > a and not moving[i]]
        if later and np.abs(q[later[0]] - q[a]).max() >= 0.5:
            nxt = [i for i in starts if i > later[0]]
            out.append((later[0], nxt[0] if nxt else None))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('session')
    args = p.parse_args()
    imu_csv = os.path.join(args.session, 'imu.csv')

    rows = list(csv.DictReader(open(os.path.join(args.session, 'ports', 'realtime.csv'))))
    t = np.array([float(r['host_t']) for r in rows])
    q = np.array([[float(r['q_target_%d' % i]) for i in range(1, 7)] for r in rows])
    qd = np.array([[float(r['qd_target_%d' % i]) for i in range(1, 7)] for r in rows])
    header = open(imu_csv).readline().strip().split(',')
    imu = np.loadtxt(imu_csv, delimiter=',', skiprows=1, ndmin=2)
    it = imu[:, header.index('t_acc' if 't_acc' in header else 't')]
    acc = imu[:, [header.index(c) for c in ('ax', 'ay', 'az')]]

    found = []
    print('%8s  %-38s %7s %9s' % ('s', 'joints at the stop (deg)', 'Hz', 'm/s2 rms'))
    for b, nxt in stops(t, q, qd):
        end = min(t[b] + 1.6, t[nxt] if nxt is not None else np.inf)
        w = (it > t[b] + 0.1) & (it < end)
        if end - t[b] < 0.7 or w.sum() < 100:
            continue
        hz, rms = peak_hz(it[w], acc[w]), band_rms(it[w], acc[w], 3, 15)
        found.append((hz, rms))
        print('%8.1f  %-38s %7.2f %9.3f' % (t[b] - t[0], ' '.join('%.0f' % v for v in q[b]), hz, rms))
    if not found:
        raise SystemExit('No stop with 0.7 s of ringing in the IMU recording')
    hz, rms = np.array(found).T
    ring = hz[rms >= rms.max() / 4]
    print('%d of %d stops ring at least a quarter as strongly as the strongest, at %.2f-%.2f Hz: '
          'servo_shaper_hz %.1f' % (len(ring), len(hz), ring.min(), ring.max(),
                                    (ring.min() + ring.max()) / 2))


if __name__ == '__main__':
    main()
