#!/usr/bin/env python3
"""Conformance and timing check for an MBP v1 device (the real Nano or mbp_fake_arduino.py).

    python3 mbp_check.py /dev/mosh_b_arduino --seconds 600 --cpr 1440 --csv soak.csv     # R2 exit check
    python3 mbp_check.py /tmp/mosh_b_fake --seconds 20

WARNING: unless --still is given, it commands the wheels (a slow profile up to --max-rad rad/s).
Put the robot on blocks first.

What it does:
  1. Handshake: sends $H every 250 ms until $I arrives (over USB the Nano reboots when the port opens;
     over the Raspberry Pi's UART it does not, and answers at once).
  2. Stream: for --seconds, sends $M at --cmd-hz with a slow speed profile and records every line.
  3. Watchdog: commands 1 rad/s, stops sending, and times how long until the stream shows the stop.
  4. Prints a verdict table against the R2 exit criteria; optionally writes every $S line to CSV.
"""
import argparse
import csv
import math
import os
import statistics
import sys
import time

import serial  # pyserial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mbp_common as mbp  # noqa: E402


class Link:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0)
        self.asm = mbp.LineAssembler()
        self.cmd_seq = 0
        self.stats = {k: 0 for k in ['lines', 's_ok', 'other_ok', 'non_mbp', 'too_long'] + mbp.ERRORS}

    def send(self, type_, *fields):
        self.ser.write(mbp.encode(type_, *fields).encode())

    def send_m(self, wl, wr):
        self.cmd_seq = (self.cmd_seq + 1) % 65536
        self.send('M', self.cmd_seq, int(round(wl * 1000)), int(round(wr * 1000)))
        return self.cmd_seq

    def poll(self):
        """Returns [(host_time, msg or None, error, raw)] for every complete line received."""
        out = []
        data = self.ser.read(4096)
        if not data:
            return out
        t = time.monotonic()
        for raw in self.asm.feed(data):
            self.stats['lines'] += 1
            if raw is None:
                self.stats['too_long'] += 1
                out.append((t, None, 'too_long', ''))
                continue
            msg, err = mbp.parse(raw)
            if err == 'no_start':
                self.stats['non_mbp'] += 1          # legacy/debug text: allowed, ignored
            elif err:
                self.stats[err] += 1
            elif msg['type'] == 'S':
                self.stats['s_ok'] += 1
            else:
                self.stats['other_ok'] += 1
            out.append((t, msg, err, raw))
        return out


def pct(xs, p):
    if not xs:
        return float('nan')
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=30)
    ap.add_argument('--rate', type=float, default=50, help='expected $S rate, Hz')
    ap.add_argument('--cpr', type=int, nargs='+', help='expected CPR: one value for both wheels, or LEFT RIGHT')
    ap.add_argument('--cmd-hz', type=float, default=25, help='how often to send $M')
    ap.add_argument('--max-rad', type=float, default=3.0, help='peak wheel speed of the test profile, rad/s')
    ap.add_argument('--still', action='store_true', help='send zero speeds only (wheels on the floor, no motion)')
    ap.add_argument('--watchdog-limit-ms', type=float, default=360)
    ap.add_argument('--csv', help='write every $S line here')
    a = ap.parse_args()

    link = Link(a.port, a.baud)
    results = []                                     # (check, value, limit, pass)

    def check(name, value, limit, ok):
        results.append((name, value, limit, 'PASS' if ok else 'FAIL'))

    # ---- 1. handshake
    t0 = time.monotonic()
    info = None
    next_h = t0
    while time.monotonic() - t0 < 4.0 and info is None:
        if time.monotonic() >= next_h:
            link.send('H')
            next_h += 0.25
        for _, msg, err, _ in link.poll():
            if msg and msg['type'] == 'I':
                info = msg
        time.sleep(0.005)
    hs_ms = (time.monotonic() - t0) * 1000
    if info is None:
        print('No $I reply within 4 s. Is it the right port and baud, and is the MBP firmware flashed?')
        print('Lines seen:', link.stats)
        return 2
    print(f'$I: proto {info["proto"]}, cpr {info["cpr_l"]}/{info["cpr_r"]}, pid_rate {info["pid_rate"]} Hz '
          f'(handshake {hs_ms:.0f} ms)')
    check('proto version', info['proto'], f'= {mbp.PROTO_VERSION}', info['proto'] == mbp.PROTO_VERSION)
    check('pid_rate in $I', info['pid_rate'], f'= {a.rate:g}', abs(info['pid_rate'] - a.rate) < 1e-9)
    if a.cpr:
        want = (a.cpr[0], a.cpr[-1])
        got = (info['cpr_l'], info['cpr_r'])
        check('CPR in $I', f'{got[0]}/{got[1]}', f'= {want[0]}/{want[1]}', got == want)

    # ---- 2. stream
    rows, host_dt, fw_dt, gaps, lat = [], [], [], 0, []
    sent = {}                                        # cmd seq -> host send time
    prev = None
    rxerr_frames = 0
    t_start = time.monotonic()
    next_cmd = t_start
    cmd = (0.0, 0.0)
    while time.monotonic() - t_start < a.seconds:
        now = time.monotonic()
        if now >= next_cmd:
            el = now - t_start
            if a.still:
                cmd = (0.0, 0.0)
            else:                                    # slow trapezoid-ish profile, opposite signs half the time
                s = a.max_rad * math.sin(2 * math.pi * el / 10.0)
                cmd = (s, s if (el // 10) % 2 == 0 else -s)
            sent[link.send_m(*cmd)] = now
            next_cmd += 1 / a.cmd_hz
        for t, msg, err, raw in link.poll():
            if not msg or msg['type'] != 'S':
                continue
            if prev:
                host_dt.append((t - prev[0]) * 1000)
                fw_dt.append(mbp.dt_us(prev[1]['t_us'], msg['t_us']) / 1000)
                gaps += mbp.seq_gap(prev[1]['seq'], msg['seq'])
            if msg['ack'] in sent:
                lat.append((t - sent.pop(msg['ack'])) * 1000)
            if msg['flags'] & mbp.F_RXERR:
                rxerr_frames += 1
            rows.append([f'{t - t_start:.4f}', msg['seq'], msg['t_us'], msg['enc_l'], msg['enc_r'], msg['vel_l'],
                         msg['vel_r'], msg['ack'], msg['flags'], f'{cmd[0]:.3f}', f'{cmd[1]:.3f}'])
            prev = (t, msg)
        time.sleep(0.001)
    dur = time.monotonic() - t_start
    n = link.stats['s_ok']
    rate = n / dur if dur else 0
    check('$S rate (Hz)', f'{rate:.2f}', f'{a.rate:g} +- 1', abs(rate - a.rate) <= 1)
    check('firmware frame period p99 (ms)', f'{pct(fw_dt, 99):.2f}', f'<= {1000 / a.rate * 1.1:.1f}',
          pct(fw_dt, 99) <= 1000 / a.rate * 1.1)
    longest = max(host_dt) if host_dt else float('inf')
    check('longest silence seen by the host (ms)', f'{longest:.0f}', '<= 100', longest <= 100)
    check('seq gaps (lines lost)', gaps, '= 0', gaps == 0)
    bad = sum(link.stats[e] for e in mbp.ERRORS if e != 'no_start')
    check('bad lines (checksum, format, length)', bad, '= 0', bad == 0)
    check('frames with RXERR (host commands rejected)', rxerr_frames, '= 0', rxerr_frames == 0)
    check('command latency p95 (ms), $M sent -> ack seen', f'{pct(lat, 95):.1f}', '<= 60', pct(lat, 95) <= 60)

    # ---- 3. watchdog
    link.send_m(1.0, 1.0)
    t_cmd = time.monotonic()
    wd_ms = None
    while time.monotonic() - t_cmd < 2.0 and wd_ms is None:
        for t, msg, err, raw in link.poll():
            if msg and msg['type'] == 'S' and msg['flags'] & mbp.F_WATCHDOG:
                wd_ms = (t - t_cmd) * 1000
        time.sleep(0.002)
    check('watchdog stop after last $M (ms)', 'never' if wd_ms is None else f'{wd_ms:.0f}',
          f'<= {a.watchdog_limit_ms:g}', wd_ms is not None and wd_ms <= a.watchdog_limit_ms)
    link.send_m(0.0, 0.0)
    link.send('X')

    # ---- report
    print(f'\n{n} $S lines in {dur:.1f} s.  Host inter-arrival ms: p50 {pct(host_dt, 50):.1f}, p99 {pct(host_dt, 99):.1f}, '
          f'max {max(host_dt) if host_dt else float("nan"):.1f}.  Firmware frame ms: mean '
          f'{statistics.fmean(fw_dt) if fw_dt else float("nan"):.2f}.')
    print('Line counts:', {k: v for k, v in link.stats.items() if v})
    w = max(len(r[0]) for r in results)
    print()
    for name, value, limit, verdict in results:
        print(f'  {name:<{w}}  {str(value):>10}  {limit:<14} {verdict}')
    ok = all(r[3] == 'PASS' for r in results)
    print(f'\nOVERALL: {"PASS" if ok else "FAIL"}')
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['host_s', 'seq', 't_us', 'enc_l', 'enc_r', 'vel_l_mrad', 'vel_r_mrad', 'ack', 'flags',
                         'cmd_l_rad', 'cmd_r_rad'])
            wr.writerows(rows)
        print(f'Wrote {len(rows)} rows to {a.csv}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
