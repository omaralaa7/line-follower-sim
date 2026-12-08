"""Line follower simulator: bang-bang vs PD steering on the same track (Threshold Tech).

Kinematic differential-drive robot, 5 IR sensors 15 mm apart, 80 mm ahead of the axle, 200 Hz loop.
Motor speed is proportional to the voltage the driver delivers (TT gear motor assumed ~0.11 m/s per volt,
i.e. ~0.66 m/s at 6 V, no load). Results come from this model, not from a real robot.
"""
import argparse, json, math
import numpy as np

DT = 1 / 200
WHEELBASE = 0.13
SENS_AHEAD = 0.08
SENS_X = np.array([-0.030, -0.015, 0.0, 0.015, 0.030])
LINE_HALF = 0.0095          # 19 mm electrical tape
K_V = 0.11                  # m/s per volt (assumption)


def track(n=4000):
    """Closed smooth track (polar curve) with wide sweeps and one tight bend."""
    phi = np.linspace(0, 2 * math.pi, n, endpoint=False)
    r = 0.62 + 0.22 * np.cos(2 * phi) + 0.10 * np.cos(3 * phi + 0.6)
    return np.stack([r * np.cos(phi) * 1.3, r * np.sin(phi)], 1)


TRACK = track()


def dist_to_track(p):
    d = np.hypot(TRACK[:, 0] - p[0], TRACK[:, 1] - p[1])
    i = int(np.argmin(d))
    return d[i], i


def sensors(x, y, th):
    c, s = math.cos(th), math.sin(th)
    out = []
    for sx in SENS_X:
        px = x + SENS_AHEAD * c - sx * s
        py = y + SENS_AHEAD * s + sx * c
        out.append(dist_to_track((px, py))[0] < LINE_HALF)
    return np.array(out)


def run(mode, speed, t_max=25.0, tau=0.12, kp=1.2, kd=0.08):
    """mode "bang" or "pd"; speed = top wheel speed in m/s."""
    x, y = TRACK[0]
    nx, ny = TRACK[5]
    th = math.atan2(ny - y, nx - x)
    vmax = speed
    last_e, e = 0.0, 0.0
    path, progress, lost_t = [], 0, None
    start_i = 0
    passed_half = False
    t = 0.0
    wl = wr = 0.0
    errs = []
    while t < t_max:
        on = sensors(x, y, th)
        if on.any():
            e = float(np.mean(SENS_X[on])) / 0.030          # -1 .. 1, + = line to the left
            lost_t = None
        else:
            e = math.copysign(1.0, last_e) if last_e else 1.0
            lost_t = t if lost_t is None else lost_t
            if t - lost_t > 0.4:
                return dict(mode=mode, speed=speed, done=False, t=round(t, 2), path=path)
        if mode == "bang":
            # classic sketch: line left -> stop left wheel, line right -> stop right wheel, centred -> both full
            if e > 0.2:
                vl, vr = 0.0, vmax
            elif e < -0.2:
                vl, vr = vmax, 0.0
            else:
                vl, vr = vmax, vmax
        else:
            u = kp * e + kd * (e - last_e) / DT
            base = vmax
            vl, vr = base * (1 - u), base * (1 + u)
            vl, vr = np.clip([vl, vr], 0, vmax)
        last_e = e
        wl += (vl - wl) * DT / tau          # gear motor + robot inertia: first-order lag
        wr += (vr - wr) * DT / tau
        errs.append(dist_to_track((x, y))[0])
        v = (wl + wr) / 2
        w = (wr - wl) / WHEELBASE
        th += w * DT
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        t += DT
        if int(t / DT) % 4 == 0:
            path.append((round(x, 4), round(y, 4)))
        _, i = dist_to_track((x, y))
        if i > len(TRACK) * 0.5:
            passed_half = True
        if passed_half and i < len(TRACK) * 0.03 and t > 1:
            return dict(mode=mode, speed=speed, done=True, t=round(t, 2), path=path, err_mm=round(1000 * float(np.mean(errs)), 1), err_max_mm=round(1000 * float(np.max(errs)), 1))
    return dict(mode=mode, speed=speed, done=False, t=round(t, 2), path=path)



def main():
    ap = argparse.ArgumentParser(description="Bang-bang vs PD line follower on one track")
    ap.add_argument("--speeds", type=float, nargs="+", default=[0.77, 1.43], help="top speeds in m/s")
    ap.add_argument("--kp", type=float, default=1.2)
    ap.add_argument("--kd", type=float, default=0.08)
    ap.add_argument("--lag", type=float, default=0.12, help="motor time constant in s")
    ap.add_argument("--png", default="laps.png")
    ap.add_argument("--json", default=None, help="also save paths as JSON")
    a = ap.parse_args()
    res = []
    print(f"{'mode':5} {'speed':>7} {'result':>8} {'max off line':>13}")
    for v in a.speeds:
        for mode in ("bang", "pd"):
            r = run(mode, v, tau=a.lag, kp=a.kp, kd=a.kd)
            res.append(r)
            out = f"{r['t']:.2f} s" if r["done"] else "LOST"
            off = f"{r['err_max_mm']:.0f} mm" if r["done"] else "-"
            print(f"{mode:5} {v:5.2f}m/s {out:>8} {off:>13}")
    if a.json:
        json.dump(dict(track=TRACK[::10].round(4).tolist(), runs=res), open(a.json, "w"))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(len(a.speeds), 2, figsize=(10, 4.2 * len(a.speeds)), squeeze=False)
    for k, r in enumerate(res):
        ax_ = ax[k // 2][k % 2]
        ax_.plot(TRACK[:, 0], TRACK[:, 1], color="0.75", lw=6)
        p = np.array(r["path"])
        ax_.plot(p[:, 0], p[:, 1], "r" if r["mode"] == "bang" else "b", lw=1.2)
        ax_.set_title(f"{r['mode'].upper()} at {r['speed']:.2f} m/s: " + (f"lap {r['t']:.2f} s" if r["done"] else "LOST the line"))
        ax_.set_aspect("equal"); ax_.axis("off")
    plt.tight_layout(); plt.savefig(a.png, dpi=90)
    print("saved", a.png)


if __name__ == "__main__":
    main()
