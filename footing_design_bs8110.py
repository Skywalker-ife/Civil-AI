"""
RC isolated pad footing design to BS 8110-1:1997 (concentric column load).

Units: mm, N/mm2, kN, kNm, m for footing plan size, unless stated.

Steps:
  1. Size the base from the service load and allowable bearing pressure
  2. Net ultimate pressure from the ultimate column load
  3. Bending at the column face, steel per metre in each direction
  4. One-way shear at d from the column face
  5. Punching shear at 1.5d from the column face, and shear at the column face
  6. Trial thickness search (or check a thickness you supply)

NOT yet covered: moments or eccentric loads on the footing, combined or strap
footings, rafts, piles, anchorage and lap lengths, column starter bars,
settlement, and the soil bearing capacity itself (you supply the allowable
bearing pressure from your geotechnical report).

IMPORTANT: Preliminary design aid only. All results must be checked by a
licensed engineer before use on a real project.
"""

import math

CONCRETE_UNIT_WEIGHT = 25.0  # kN/m3


# ----------------------------------------------------------------------
# Section helpers (per metre width)
# ----------------------------------------------------------------------

def flexure_per_metre(M, d, fcu, fy):
    """BS 8110 cl 3.4.4, b = 1000 mm, singly reinforced. M in kNm/m."""
    K = M * 1e6 / (fcu * 1000 * d**2)
    if K > 0.156:
        return {"K": K, "As": None}
    z = min(d * (0.5 + math.sqrt(0.25 - K / 0.9)), 0.95 * d)
    return {"K": K, "As": M * 1e6 / (0.87 * fy * z)}


def min_steel(h, fy):
    """Minimum tension steel (mm2/m), BS 8110 Table 3.25."""
    return (0.24 if fy <= 250 else 0.13) / 100 * 1000 * h


def select_bars(As_req, d, dias=(12, 16, 20, 25)):
    """Bar diameter and spacing (multiple of 25 mm, <= min(3d, 750, 300))."""
    max_s = min(3 * d, 750, 300)
    fallback = None
    for dia in dias:
        area = math.pi * dia**2 / 4
        s = min(math.floor(1000 * area / As_req / 25) * 25, max_s)
        if s < 75:
            continue
        choice = {"dia": dia, "spacing": s, "As_prov": 1000 * area / s}
        if s >= 100:
            return choice
        fallback = choice
    return fallback


def vc_value(As_prov, d, fcu):
    """Design concrete shear stress (N/mm2), BS 8110 Table 3.8, per metre width."""
    rho = min(100 * As_prov / (1000 * d), 3.0)
    return (0.79 * rho ** (1 / 3) * max(400 / d, 1.0) ** 0.25 / 1.25
            * (min(fcu, 40.0) / 25) ** (1 / 3))


# ----------------------------------------------------------------------
# Plan size
# ----------------------------------------------------------------------

def _ceil_to(value, step):
    return math.ceil(value / step - 1e-9) * step


def plan_size(Ns, q_allow, self_weight_pct=10.0, aspect=1.0, step=0.05):
    """
    Plan dimensions B (short) and L (long) in m. Ns = service column load (kN),
    q_allow in kN/m2. Footing self-weight and backfill allowance as a % of Ns.
    """
    area = (1 + self_weight_pct / 100) * Ns / q_allow
    B = _ceil_to(math.sqrt(area / aspect), step)
    L = _ceil_to(aspect * B, step)
    while B * L < area:
        B += step
    return round(B, 3), round(L, 3)


# ----------------------------------------------------------------------
# Check one trial thickness
# ----------------------------------------------------------------------

def evaluate(h, B, L, Nu, cl, cb, fcu, fy, cover, bar_dia):
    """
    Full strength checks for thickness h (mm). B is the width (m) across the
    column dimension cb, L the length (m) along the column dimension cl.
    Bars parallel to L (design 'L') and parallel to B (design 'B').
    """
    pu = Nu / (B * L)                                   # kN/m2 net ultimate
    aL = (L * 1000 - cl) / 2 / 1000                      # projection along L (m)
    aB = (B * 1000 - cb) / 2 / 1000                      # projection along B (m)

    # Lower layer goes to the direction with the longer projection
    low = "L" if aL >= aB else "B"
    d = {"L": h - cover - bar_dia * (0.5 if low == "L" else 1.5),
         "B": h - cover - bar_dia * (0.5 if low == "B" else 1.5)}
    proj = {"L": aL, "B": aB}

    ev = {"h": h, "B": B, "L": L, "pu": pu, "aL": aL, "aB": aB,
          "lower": low, "dirs": {}, "failures": []}

    for key in ("L", "B"):
        a, dd = proj[key], d[key]
        M = pu * a**2 / 2                                # kNm per metre
        fl = flexure_per_metre(M, dd, fcu, fy)
        out = {"M": M, "d": dd, "K": fl["K"]}
        if fl["As"] is None:
            ev["failures"].append(f"Bars parallel to {key}: K > 0.156, section too thin.")
            ev["dirs"][key] = out
            continue
        As_req = max(fl["As"], min_steel(h, fy))
        bars = select_bars(As_req, dd)
        out.update(As_req=As_req, bars=bars)

        # One-way shear at d from the column face
        if a * 1000 > dd:
            V = pu * (a - dd / 1000)                     # kN per metre
            v = V / dd                                   # N/mm2
        else:
            V, v = 0.0, 0.0
        vc = vc_value(bars["As_prov"], dd, fcu)
        out.update(V=V, v=v, vc=vc)
        if v > vc:
            ev["failures"].append(
                f"One-way shear (bars parallel to {key}): v = {v:.3f} > vc = {vc:.3f}.")
        ev["dirs"][key] = out

    if ev["failures"] and any("K > 0.156" in f for f in ev["failures"]):
        ev["ok"] = False
        return ev

    # Punching shear at 1.5d, using average effective depth and steel
    dav = (d["L"] + d["B"]) / 2
    As_av = (ev["dirs"]["L"]["bars"]["As_prov"] + ev["dirs"]["B"]["bars"]["As_prov"]) / 2
    vc_p = vc_value(As_av, dav, fcu)
    cl_m, cb_m = cl / 1000, cb / 1000
    crit_L, crit_B = cl_m + 3 * dav / 1000, cb_m + 3 * dav / 1000
    ev["punching"] = {"d_avg": dav, "vc": vc_p}
    if crit_L >= L or crit_B >= B:
        ev["punching"].update(checked=False, v=0.0,
                              note="Critical perimeter reaches the footing edge; "
                                   "one-way shear governs.")
    else:
        Vp = Nu - pu * crit_L * crit_B
        u = 2 * (cl + cb) + 12 * dav
        vp = Vp * 1000 / (u * dav)
        ev["punching"].update(checked=True, V=Vp, u=u, v=vp)
        if vp > vc_p:
            ev["failures"].append(f"Punching shear: v = {vp:.3f} > vc = {vc_p:.3f}.")

    # Shear at the column face
    u0 = 2 * (cl + cb)
    v0 = Nu * 1000 / (u0 * dav)
    v_max = min(0.8 * math.sqrt(fcu), 5.0)
    ev["face"] = {"v": v0, "v_max": v_max}
    if v0 > v_max:
        ev["failures"].append(f"Shear at column face: v = {v0:.2f} > {v_max:.2f}.")

    ev["ok"] = not ev["failures"]
    return ev


# ----------------------------------------------------------------------
# Full design
# ----------------------------------------------------------------------

def design_footing(Gk, Qk, cl, cb, q_allow, fcu, fy, cover=50, bar_dia=16,
                   h=None, self_weight_pct=10.0, aspect=1.0):
    """
    Gk, Qk: characteristic dead and imposed column loads (kN).
    cl, cb: column dimensions (mm) along L and B. q_allow in kN/m2.
    h: footing thickness in mm. If None, the smallest thickness (multiple
    of 25 mm, 300 to 1500) that passes all checks is used.
    """
    Ns = Gk + Qk
    Nu = 1.4 * Gk + 1.6 * Qk
    B, L = plan_size(Ns, q_allow, self_weight_pct, aspect)

    for _ in range(40):                                  # grow plan size if needed
        if h is None:
            ev = None
            for trial in range(300, 1501, 25):
                ev = evaluate(trial, B, L, Nu, cl, cb, fcu, fy, cover, bar_dia)
                if ev["ok"]:
                    break
        else:
            ev = evaluate(h, B, L, Nu, cl, cb, fcu, fy, cover, bar_dia)

        weight = CONCRETE_UNIT_WEIGHT * B * L * ev["h"] / 1000
        q_act = (Ns + weight) / (B * L)
        if q_act <= q_allow:
            break
        B += 0.05
        L = max(L, _ceil_to(aspect * B, 0.05))

    ev.update(Gk=Gk, Qk=Qk, Ns=Ns, Nu=Nu, q_allow=q_allow, q_act=q_act,
              weight=weight, cl=cl, cb=cb, fcu=fcu, fy=fy)
    return ev


def print_report(r):
    print("=" * 58)
    print("RC PAD FOOTING DESIGN TO BS 8110")
    print("=" * 58)
    print(f"Column {r['cl']} x {r['cb']} mm   Gk = {r['Gk']:.0f} kN   Qk = {r['Qk']:.0f} kN")
    print(f"Service load = {r['Ns']:.0f} kN    Ultimate load = {r['Nu']:.0f} kN")
    print(f"fcu = {r['fcu']}  fy = {r['fy']}  Allowable bearing = {r['q_allow']:.0f} kN/m2")
    print(f"\nFooting: {r['L']:.2f} m (L) x {r['B']:.2f} m (B) x {r['h']:.0f} mm thick")
    print(f"Bearing pressure incl. self-weight = {r['q_act']:.1f} kN/m2 "
          f"-> {'OK' if r['q_act'] <= r['q_allow'] else 'EXCEEDS ALLOWABLE'}")
    print(f"Net ultimate pressure = {r['pu']:.1f} kN/m2")

    for key in ("L", "B"):
        dd = r["dirs"][key]
        print(f"\n--- Bars parallel to {key} "
              f"({'bottom layer' if r['lower'] == key else 'upper layer'}) ---")
        print(f"M = {dd['M']:.1f} kNm/m   d = {dd['d']:.0f} mm   K = {dd['K']:.4f}")
        if "bars" not in dd:
            print("FAIL: section too thin for flexure.")
            continue
        b = dd["bars"]
        width = r["B"] if key == "L" else r["L"]
        n = int((width * 1000 - 100) // b["spacing"]) + 1
        print(f"As required = {dd['As_req']:.0f} mm2/m  ->  T{b['dia']} @ {b['spacing']} mm c/c"
              f"  (about {n} bars across {width:.2f} m)")
        print(f"One-way shear: v = {dd['v']:.3f}  vc = {dd['vc']:.3f} N/mm2 "
              f"-> {'OK' if dd['v'] <= dd['vc'] else 'FAIL'}")

    if "punching" in r:
        p = r["punching"]
        print("\n--- Punching shear (1.5d from column face) ---")
        if p["checked"]:
            print(f"v = {p['v']:.3f}  vc = {p['vc']:.3f} N/mm2 "
                  f"-> {'OK' if p['v'] <= p['vc'] else 'FAIL'}")
        else:
            print(p["note"])
        print(f"Column face: v = {r['face']['v']:.2f}  max = {r['face']['v_max']:.2f} N/mm2")

    if not r["ok"]:
        print("\nFAILED CHECKS:")
        for f in r["failures"]:
            print(" -", f)
    print("\nPreliminary design only. Must be checked by a licensed engineer.")


# ----------------------------------------------------------------------
# Worked test examples
# ----------------------------------------------------------------------
if __name__ == "__main__":
    # --- Example 1: square pad, 300 x 300 column, Gk 600, Qk 400 ----------
    print("EXAMPLE 1: square pad footing")
    r1 = design_footing(Gk=600, Qk=400, cl=300, cb=300, q_allow=200,
                        fcu=30, fy=460, cover=50, bar_dia=16)
    print_report(r1)

    # Hand checks:
    #   Area = 1.1 x 1000 / 200 = 5.5 m2 -> B = 2.35 m (rounded up to 50 mm)
    #   Nu = 1.4 x 600 + 1.6 x 400 = 1480 kN, pu = 1480 / 2.35^2 = 268.0 kN/m2
    #   Projection a = (2.35 - 0.3)/2 = 1.025 m, M = 268.0 x 1.025^2 / 2 = 140.8 kNm/m
    assert r1["B"] == 2.35 and r1["L"] == 2.35
    assert abs(r1["Nu"] - 1480) < 1e-9
    assert abs(r1["pu"] - 268.0) < 0.1
    assert abs(r1["dirs"]["L"]["M"] - 140.8) < 0.2
    assert r1["ok"] and r1["q_act"] <= r1["q_allow"]

    # --- Example 2: rectangular pad, 400 x 250 column, L/B = 1.5 ---------
    print("\n\nEXAMPLE 2: rectangular pad footing")
    r2 = design_footing(Gk=450, Qk=250, cl=400, cb=250, q_allow=150,
                        fcu=30, fy=460, cover=50, bar_dia=16, aspect=1.5)
    print_report(r2)
    assert r2["ok"] and r2["L"] > r2["B"]

    print("\nAll checks passed.")
