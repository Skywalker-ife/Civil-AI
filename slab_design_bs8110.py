"""
RC slab design to BS 8110-1:1997 (per metre width, ultimate limit state).

Units: mm, N/mm2, kN, kNm unless stated.

Covers:
  - One-way slabs: simply supported, end span, interior span, cantilever
  - Two-way slabs: simply supported panel and interior panel (all edges
    continuous), using BS 8110 Tables 3.13 and 3.14
  - Flexure, minimum steel, bar and spacing selection
  - Shear check and span/depth deflection check

NOT yet covered: other edge conditions of Table 3.14 (corner, one or two
discontinuous edges), openings, point loads, flat slabs, ribbed slabs.

IMPORTANT: Preliminary design aid only. All results must be checked by a
licensed engineer before use on a real project.
"""

import math

CONCRETE_UNIT_WEIGHT = 25.0  # kN/m3

# ----------------------------------------------------------------------
# Loads
# ----------------------------------------------------------------------

def slab_loads(h, finishes, qk, gamma_g=1.4, gamma_q=1.6):
    """
    h in mm; finishes (screed, tiles, services, partitions allowance) and
    imposed load qk in kN/m2. Returns (gk, n) in kN/m2.
    """
    self_weight = CONCRETE_UNIT_WEIGHT * h / 1000
    gk = self_weight + finishes
    return gk, gamma_g * gk + gamma_q * qk


# ----------------------------------------------------------------------
# Core section design (per metre width)
# ----------------------------------------------------------------------

def flexure_per_metre(M, d, fcu, fy):
    """BS 8110 cl 3.4.4 for b = 1000 mm. M in kNm/m. Singly reinforced only."""
    b = 1000.0
    K = M * 1e6 / (fcu * b * d**2)
    if K > 0.156:
        return {"K": K, "z": None, "As": None,
                "note": "K > 0.156: section too shallow. Increase slab thickness."}
    z = min(d * (0.5 + math.sqrt(0.25 - K / 0.9)), 0.95 * d)
    As = M * 1e6 / (0.87 * fy * z)
    return {"K": K, "z": z, "As": As, "note": ""}


def min_steel(h, fy):
    """Minimum tension steel (mm2/m), BS 8110 Table 3.25."""
    pct = 0.24 if fy <= 250 else 0.13
    return pct / 100 * 1000 * h


def select_bars(As_req, d, dias=(10, 12, 16, 20)):
    """Choose bar diameter and spacing (multiple of 25 mm, <= min(3d, 750))."""
    max_s = min(3 * d, 750)
    fallback = None
    for dia in dias:
        area = math.pi * dia**2 / 4
        s = math.floor(1000 * area / As_req / 25) * 25
        s = min(s, max_s, 300)
        if s < 75:
            continue
        As_prov = 1000 * area / s
        choice = {"dia": dia, "spacing": s, "As_prov": As_prov}
        if s >= 125:
            return choice
        fallback = choice
    return fallback


def deflection_check(span, d, M, fy, As_req, As_prov, basic):
    """
    Span/effective depth check, BS 8110 cl 3.4.6 (tension steel only).
    basic: 20 simply supported, 26 continuous, 7 cantilever.
    """
    fs = 2 * fy * As_req / (3 * As_prov)
    mf = 0.55 + (477 - fs) / (120 * (0.9 + M * 1e6 / (1000 * d**2)))
    mf = min(mf, 2.0)
    allowable = basic * mf
    actual = span * 1000 / d
    return {"actual": actual, "allowable": allowable, "ok": actual <= allowable}


def shear_check(V, d, fcu, As_prov):
    """Slab shear: v = V/bd against vc (BS 8110 Table 3.8). V in kN/m."""
    v = V * 1000 / (1000 * d)
    rho = min(100 * As_prov / (1000 * d), 3.0)
    vc = (0.79 * rho ** (1 / 3) * max(400 / d, 1.0) ** 0.25 / 1.25
          * (min(fcu, 40.0) / 25) ** (1 / 3))
    return {"v": v, "vc": vc, "ok": v <= vc}


def design_strip(label, M, V, span, d, h, fcu, fy, basic):
    """Design one moment strip: steel, bars, shear and deflection."""
    flex = flexure_per_metre(M, d, fcu, fy)
    out = {"label": label, "M": M, "d": d, "flex": flex}
    if flex["As"] is None:
        out["error"] = flex["note"]
        return out
    As_req = max(flex["As"], min_steel(h, fy))
    bars = select_bars(As_req, d)
    out.update(As_req=As_req, bars=bars)
    if V is not None:
        out["shear"] = shear_check(V, d, fcu, bars["As_prov"])
    out["defl"] = deflection_check(span, d, M, fy, As_req, bars["As_prov"], basic)
    return out


# ----------------------------------------------------------------------
# One-way slab
# ----------------------------------------------------------------------

ONE_WAY = {
    # support: (sagging coeff, hogging coeff, shear coeff, basic span/d)
    "simple":        (0.125, 0.0,   0.5, 20),
    "end_span":      (0.086, 0.086, 0.6, 26),
    "interior_span": (0.063, 0.063, 0.5, 26),
    "cantilever":    (0.0,   0.5,   1.0, 7),
}


def design_one_way(span, finishes, qk, h, cover, fcu, fy,
                   support="simple", assumed_dia=10):
    """
    One-way slab per metre width. span in m, loads in kN/m2.
    Moments use M = coefficient * n * L^2 (shear = coefficient * n * L).
    """
    gk, n = slab_loads(h, finishes, qk)
    d = h - cover - assumed_dia / 2
    sag_c, hog_c, v_c, basic = ONE_WAY[support]
    F = n * span
    V = v_c * F
    result = {"type": "one-way", "support": support, "gk": gk, "n": n,
              "d": d, "strips": []}
    if sag_c:
        result["strips"].append(design_strip(
            "Sagging (bottom steel, main span)", sag_c * F * span, V, span, d,
            h, fcu, fy, basic))
    if hog_c:
        result["strips"].append(design_strip(
            "Hogging (top steel)", hog_c * F * span, None, span, d,
            h, fcu, fy, basic))
    # Distribution (secondary) steel: minimum steel
    As_dist = min_steel(h, fy)
    result["distribution"] = {"As": As_dist,
                              "bars": select_bars(As_dist, d - assumed_dia)}
    return result


# ----------------------------------------------------------------------
# Two-way slab (BS 8110 Tables 3.13 and 3.14)
# ----------------------------------------------------------------------

# ly/lx, alpha_sx, alpha_sy  (simply supported, Table 3.13)
TWO_WAY_SIMPLE = [
    (1.0, 0.062, 0.062), (1.1, 0.074, 0.061), (1.2, 0.084, 0.059),
    (1.3, 0.093, 0.055), (1.4, 0.099, 0.051), (1.5, 0.104, 0.046),
    (1.75, 0.113, 0.037), (2.0, 0.118, 0.029),
]

# ly/lx, beta_sx, beta_sy, alpha_sx, alpha_sy  (interior panel, Table 3.14)
TWO_WAY_INTERIOR = [
    (1.0, 0.031, 0.032, 0.024, 0.024), (1.1, 0.037, 0.032, 0.028, 0.024),
    (1.2, 0.042, 0.032, 0.032, 0.024), (1.3, 0.046, 0.032, 0.036, 0.024),
    (1.4, 0.050, 0.032, 0.039, 0.024), (1.5, 0.053, 0.032, 0.041, 0.024),
    (1.75, 0.059, 0.032, 0.045, 0.024), (2.0, 0.063, 0.032, 0.049, 0.024),
]


def _interpolate(table, ratio):
    """Linear interpolation of a coefficient table on ly/lx."""
    if ratio <= table[0][0]:
        return table[0][1:]
    for lo, hi in zip(table, table[1:]):
        if ratio <= hi[0]:
            t = (ratio - lo[0]) / (hi[0] - lo[0])
            return tuple(a + t * (b - a) for a, b in zip(lo[1:], hi[1:]))
    return table[-1][1:]


def design_two_way(lx, ly, finishes, qk, h, cover, fcu, fy,
                   panel="simple", assumed_dia=10):
    """
    Two-way slab per metre width. lx = shorter span, ly = longer span (m).
    panel: "simple" (four edges simply supported) or
           "interior" (all four edges continuous).
    """
    if ly < lx:
        raise ValueError("ly must be the longer span; swap lx and ly.")
    ratio = ly / lx
    if ratio > 2.0:
        raise ValueError("ly/lx > 2: design as a one-way slab spanning lx.")

    gk, n = slab_loads(h, finishes, qk)
    dx = h - cover - assumed_dia / 2          # short-span bars (outer layer)
    dy = dx - assumed_dia                     # long-span bars (inner layer)
    base = n * lx**2
    V = 0.5 * n * lx                          # conservative edge shear

    result = {"type": "two-way", "panel": panel, "ratio": ratio, "gk": gk,
              "n": n, "dx": dx, "dy": dy, "strips": []}

    if panel == "simple":
        asx, asy = _interpolate(TWO_WAY_SIMPLE, ratio)
        basic = 20
        result["strips"] += [
            design_strip("Short span sagging (bottom, x-direction)",
                         asx * base, V, lx, dx, h, fcu, fy, basic),
            design_strip("Long span sagging (bottom, y-direction)",
                         asy * base, None, lx, dy, h, fcu, fy, basic)]
    elif panel == "interior":
        bsx, bsy, asx, asy = _interpolate(TWO_WAY_INTERIOR, ratio)
        basic = 26
        result["strips"] += [
            design_strip("Short span sagging (bottom, x-direction)",
                         asx * base, V, lx, dx, h, fcu, fy, basic),
            design_strip("Long span sagging (bottom, y-direction)",
                         asy * base, None, lx, dy, h, fcu, fy, basic),
            design_strip("Short span hogging (top, over supports)",
                         bsx * base, None, lx, dx, h, fcu, fy, basic),
            design_strip("Long span hogging (top, over supports)",
                         bsy * base, None, lx, dy, h, fcu, fy, basic)]
    else:
        raise ValueError("panel must be 'simple' or 'interior'")
    return result


# ----------------------------------------------------------------------
# Report
# ----------------------------------------------------------------------

def print_report(r, inputs):
    print("=" * 58)
    print(f"RC SLAB DESIGN TO BS 8110  ({r['type']}, "
          f"{r.get('support', r.get('panel'))})")
    print("=" * 58)
    print("Inputs:", inputs)
    print(f"\nDead load gk = {r['gk']:.2f} kN/m2 (incl. self-weight)")
    print(f"Ultimate load n = {r['n']:.2f} kN/m2")
    if r["type"] == "two-way":
        print(f"ly/lx = {r['ratio']:.2f}   dx = {r['dx']:.0f} mm   dy = {r['dy']:.0f} mm")
    else:
        print(f"Effective depth d = {r['d']:.0f} mm")

    for s in r["strips"]:
        print(f"\n--- {s['label']} ---")
        print(f"M = {s['M']:.2f} kNm/m   d = {s['d']:.0f} mm   K = {s['flex']['K']:.4f}")
        if "error" in s:
            print("FAIL:", s["error"])
            continue
        b = s["bars"]
        print(f"As required = {s['As_req']:.0f} mm2/m  ->  T{b['dia']} @ {b['spacing']} mm c/c"
              f"  (As = {b['As_prov']:.0f} mm2/m)")
        if "shear" in s:
            sh = s["shear"]
            print(f"Shear: v = {sh['v']:.3f}  vc = {sh['vc']:.3f} N/mm2  "
                  f"-> {'OK' if sh['ok'] else 'FAIL, increase thickness'}")
        df = s["defl"]
        print(f"Deflection: span/d = {df['actual']:.1f}  allowable = {df['allowable']:.1f}"
              f"  -> {'OK' if df['ok'] else 'FAIL, increase thickness'}")

    if "distribution" in r:
        d = r["distribution"]
        b = d["bars"]
        print("\n--- Distribution steel (minimum) ---")
        print(f"As = {d['As']:.0f} mm2/m  ->  T{b['dia']} @ {b['spacing']} mm c/c")

    print("\nPreliminary design only. Must be checked by a licensed engineer.")


# ----------------------------------------------------------------------
# Worked test examples
# ----------------------------------------------------------------------
if __name__ == "__main__":
    # Example 1: one-way simply supported slab, 4 m span
    in1 = dict(span=4.0, finishes=1.5, qk=2.0, h=175, cover=20,
               fcu=30, fy=460, support="simple")
    r1 = design_one_way(**in1)
    print_report(r1, in1)

    # Hand checks: gk = 0.175*25 + 1.5 = 5.875, n = 1.4*5.875 + 1.6*2 = 11.425
    # M = n L^2 / 8 = 22.85 kNm/m, d = 175 - 20 - 5 = 150
    assert abs(r1["n"] - 11.425) < 1e-9
    assert abs(r1["strips"][0]["M"] - 22.85) < 1e-6
    assert abs(r1["d"] - 150) < 1e-9
    assert abs(r1["strips"][0]["flex"]["K"] - 0.0339) < 0.0005
    assert 395 < r1["strips"][0]["As_req"] < 410

    print("\n\n")

    # Example 2: two-way simply supported panel, 4 m x 5 m (ly/lx = 1.25)
    in2 = dict(lx=4.0, ly=5.0, finishes=1.5, qk=2.0, h=175, cover=20,
               fcu=30, fy=460, panel="simple")
    r2 = design_two_way(**in2)
    print_report(r2, in2)

    # Hand checks: alpha_sx = (0.084 + 0.093)/2 = 0.0885, alpha_sy = 0.057
    # Mx = 0.0885 * 11.425 * 16 = 16.18 kNm/m, My = 0.057 * 11.425 * 16 = 10.42
    assert abs(r2["strips"][0]["M"] - 16.178) < 0.01
    assert abs(r2["strips"][1]["M"] - 10.42) < 0.01

    print("\nAll checks passed.")
