"""
RC column design to BS 8110-1:1997 (rectangular, short columns, ultimate limit state).

Units: mm, N/mm2, kN, kNm unless stated.

Covers:
  - Slenderness classification (effective length, braced or unbraced)
  - Minimum eccentricity
  - Axial load only: BS 8110 equations 38 and 39
  - Uniaxial bending: strain compatibility (replaces the Part 3 design charts)
  - Biaxial bending: BS 8110 clause 3.8.4.5 (Table 3.22 beta)
  - Longitudinal bar selection and link (tie) details

NOT yet covered: slender columns (additional moments), circular columns,
columns with bars on all four faces in the bending analysis.

IMPORTANT: Preliminary design aid only. All results must be checked by a
licensed engineer before use on a real project.
"""

import math

ES = 200000.0        # N/mm2, steel modulus
ECU = 0.0035         # ultimate concrete strain


# ----------------------------------------------------------------------
# Slenderness (BS 8110 cl 3.8.1, Table 3.19)
# ----------------------------------------------------------------------

# End condition 1 = fixed into a deep beam/foundation, 2 = connected to shallower
# beams, 3 = nominal restraint only. Values are the effective length factor beta.
BETA_BRACED = {(1, 1): 0.75, (1, 2): 0.80, (1, 3): 0.90,
               (2, 2): 0.85, (2, 3): 0.95, (3, 3): 1.00}
BETA_UNBRACED = {(1, 1): 1.2, (1, 2): 1.3, (1, 3): 1.6,
                 (2, 2): 1.5, (2, 3): 1.8}


def classify_slenderness(l0, b, h, end_top, end_bottom, braced=True):
    """
    l0: clear height between restraints (m). Returns dict with effective
    length, slenderness ratios and whether the column is short.
    """
    key = tuple(sorted((end_top, end_bottom)))
    table = BETA_BRACED if braced else BETA_UNBRACED
    if key not in table:
        raise ValueError(f"End condition pair {key} not available for this case.")
    le = table[key] * l0 * 1000          # mm
    limit = 15 if braced else 10
    ratio_h = le / h
    ratio_b = le / b
    return {"le": le, "le_over_h": ratio_h, "le_over_b": ratio_b,
            "limit": limit, "short": ratio_h < limit and ratio_b < limit}


def minimum_moment(N, dim):
    """Minimum eccentricity e = 0.05 x dimension, max 20 mm (cl 3.8.2.4)."""
    e_min = min(0.05 * dim, 20.0)
    return N * e_min / 1000.0   # kNm


# ----------------------------------------------------------------------
# Axial load only (equations 38 and 39)
# ----------------------------------------------------------------------

def axial_design(N, b, h, fcu, fy, symmetric_beams=False):
    """
    Short braced column, axial load only. N in kN.
    Eq 38: N = 0.4 fcu Ac + 0.75 fy Asc  (e < 0.05 h)
    Eq 39: N = 0.35 fcu Ac + 0.67 fy Asc (approximately symmetrical beams)
    """
    Ac = b * h
    if symmetric_beams:
        a, c, label = 0.35, 0.67, "Eq 39"
    else:
        a, c, label = 0.40, 0.75, "Eq 38"
    Asc = (N * 1000 - a * fcu * Ac) / (c * fy)
    As_min = 0.004 * Ac
    As_max = 0.06 * Ac
    notes = []
    if Asc < As_min:
        notes.append("Concrete alone carries the load. Minimum steel (0.4%) governs.")
    if Asc > As_max:
        notes.append("Steel exceeds 6%. Increase the section or concrete grade.")
    return {"equation": label, "As_calc": Asc, "As_req": max(Asc, As_min),
            "As_min": As_min, "As_max": As_max, "notes": notes,
            "fits": Asc <= As_max}


# ----------------------------------------------------------------------
# Strain compatibility (uniaxial bending)
# ----------------------------------------------------------------------

def _strain(y, x, h):
    """
    Compressive strain at depth y from the compressed face, neutral axis at x.
    For x > h the 0.0035 limit is replaced by a pivot of 0.002 at 3h/7
    (continuous at x = h). Positive = compression.
    """
    if x <= h:
        return ECU * (x - y) / x
    return 0.002 * (x - y) / (x - 3 * h / 7)


def _stress(eps, fy):
    return max(-0.87 * fy, min(0.87 * fy, ES * eps))


def _forces(x, b, h, d_p, As_face, fcu, fy):
    """Concrete force, steel forces (kN, compression +) for neutral axis x."""
    a = min(0.9 * x, h)
    Cc = 0.45 * fcu * b * a / 1000
    F1 = As_face * _stress(_strain(d_p, x, h), fy) / 1000          # near face
    F2 = As_face * _stress(_strain(h - d_p, x, h), fy) / 1000      # far face
    return Cc, F1, F2, a


def moment_capacity(N, b, h, d_p, As_total, fcu, fy):
    """
    Moment capacity (kNm) about the centroid at axial load N (kN), with
    As_total split equally between the two faces perpendicular to bending.
    Returns None if N exceeds the section's axial capacity.
    """
    As_face = As_total / 2

    def axial(x):
        Cc, F1, F2, _ = _forces(x, b, h, d_p, As_face, fcu, fy)
        return Cc + F1 + F2

    lo, hi = 1e-3, 20 * h
    if N > axial(hi) or N < axial(lo):
        return None
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        if axial(mid) < N:
            lo = mid
        else:
            hi = mid
    x = 0.5 * (lo + hi)
    Cc, F1, F2, a = _forces(x, b, h, d_p, As_face, fcu, fy)
    M = Cc * (h / 2 - a / 2) + (F1 - F2) * (h / 2 - d_p)
    return M / 1000


def bending_design(N, M, b, h, d_p, fcu, fy):
    """
    Find total steel As so capacity >= (N, M). Searches 0.4% to 6% of bh.
    M in kNm about the axis that makes h the depth.
    """
    As_min, As_max = 0.004 * b * h, 0.06 * b * h
    cap_max = moment_capacity(N, b, h, d_p, As_max, fcu, fy)
    if cap_max is None or cap_max < M:
        return {"error": "Section inadequate even with 6% steel. Increase size or fcu."}
    cap_min = moment_capacity(N, b, h, d_p, As_min, fcu, fy)
    if cap_min is not None and cap_min >= M:
        return {"As_calc": As_min, "As_req": As_min, "As_min": As_min,
                "As_max": As_max, "capacity": cap_min}
    lo, hi = As_min, As_max
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        cap = moment_capacity(N, b, h, d_p, mid, fcu, fy)
        if cap is not None and cap >= M:
            hi = mid
        else:
            lo = mid
    return {"As_calc": hi, "As_req": hi, "As_min": As_min, "As_max": As_max,
            "capacity": moment_capacity(N, b, h, d_p, hi, fcu, fy)}


# Table 3.22: beta against N / (b h fcu)
_BETA_TABLE = [(0.0, 1.00), (0.1, 0.88), (0.2, 0.77), (0.3, 0.65),
               (0.4, 0.53), (0.5, 0.42), (0.6, 0.30)]


def biaxial_beta(N, b, h, fcu):
    r = N * 1000 / (b * h * fcu)
    if r >= 0.6:
        return 0.30
    for (r0, b0), (r1, b1) in zip(_BETA_TABLE, _BETA_TABLE[1:]):
        if r <= r1:
            return b0 + (b1 - b0) * (r - r0) / (r1 - r0)
    return 0.30


def biaxial_equivalent(N, Mx, My, b, h, d_p, fcu):
    """
    BS 8110 cl 3.8.4.5. Mx acts about the x-x axis (h is the depth),
    My about y-y (b is the depth). Returns the single-axis design moment
    and which axis governs.
    """
    hp, bp = h - d_p, b - d_p
    beta = biaxial_beta(N, b, h, fcu)
    if Mx / hp >= My / bp:
        return {"axis": "x", "M": Mx + beta * (hp / bp) * My, "beta": beta}
    return {"axis": "y", "M": My + beta * (bp / hp) * Mx, "beta": beta}


# ----------------------------------------------------------------------
# Bars and links
# ----------------------------------------------------------------------

def select_bars(As_req, depth_dim, width_dim, cover, link_dia,
                diameters=(16, 20, 25, 32)):
    """
    Bars placed on the two faces perpendicular to bending: n_face per face,
    in a single layer across width_dim. Steel on the side faces is extra
    and is not counted.
    """
    clear = width_dim - 2 * (cover + link_dia)
    best = None
    for dia in diameters:
        area = math.pi * dia**2 / 4
        n_face = max(2, math.ceil(As_req / (2 * area)))
        gap = max(dia, 25)
        if n_face * dia + (n_face - 1) * gap > clear:
            continue
        total = 2 * n_face * area
        if best is None or 2 * n_face < best["n"] or (
                2 * n_face == best["n"] and total < best["As_prov"]):
            best = {"n": 2 * n_face, "n_face": n_face, "dia": dia, "As_prov": total}
    return best


def link_details(bar_dia):
    """Link diameter >= max(6, bar/4); spacing <= 12 x smallest bar (cl 3.12.7)."""
    dia = max(6, math.ceil(bar_dia / 4 / 2) * 2)
    return {"dia": dia, "spacing": math.floor(12 * bar_dia / 25) * 25}


# ----------------------------------------------------------------------
# Full column design
# ----------------------------------------------------------------------

def design_column(N, Mx, My, b, h, fcu, fy, cover=30, link_dia=8,
                  assumed_bar_dia=20, l0=None, end_top=None, end_bottom=None,
                  braced=True, symmetric_beams=False):
    """
    N in kN; Mx about x-x (h is the depth), My about y-y (b is the depth),
    both kNm at the column ends/critical section (before minimum eccentricity).
    If l0, end_top, end_bottom are given, slenderness is checked first.
    """
    result = {"inputs": dict(N=N, Mx=Mx, My=My, b=b, h=h, fcu=fcu, fy=fy)}
    d_p = cover + link_dia + assumed_bar_dia / 2

    if l0 is not None:
        sl = classify_slenderness(l0, b, h, end_top, end_bottom, braced)
        result["slenderness"] = sl
        if not sl["short"]:
            result["error"] = ("Column is SLENDER. Additional moments are not "
                               "implemented. Increase the section or reduce the height.")
            return result

    # Minimum eccentricity in each direction
    Mx_d = max(abs(Mx), minimum_moment(N, h))
    My_d = max(abs(My), minimum_moment(N, b))
    result["Mx_design"], result["My_design"] = Mx_d, My_d

    nearly_axial = (abs(Mx) <= minimum_moment(N, h)
                    and abs(My) <= minimum_moment(N, b))

    if nearly_axial:
        ax = axial_design(N, b, h, fcu, fy, symmetric_beams)
        result["method"] = f"Axial ({ax['equation']})"
        result["design"] = ax
        As_req = ax["As_req"]
        if not ax["fits"]:
            result["error"] = ax["notes"][-1]
            return result
        depth_dim, width_dim = h, b
    else:
        if Mx_d > 0 and My_d > 0 and Mx > 0 and My > 0:
            bi = biaxial_equivalent(N, Mx_d, My_d, b, h, d_p, fcu)
            result["biaxial"] = bi
            if bi["axis"] == "x":
                bb, hh, M_eq = b, h, bi["M"]
            else:
                bb, hh, M_eq = h, b, bi["M"]
            result["method"] = f"Biaxial bending (axis {bi['axis']} governs)"
        elif Mx_d >= My_d:
            bb, hh, M_eq = b, h, Mx_d
            result["method"] = "Uniaxial bending about x-x"
        else:
            bb, hh, M_eq = h, b, My_d
            result["method"] = "Uniaxial bending about y-y"
        des = bending_design(N, M_eq, bb, hh, d_p, fcu, fy)
        result["design"] = des
        if "error" in des:
            result["error"] = des["error"]
            return result
        As_req = des["As_req"]
        depth_dim, width_dim = hh, bb

    result["As_req"] = As_req
    result["bars"] = select_bars(As_req, depth_dim, width_dim, cover, link_dia)
    if result["bars"] is None:
        result["error"] = "Bars do not fit in one layer. Increase the section width."
        return result
    result["links"] = link_details(result["bars"]["dia"])
    result["steel_pct"] = 100 * result["bars"]["As_prov"] / (b * h)
    return result


def print_report(r):
    print("=" * 58)
    print("RC COLUMN DESIGN TO BS 8110")
    print("=" * 58)
    print("Inputs:", r["inputs"])
    if "slenderness" in r:
        s = r["slenderness"]
        print(f"\nEffective length = {s['le']:.0f} mm   le/h = {s['le_over_h']:.1f}"
              f"   le/b = {s['le_over_b']:.1f}   limit = {s['limit']}")
        print("Short column." if s["short"] else "SLENDER column.")
    if "Mx_design" in r:
        print(f"\nDesign moments (incl. minimum eccentricity): "
              f"Mx = {r['Mx_design']:.1f} kNm, My = {r['My_design']:.1f} kNm")
    if "method" in r:
        print("Method:", r["method"])
    if "biaxial" in r:
        bi = r["biaxial"]
        print(f"Biaxial: beta = {bi['beta']:.2f}, equivalent moment = {bi['M']:.1f} kNm")
    if "error" in r:
        print("\nFAIL:", r["error"])
        return
    print(f"\nAs required = {r['As_req']:.0f} mm2")
    b = r["bars"]
    print(f"Provide {b['n']}T{b['dia']}  (As = {b['As_prov']:.0f} mm2, "
          f"{r['steel_pct']:.2f}% of bh)")
    print(f"Links: R{r['links']['dia']} @ {r['links']['spacing']} mm c/c")
    print("\nPreliminary design only. Must be checked by a licensed engineer.")


# ----------------------------------------------------------------------
# Worked test examples
# ----------------------------------------------------------------------
if __name__ == "__main__":
    # --- Example 1: axial load only, 300 x 300, N = 1500 kN ---------------
    print("EXAMPLE 1: axial load only")
    r1 = design_column(N=1500, Mx=0, My=0, b=300, h=300, fcu=30, fy=460,
                       l0=3.0, end_top=2, end_bottom=1)
    print_report(r1)
    # Hand check: As = (1500e3 - 0.4*30*90000) / (0.75*460) = 1217 mm2
    assert abs(r1["design"]["As_calc"] - 1217.4) < 1.0
    assert abs(axial_design(1500, 300, 300, 30, 460, True)["As_calc"] - 1801.0) < 2.0

    # --- Check of the strain-compatibility engine (N = 0) ----------------
    # Hand calc: 2 x 400 mm2, b = h = 300, d' = 40, fcu 30, fy 460 -> about 38.6 kNm
    cap = moment_capacity(0, 300, 300, 40, 800, 30, 460)
    print(f"\nEngine check at N = 0: M_cap = {cap:.1f} kNm (hand calc about 38.6)")
    assert 38.0 < cap < 39.3

    # --- Example 2: uniaxial bending, N = 1200 kN, Mx = 80 kNm -----------
    print("\n\nEXAMPLE 2: axial load with uniaxial bending")
    r2 = design_column(N=1200, Mx=80, My=0, b=300, h=300, fcu=30, fy=460,
                       l0=3.0, end_top=2, end_bottom=1)
    print_report(r2)
    d_p = 30 + 8 + 10
    cap2 = moment_capacity(1200, 300, 300, d_p, r2["bars"]["As_prov"], 30, 460)
    print(f"Capacity of provided steel at N = 1200 kN: {cap2:.1f} kNm (needs 80)")
    assert cap2 >= 80

    # --- Example 3: biaxial bending ---------------------------------------
    print("\n\nEXAMPLE 3: biaxial bending")
    r3 = design_column(N=1000, Mx=60, My=40, b=350, h=350, fcu=30, fy=460,
                       l0=3.0, end_top=2, end_bottom=1)
    print_report(r3)
    assert "error" not in r3

    print("\nAll checks passed.")
