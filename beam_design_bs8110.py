"""
RC beam design to BS 8110-1:1997 (rectangular section, ultimate limit state).

Units: mm, N/mm2, kN, kNm unless stated.

Covers:
  - Load combination and simply supported / continuous / cantilever moments
  - Flexural design (singly or doubly reinforced)
  - Shear design (links)
  - Deflection check (span/depth)
  - Bar selection

IMPORTANT: Preliminary design aid only. All results must be checked by a
licensed engineer before use on a real project.
"""

import math

# ----------------------------------------------------------------------
# Loads and analysis
# ----------------------------------------------------------------------

def ultimate_load(gk, qk, gamma_g=1.4, gamma_q=1.6):
    """Design ultimate UDL in kN/m from characteristic dead (gk) and live (qk)."""
    return gamma_g * gk + gamma_q * qk


def beam_forces(n, span, support="simple"):
    """
    Design moment (kNm) and shear (kN) for a single span under UDL n (kN/m).
    support: "simple", "continuous" (BS 8110 Table 3.5 approx, end span
             coefficients simplified), or "cantilever".
    """
    if support == "simple":
        return n * span**2 / 8, n * span / 2
    if support == "continuous":
        # Simplified: mid-span sagging moment 0.086 F L, shear 0.6 F
        F = n * span
        return 0.086 * F * span, 0.6 * F
    if support == "cantilever":
        return n * span**2 / 2, n * span
    raise ValueError("support must be 'simple', 'continuous' or 'cantilever'")


# ----------------------------------------------------------------------
# Flexure
# ----------------------------------------------------------------------

def flexural_design(M, b, d, fcu, fy, d_prime=50.0):
    """
    BS 8110 Clause 3.4.4. M in kNm, b, d in mm.
    Returns dict with As (tension), As_comp (compression), K, z, notes.
    """
    M_Nmm = M * 1e6
    K = M_Nmm / (fcu * b * d**2)
    K_lim = 0.156  # no moment redistribution
    notes = []

    if K <= K_lim:
        z = d * (0.5 + math.sqrt(0.25 - K / 0.9))
        z = min(z, 0.95 * d)
        As = M_Nmm / (0.87 * fy * z)
        As_comp = 0.0
        notes.append("Singly reinforced (K <= 0.156).")
    else:
        z = 0.775 * d
        As_comp = (K - K_lim) * fcu * b * d**2 / (0.87 * fy * (d - d_prime))
        As = K_lim * fcu * b * d**2 / (0.87 * fy * z) + As_comp
        notes.append("Doubly reinforced (K > 0.156). Consider a deeper section.")

    return {"K": K, "z": z, "As_req": As, "As_comp_req": As_comp, "notes": notes}


def steel_limits(b, h, fy):
    """Minimum and maximum tension steel areas (BS 8110 Table 3.25, cl 3.12.6.1)."""
    pct_min = 0.24 if fy <= 250 else 0.13
    return pct_min / 100 * b * h, 4.0 / 100 * b * h


# ----------------------------------------------------------------------
# Shear
# ----------------------------------------------------------------------

def concrete_shear_stress(As_prov, b, d, fcu):
    """Design concrete shear stress vc (N/mm2), BS 8110 Table 3.8 formula."""
    rho = min(100 * As_prov / (b * d), 3.0)
    depth_factor = max(400 / d, 1.0) ** 0.25
    fcu_eff = min(fcu, 40.0)
    return 0.79 * rho ** (1 / 3) * depth_factor / 1.25 * (fcu_eff / 25) ** (1 / 3)


def shear_design(V, b, d, fcu, fyv, As_prov):
    """
    BS 8110 Clause 3.4.5. V in kN.
    Returns dict with v, vc, and required Asv/sv (mm2 per mm).
    """
    v = V * 1000 / (b * d)
    v_max = min(0.8 * math.sqrt(fcu), 5.0)
    vc = concrete_shear_stress(As_prov, b, d, fcu)
    result = {"v": v, "vc": vc, "v_max": v_max}

    if v > v_max:
        result.update(status="FAIL: shear stress exceeds maximum. Increase section.",
                      Asv_sv=None)
    elif v < 0.5 * vc:
        result.update(status="Links not required by calculation (provide nominal links).",
                      Asv_sv=0.4 * b / (0.87 * fyv))
    elif v < vc + 0.4:
        result.update(status="Minimum links.",
                      Asv_sv=0.4 * b / (0.87 * fyv))
    else:
        result.update(status="Designed links.",
                      Asv_sv=b * (v - vc) / (0.87 * fyv))
    return result


def select_links(Asv_sv, b, d, dia=8, legs=2):
    """Choose a link spacing (multiple of 25 mm, max 0.75 d) for the required Asv/sv."""
    Asv = legs * math.pi * dia**2 / 4
    s = Asv / Asv_sv
    s = min(s, 0.75 * d)
    s = math.floor(s / 25) * 25
    return f"R/T{dia} @ {max(s, 75):.0f} mm c/c ({legs} legs)"


# ----------------------------------------------------------------------
# Deflection
# ----------------------------------------------------------------------

def deflection_check(span, d, M, b, fy, As_req, As_prov, support="simple"):
    """
    Span/effective depth check, BS 8110 cl 3.4.6. Tension steel modification
    only (compression steel ignored, which is conservative).
    """
    basic = {"simple": 20, "continuous": 26, "cantilever": 7}[support]
    fs = 2 * fy * As_req / (3 * As_prov)
    mf = 0.55 + (477 - fs) / (120 * (0.9 + M * 1e6 / (b * d**2)))
    mf = min(mf, 2.0)
    allowable = basic * mf
    actual = span * 1000 / d
    return {"actual": actual, "allowable": allowable, "ok": actual <= allowable,
            "mod_factor": mf}


# ----------------------------------------------------------------------
# Bar selection
# ----------------------------------------------------------------------

def select_bars(As_req, b, cover, link_dia=8, diameters=(12, 16, 20, 25, 32)):
    """Pick the fewest bars (min 2) that provide As_req and fit in one layer."""
    best = None
    for dia in diameters:
        area = math.pi * dia**2 / 4
        n = max(2, math.ceil(As_req / area))
        clear_width = b - 2 * (cover + link_dia)
        min_gap = max(dia, 25)
        needed = n * dia + (n - 1) * min_gap
        if needed <= clear_width:
            As_prov = n * area
            if best is None or n < best["n"] or (n == best["n"] and As_prov < best["As_prov"]):
                best = {"n": n, "dia": dia, "As_prov": As_prov}
    return best


# ----------------------------------------------------------------------
# Full beam design
# ----------------------------------------------------------------------

def design_beam(span, gk, qk, b, h, cover, fcu, fy, fyv=250,
                link_dia=8, support="simple", assumed_bar_dia=20):
    """Run the full design and return a dictionary of results."""
    d = h - cover - link_dia - assumed_bar_dia / 2
    n = ultimate_load(gk, qk)
    M, V = beam_forces(n, span, support)
    flex = flexural_design(M, b, d, fcu, fy)

    As_min, As_max = steel_limits(b, h, fy)
    As_req = max(flex["As_req"], As_min)

    bars = select_bars(As_req, b, cover, link_dia)
    if bars is None:
        return {"error": "Bars do not fit in one layer. Widen the beam or use two layers."}

    As_prov = bars["As_prov"]
    shear = shear_design(V, b, d, fcu, fyv, As_prov)
    links = select_links(shear["Asv_sv"], b, d, link_dia) if shear["Asv_sv"] else None
    defl = deflection_check(span, d, M, b, fy, As_req, As_prov, support)

    return {"d": d, "n": n, "M": M, "V": V, "flexure": flex,
            "As_min": As_min, "As_max": As_max, "As_req": As_req,
            "bars": bars, "shear": shear, "links": links, "deflection": defl,
            "as_max_ok": As_prov <= As_max}


def print_report(r, inputs):
    print("=" * 56)
    print("RC BEAM DESIGN TO BS 8110")
    print("=" * 56)
    print("Inputs:", inputs)
    if "error" in r:
        print(r["error"])
        return
    f, s, dfl, bars = r["flexure"], r["shear"], r["deflection"], r["bars"]
    print(f"\nEffective depth d = {r['d']:.0f} mm")
    print(f"Ultimate load n   = {r['n']:.2f} kN/m")
    print(f"Design moment M   = {r['M']:.1f} kNm")
    print(f"Design shear V    = {r['V']:.1f} kN")
    print("\n--- Flexure ---")
    print(f"K = {f['K']:.4f}   z = {f['z']:.0f} mm")
    print(f"As required = {f['As_req']:.0f} mm2  (min {r['As_min']:.0f}, max {r['As_max']:.0f})")
    for note in f["notes"]:
        print(note)
    if f["As_comp_req"] > 0:
        print(f"Compression steel required: {f['As_comp_req']:.0f} mm2")
    print(f"Provide {bars['n']}T{bars['dia']}  (As = {bars['As_prov']:.0f} mm2)")
    print("\n--- Shear ---")
    print(f"v = {s['v']:.2f}  vc = {s['vc']:.2f}  v_max = {s['v_max']:.2f} N/mm2")
    print(s["status"])
    if r["links"]:
        print("Provide", r["links"])
    print("\n--- Deflection ---")
    print(f"Actual span/d = {dfl['actual']:.1f}   Allowable = {dfl['allowable']:.1f}"
          f"   -> {'OK' if dfl['ok'] else 'FAIL'}")
    print("\nPreliminary design only. Must be checked by a licensed engineer.")


# ----------------------------------------------------------------------
# Worked test example
# ----------------------------------------------------------------------
if __name__ == "__main__":
    inputs = dict(span=6.0, gk=25.0, qk=10.0, b=300, h=500, cover=25,
                  fcu=30, fy=460, fyv=250)
    result = design_beam(**inputs)
    print_report(result, inputs)

    # Hand-calculation checks (simply supported, 6 m, n = 51 kN/m)
    assert abs(result["n"] - 51.0) < 1e-9
    assert abs(result["M"] - 229.5) < 1e-6
    assert abs(result["V"] - 153.0) < 1e-6
    assert abs(result["flexure"]["K"] - 0.1221) < 0.0005
    assert 1480 < result["flexure"]["As_req"] < 1520
    print("\nAll checks passed.")
