"""
Structural Design Assistant (BS 8110) - Streamlit app.

Run with:   streamlit run app.py
Needs the four module files in the same folder:
  beam_design_bs8110.py, slab_design_bs8110.py,
  column_design_bs8110.py, footing_design_bs8110.py
"""

import io
from contextlib import redirect_stdout

import pandas as pd
import streamlit as st

import beam_design_bs8110 as beam
import slab_design_bs8110 as slab
import column_design_bs8110 as column
import footing_design_bs8110 as footing

st.set_page_config(page_title="Structural Design Assistant", page_icon="🏗️",
                   layout="centered")

st.title("Structural Design Assistant")
st.caption("RC design to BS 8110. Preliminary design only. A licensed engineer "
           "must check all results before use on a real project.")

# ----------------------------------------------------------------------
# Shared materials (sidebar)
# ----------------------------------------------------------------------
with st.sidebar:
    st.header("Materials")
    fcu = st.selectbox("Concrete grade fcu (N/mm2)", [20, 25, 30, 35, 40], index=2)
    fy = st.selectbox("Main steel fy (N/mm2)", [460, 250], index=0,
                      help="460 = high yield (T bars), 250 = mild steel (R bars)")
    fyv = st.selectbox("Link steel fyv (N/mm2)", [250, 460], index=0)
    cover = st.number_input("Nominal cover (mm)", 15, 100, 25, step=5)
    st.divider()
    st.caption("Units: mm, N/mm2, kN, kNm unless stated.")


def capture(report_fn, *args):
    """Run a print_report function and return its text."""
    buf = io.StringIO()
    with redirect_stdout(buf):
        report_fn(*args)
    return buf.getvalue()


tab_beam, tab_slab, tab_col, tab_foot, tab_img = st.tabs(
    ["Beam", "Slab", "Column", "Footing", "From picture"])

# ----------------------------------------------------------------------
# Beam
# ----------------------------------------------------------------------
with tab_beam:
    st.subheader("RC beam")
    c1 = c2 = st.container()
    span = c1.number_input("Span (m)", 0.5, 20.0, 6.0, step=0.25, key="b_span")
    support = c2.selectbox("Support", ["simple", "continuous", "cantilever"], key="b_sup")
    gk = c1.number_input("Dead load gk (kN/m)", 0.0, 500.0, 25.0, step=1.0, key="b_gk",
                         help="Include the beam self-weight and any wall or slab "
                              "load carried by the beam.")
    qk = c2.number_input("Imposed load qk (kN/m)", 0.0, 500.0, 10.0, step=1.0, key="b_qk")
    b = c1.number_input("Width b (mm)", 150, 800, 300, step=25, key="b_b")
    h = c2.number_input("Overall depth h (mm)", 200, 1500, 500, step=25, key="b_h")

    n_pts = c1.number_input("Number of point loads", 0, 5, 0, step=1, key="b_npts",
                            help="Walls, columns or other concentrated loads on the beam. "
                                 "Works for simple and cantilever beams.")
    point_loads = []
    for i in range(int(n_pts)):
        st.markdown(f"**Point load {i + 1}**")
        px = st.number_input("Position from left end or fixed support (m)", 0.0, 20.0,
                             1.0, step=0.25, key=f"b_px{i}")
        pg = st.number_input("Dead load Gk (kN)", 0.0, 5000.0, 0.0, step=5.0,
                             key=f"b_pg{i}")
        pq = st.number_input("Imposed load Qk (kN)", 0.0, 5000.0, 0.0, step=5.0,
                             key=f"b_pq{i}")
        point_loads.append((px, pg, pq))

    if st.button("Design beam", type="primary", key="b_go"):
        inputs = dict(span=span, gk=gk, qk=qk, b=b, h=h, cover=cover,
                      fcu=fcu, fy=fy, fyv=fyv, support=support)
        if point_loads:
            inputs["point_loads"] = point_loads
        r = beam.design_beam(**inputs)
        if "error" in r:
            st.error(r["error"])
        else:
            if not r["deflection"]["ok"]:
                st.warning("Deflection check FAILS. Increase the depth.")
            elif r["shear"]["status"].startswith("FAIL"):
                st.error(r["shear"]["status"])
            else:
                st.success("All checks pass.")
            m1, m2, m3 = st.columns(3)
            m1.metric("Moment (kNm)", f"{r['M']:.1f}")
            m2.metric("Shear (kN)", f"{r['V']:.1f}")
            m3.metric("Steel", f"{r['bars']['n']}T{r['bars']['dia']}")
            if r.get("analysis"):
                a = r["analysis"]
                st.markdown("**Bending moment diagram (kNm)**")
                st.line_chart(pd.DataFrame({"Moment (kNm)": a["M"]}, index=a["xs"]))
                st.markdown("**Shear force diagram (kN)**")
                st.line_chart(pd.DataFrame({"Shear (kN)": a["V"]}, index=a["xs"]))
                st.caption("Horizontal axis: distance along the beam in metres.")
        st.code(capture(beam.print_report, r, inputs), language=None)

# ----------------------------------------------------------------------
# Slab
# ----------------------------------------------------------------------
with tab_slab:
    st.subheader("RC slab")
    kind = st.radio("Slab type", ["One-way", "Two-way"], horizontal=True, key="s_kind")
    c1 = c2 = st.container()
    if kind == "One-way":
        span_s = c1.number_input("Span (m)", 1.0, 8.0, 4.0, step=0.25, key="s_span")
        sup_s = c2.selectbox("Support", ["simple", "end_span", "interior_span",
                                         "cantilever"], key="s_sup")
    else:
        lx = c1.number_input("Short span lx (m)", 1.0, 8.0, 4.0, step=0.25, key="s_lx")
        ly = c2.number_input("Long span ly (m)", 1.0, 12.0, 5.0, step=0.25, key="s_ly")
        panel = st.selectbox("Panel", ["simple", "interior"], key="s_panel",
                             help="simple = four edges simply supported; "
                                  "interior = all four edges continuous")
    fin = c1.number_input("Finishes and partitions (kN/m2)", 0.0, 10.0, 1.5, step=0.25,
                          key="s_fin")
    qk_s = c2.number_input("Imposed load (kN/m2)", 0.0, 20.0, 2.0, step=0.25, key="s_qk")
    h_s = c1.number_input("Slab thickness (mm)", 100, 400, 175, step=25, key="s_h")
    cover_s = c2.number_input("Slab cover (mm)", 15, 50, 20, step=5, key="s_cov")

    if st.button("Design slab", type="primary", key="s_go"):
        try:
            if kind == "One-way":
                inputs = dict(span=span_s, finishes=fin, qk=qk_s, h=h_s,
                              cover=cover_s, fcu=fcu, fy=fy, support=sup_s)
                r = slab.design_one_way(**inputs)
            else:
                inputs = dict(lx=lx, ly=ly, finishes=fin, qk=qk_s, h=h_s,
                              cover=cover_s, fcu=fcu, fy=fy, panel=panel)
                r = slab.design_two_way(**inputs)
        except ValueError as e:
            st.error(str(e))
        else:
            fails = []
            for s in r["strips"]:
                if "error" in s:
                    fails.append(s["error"])
                    continue
                if not s["defl"]["ok"]:
                    fails.append(f"Deflection fails: {s['label']}")
                if "shear" in s and not s["shear"]["ok"]:
                    fails.append(f"Shear fails: {s['label']}")
            if fails:
                for f in fails:
                    st.warning(f)
            else:
                st.success("All checks pass.")
            st.code(capture(slab.print_report, r, inputs), language=None)

# ----------------------------------------------------------------------
# Column
# ----------------------------------------------------------------------
with tab_col:
    st.subheader("RC column")
    c1 = c2 = st.container()
    N = c1.number_input("Ultimate axial load N (kN)", 0.0, 20000.0, 1200.0, step=50.0,
                        key="c_N")
    bc = c2.number_input("Width b (mm)", 200, 1000, 300, step=25, key="c_b")
    hc = c1.number_input("Depth h (mm), the side Mx bends about", 200, 1000, 300,
                         step=25, key="c_h")
    Mx = c2.number_input("Moment Mx (kNm)", 0.0, 2000.0, 80.0, step=5.0, key="c_Mx")
    My = c1.number_input("Moment My (kNm)", 0.0, 2000.0, 0.0, step=5.0, key="c_My")
    l0 = c2.number_input("Clear height l0 (m)", 1.0, 10.0, 3.0, step=0.25, key="c_l0")
    e1 = c1.selectbox("End condition, top", [1, 2, 3], index=1, key="c_e1",
                      help="1 = fixed to deep beam/foundation, 2 = joined to shallower "
                           "beams, 3 = nominal restraint")
    e2 = c2.selectbox("End condition, bottom", [1, 2, 3], index=0, key="c_e2")
    braced = c1.checkbox("Braced frame", value=True, key="c_br")
    sym = c2.checkbox("Symmetrical beam arrangement (Eq 39)", value=False, key="c_sym")

    if st.button("Design column", type="primary", key="c_go"):
        try:
            r = column.design_column(N=N, Mx=Mx, My=My, b=bc, h=hc, fcu=fcu, fy=fy,
                                     cover=max(cover, 25), l0=l0, end_top=e1,
                                     end_bottom=e2, braced=braced,
                                     symmetric_beams=sym)
        except ValueError as e:
            st.error(str(e))
        else:
            if "error" in r:
                st.error(r["error"])
            else:
                st.success("Design found.")
                m1, m2 = st.columns(2)
                m1.metric("Steel", f"{r['bars']['n']}T{r['bars']['dia']}")
                m2.metric("Steel %", f"{r['steel_pct']:.2f}%")
            st.code(capture(column.print_report, r), language=None)

# ----------------------------------------------------------------------
# Footing
# ----------------------------------------------------------------------
with tab_foot:
    st.subheader("Pad footing")
    c1 = c2 = st.container()
    Gk = c1.number_input("Dead load Gk (kN)", 0.0, 20000.0, 600.0, step=25.0, key="f_G")
    Qk = c2.number_input("Imposed load Qk (kN)", 0.0, 20000.0, 400.0, step=25.0, key="f_Q")
    cl = c1.number_input("Column size along L (mm)", 150, 1000, 300, step=25, key="f_cl")
    cb = c2.number_input("Column size along B (mm)", 150, 1000, 300, step=25, key="f_cb")
    qa = c1.number_input("Allowable bearing pressure (kN/m2)", 50.0, 1000.0, 200.0,
                         step=10.0, key="f_q",
                         help="From your soil investigation report.")
    aspect = c2.number_input("Length / width ratio", 1.0, 3.0, 1.0, step=0.1, key="f_asp")
    bar_dia = c1.selectbox("Assumed bar diameter (mm)", [12, 16, 20, 25], index=1,
                           key="f_dia")
    h_f = c2.number_input("Thickness (mm), 0 = find automatically", 0, 1500, 0, step=25,
                          key="f_h")

    if st.button("Design footing", type="primary", key="f_go"):
        r = footing.design_footing(Gk=Gk, Qk=Qk, cl=cl, cb=cb, q_allow=qa, fcu=fcu,
                                   fy=fy, cover=max(cover, 50), bar_dia=bar_dia,
                                   h=(h_f if h_f > 0 else None), aspect=aspect)
        if r["ok"] and r["q_act"] <= r["q_allow"]:
            st.success("All checks pass.")
        else:
            st.warning("One or more checks fail. See the report.")
        m1, m2 = st.columns(2)
        m1.metric("Plan size", f"{r['L']:.2f} x {r['B']:.2f} m")
        m2.metric("Thickness", f"{r['h']:.0f} mm")
        st.code(capture(footing.print_report, r), language=None)

# ----------------------------------------------------------------------
# Picture input (placeholder for the next stage)
# ----------------------------------------------------------------------
with tab_img:
    st.subheader("Read a diagram or plan")
    st.info("Not available yet. For now, send your sketch or plan to Claude in the "
            "chat app. Claude reads the spans, loads and sizes, and tells you what to "
            "enter in the tabs here.")
