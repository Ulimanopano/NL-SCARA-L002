"""Revisa choques de la carcasa contra la placa y los componentes (alturas con headers)."""
import json, os, cadquery as cq
import carcasa_scara_pcb as C
fps = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "componentes_pcb.json")))

def altura(ref):
    if ref in ("U3", "U4", "U5", "U6"): return 0, 19.5
    if ref == "U17": return 0, 14.0
    if ref in ("U18", "U19", "U20", "U21", "U22"): return C.H_ZOCALO, 20.0   # módulo elevado en su header
    if ref.startswith("H") or ref == "P1": return 0, 25.0
    if ref in ("P2", "J4", "U12", "U13", "U14", "U15", "U16"): return 0, 11.0
    if ref in ("J2", "J3"): return 0, 20.0
    if ref == "U2": return 0, 10.0
    if ref in ("C13", "C24", "C25", "C26"): return 0, 12.5
    return 0, 7.0

def vol(a, b):
    try: return a.intersect(b).val().Volume()
    except Exception: return 0.0

base, tapa = C.hacer_base(), C.hacer_tapa()
NX, NY = C.P(*C.NEO_C)
ret = C.hacer_retenedor().translate((NX, NY, C.H_INT - C.RET_E))
dif = C.hacer_difusor().translate((NX, NY, C.H_INT + C.NEO_ANILLO_E))
anillo = C.cil_z(NX, NY, C.NEO_ANILLO_DE, C.H_INT, C.H_INT + 3.2).cut(C.cil_z(NX, NY, 31.5, C.H_INT - 1, C.H_INT + 4))
pts = [C.P(x, y) for x, y in C.CONTORNO]
pcb = cq.Workplane("XY").workplane(offset=C.STANDOFF).polyline(pts).close().extrude(C.PCB_E)

ok = True
for nombre, a, b in [("tapa/base", tapa, base), ("pcb/base", pcb, base), ("pcb/tapa", pcb, tapa),
                     ("difusor/tapa", dif, tapa), ("anillo/tapa", anillo, tapa), ("retenedor/base", ret, base)]:
    v = vol(a, b); print(f"{nombre:16} {v:8.2f} mm3"); ok &= v < 0.05
for f in fps:
    r = f["ref"]
    if r.startswith("JP"): continue
    dz, h = altura(r)
    x0, y0, x1, y1 = f["bb"]
    k = C.caja(x0, x1, -y1, -y0, C.Z_PCB_TOP + dz, C.Z_PCB_TOP + h)
    for n, s in (("base", base), ("tapa", tapa), ("retenedor", ret)):
        v = vol(k, s)
        if v > 0.05: print("CHOQUE", r, n, round(v, 2)); ok = False
print("sólidos válidos:", all(x.val().isValid() for x in (base, tapa, ret, dif)))
bb = base.val().BoundingBox(); print("base", round(bb.xlen, 1), "x", round(bb.ylen, 1), "x", round(bb.zlen, 1))
print("RESULTADO:", "sin choques" if ok else "HAY CHOQUES")
