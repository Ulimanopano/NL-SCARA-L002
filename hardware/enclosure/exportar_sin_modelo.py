"""Bloques de referencia SOLO para los componentes cuyo modelo 3D es VRML (KiCad no los mete al STEP)."""
import json, cadquery as cq, carcasa_scara_pcb as C
from exportar_ensamble import a_sw
CON_STEP = {"U3","U4","U5","U6","U18","U19","U20","U21","U22","D2","R4","R5","R6","R7","R8","R9","J2","J3","J4"}
fps = json.load(open("componentes_pcb.json"))
z0 = C.Z_PCB_TOP
sol = None
def add(w):
    global sol; sol = w if sol is None else sol.union(w)
for f in fps:
    r = f["ref"]
    if r.startswith("JP") or r in CON_STEP: continue
    x0, y0, x1, y1 = f["bb"]
    if r == "U17":   # ESP32 DevKit 38P en zócalos: 2 tiras hembra + PCB + módulo con blindaje
        pads = f["pads"]; xs = sorted(set(round(p[0], 1) for p in pads))
        xa, xb = min(p[0] for p in pads), max(p[0] for p in pads)
        ya, yb = min(p[1] for p in pads), max(p[1] for p in pads)
        for xr in (xa, xb):
            add(C.caja(xr - 1.27, xr + 1.27, -yb - 1.3, -ya + 1.3, z0, z0 + 8.5))
        cxp = (xa + xb) / 2
        add(C.caja(cxp - 14, cxp + 14, -yb - 2.5, -ya + 4.0, z0 + 8.5, z0 + 10.1))           # PCB DevKit
        add(C.caja(cxp - 9, cxp + 9, -ya + 4.0 - 25.5, -ya + 4.0 - 7.5, z0 + 10.1, z0 + 13.2))  # blindaje WROOM
        add(C.caja(cxp - 9, cxp + 9, -ya + 4.0 - 7.5, -ya + 4.0, z0 + 10.1, z0 + 10.9))     # antena
        add(C.caja(cxp - 4, cxp + 4, -yb - 3.5, -yb + 2.0, z0 + 10.1, z0 + 13.1))          # USB
        continue
    h = 7
    if r.startswith("H"): h = 11.5
    elif r in ("P1", "P2", "U12", "U13", "U14", "U15", "U16"): h = 10.5
    elif r in ("C13", "C24", "C25", "C26"): h = 12
    elif r == "U2": h = 9
    add(C.caja(x0, x1, -y1, -y0, z0, z0 + h))
# lámina de 0.1 mm sobre la placa para que todo sea UN sólido (SolidWorks lo abre como pieza)
pts = [C.P(x, y) for x, y in C.CONTORNO]
sol = sol.union(cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(0.1))
print("sólidos:", len(sol.solids().vals()))
cq.exporters.export(a_sw(sol), "salida_ensamble/componentes_sin_modelo_ref.step"); print("ok")
