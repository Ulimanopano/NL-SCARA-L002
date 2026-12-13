"""Exporta cada pieza en coordenadas de ENSAMBLE para SolidWorks (Y arriba, centrado en X/Z).
SolidWorks: X = X KiCad, Y = altura (0 = piso interior), Z = Y KiCad (frente = lado del USB)."""
import os, json, math, cadquery as cq
import carcasa_scara_pcb as C
OUT = "salida_ensamble"; os.makedirs(OUT, exist_ok=True)
cx, cy = C.CENTRO
def a_sw(w):
    return w.translate((-cx, -cy, 0)).rotate((0, 0, 0), (1, 0, 0), -90)
NX, NY = C.P(*C.NEO_C)
X, Y = C.P(*C.FAN_TOP_C); z = C.H_INT + C.TAPA_E
def ventilador(lado, esp, boca, sep):
    f = (cq.Workplane("XY").box(lado, lado, esp, centered=(True, True, False)).edges("|Z").fillet(lado * 0.06)
         .cut(cq.Workplane("XY").circle(boca / 2).extrude(esp + 2).translate((0, 0, -1))))
    f = f.union(cq.Workplane("XY").circle(lado * 0.2).extrude(esp - 1).translate((0, 0, 0.5)))
    for k in range(7):
        a = k * 360 / 7
        f = f.union(cq.Workplane("XY").rect(boca * 0.32, 1.6).extrude(1.2).rotate((0, 0, 0), (1, 0, 0), 25)
                    .translate((boca * 0.27, 0, esp / 2)).rotate((0, 0, 0), (0, 0, 1), a))
    for dx in (-sep / 2, sep / 2):
        for dy in (-sep / 2, sep / 2):
            f = f.cut(C.cil_z(dx, dy, 4.3, -1, esp + 1))
    return f
fan80 = ventilador(80, 25, 76, 71.5).translate((X, Y, z))
fan40 = (ventilador(40, 10, 38, 32).rotate((0, 0, 0), (1, 0, 0), -90)
         .translate((C.FAN_LAT_X, C.OY1 + 0.8, C.FAN_LAT_Z)))
# placa de referencia: PCB + volúmenes de componentes
fps = json.load(open("componentes_pcb.json"))
pts = [C.P(x, y) for x, y in C.CONTORNO]
placa = cq.Workplane("XY").workplane(offset=C.STANDOFF).polyline(pts).close().extrude(C.PCB_E)
comps = None
for f in fps:
    r = f["ref"]
    if r.startswith("JP"): continue
    x0, y0, x1, y1 = f["bb"]; z0 = C.Z_PCB_TOP; h = 7
    if r in ("U3", "U4", "U5", "U6"): h = 19.5
    elif r == "U17": h = 14
    elif r in ("U18", "U19", "U20", "U21", "U22"): z0 += 8.5; h = 11.5
    elif r.startswith("H"): h = 11.5
    elif r in ("P1", "P2", "J4", "U12", "U13", "U14", "U15", "U16"): h = 10.5
    elif r in ("C13", "C24", "C25", "C26"): h = 12
    elif r in ("J2", "J3"): h = 8.5
    b = C.caja(x0, x1, -y1, -y0, z0, z0 + h)
    comps = b if comps is None else comps.union(b)
anillo = C.cil_z(NX, NY, C.NEO_ANILLO_DE, C.H_INT, C.H_INT + 3.2).cut(C.cil_z(NX, NY, 31.5, C.H_INT - 1, C.H_INT + 4))
piezas = {
    "base": C.hacer_base(),
    "tapa": C.hacer_tapa(),
    "difusor_neopixel": C.hacer_difusor().translate((NX, NY, C.H_INT + C.NEO_ANILLO_E)),
    "anillo_neopixel_ref": anillo,
    "retenedor_neopixel": C.hacer_retenedor().translate((NX, NY, C.H_INT - C.RET_E)),
    "ventilador_80mm_ref": fan80,
    "ventilador_40mm_ref": fan40,
    "placa_pcb_ref": placa,
    "componentes_ref": comps,
}
if __name__ == "__main__":
  for n, w in piezas.items():
    cq.exporters.export(a_sw(w), os.path.join(OUT, f"{n}.step")); print("ok", n)
