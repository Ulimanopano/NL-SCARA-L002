"""
Carcasa paramétrica v2 para la placa SCARA_LASER_1cara (NL-SCARA-L002).

Estilo: esquinas achaflanadas, rejillas hexagonales, trazas tipo PCB grabadas en la tapa y
un módulo hexagonal con el anillo NeoPixel de estado (WS2812B, 16 LEDs, GPIO15 / conector P2).

Piezas (CadQuery):
  base                 caja con postes, topes, ventanas, ventilador LATERAL hacia los A4988
  tapa                 ventilador GRANDE sobre el ESP32 + módulo del anillo NeoPixel
  difusor_neopixel     anillo con 16 "gemas" que asoman por las ventanas (imprimir en PETG/PLA
                       natural, blanco o transparente)
  retenedor_neopixel   aro que sujeta el anillo por debajo de la tapa (3 tornillos M2)
  adaptadores          tapa: 40/50/60/70 mm (80 mm directo) · lateral: 25/30 mm (40 mm directo)

Coordenadas: X,Y de KiCad (mm) con Y invertida (Y_modelo = -Y_kicad). Z = 0 es el piso interior.
Uso:  pip install cadquery ;  python carcasa_scara_pcb.py   -> ./salida/*.step / *.stl
"""
import math
import os
import cadquery as cq

# ------------------------------------------------------------------ generales
PARED = 2.5
PISO = 2.5
TAPA_E = 3.0
H_INT = 44.0           # piso interior -> cara inferior de la tapa
CHAFLAN_V = 5.0        # chaflán de las aristas verticales exteriores
CHAFLAN_H = 1.2        # chaflán de aristas horizontales (base abajo, tapa arriba)

# cavidad (KiCad). Incluye los INA219 que sobresalen a la derecha y las columnas de esquina.
CAV_X0, CAV_X1 = 35.0, 180.0
CAV_Y0, CAV_Y1 = 20.0, 165.0

PCB_E = 1.6
STANDOFF = 6.0
Z_PCB_TOP = STANDOFF + PCB_E

CONTORNO = [(36.5, 29.75), (72, 29.75), (82.3, 22.5), (165.9, 22.5), (169.9, 26.5),
            (169.9, 156.8), (166.4, 160.3), (55.5, 160.3), (40.55, 159.2), (38.45, 157.1),
            (38.45, 144), (36.5, 142.05)]

H_ZOCALO = 8.5
ALTURAS = {
    "A4988 (U3-U6) en zócalo + disipador": H_ZOCALO + 1.6 + 9.0 + 0.4,   # 19.5
    "ESP32 DevKit (U17) en zócalo":        H_ZOCALO + 1.6 + 3.9,         # 14.0
    "INA219 (U18-U22) en header":          H_ZOCALO + 1.6 + 9.9,         # 20.0
    "Headers motor H1-H4 + Dupont + curva del cable": 25.0,
    "Bornera vertical 12 V P1 + cable":    25.0,
    "Borneras KF128 / P2 / J4":            11.0,
    "Pines láser J2/J3 + Dupont":          20.0,
    "MP1584 (U2)":                         10.0,
    "Electrolíticos 100 uF":               12.5,
}

# ------------------------------------------------------------------ ventiladores
FAN_TOP_C = (85.5, 119.25)       # sobre el ESP32 (U17)
FAN_TOP_NATIVO = 80
FAN_LAT_X = 119.5                # columna de drivers A4988
FAN_LAT_Z = 22.0
FAN_LAT_NATIVO = 40
FANS = {25: (20.0, 23.0), 30: (24.0, 28.0), 40: (32.0, 38.0), 50: (40.0, 47.0),
        60: (50.0, 57.0), 70: (60.0, 66.0), 80: (71.5, 76.0)}
D_TORN_FAN = 4.3
D_M3, D_M3_CSK, TUERCA_M3 = 3.4, 6.6, 6.4

# rejilla hexagonal
HEX_S = 6.0        # hexágono entre caras
HEX_WEB = 1.5      # pared entre hexágonos

# ------------------------------------------------------------------ anillo NeoPixel (WS2812B x16)
NEO_C = (146.0, 52.0)            # centro en la tapa (KiCad), zona libre a la derecha del ventilador
NEO_N = 16
NEO_ANILLO_DE = 45.0             # diámetro exterior típico del anillo de 16 LEDs (44-44.5)
NEO_R_LED = 19.0                 # radio de los LEDs
NEO_ANILLO_E = 3.4               # PCB 1.6 + LED 1.6 + holgura
NEO_GIRO0 = 90.0                 # ángulo (°) del LED 0 visto desde arriba (90 = hacia el lado del MP1584)
NEO_HORARIO = True               # sentido del índice de LEDs visto desde arriba
NEO_POD = 58.0                   # módulo hexagonal: medida entre caras
NEO_POD_H = 3.0                  # cuánto sobresale de la tapa
DIF_E = 1.2                      # espesor del aro del difusor
NEO_VENT_ANCHO = 4.6             # ventana por LED
NEO_VENT_LARGO = 6.5
RET_DE, RET_DI, RET_E = 54.0, 26.0, 2.0
RET_R_TORN = 25.5
D_M2_PILOTO, D_M2 = 1.8, 2.4
# sectores definidos en firmware/FluidNC/src/NeoPixelStatus.h
NEO_SECTORES = [("X", 0, 3), ("Y", 4, 7), ("Z", 8, 11), ("A", 12, 13), ("T", 14, 15)]

# ------------------------------------------------------------------ sujeción de la placa
APOYOS = [(59.5, 33), (40, 47), (100, 26), (120, 26), (140, 26), (60, 154.5), (80, 154.5),
          (120, 154.5), (140, 154.5), (166, 49.75), (165.25, 79.25), (166, 107.5),
          (167, 135.75), (39.5, 65.5), (39.5, 124.75), (95, 79.25), (141, 97), (140.25, 66.25),
          (105.25, 135.75)]
D_APOYO = 7.0
TOPES = [(100, 22.5, "N"), (140, 22.5, "N"), (80, 160.3, "S"), (140, 160.3, "S"),
         (36.5, 47, "O"), (36.5, 124.75, "O"), (169.9, 49.75, "E"), (169.9, 135.75, "E")]
HOLG_TOPE = 0.3
PRESION = [(59.5, 33), (40, 47), (100, 26), (60, 154.5), (140, 154.5)]
D_PRESION = 6.0
HOLG_PRESION = 0.2

# ------------------------------------------------------------------ aberturas
VENT_IZQ = [(58, 11), (73.25, 11), (89, 11), (101.75, 11), (116, 11), (133, 16)]
VENT_IZQ_Z = (Z_PCB_TOP - 1.0, Z_PCB_TOP + 11.5)
MUESCA_IZQ = [(35.75, 13), (151.4, 15)]
MUESCA_Z0 = Z_PCB_TOP + 10
MUESCA_DER = [50.5, 82.0, 112.25, 135.75]
MUESCA_DER_ANCHO, MUESCA_DER_Z0 = 9.0, 31.0
USB_X, USB_ANCHO, USB_Z = 85.5, 13.0, (11.0, 27.0)
LED_D2 = (100.25, 62.75)

D_COLUMNA = 9.0
COL_OFF = 2.5                    # centro de la columna dentro de la esquina de la cavidad
D_PILOTO = 4.0                   # inserto térmico M3 (2.6 para autorroscante)
PROF_PILOTO = 10.0

# trazas decorativas grabadas en la tapa (KiCad) y su "via" final
TRAZAS = [
    [(112.0, 52.0), (104.0, 52.0), (100.25, 55.75), (100.25, 58.5)],          # al LED D2
    [(96.0, 62.75), (62.0, 62.75), (52.0, 72.75)],
    [(40.0, 27.5), (66.0, 27.5), (74.0, 35.5), (96.0, 35.5)],
    [(40.0, 33.5), (60.0, 33.5), (70.0, 43.5), (70.0, 52.0)],
    [(140.0, 81.5), (140.0, 92.0), (150.0, 102.0), (150.0, 136.0)],
    [(158.0, 81.5), (158.0, 94.0), (170.0, 106.0), (170.0, 130.0)],
    [(130.0, 102.0), (130.0, 138.0), (136.0, 144.0)],
]
TRAZA_ANCHO, TRAZA_PROF = 1.2, 0.6
TEXTO = ("NL-SCARA-L002", (152.0, 157.0), 4.5)


# ================================================================== utilidades
def P(x, y):
    return (x, -y)


CX0, CX1 = CAV_X0, CAV_X1
CY0, CY1 = -CAV_Y1, -CAV_Y0
OX0, OX1 = CX0 - PARED, CX1 + PARED
OY0, OY1 = CY0 - PARED, CY1 + PARED
CENTRO = ((OX0 + OX1) / 2, (OY0 + OY1) / 2)
W_OUT, D_OUT = OX1 - OX0, OY1 - OY0
ESQUINAS = [(CX0 + COL_OFF, CY0 + COL_OFF), (CX1 - COL_OFF, CY0 + COL_OFF),
            (CX0 + COL_OFF, CY1 - COL_OFF), (CX1 - COL_OFF, CY1 - COL_OFF)]


def caja(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cil_z(x, y, d, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def cascaron(z0, z1):
    s = cq.Workplane("XY").box(W_OUT, D_OUT, z1 - z0, centered=(True, True, False))
    s = s.edges("|Z").chamfer(CHAFLAN_V)
    return s.translate((CENTRO[0], CENTRO[1], z0))


def centros_hex(ancho, alto, s=HEX_S, web=HEX_WEB, forma=None):
    """Centros de un panal (vértice en X) que caben en un rectángulo centrado o en forma(x,y)."""
    p = s + web
    dx, dy = 1.5 * p / math.sqrt(3), p
    rc = s / math.sqrt(3)
    pts = []
    nx, ny = int(ancho / dx) + 2, int(alto / dy) + 2
    for i in range(-nx, nx + 1):
        for j in range(-ny, ny + 1):
            x, y = i * dx, j * dy + (dy / 2 if i % 2 else 0)
            if forma is not None:
                if forma(x, y, rc):
                    pts.append((x, y))
            elif abs(x) + rc <= ancho / 2 and abs(y) + s / 2 <= alto / 2:
                pts.append((x, y))
    return pts


def panal(pts, espesor, s=HEX_S):
    """Prismas hexagonales en XY, de z=0 a z=espesor (para restar)."""
    return cq.Workplane("XY").pushPoints(pts).polygon(6, 2 * s / math.sqrt(3)).extrude(espesor)


def panal_circular(d, espesor):
    r = d / 2
    return panal(centros_hex(d, d, forma=lambda x, y, rc: math.hypot(x, y) + rc <= r), espesor)


def en_pared(sol, pared, u, z):
    """Lleva un sólido hecho en XY (z=0 hacia dentro, espesor = PARED) a una pared.
    u = coordenada a lo largo de la pared (X para N/S, Y_modelo para E/O)."""
    if pared == "N":   # exterior +Y
        return sol.rotate((0, 0, 0), (1, 0, 0), 90).translate((u, OY1 + 0.01, z))
    if pared == "S":
        return sol.rotate((0, 0, 0), (1, 0, 0), -90).translate((u, OY0 - 0.01, z))
    if pared == "E":
        return sol.rotate((0, 0, 0), (0, 1, 0), -90).translate((OX1 + 0.01, u, z))
    if pared == "O":
        return sol.rotate((0, 0, 0), (0, 1, 0), 90).translate((OX0 - 0.01, u, z))


def avellanado(x, y, z_cara, hacia_abajo=True):
    """Cono de avellanado M3 con la boca en z_cara."""
    if hacia_abajo:
        return (cq.Workplane("XY").workplane(offset=z_cara - 1.65).center(x, y)
                .circle(D_M3 / 2).workplane(offset=1.66).circle(D_M3_CSK / 2).loft())
    return (cq.Workplane("XY").workplane(offset=z_cara).center(x, y)
            .circle(D_M3_CSK / 2).workplane(offset=1.66).circle(D_M3 / 2).loft())


def angulo_led(i):
    paso = 360.0 / NEO_N
    return math.radians(NEO_GIRO0 - i * paso if NEO_HORARIO else NEO_GIRO0 + i * paso)


# ================================================================== BASE
def hacer_base():
    b = cascaron(-PISO, H_INT)
    b = b.faces("<Z").edges().chamfer(CHAFLAN_H)
    b = b.cut(caja(CX0, CX1, CY0, CY1, 0, H_INT + 1))

    # línea de acento horizontal alrededor de la caja
    anillo = cascaron(33.0, 34.2).cut(
        cq.Workplane("XY").box(W_OUT - 1.2, D_OUT - 1.2, 1.2, centered=(True, True, False))
        .edges("|Z").chamfer(CHAFLAN_V - 0.25).translate((CENTRO[0], CENTRO[1], 33.0)))
    b = b.cut(anillo)

    # columnas de esquina
    for (x, y) in ESQUINAS:
        b = b.union(cil_z(x, y, D_COLUMNA, 0, H_INT))
        b = b.cut(cil_z(x, y, D_PILOTO, H_INT - PROF_PILOTO, H_INT + 1))

    for (x, y) in APOYOS:
        X, Y = P(x, y)
        b = b.union(cil_z(X, Y, D_APOYO, -0.5, STANDOFF))

    for (x, y, lado) in TOPES:
        X, Y = P(x, y)
        zt = Z_PCB_TOP + 2.5
        if lado == "N":
            t = caja(X - 3, X + 3, Y + HOLG_TOPE, Y + HOLG_TOPE + 1.6, 0, zt)
        elif lado == "S":
            t = caja(X - 3, X + 3, Y - HOLG_TOPE - 1.6, Y - HOLG_TOPE, 0, zt)
        elif lado == "O":
            t = caja(X - HOLG_TOPE - 1.6, X - HOLG_TOPE, Y - 3, Y + 3, 0, zt)
        else:
            t = caja(X + HOLG_TOPE, X + HOLG_TOPE + 1.6, Y - 3, Y + 3, 0, zt)
        b = b.union(t)

    # ---------------- ventilador lateral: panal hexagonal + marco en relieve ----------------
    s, boca = FANS[FAN_LAT_NATIVO]
    b = b.cut(en_pared(panal_circular(boca, PARED + 0.2), "N", FAN_LAT_X, FAN_LAT_Z))
    marco = (cq.Workplane("XY").rect(FAN_LAT_NATIVO + 4, FAN_LAT_NATIVO + 4).extrude(0.8)
             .edges("|Z").chamfer(3).cut(cq.Workplane("XY").circle(boca / 2 + 0.6).extrude(1)))
    b = b.union(marco.rotate((0, 0, 0), (1, 0, 0), -90).translate((FAN_LAT_X, OY1, FAN_LAT_Z)))
    wp_n = cq.Workplane("XZ", origin=(0, OY1 + 1.0, 0))
    for dx in (-s / 2, s / 2):
        for dz in (-s / 2, s / 2):
            b = b.cut(wp_n.center(FAN_LAT_X + dx, FAN_LAT_Z + dz).circle(D_TORN_FAN / 2).extrude(PARED + 2))
    b = b.cut(wp_n.center(FAN_LAT_X - 30, FAN_LAT_Z + 14).circle(3.0).extrude(PARED + 2))

    # ---------------- pared oeste ----------------
    for (yk, ancho) in VENT_IZQ:
        b = b.cut(caja(OX0 - 1, CX0 + 0.5, -yk - ancho / 2, -yk + ancho / 2, *VENT_IZQ_Z))
    for (yk, ancho) in MUESCA_IZQ:
        b = b.cut(caja(OX0 - 1, CX0 + 0.5, -yk - ancho / 2, -yk + ancho / 2, MUESCA_Z0, H_INT + 1))

    # ---------------- pared este: muescas de cables + panales de salida ----------------
    for yk in MUESCA_DER:
        b = b.cut(caja(CX1 - 0.5, OX1 + 1, -yk - MUESCA_DER_ANCHO / 2, -yk + MUESCA_DER_ANCHO / 2,
                       MUESCA_DER_Z0, H_INT + 1))
    # panales entre las muescas, a la altura de los INA219 (salida del aire de los drivers)
    for y0, y1 in ((24.0, 45.0), (56.0, 77.0), (87.0, 107.0), (117.5, 130.5), (141.0, 161.0)):
        b = b.cut(en_pared(panal(centros_hex(22.0, y1 - y0), PARED + 0.2), "E", -(y0 + y1) / 2, 20.0))

    # ---------------- pared sur: USB + panal de salida frente a los drivers ----------------
    b = b.cut(caja(USB_X - USB_ANCHO / 2, USB_X + USB_ANCHO / 2, OY0 - 1, CY0 + 0.5, *USB_Z))
    b = b.cut(en_pared(panal(centros_hex(46, 26), PARED + 0.2), "S", 126.0, 23.5))

    # ---------------- piso: panal bajo la columna de drivers ----------------
    b = b.cut(panal(centros_hex(22, 98), PISO + 0.4).translate((119.5, -96.0, -PISO - 0.2)))

    # patas de goma
    for (x, y) in ESQUINAS:
        xi = x + (7 if x < CENTRO[0] else -7)
        yi = y + (7 if y < CENTRO[1] else -7)
        b = b.cut(cil_z(xi, yi, 10.5, -PISO - 0.1, -PISO + 1.0))
    return b


# ================================================================== TAPA
def pod_neopixel():
    X, Y = P(*NEO_C)
    z0 = H_INT + TAPA_E - 0.01
    pod = (cq.Workplane("XY").workplane(offset=z0).center(X, Y)
           .polygon(6, NEO_POD / math.cos(math.radians(30))).extrude(NEO_POD_H))
    pod = pod.faces(">Z").edges().chamfer(1.4)
    return pod


def hacer_tapa():
    t = cascaron(H_INT, H_INT + TAPA_E)
    t = t.faces(">Z").edges().chamfer(CHAFLAN_H)
    t = t.union(pod_neopixel())

    hol = 0.3
    ceja = caja(CX0 + hol, CX1 - hol, CY0 + hol, CY1 - hol, H_INT - 3, H_INT + 0.01)
    ceja = ceja.cut(caja(CX0 + hol + 1.6, CX1 - hol - 1.6, CY0 + hol + 1.6, CY1 - hol - 1.6, H_INT - 4, H_INT + 1))
    for (x, y) in ESQUINAS:
        ceja = ceja.cut(cil_z(x, y, D_COLUMNA + 1.0, H_INT - 4, H_INT + 1))
    for yk in MUESCA_DER:
        ceja = ceja.cut(caja(CX1 - 3, CX1 + 1, -yk - MUESCA_DER_ANCHO / 2, -yk + MUESCA_DER_ANCHO / 2, H_INT - 4, H_INT + 1))
    for (yk, ancho) in MUESCA_IZQ:
        ceja = ceja.cut(caja(CX0 - 1, CX0 + 3, -yk - ancho / 2, -yk + ancho / 2, H_INT - 4, H_INT + 1))
    t = t.union(ceja)

    ztop = H_INT + TAPA_E
    for (x, y) in ESQUINAS:
        t = t.cut(cil_z(x, y, D_M3, H_INT - 5, ztop + 1))
        t = t.cut(avellanado(x, y, ztop))

    # ventilador grande: panal hexagonal + anillo en relieve
    X, Y = P(*FAN_TOP_C)
    s, boca = FANS[FAN_TOP_NATIVO]
    t = t.cut(panal_circular(boca, TAPA_E + 0.4).translate((X, Y, H_INT - 0.2)))
    for dx in (-s / 2, s / 2):
        for dy in (-s / 2, s / 2):
            t = t.cut(cil_z(X + dx, Y + dy, D_TORN_FAN, H_INT - 1, ztop + 1))
    ranura = cil_z(X, Y, boca + 3.2, ztop - 0.5, ztop + 0.1).cut(cil_z(X, Y, boca + 1.6, ztop - 1, ztop + 1))
    t = t.cut(ranura)
    t = t.cut(cil_z(X + 46, Y + 30, 6.0, H_INT - 1, ztop + 1))   # cable del ventilador

    # LED D2
    t = t.cut(cil_z(*P(*LED_D2), 5.5, H_INT - 1, ztop + 1))
    t = t.cut(cil_z(*P(*LED_D2), 8.5, ztop - TRAZA_PROF, ztop + 1).cut(cil_z(*P(*LED_D2), 7.0, ztop - 2, ztop + 2)))

    # ---------------- anillo NeoPixel ----------------
    NX, NY = P(*NEO_C)
    z_bolsa = H_INT + DIF_E + NEO_ANILLO_E        # techo de la cavidad del anillo + difusor
    t = t.cut(cil_z(NX, NY, NEO_ANILLO_DE + 0.8, H_INT - 1, z_bolsa))
    z_pod_top = ztop + NEO_POD_H
    for i in range(NEO_N):
        a = angulo_led(i)
        v = (cq.Workplane("XY").rect(NEO_VENT_LARGO, NEO_VENT_ANCHO).extrude(z_pod_top - z_bolsa + 1)
             .edges("|Z").fillet(1.0)
             .rotate((0, 0, 0), (0, 0, 1), math.degrees(a))
             .translate((NX + NEO_R_LED * math.cos(a), NY + NEO_R_LED * math.sin(a), z_bolsa - 0.5)))
        t = t.cut(v)
    # marca del LED 0 y etiquetas de sectores (firmware: NeoPixelStatus.h)
    a0 = angulo_led(0)
    t = t.cut(cq.Workplane("XY").workplane(offset=z_pod_top - 0.6)
              .center(NX + 13.0 * math.cos(a0), NY + 13.0 * math.sin(a0)).circle(0.9).extrude(1))
    for (nombre, i0, i1) in NEO_SECTORES:
        a = (angulo_led(i0) + angulo_led(i1)) / 2
        r = 26.0
        try:
            t = t.cut(cq.Workplane("XY").workplane(offset=z_pod_top)
                      .center(NX + r * math.cos(a), NY + r * math.sin(a))
                      .text(nombre, 3.2, -0.6, kind="bold"))
        except Exception as e:
            print("texto omitido:", e)
    # anillo de acento alrededor de las ventanas
    t = t.cut(cil_z(NX, NY, 2 * (NEO_R_LED + NEO_VENT_LARGO / 2 + 1.6), z_pod_top - 0.5, z_pod_top + 1)
              .cut(cil_z(NX, NY, 2 * (NEO_R_LED + NEO_VENT_LARGO / 2 + 0.8), z_pod_top - 1, z_pod_top + 2)))
    t = t.cut(cil_z(NX, NY, 6.0, z_pod_top - 0.6, z_pod_top + 1).cut(cil_z(NX, NY, 4.4, z_pod_top - 1, z_pod_top + 2)))
    # pilotos de los tornillos del retenedor
    for k in range(3):
        a = math.radians(90 + 120 * k)
        t = t.cut(cil_z(NX + RET_R_TORN * math.cos(a), NY + RET_R_TORN * math.sin(a), D_M2_PILOTO, H_INT - 1, H_INT + 5.0))

    # trazas tipo PCB
    for tr in TRAZAS:
        pts = [P(*p) for p in tr]
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            L = math.hypot(x1 - x0, y1 - y0)
            ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
            seg = (cq.Workplane("XY").slot2D(L + TRAZA_ANCHO, TRAZA_ANCHO).extrude(TRAZA_PROF + 0.5)
                   .rotate((0, 0, 0), (0, 0, 1), ang)
                   .translate(((x0 + x1) / 2, (y0 + y1) / 2, ztop - TRAZA_PROF)))
            t = t.cut(seg)
        xe, ye = pts[-1]
        via = cil_z(xe, ye, 3.4, ztop - TRAZA_PROF, ztop + 1).cut(cil_z(xe, ye, 1.4, ztop - 1, ztop + 2))
        t = t.cut(via)

    for (x, y) in PRESION:
        Xp, Yp = P(x, y)
        t = t.union(cil_z(Xp, Yp, D_PRESION, Z_PCB_TOP + HOLG_PRESION, H_INT + 0.01))

    try:
        txt, (tx, ty), th = TEXTO
        t = t.cut(cq.Workplane("XY").workplane(offset=ztop).center(tx, -ty).text(txt, th, -0.6, kind="bold"))
    except Exception as e:
        print("texto omitido:", e)
    return t


# ================================================================== NeoPixel: difusor y retenedor
def hacer_difusor():
    """Se imprime con las gemas hacia arriba. Va dentro de la tapa, encima del anillo."""
    NX, NY = P(*NEO_C)
    d = cil_z(0, 0, NEO_ANILLO_DE + 0.3, 0, DIF_E).cut(cil_z(0, 0, 2 * NEO_R_LED - NEO_VENT_LARGO - 2, -1, DIF_E + 1))
    alto_gema = (TAPA_E + NEO_POD_H) - (DIF_E + NEO_ANILLO_E) - 0.2
    for i in range(NEO_N):
        a = angulo_led(i)
        g = (cq.Workplane("XY").rect(NEO_VENT_LARGO - 0.35, NEO_VENT_ANCHO - 0.35).extrude(alto_gema)
             .edges("|Z").fillet(0.8)
             .rotate((0, 0, 0), (0, 0, 1), math.degrees(a))
             .translate((NEO_R_LED * math.cos(a), NEO_R_LED * math.sin(a), DIF_E - 0.01)))
        d = d.union(g)
    return d


def hacer_retenedor():
    r = cil_z(0, 0, RET_DE, 0, RET_E).cut(cil_z(0, 0, RET_DI, -1, RET_E + 1))
    for k in range(3):
        a = math.radians(90 + 120 * k)
        r = r.cut(cil_z(RET_R_TORN * math.cos(a), RET_R_TORN * math.sin(a), D_M2, -1, RET_E + 1))
    # salida de los 3 cables (5V, GND, DIN) hacia P2
    r = r.cut(caja(-4, 4, -RET_DE / 2 - 1, -RET_DI / 2 + 1, -1, RET_E + 2))
    return r


# ================================================================== ADAPTADORES
def adaptador(nativo, medida, espesor):
    s_n, _ = FANS[nativo]
    s_m, boca_m = FANS[medida]
    a = (cq.Workplane("XY").box(nativo, nativo, espesor, centered=(True, True, False))
         .edges("|Z").chamfer(4.0))
    a = a.faces(">Z").edges().chamfer(0.6)
    a = a.cut(cq.Workplane("XY").circle(boca_m / 2).extrude(espesor + 1).translate((0, 0, -0.5)))
    for dx in (-s_n / 2, s_n / 2):
        for dy in (-s_n / 2, s_n / 2):
            a = a.cut(cil_z(dx, dy, D_M3, -1, espesor + 1))
            a = a.cut(avellanado(dx, dy, espesor))
    for dx in (-s_m / 2, s_m / 2):
        for dy in (-s_m / 2, s_m / 2):
            a = a.cut(cil_z(dx, dy, D_M3, -1, espesor + 1))
            a = a.cut(cq.Workplane("XY").center(dx, dy).polygon(6, TUERCA_M3 / 0.866).extrude(2.6).translate((0, 0, -0.01)))
    return a


ADAPT_TAPA = [40, 50, 60, 70]
ADAPT_LAT = [25, 30]


# ================================================================== salida
def piezas():
    p = {"base": hacer_base(), "tapa": hacer_tapa(),
         "difusor_neopixel": hacer_difusor(), "retenedor_neopixel": hacer_retenedor()}
    for m in ADAPT_TAPA:
        p[f"adaptador_tapa_{m}mm"] = adaptador(FAN_TOP_NATIVO, m, 4.0)
    for m in ADAPT_LAT:
        p[f"adaptador_lateral_{m}mm"] = adaptador(FAN_LAT_NATIVO, m, 3.5)
    return p


def main(dir_out="salida"):
    os.makedirs(dir_out, exist_ok=True)
    for n, s in piezas().items():
        obj = s.rotate((0, 0, 0), (1, 0, 0), 180) if n == "tapa" else s   # tapa boca abajo
        cq.exporters.export(obj, os.path.join(dir_out, f"{n}.step"))
        cq.exporters.export(obj, os.path.join(dir_out, f"{n}.stl"), tolerance=0.05, angularTolerance=0.2)
        print("ok", n)


if __name__ == "__main__":
    main()
