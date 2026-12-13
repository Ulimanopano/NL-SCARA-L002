# Carcasa para la placa SCARA_LASER_1cara (v2)

Carcasa imprimible para la placa de control de `hardware/pcb/`, con estilo tecnológico
(esquinas achaflanadas, rejillas hexagonales, trazas tipo PCB grabadas en la tapa),
dos ventiladores y el **anillo NeoPixel de estado** en la tapa.

![Carcasa cerrada](render_v2_cerrada.png)

| Tapa | Base |
|:---:|:---:|
| ![Tapa](render_v2_tapa.png) | ![Base](render_v2_base_frente.png) |

## Qué tiene

- **Ventilador grande en la tapa, sobre el ESP32 (U17)**, soplando hacia abajo a través de una
  rejilla hexagonal. Patrón nativo de **80 mm**; con adaptador: **40, 50, 60, 70 mm**.
- **Ventilador chico lateral**, en la pared del lado del MP1584, a la altura de los disipadores y
  alineado con la columna de los 4 A4988 (U4, U3, U5, U6). Patrón nativo de **40 mm**; con
  adaptador: **25 y 30 mm**.
- **Anillo NeoPixel WS2812B de 16 LEDs** (el que usa `firmware/FluidNC/src/NeoPixelStatus.h`,
  GPIO15, conector **P2**: 5 V, GND, NEO) en un módulo hexagonal de la tapa: 16 ventanas con un
  difusor y las etiquetas de cada sector grabadas:

  | LEDs | Sector | Color en firmware |
  |---|---|---|
  | 0–3 | X (J1, hombro) | rojo |
  | 4–7 | Y (J2, codo) | verde |
  | 8–11 | Z | azul |
  | 12–13 | A | naranja |
  | 14–15 | T (herramienta) | — |

  El punto grabado junto a la ventana del LED 0 indica cómo orientar el anillo. Si tu anillo
  numera al revés, cambia `NEO_HORARIO` o `NEO_GIRO0` y regenera.
- Los ventiladores son de 12 V y van a la bornera **J4 "Ventiladores 12V"** (cada uno tiene su paso
  de cable).

## Archivos

| Archivo | Qué es |
|---|---|
| `carcasa_scara_pcb.py` | Modelo paramétrico (CadQuery). Todo se ajusta desde los parámetros del inicio. |
| `salida/base` | Caja con postes, topes, ventanas, ventilador lateral y rejillas |
| `salida/tapa` | Tapa con ventilador, módulo NeoPixel, trazas y pines de presión (STL ya volteado) |
| `salida/difusor_neopixel` | Aro con 16 "gemas" que asoman por las ventanas |
| `salida/retenedor_neopixel` | Aro que sujeta el anillo por debajo de la tapa |
| `salida/adaptador_tapa_{40,50,60,70}mm` | Adaptadores del ventilador superior |
| `salida/adaptador_lateral_{25,30}mm` | Adaptadores del ventilador lateral |
| `verificar.py` + `componentes_pcb.json` | Revisa choques contra la placa y los componentes |

Cada pieza viene en `.step` (SolidWorks) y `.stl` (impresión).
Regenerar: `pip install cadquery` y `python carcasa_scara_pcb.py`. Verificar: `python verificar.py`.

## SolidWorks

Los `.step` de `salida/` se abren directo en SolidWorks. El ensamble nativo no se incluye en el
repositorio por su tamaño; `exportar_ensamble.py` genera las piezas ya colocadas en coordenadas de
ensamble (Y hacia arriba, 0 = piso interior) en `salida_ensamble/`.

## Medidas

- Base: **150 × 150 × 46.5 mm** (exterior). Altura interior 44 mm; la placa queda a 6 mm del piso.
- Altura con tapa: 49.5 mm (52.5 en el módulo NeoPixel), más el grosor del ventilador superior.

### Alturas de componentes consideradas (sobre la cara superior de la placa)

| Componente | Altura | Supuesto |
|---|---:|---|
| A4988 (U3–U6) | 19.5 mm | zócalo hembra 8.5 + PCB 1.6 + disipador ~9 |
| ESP32 DevKit (U17) | 14 mm | zócalo hembra 8.5 + PCB + módulo |
| INA219 (U18–U22) | 20 mm | header 8.5 + PCB + bornera (el módulo empieza a ~16 mm) |
| Headers de motor H1–H4 | 25 mm | Dupont + curva del cable |
| P1 (12 V, entrada vertical) | 25 mm | bornera + cable |
| Borneras KF128, P2, J4 | 11 mm | |
| Pines láser J2/J3 | 20 mm | con Dupont |

Si usas zócalos o disipadores más altos, sube `H_INT`.

## Sujeción de la placa

La placa no tiene barrenos de montaje:

- **19 postes de apoyo** (Ø7 × 6 mm) en zonas sin pads THT (≥4 mm de cualquier pad).
- **8 topes** en el borde que la centran (0.3 mm de holgura).
- **5 pines en la tapa** que la presionan desde arriba en zonas libres (0.2 mm de juego).

## Aberturas

- **Izquierda:** ventanas para las 5 borneras KF128 y P2; muescas para P1 (12 V) y J2/J3 (láser).
- **Derecha:** 4 muescas para los cables de motor (pasan sobre los INA219) y panales de salida
  entre ellas.
- **Inferior:** USB del ESP32 (13 × 16 mm, con o sin zócalo) y panal de salida frente a los drivers.
- **Piso:** panal bajo la columna de drivers.
- **Tapa:** ventana para el LED D2 (la traza grabada llega hasta ella).

## Armado del NeoPixel

1. Suelda 3 cables al anillo (5V, GND, DIN) y llévalos a **P2** (5 V, GND, NEO).
2. Mete el **difusor** en la tapa desde abajo, con las gemas en las ventanas.
3. Pon el **anillo** encima con los LEDs hacia el difusor y el LED 0 junto al punto grabado.
4. Atornilla el **retenedor** con 3 tornillos M2 × 6 autorroscantes; la ranura del aro es la
   salida de los cables.

## Tornillería

| Qty | Pieza | Uso |
|---:|---|---|
| 4 | Inserto térmico M3 (Ø4 × 5) + M3×8 avellanado | Tapa a base (autorroscante: `D_PILOTO = 2.6`) |
| 4 | M3/M4 + tuerca, o tornillo de ventilador | Ventilador 80 mm |
| 4 | M3 + tuerca | Ventilador 40 mm |
| 3 | M2 × 6 autorroscante | Retenedor del NeoPixel |
| 4+4 | M3 avellanado + tuerca, M3 + tuerca atrapada | Cada adaptador |
| 4 | Pata de goma Ø10 | Bajo el piso |

## Impresión

- Base y tapa en PETG o PLA oscuro (el STL de la tapa ya viene boca abajo). 0.2 mm, 3 perímetros,
  20 % de relleno, sin soportes (las ventanas son puentes cortos).
- **Difusor** en PETG/PLA natural, blanco o transparente, gemas hacia arriba, 100 % de relleno.
- Las trazas y textos grabados (0.6 mm) se ven mejor con 0.12–0.16 mm de capa en la tapa, o
  rellenos con pintura de otro color.

## Pendiente / a revisar

- Falta confirmar en físico que ajusta con la placa actual de `hardware/pcb/`. Si no coincide el
  contorno o las borneras, ajusta `CONTORNO`, `VENT_IZQ`, `APOYOS` y `PRESION`.
- El anillo de 16 LEDs se supuso de 45 mm de diámetro exterior con LEDs a r = 19 mm; mide el tuyo
  y ajusta `NEO_ANILLO_DE` y `NEO_R_LED` si difiere.
- Los renders `render_explosionado.png` y `render_base.png` son de la v1.
