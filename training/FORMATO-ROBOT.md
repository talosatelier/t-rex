# Cambios del formato

**`robot_montado/2` — 22-12-2026, noche.** Un fichero `/1` ya no se lee: el generador para y lo dice. Se rehace con `juntos/hace_robot.py`; no hay que tocarlo a mano.
| Qué cambia | Por qué |
|---|---|
| `juntas[].tope_origen` (obligatorio) y `tope_medido_grados` (obligatorio en un «montado») | un tope no se sabía de dónde salía. El generador exige 2° entre lo medido y el tope |
| `procedencia` (obligatoria en un «montado»): huellas de mallas, STL de origen, tablas de masas, topes y recibo del montaje, y `huella_robot` | «montado» era una palabra que nadie comprobaba |
| `masa_total_g` desaparece; con báscula, `masa_bascula_g` | era la suma de las propias piezas: no podía fallar |
| `piezas[].origen` y `servos[].origen` obligatorios, de una lista cerrada (se añade `calculado`) | de ahí sale cuánto varía cada eslabón al entrenar |
| Seis grupos de choque en vez de dos: `pata_L/R`, `cadera_L/R`, `torso` | las patas atravesaban la bandeja, los brazos y su propia cadera sin que el modelo lo viera |
| En un «montado», lo que antes era aviso ahora para | platos fuera de su eje, patas no simétricas, suelas que no son espejo, cuerpos sin piezas |
| `modelos/<robot>.json` trae además `huella_robot` y `varia` | las usan `corre.py`, `entrena.py`, `evalua.py` y `azar.py` |

## Formas de choque que saca ahora el generador
Nombre exacto del `geom` en el MJCF. Suelo: solo las dos suelas. `contype`/`conaffinity` salen de `chocan_entre_si`; la primera pareja sigue siendo `pata_L`–`pata_R` (bits 1 y 2) y **no se mueve de sitio**.
| `geom` (`_L` y `_R`) | Cuerpo del MJCF | Grupo | De qué sale |
|---|---|---|---|
| `left_foot_collision`, `right_foot_collision` | `ankle_left`, `ankle_right` | `pata_L/R` y suelo | contorno de la suela, 6 mm de alto |
| `pie_L`, `pie_R` | los mismos | `pata_L/R` | casco de pie y tres garras |
| `tibia_L`, `tibia_R` | `leg`, `leg_2` | `pata_L/R` | casco de espinilla y servo 9 |
| `muslo_L`, `muslo_R` | `upper_leg_left`, `upper_leg_right` | `pata_L/R` | casco de muslo, tapa y servo 5 |
| `escuadra_L`, `escuadra_R` | `hip_l`, `hip_l_2` | `cadera_L/R` | casco de la escuadra |
| `bloque_L`, `bloque_R` | `yaw2roll`, `bearing_roll` | `cadera_L/R` | casco del bloque |
| `bandeja` | `trunk_base` | `torso` | caja, 3 mm más estrecha por lado y hasta z 125 |
| `tapa_bateria` | `trunk_base` | `torso` | casco de la tapa |
| `brazo_izq`, `brazo_der` | `trunk_base` | `torso` | casco de cada brazo |
| `borde_carcasa_L`, `borde_carcasa_R` | `trunk_base` | `torso` | casco del canto de abajo de la carcasa, a cada lado |

Parejas: `pata_L`–`pata_R`, `pata_L`–`torso`, `pata_R`–`torso`, `cadera_L`–`pata_L`, `cadera_R`–`pata_R`, `cadera_L`–`cadera_R`. (`robot_previsto.json` sigue con las suyas: suelas, `left_pie_choque`, `left_tibia_choque`, `left_muslo_choque` y las tres `right_`.)
Cráneo, mandíbula, cuello y cola **no tienen forma aquí**: en el andar se vigilan con `puntos_bajos`.

# `robot_montado.json`: el robot en un solo fichero

Va en `paquete/robots/robot_montado.json`. De ahí sale todo lo del robot: `robot_a_mjcf.py` lo convierte en MJCF y ningún otro guion lleva medidas escritas.
Ejemplo completo: `paquete/robots/robot_previsto.json` (lo de hoy, con masas previstas).

```
python robot_a_mjcf.py robots/robot_montado.json modelos/     # MJCF + resumen; para si algo no cuadra
python prueba_generador.py                                    # con lo de hoy sale el mismo modelo; y rechaza 23 ficheros mal hechos
python prueba_choques.py                                      # los choques del fichero llegan vivos a la simulación
```

**Marco y unidades.** x adelante, y izquierda, z arriba, el del modelo del vídeo. Robot en reposo: todas las juntas a 0. Milímetros, gramos, grados, inercias en g·mm².

| Campo | Qué es |
|---|---|
| `formato` | `"robot_montado/2"` |
| `estado` | `"montado"` o `"previsto"`. **Con `previsto` no se entrena**, y «montado» pide `procedencia` completa |
| `nombre`, `nota` | texto libre |
| `suelo_z_mm` | altura del suelo en reposo (0) |
| `tronco_origen_mm`, `imu_mm` | punto de referencia del tronco (0, 0, 122) y sitio del sensor de inclinación. **El segundo cambia lo que ve la política**: poner el de la placa montada |
| `flexion_de_pie_grados` | rodilla de la postura de partida (40; el reposo son 32,3). La postura la calcula el generador, con el centro de masas sobre el centro de la suela |
| `pegados` | cuerpos que no giran al andar y se suman a otro: `{"cola": "torso", "brazos": "torso", "mandibula": "cabeza"}` |
| `masa_bascula_g` | opcional: lo que pese el robot entero **en la báscula**. Si las piezas no suman eso (±0,5 g), para |
| `procedencia` | la escribe `hace_robot.py`: `mallas`, `piezas` (STL de cada zona), `masas`, `topes`, `montaje` (pasos, limpios, sin colocar), `pendiente` y `huella_robot`. Si el fichero se cambia a mano después, la huella no coincide y un «montado» se rechaza |

**Cuerpos**: `torso`; por pata `giro_L balanceo_L muslo_L tibia_L pie_L` (y `_R`); `cuello`, `horquilla_cabeza`, `puente_cabeza`, `cabeza`; más los de `pegados`.

**`juntas`**, las 14 que se mueven: `giro_ balanceo_ cabeceo_ rodilla_ tobillo_` (`L` y `R`), `cuello_cabeceo cabeza_cabeceo cabeza_giro cabeza_balanceo`.
```
{"nombre": "rodilla_L", "padre": "muslo_L", "punto_mm": [-10.9, 58.0, 68.87], "eje": "y",
 "tope_grados": [-62, 38.5], "tope_medido_grados": [-64, 40.5], "tope_origen": ["medido el …: libre hasta −64°, choca a −64,5° escuadra–pie; −2° de margen", "…"]}
```
- `punto_mm`: un punto del eje. `eje`: `x` (balanceos), `y` (cabeceos, rodilla, tobillo) o `z` (giros). Si un eje montado no queda paralelo, el formato no lo admite: avisar.
- `tope_grados`: lo que gira de verdad antes de chocar, contado desde el reposo y girando a derechas alrededor de +x, +y o +z. En `rodilla_`, + es estirar. En la pata derecha, giro y balanceo llevan los signos cambiados. Son los topes **montados** (piezas, cables), no los del servo.
- `tope_medido_grados`: hasta dónde gira libre con las piezas de verdad (`andar/rev/mide_topes.py`). El tope tiene que quedar al menos 2° por dentro. `tope_origen`: de dónde sale cada uno, y si algo lo acorta más.

**`servos`**, los 15 (las 14 juntas más `mandibula`). Pesan aquí: no repetirlos en `piezas`.
```
{"nombre": "rodilla_L", "modelo": "XL330-M288-T", "cuerpo": "muslo_L", "masa_g": 18, "centro_mm": [..], "inercia_g_mm2": [..],
 "plato_mm": [..], "plato_hacia": [0, 1, 0], "caja_mm": [[..], [..]], "origen": "ficha"}
```
- `cuerpo`: el lado donde va la carcasa; tiene que ser uno de los dos de su junta.
- `modelo`: `XL330-M288-T` o `XC330-M288-T`. De aquí sale el motor de cada junta.
- `plato_mm`, `plato_hacia`: centro y dirección del plato. Avisa si queda a más de 0,5 mm del eje de la junta. `caja_mm` es informativa.

**`piezas`**, todo lo demás: impresas, batería, placas, cables y tornillos, cada una en su cuerpo.
```
{"id": "bastidor", "cuerpo": "torso", "masa_g": 31.58, "centro_mm": [29.7, -0.3, 148.6], "inercia_g_mm2": [Ixx, Iyy, Izz, Ixy, Ixz, Iyz], "origen": "laminado"}
```
- `inercia_g_mm2`: respecto al **centro de la pieza** y con los ejes del robot en reposo. Ixy, Ixz e Iyz son los términos fuera de la diagonal del tensor (con su signo: Ixy = −Σ m·x·y).
  Desde CAD: volumen del sólido a densidad 1 × (masa real / volumen). Una caja de lados a, b, c: Ixx = m(b² + c²)/12.
- `origen`, obligatorio: `pesado`, `medido`, `laminado`, `ficha`, `calculado`, `supuesto` o `prevista: …`. El generador suma los gramos de cada clase y los dice al empezar, y de ahí saca cuánto varía cada eslabón al entrenar (tabla `TOLERANCIA` de `robot_a_mjcf.py`, con el porqué de cada número).

**`choques`**: solo lo que se puede tocar al andar. Con el suelo chocan solo las suelas.
```
{"nombre": "suela_L", "cuerpo": "pie_L", "grupo": "pata_L", "tipo": "suela", "contorno_mm": [[x, y], ...], "z_mm": 0, "alto_mm": 6}
{"nombre": "tibia_L", "cuerpo": "tibia_L", "grupo": "pata_L", "tipo": "caja", "min_mm": [..], "max_mm": [..]}
{"nombre": "muslo_L", "cuerpo": "muslo_L", "grupo": "pata_L", "tipo": "convexo", "puntos_mm": [[x, y, z], ...]}
```
- Una `suela` por pie, con el contorno **que apoya** (unos 14 puntos bastan). Se usa su casco convexo: si la suela tiene entrantes, no los ve.
- `convexo`: también casco convexo. Una pieza cóncava se parte en varias.
- `chocan_entre_si`: parejas de grupos que se tocan, p. ej. `[["pata_L", "pata_R"], ["pata_L", "cola"]]`. Lo que no esté aquí se atraviesa.

**`puntos_bajos`**: puntos de cola, barbilla o panza que no deben tocar el suelo (`{"nombre", "cuerpo", "punto_mm"}`). Si uno baja de z = 0, cuenta como caída. **Poner los del robot montado**: hoy son 8, a ojo sobre el modelo del vídeo.

**`dibujo`** (opcional): cajas que solo se pintan.

## Lo que aún no admite
Una junta más para la boca (`passive_boca`): hoy `mandibula` va pegada a `cabeza` y las juntas son 14 justas. Qué falta, en el `INFORME.md` de `andar/`.

## Qué comprueba el generador
15 servos y 14 juntas con su nombre; masas > 0; inercias posibles; nada repetido; el total contra la báscula, si se pesó; el reposo dentro de los topes; cada tope con su origen y 2° de margen; cada pieza con el suyo; en un «montado», la procedencia y que nadie lo haya cambiado después; cada servo en uno de los lados de su junta; suelas en el suelo; de pie no se toca nada ni hay un punto bajo el suelo.
Avisa, sin parar (y en un «montado», para): cuerpos sin piezas, platos fuera de su eje, juntas no simétricas, suelas que no son espejo. Avisa siempre sin parar: postura a menos de 3° de un tope.

**No comprueba** que las piezas quepan, se monten o aguanten, ni que los topes y los centros de masas sean ciertos: eso viene en el fichero. Tampoco puede abrir los STL: que las huellas de `procedencia` son las de hoy lo comprueba `hace_robot.py`, que es quien los tiene.
