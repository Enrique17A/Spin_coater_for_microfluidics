# Identificación y control de velocidad

Entrada: throttle DShot (48 a 2047). Salida: velocidad en rpm. Periodo de muestreo: 10 ms. El desarrollo completo en MATLAB, con sus gráficas, está en [identificacion_planta.pdf](identificacion_planta.pdf).

## 1. Medición de velocidad

El sensor genera 30 pulsos por vuelta. El periodo entre pulsos se mide con MCPWM capture a 80 MHz. El firmware final promedia la última vuelta completa, con una ventana máxima de 50 ms, y aplica una mediana de 3 muestras. Promediar la vuelta cancela los errores de posición de las ranuras y la excentricidad del disco. También se descartan los pulsos que llegan antes de la mitad del periodo anterior.

## 2. Curva estática

![Curva estática](img/curva_estatica.png)

- Zona lineal con chuck (throttle 80–460): rpm ≈ 6.46·throttle − 70.8.
- Con chuck hay una irregularidad cerca de 3000 rpm y un estancamiento alrededor de 3700 rpm.
- Sin chuck ninguna de las dos aparece hasta 4670 rpm (throttle 700).

## 3. Modelo dinámico

Se aplicaron escalones pequeños alrededor de varios puntos de operación y se ajustó a cada uno un modelo de primer orden con retardo. El modelo nominal es la mediana de los 15 escalones con ajuste mayor al 50 % en la zona de throttle 100–400:

```
G(s)  = 6.766 · e^(−0.009 s) / (0.300 s + 1)
Gd(z) = z^-1 · (0.03245 z + 0.1897) / (z − 0.9672)      Ts = 0.01 s
```

La planta no es lineal en todo el rango. Cerca de 500 rpm la ganancia sube a unas 10 rpm/unidad y la constante de tiempo a 1 s; en la zona alta la ganancia baja a 3.4–4.2 rpm/unidad.

## 4. Controlador

![Lazo de control](img/lazo_control.png)

```
u = tabla(ref) + 0.09 · dref/dt + Kp · e + I
Kp = 0.3337     Ki = 1.2119     50 ≤ u ≤ 720
```

- **PI:** calculado con `pidTuner` sobre Gd(z). Margen de fase de 81.9°, margen de ganancia de 24 dB.
- **Feedforward estático:** tabla rpm → throttle interpolada, obtenida de la curva estática.
- **Feedforward de aceleración:** compensa la inercia durante las rampas.
- **Anti-windup:** el integrador se congela mientras la salida está saturada en el sentido del error.
- **Arranque:** el motor no tiene sensores internos, así que recibe un impulso de throttle 160 hasta superar 250 rpm, con 3 intentos.

![Evolución del control](img/evolucion_control.png)

La misma receta de 10 pasos con las tres versiones del control. El eje del error está recortado a ±250 rpm; lo superan la bajada a 2000 rpm/s, cerca del segundo 62, en las dos primeras versiones, y el frenado final en las tres. El firmware final limita la rampa a 1000 rpm/s.

## 5. Estabilidad y banda a evitar

![Estabilidad](img/estabilidad_banda.png)

A 3000 rpm aparece una oscilación con periodo de 2 a 3 s que crece durante la corrida, hasta 88 rpm sobre la consigna. A 2600 y 3200 rpm la desviación estándar es de 0.6 rpm.

## 6. Seguridad en el firmware

| Condición | Respuesta |
|---|---|
| Velocidad medida mayor a 5000 rpm | corte del throttle en 2 s y error en pantalla |
| Motor detenido 0.5 s durante el giro | nuevo impulso de arranque |
| 3 arranques fallidos | error en pantalla |
| Tapa abierta (si se instala el interruptor) | corte y error |

## Reproducir el análisis

```matlab
run('matlab/configurar_rutas.m')   % agrega los datos a la ruta
cd data/identificacion
identificacion                     % requiere System Identification y Control System Toolbox
cd ../corridas
plot_control                       % una corrida y comparación de todas
plot_receta                        % receta de 10 pasos de data/control
```

Las figuras de esta página se regeneran con `python tools/generar_figuras.py`.
