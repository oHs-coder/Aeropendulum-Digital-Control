# Aeropéndulo: identificación y control digital

![MATLAB](https://img.shields.io/badge/MATLAB-modelado-orange) ![Control](https://img.shields.io/badge/Control-LGR%20%7C%20PID%20digital-blue) ![License](https://img.shields.io/badge/License-MIT-green)

> *Experimental identification (free response + step test) and digital control of a propeller-driven pendulum: ZOH discretization, root-locus PID design, segmented two-zone control and a MATLAB serial oscilloscope for real-time tests.*

Proyecto final de **Control** (Ingeniería Electrónica, Universidad Distrital Francisco José de Caldas). Se construyó un aeropéndulo (brazo ≥ 30 cm, hélice-motor, rango ≈ ±90°), se identificó su dinámica con datos reales y se implementaron controladores digitales en un microcontrolador, con una interfaz propia en MATLAB para fijar la referencia en tiempo real sin reprogramar.

📄 [Informe completo (PDF)](report/Aeropendulo_Proyecto_Final_Control.pdf)

## 1. Identificación del modelo

**Respuesta libre → parámetros de 2.º orden.** Se recortó la oscilación amortiguada (t ∈ [3,816; 7,5] s), se centró en el equilibrio, se filtró (Butterworth 2.º orden, 5 Hz, `filtfilt`) y se aplicó el **decremento logarítmico** a los dos primeros picos.

| Parámetro | Valor |
|---|---:|
| θ_eq | −89,51° |
| ζ | 0,1883 |
| ω_d | 6,800 rad/s |
| ω_n | 6,924 rad/s |
| B/J_a = 2ζω_n | 2,607 |
| α = ω_n² | 47,94 |

**Ganancia estática (escalón en PWM).** Alrededor del punto de operación θ₀ ≈ −14,26°, u₀ ≈ 191: Δθ ≈ 75,44° para Δu ≈ 191, o sea K_θ = 0,3950 °/PWM y K_p = α·K_θ ≈ 18,94.

```
            18,94
G(s) = ─────────────────      (PWM → ángulo, incremental)
        s² + 2,607 s + 47,94
```

<p align="center">
<img src="docs/figures/fig2_picos.png" width="48%" alt="Picos para el decremento logarítmico">
<img src="docs/figures/fig3_modelo_vs_medido.png" width="48%" alt="Modelo vs medido">
</p>

**Discretización.** Con t_r ≈ 0,1731 s se tomó T_s ≈ 0,018 s (promedio de t_r/12 y t_r/8) y retención de orden cero:

```
Gz(z) = (0,003026 z + 0,002979) / (z² − 1,939 z + 0,9541)
```

<p align="center"><img src="docs/figures/fig5_lazo_abierto.png" width="60%" alt="Continuo vs discreto"></p>

## 2. Control segmentado en dos zonas

Por las no linealidades del sistema se dividió el rango en dos controladores. Error `e[k] = θ_ref − θ` con zona muerta de ±1°, saturación 0 ≤ u ≤ 255 y T_s = 18 ms. El ángulo se mide con un sensor MPU6050.

| Zona | Controlador | Detalle |
|---|---|---|
| **−90° a 0°** | Integrador incremental | `Δu[k] = K_I·e[k]`, K_I = 0,05602, |Δu| ≤ 30 |
| **0° a 90°** | PID digital por LGR | `C(z) = 20·(z−0,7587)²(z−0,8826) / [z(z−1)(z−0,05744)]` más compensación *PWM hold* |

**Diseño por LGR (zona positiva).** Especificaciones: t_s deseado = 75 % del t_s en lazo abierto (2,88 s → 2,16 s) y sobreimpulso 10 % ⇒ ζ = 0,5912, ω_n = 3,13 rad/s. El polo dominante en el plano z es z_d = 0,8826 ± 0,1371j. Se completó la fase con un compensador adelanto/atraso. La condición de magnitud dio K ≈ 58, y en la implementación se usó **K = 20**. Los 5 polos de lazo cerrado quedaron dentro del círculo unitario.

<p align="center">
<img src="docs/figures/fig7_lgr.png" width="48%" alt="Lugar de las raíces">
<img src="docs/figures/fig6_integrador.png" width="48%" alt="Simulación del integrador">
</p>

**PWM hold:** para compensar gravedad, fricción y el empuje no lineal de la hélice, se impone un PWM mínimo según el ángulo (por ejemplo, 190–200 cerca de 0–20° y ≈ 2–5 por encima de 50°). La tabla experimental completa está en el informe.

Ecuación en diferencias implementada (zona positiva):

```
u[k] = 1,05744·u[k−1] − 0,05744·u[k−2] + 20·e[k] − 48·e[k−1] + 38,2977·e[k−2] − 10,1609·e[k−3]
```

## 3. Interfaz de osciloscopio en MATLAB

App con `uifigure` y `serialport` (115200 baudios): envía referencias en grados, grafica θ(t) cruda y filtrada (IIR de primer orden, α = 0,15), calcula tiempo de respuesta (banda ±2°) y sobreimpulso, y ejecuta secuencias automáticas de referencias para pruebas repetibles. Lectura cada 20 ms (≈ 50 Hz).

## 4. Resultados experimentales

<p align="center"><img src="docs/figures/fig9_experimental.png" width="65%" alt="Respuesta experimental"></p>

- **−90° a ≈ −20°:** respuesta suave y estable, sobreimpulso prácticamente nulo y error estacionario reducido.
- **0° a 90°:** seguimiento estable y repetible **hasta ≈ 45°**. Por encima se degrada, con oscilaciones y más sobreimpulso, sobre todo para referencias mayores a 20°.

## Limitaciones

- **No se logró controlar todo el rango positivo (0–90°) con un único modelo lineal y un controlador fijo.** El informe atribuye la degradación a dinámicas no modeladas: no linealidad del empuje de la hélice, fricción variable y efectos aerodinámicos.
- Entre el T_s de diseño del lazo con LGR (0,061 s) y el implementado (0,018 s) hay una diferencia. Se usó el valor más corto porque dio mejores respuestas en la planta física.
- El objetivo inicial incluía un segundo controlador por el método de Bode, pero el informe solo desarrolla el integrador y el PID por LGR.

**Trabajo futuro:** control no lineal, adaptativo o por ganancia programada para ampliar el rango controlable.

## Estado del repositorio

Contiene el informe con el análisis completo. **El código de MATLAB y el firmware del microcontrolador todavía no están publicados aquí.**

## Autores

Julian Santiago Moreno Cucaita · Elvis Salazar Méndez · Hosman Javier Nieto Cruz. Universidad Distrital Francisco José de Caldas, Bogotá.

## Licencia y atribución

[MIT](LICENSE). **Si usas o te basas en este trabajo, menciona a sus autores** ([`CITATION.cff`](CITATION.cff)).

## Referencias

K. Ogata, *Ingeniería de control moderna*, 5.ª ed., Pearson, 2010. · D. M. Ovalle Martínez, *Sistemas de Control Digital: Teoría, Simulación y Práctica*.
