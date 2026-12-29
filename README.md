# RWIP-Control-LGR-Bode
Diseño e implementación de un péndulo invertido con rueda de reacción (RWIP), modelado mediante las leyes de Newton. Incluye controladores digitales LGR y PI con adelanto, simulaciones en MATLAB/Simulink y validación experimental con Arduino UNO, sensor AS5600 y puente H BTS7960.

# Péndulo invertido con rueda de reacción (RWIP)

### Diseño de controladores LGR y PI con adelanto

**Universidad Distrital Francisco José de Caldas**  
Ingeniería Electrónica — Control I

**Autores:**
- Diego Ernesto Gómez Poveda
- Andrés Daniel Vargas Ortiz

---

## Descripción del proyecto

Diseño, modelamiento e implementación de un péndulo
invertido con rueda de reacción (RWIP), estabilizado
mediante dos controladores digitales:

- Lugar Geométrico de las Raíces (LGR).
- PI con red de adelanto diseñado por Bode.

El sistema utiliza Arduino UNO, un sensor AS5600 y un
motor DC 775 controlado mediante el puente H BTS7960.

![Prototipo RWIP](figuras/prototipo.jpg)

## Informe técnico

**[Leer informe completo en PDF](Informe_Final_RWIP.pdf)**

---

## Modelo dinámico

Se obtuvo la función de transferencia aplicando
las leyes de Newton y Kirchhoff:

$$
G(s)=\frac{-2.90363s}
{s^3+1.93905s^2-75.87495s-111.65314}
$$

### Tiempo de muestreo

Se utilizó:

$$
T_s=0.01\ \text{s}=10\ \text{ms}
$$

Frecuencia de control: **100 Hz**.

La implementación emplea Timer2 del Arduino UNO.

---

## Controlador LGR

El controlador discreto diseñado fue:

$$
C_{LGR}(z)=-1700
\frac{(z-0.94)(z-0.97)}{z(z-1)}
$$

### Ecuación en diferencias

$$
u[k]=u[k-1]-1700e[k]+3247e[k-1]
-1550.06e[k-2]
$$

Implementación en Arduino:

```cpp
float calcularLGR(float e) {
    return u1
         - 1700.0 * e
         + 3247.0 * e1
         - 1550.06 * e2;
}
```

---

## Controlador PI con adelanto

Diseñado mediante respuesta en frecuencia.

**Margen de fase obtenido: 59.95°**

### Función de transferencia discreta

$$
C_B(z)=
\frac{-1616.46193z^2+3090.95088z-1477.28657}
{z^2-0.88095060z-0.11904940}
$$

### Ecuación en diferencias

$$
\begin{aligned}
u[k]={}&0.88095060u[k-1]\\
&+0.11904940u[k-2]\\
&-1616.46193e[k]\\
&+3090.95088e[k-1]\\
&-1477.28657e[k-2]
\end{aligned}
$$

Implementación en Arduino:

```cpp
float calcularBode(float e) {
    return 0.8809505985 * u1
         + 0.1190494015 * u2
         - 1616.4619331 * e
         + 3090.9508838 * e1
         - 1477.2865742 * e2;
}
```

---

## Resultados experimentales

| Parámetro | LGR | PI con adelanto |
|---|---|---|
| Tiempo de regulación | 262.02 s | 267.57 s |
| Error RMS | 0.194° | 0.218° |
| Muestras dentro de ±0.5° | 98.2% | 98.0% |

Los dos controladores lograron regular la posición
angular y recuperar perturbaciones manuales.

Estos resultados describen el comportamiento angular
experimental, no una demostración de estabilidad
interna asintótica.

---

## Componentes utilizados

- Arduino UNO
- Motor DC 775
- Sensor magnético AS5600
- Puente H BTS7960
- Rueda de reacción impresa en 3D
- MATLAB y Simulink

## Herramientas

**Arduino IDE | MATLAB | Simulink | LaTeX**

---

## Documentación

El informe completo incluye:

- Modelamiento dinámico por Newton.
- Obtención de la función de transferencia.
- Diseño del controlador LGR.
- Diseño PI con adelanto por Bode.
- Ecuaciones en diferencias.
- Implementación digital con Timer2.
- Simulaciones y resultados experimentales.

**[Consultar documento completo](Informe_Final_RWIP.pdf)**
