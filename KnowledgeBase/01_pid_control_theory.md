# Síntesis Técnica: Teoría Agnóstica de Control PID Industrial y de Posgrado

> **Código KB:** `KB-TATTO05-001`  
> **Referencias:** KB-01 a KB-12 (ver `CATALOG_PRIMARY_SOURCES.md`)

---

## 1. Estructuras Canónicas y Equivalencia Algebraica

Un controlador PID lineal e invariante en el tiempo (1-DOF ideal) se presenta en tres parametrizaciones industriales:

1. **Forma Paralela (no interactiva desacoplada):**
   $$C_{\mathrm{par}}(s) = K_p + \frac{K_i}{s} + K_d s$$
2. **Forma Estándar ISA (no interactiva):**
   $$C_{\mathrm{ISA}}(s) = K_c\left(1 + \frac{1}{T_i s} + T_d s\right)$$
3. **Forma en Serie / Interactiva (neumática/analógica clásica):**
   $$C_{\mathrm{ser}}(s) = K_c'\left(1 + \frac{1}{T_i' s}\right)\left(1 + T_d' s\right)$$

**Conversión exacta (caso ideal sin filtro):**
- ISA $\leftrightarrow$ Paralela: $K_p = K_c$, $K_i = K_c/T_i$, $K_d = K_c T_d$ (biyección para $K_c \neq 0, T_i > 0$).
- Serie $\to$ ISA: $K_c = K_c'\!\left(1 + \frac{T_d'}{T_i'}\right)$, $T_i = T_i' + T_d'$, $T_d = \frac{T_i' T_d'}{T_i' + T_d'}$.
- ISA $\to$ Serie: solo existe con parámetros reales positivos si $T_i \ge 4T_d$ (ceros reales).

---

## 2. Arquitectura Industrial 2-DOF con Filtro Derivativo

Para garantizar **causalidad propia** (grado relativo 0) y evitar el impulso derivativo (*derivative kick*) y el salto proporcional (*proportional kick*) ante cambios escalón en la consigna $r(t)$ (KB-01, KB-02):

$$U(s) = K_p\!\bigl(b R(s) - Y_m(s)\bigr) + \frac{K_i}{s}\!\bigl(R(s) - Y_m(s)\bigr) + \frac{K_d s}{1 + \tau_f s}\!\bigl(c R(s) - Y_m(s)\bigr)$$

donde $\tau_f = T_d / N$ con $N \in [5, 20]$ típicamente, $b \in [0, 1]$ pondera la consigna en la rama proporcional y $c \in [0, 1]$ en la derivativa ($c = 0$ elimina completamente el *derivative kick*).

- **Ganancia de alta frecuencia:**
  $$\lim_{\omega \to \infty} \left|\frac{K_d (j\omega)}{1 + j\omega \tau_f}\right| = \frac{K_d}{\tau_f} = K_c N < \infty$$
- **Respuesta ante escalón de amplitud $r_0$ en $r(t)$ con $y_m(0^-) = 0$:**
  $$u_D(0^+) = \frac{K_d c r_0}{\tau_f} = c K_c N r_0 \implies u_D(0^+) = 0 \iff c = 0.$$

---

## 3. Funciones de Sensibilidad ("Gang of Four" / "Gang of Six")

Para el lazo unitario ($H(s) = 1$) con $L(s) = C_{\mathrm{fb}}(s)G(s)$, donde $C_{\mathrm{fb}}(s)$ es la trayectoria de realimentación desde $-Y_m(s)$ hacia $U(s)$:

$$Y(s) = T_r(s) R(s) + S(s) G(s) D(s) - T(s) N_s(s)$$

con:
- **Sensibilidad:** $S(s) = \dfrac{1}{1 + L(s)}$
- **Sensibilidad complementaria:** $T(s) = \dfrac{L(s)}{1 + L(s)}$
- **Sensibilidad de entrada de carga:** $S_i(s) = S(s)G(s)$
- **Sensibilidad de esfuerzo de control:** $CS(s) = \dfrac{C_{\mathrm{fb}}(s)}{1 + L(s)}$
- **Identidad fundamental:** $S(s) + T(s) \equiv 1$
- **Relación 2-DOF:** $T_r(s) = \dfrac{C_{\mathrm{ff}}(s) G(s)}{1 + C_{\mathrm{fb}}(s) G(s)}$, permitiendo desacoplar parcialmente seguimiento de consigna y rechazo de perturbaciones de carga (KB-01).

**Métricas de robustez:**
- Sensibilidad máxima: $M_s = \sup_{\omega} |S(j\omega)|$ (valores industriales robustos: $1.2 \le M_s \le 2.0$; $M_s^{-1}$ es la distancia mínima al punto crítico $(-1, 0)$ en el plano de Nyquist).
- Sensibilidad complementaria máxima: $M_t = \sup_{\omega} |T(j\omega)|$.
- Margen de fase $\Phi_m$ y margen de ganancia $G_m$ (cotas garantizadas a partir de $M_s$: $G_m \ge \frac{M_s}{M_s - 1}$ y $\Phi_m \ge 2\arcsin\!\left(\frac{1}{2M_s}\right)$).

---

## 4. Saturación de Actuador y Anti-Windup (*Back-Calculation*)

Cuando el comando ideal $u(t)$ excede $[u_{\min}, u_{\max}]$, la planta recibe $u_{\mathrm{sat}}(t) = \operatorname{sat}(u(t))$. Sin compensación, el integrador continúa acumulando el error $e(t)$ (*integrator windup*), induciendo fuerte sobreimpulso y recuperación lenta.

Con *back-calculation* (KB-01, KB-09, KB-10):
$$\dot{x}_i(t) = K_i e(t) + \frac{1}{T_t}\bigl(u_{\mathrm{sat}}(t) - u(t)\bigr), \qquad u(t) = u_P(t) + x_i(t) + u_D(t)$$

Durante saturación ($u_{\mathrm{sat}} = \bar{u}$ constante), el estado integral satisface una EDO lineal de primer orden con polo en $-1/T_t$:
$$\dot{x}_i + \frac{1}{T_t} x_i = K_i e(t) + \frac{1}{T_t}\bigl(\bar{u} - u_P(t) - u_D(t)\bigr)$$
garantizando convergencia exponencial hacia el equilibrio de seguimiento con constante de tiempo $T_t$ (regla práctica de Åström & Hägglund: $T_t = \sqrt{T_i T_d}$ para PID y $T_t = T_i$ para PI).

---

## 5. Reglas Analíticas de Sintonía (Forma Estándar ISA)

| Método | Modelo de Planta | $K_c$ | $T_i$ | $T_d$ | Observaciones |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **ZN (Curva reacción, 1942)** | FOPDT $\frac{k e^{-\theta s}}{\tau s + 1}$ | $\frac{1.2\tau}{k\theta}$ | $2\theta$ | $0.5\theta$ | Agresivo ($M_p$ elevado, bajo $\Phi_m$) |
| **ZN (Última ganancia, 1942)** | Oscilación $(K_u, T_u)$ | $0.6 K_u$ | $0.5 T_u$ | $0.125 T_u$ | Amortiguamiento $\approx 1/4$ |
| **Tyreus-Luyben PI (1992)** | Integrador / $(K_u, T_u)$ | $0.3125 K_u$ | $2.2 T_u$ | $0$ | Más robusto que ZN en lazos tipo 1 |
| **IMC-PID (Rivera et al., 1986)** | FOPDT (Padé 1.º orden) | $\frac{\tau + \theta/2}{k(\lambda + \theta/2)}$ | $\tau + \frac{\theta}{2}$ | $\frac{\tau \theta}{2\tau + \theta}$ | Parámetro único $\lambda$ |
| **SIMC-PI (Skogestad, 2003)** | FOPDT $\frac{k e^{-\theta s}}{\tau s + 1}$ | $\frac{1}{k}\frac{\tau}{\tau_c + \theta}$ | $\min\!\bigl(\tau,\, 4(\tau_c + \theta)\bigr)$ | $0$ | Recomendación robusta: $\tau_c = \theta$ |
| **SIMC-PID (serie)$^\dagger$ (Skogestad, 2003)** | SOPDT / Integrador + retardo | $K_c'=\frac{1}{k}\frac{\tau_1}{\tau_c + \theta}$ | $T_i'=\min\!\bigl(\tau_1,\, 4(\tau_c + \theta)\bigr)$ | $T_d'=\tau_2$ | Forma serie nativa; mitiga sobreimpulso en carga lenta |

$^\dagger$Conversión a forma estándar ISA: $K_c = K_c'(1 + T_d'/T_i')$, $T_i = T_i' + T_d'$, $T_d = T_i'T_d'/(T_i' + T_d')$.

---

## 6. Discretización Bilineal de Tustin

Aplicando la sustitución bilineal $s = \frac{2}{T_s}\frac{1 - z^{-1}}{1 + z^{-1}}$ (KB-05):
- **Mapeo conformacional:** $\operatorname{Re}(s) < 0 \iff |z| < 1$ y $\operatorname{Re}(s) = 0 \iff |z| = 1$ (preserva estabilidad exacta y margen de estabilidad).
- **Integrador discreto (regla trapezoidal):**
  $$x_i[k] = x_i[k-1] + \frac{T_s}{2}\bigl(v_i[k] + v_i[k-1]\bigr)$$
  donde $v_i[k] = K_i e[k] + \frac{1}{T_t}\bigl(u_{\mathrm{sat}}[k-1] - u[k-1]\bigr)$ (con retraso de una muestra en anti-windup para evitar lazos algebraicos implícitos) o mediante solución exacta de la ecuación implícita en saturación activa.
- **Derivada filtrada discreta:**
  $$u_D[k] = \frac{2\tau_f - T_s}{2\tau_f + T_s}\,u_D[k-1] + \frac{2 K_d}{2\tau_f + T_s}\bigl(e_D[k] - e_D[k-1]\bigr)$$
  con polo discreto $z_p = \frac{2\tau_f - T_s}{2\tau_f + T_s} \in (-1, 1)$ garantizado para todo $T_s > 0, \tau_f > 0$ (y libre de oscilaciones alternantes cuando $T_s \le 2\tau_f$).
