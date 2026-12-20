# Catálogo de Fuentes Primarias Verificadas — TATTO-05 (Control Agnóstico PID)

> **Proyecto:** `05_diagrama_control_pid`  
> **Estándar:** Verificación bibliográfica primaria (DOI / ISBN confirmados mediante búsqueda web)  
> **Fecha de verificación:** 2026-12-19

---

## 1. Monografías Clásicas y Tratados de Referencia

| ID | Autores | Año | Título | Editorial / Serie | ISBN / Identificador | Aporte Directo al Dossier |
| :--- | :--- | :---: | :--- | :--- | :--- | :--- |
| **KB-01** | Åström, K. J. & Hägglund, T. | 2006 | *Advanced PID Control* | ISA — The Instrumentation, Systems, and Automation Society (Research Triangle Park, NC) | ISBN-13: `978-1-55617-942-6`<br>ISBN-10: `1-55617-942-1` | Estructura 2-DOF con pesos de consigna $(b,c)$, filtro derivativo $N$, anti-windup *back-calculation* ($T_t$), *Gang of Four/Six*, sensibilidad máxima $M_s$. |
| **KB-02** | Visioli, A. | 2006 | *Practical PID Control* | Springer (*Advances in Industrial Control*) | ISBN-13: `978-1-84628-585-1` | Realizabilidad del filtro derivativo, técnicas de *set-point weighting*, esquemas anti-windup industriales y evaluación integral de desempeño. |
| **KB-03** | Ogata, K. | 2010 | *Modern Control Engineering* (5.ª ed.) | Prentice Hall / Pearson | ISBN-13: `978-0-13-615673-4` | Formulación paralela/estándar PID en Laplace, Teorema del Valor Final, criterio de Routh-Hurwitz, lugar de raíces y reglas de Ziegler-Nichols. |
| **KB-04** | Franklin, G. F., Powell, J. D. & Emami-Naeini, A. | 2019 | *Feedback Control of Dynamic Systems* (8.ª ed.) | Pearson | ISBN-13: `978-0-13-458530-2` | Análisis de sensibilidad $S(s)+T(s)=1$, márgenes de fase/ganancia/retardo, robustez en Nyquist y equivalencia discreta Tustin. |
| **KB-05** | Åström, K. J. & Wittenmark, B. | 1997 | *Computer-Controlled Systems: Theory and Design* (3.ª ed.) | Prentice Hall (reimp. Dover, 2011) | ISBN-13: `978-0-13-314899-2`<br>(Dover: `978-0-486-48613-0`) | Transformación bilineal de Tustin, preservación de estabilidad del semiplano izquierdo al disco unitario, selección de periodo de muestreo $T_s$ y anti-windup discreto. |

---

## 2. Artículos Primarios Fundacionales (Sintonía, Anti-Windup y Principio del Modelo Interno)

| ID | Autores | Año | Título | Revista / Congreso | Vol., Núm., Págs. | DOI | Aporte Directo al Dossier |
| :--- | :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| **KB-06** | Ziegler, J. G. & Nichols, N. B. | 1942 | Optimum Settings for Automatic Controllers | *Transactions of the ASME* | Vol. 64, pp. 759–768 | [`10.1115/1.2899060`](https://doi.org/10.1115/1.2899060) | Métodos clásicos de curva de reacción abierta y sensibilidad última ($K_u, T_u$) con amortiguamiento de cuarto de amplitud. |
| **KB-07** | Francis, B. A. & Wonham, W. M. | 1976 | The internal model principle of control theory | *Automatica* | Vol. 12, No. 5, pp. 457–465 | [`10.1016/0005-1098(76)90006-6`](https://doi.org/10.1016/0005-1098(76)90006-6) | Justificación rigurosa del polo en el origen ($\frac{1}{s}$) para rechazo asintótico robusto de perturbaciones escalón y seguimiento sin error. |
| **KB-08** | Rivera, D. E., Morari, M. & Skogestad, S. | 1986 | Internal Model Control. 4. PID Controller Design | *Industrial & Engineering Chemistry Process Design and Development* | Vol. 25, No. 1, pp. 252–265 | [`10.1021/i200032a041`](https://doi.org/10.1021/i200032a041) | Derivación analítica de reglas PI/PID a partir de IMC con un único parámetro de compromiso desempeño-robustez ($\lambda$). |
| **KB-09** | Hanus, R., Kinnaert, M. & Henrotte, J.-L. | 1987 | Conditioning technique, a general anti-windup and bumpless transfer method | *Automatica* | Vol. 23, No. 6, pp. 729–739 | [`10.1016/0005-1098(87)90029-X`](https://doi.org/10.1016/0005-1098(87)90029-X) | Técnica de acondicionamiento para anti-windup y transferencia sin salto (*bumpless*), caso particular de *back-calculation* con $T_t$ acoplada. |
| **KB-10** | Åström, K. J. & Rundqwist, L. | 1989 | Integrator windup and how to avoid it | *Proc. 1989 American Control Conference (ACC)* | Vol. 2, pp. 1693–1698 | [`10.23919/ACC.1989.4790464`](https://doi.org/10.23919/ACC.1989.4790464) | Análisis formal del *windup* de integradores bajo saturación y diseño del lazo de seguimiento (*tracking*) con constante $T_t$. |
| **KB-11** | Tyreus, B. D. & Luyben, W. L. | 1992 | Tuning PI Controllers for Integrator/Dead Time Processes | *Industrial & Engineering Chemistry Research* | Vol. 31, No. 11, pp. 2625–2628 | [`10.1021/ie00011a029`](https://doi.org/10.1021/ie00011a029) | Reglas conservadoras y robustas para procesos integradores con retardo (alternativa estable a Ziegler-Nichols en lazos tipo 1). |
| **KB-12** | Skogestad, S. | 2003 | Simple analytic rules for model reduction and PID controller tuning | *Journal of Process Control* | Vol. 13, No. 4, pp. 291–309 | [`10.1016/S0959-1524(02)00062-8`](https://doi.org/10.1016/S0959-1524(02)00062-8) | Reglas analíticas SIMC (*Simple IMC*) para modelos FOPDT/SOPDT/integradores con la regla $\tau_I = \min(\tau_1, 4(\tau_c + \theta))$ y recomendación $\tau_c \ge \theta$. |

---

## 3. Trazabilidad Hacia Artefactos del Dossier

| Sección del Dossier | Fuentes Primarias Asociadas |
| :--- | :--- |
| Capítulo 1 — Formulación Paralela, ISA, Interactiva y 2-DOF (Lema 1, Teorema 1) | KB-01, KB-02, KB-03 |
| Capítulo 2 — Lazo Cerrado, Sensibilidad, IMP y Robustez (Teoremas 2 y 3, Lema 2) | KB-01, KB-04, KB-06, KB-07, KB-08, KB-11, KB-12 |
| Capítulo 3 — Saturación, Anti-Windup y Discretización Tustin (Teorema 4, Lema 3) | KB-01, KB-02, KB-05, KB-09, KB-10 |
| Capítulo 4 — Validación Cruzada Python / MATLAB (4 plantas agnósticas) | KB-01, KB-08, KB-10, KB-11, KB-12 |
| Diagrama Maestro `master_pid_architecture.tex` | KB-01, KB-02, KB-04, KB-10 |
