# TIQUETE BRÚJULA v4.0: `TATTO-05B` — Diseño Forearm 1:1 de Control PID (Diagrama Izquierdo + Ecuaciones Derechas + Overlay)

- **Proyecto:** `05_diagrama_control_pid`
- **Patrón de Referencia:** `01_circuito_transformador_regulador_lineal/figures/tikz/{master_integrated_v2_clean,master_integrated_math_clean,master_integrated_overlay}.tex`
- **Entregables (MediaBox 1:1 idéntico, formato alargado esbelto para antebrazo):**
  1. `figures/tikz/pid_forearm_clean.{tex,pdf}` + `figures/renders/pid_forearm_clean.png` — Diagrama PID 2-DOF + Anti-Windup (`K_i -> sumAW -> 1/s`, `1/T_t`, `sat`, `G(s)`, `d`, `H(s)`, `n`) alargado y esbelto (~4.2:1–4.8:1 en la franja gráfica), tinta negra pura, 0 rellenos grises, 0 marcos de dominio, 0 prosa en español, solo símbolos matemáticos limpios.
  2. `figures/tikz/pid_forearm_math_clean.{tex,pdf}` + `figures/renders/pid_forearm_math_clean.png` — Capa transparente 1:1 únicamente con las ecuaciones exactas del PID escalonadas en orden 1:1 (`rotate=-45`, negrita `\boldmath`, 0 cajas, 0 prosa).
  3. `figures/tikz/pid_forearm_overlay.{tex,pdf}` + `figures/renders/pid_forearm_overlay.png` — Prueba de registro 1:1 exacto (`0 px` colisiones).