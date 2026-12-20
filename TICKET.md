# TIQUETE BRÚJULA v4.0: `TATTO-05` — Diagrama y Arquitectura Agnóstica de Control PID

| Campo | Valor |
| :--- | :--- |
| **ID de Tiquete** | `TATTO-05` |
| **Proyecto** | `05_diagrama_control_pid` |
| **Dominio** | Ingeniería de Control |
| **Repositorio Local** | `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid` |
| **Repositorio GitHub** | `https://github.com/alonsoalvaradohr/tatto-05-control-pid` |
| **Referencia Canónica** | `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\01_circuito_transformador_regulador_lineal` (`main.pdf`, `main.tex`, `preamble/`, `chapters/06_integrated_system_body.tex`, `appendices/A_digital_twins.tex`) |
| **Hard-Harness** | BRÚJULA v4.0 (`S0..S8`, auditoría adversarial `S5` obligatoria, gate HITL `S7`) |

---

## 1. Objetivo y Filosofía (Análogo al Proyecto 01)
Crear un dossier científico-técnico completo, autocontenido, paramétricamente agnóstico y reproducible en **LuaLaTeX** (`main.pdf`), respaldado por fuentes primarias (`KnowledgeBase/`), una figura maestra vectorial determinista (`figures/tikz/`) y scripts ejecutables de verificación simbólica/numérica (`simulations/`) embebidos dentro del propio PDF mediante **ISO 32000-1 (`embedfile`)**.

---

## 2. Cuerpo Analítico y Ecuaciones Objetivo (100% Agnósticas)
- Ley de control PID en tiempo continuo (forma paralela y estándar ISA): $u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt} = K_p\left(e(t) + \frac{1}{T_i}\int_0^t e(\tau)\,d\tau + T_d \frac{de(t)}{dt}\right)$.
- Forma industrial filtrada en Laplace: $C(s) = K_p\left(1 + \frac{1}{T_i s} + \frac{T_d s}{1 + \frac{T_d}{N}s}\right)$, con filtro derivativo de orden $N$ y ponderación de consigna $(b, c)$.
- Dinámica en lazo cerrado con planta genérica $G(s)$ y perturbación $d(t)$: $Y(s) = \frac{C(s)G(s)}{1+C(s)G(s)}R(s) + \frac{G(s)}{1+C(s)G(s)}D(s) - \frac{C(s)G(s)}{1+C(s)G(s)}N_s(s)$.
- Esquema Anti-Windup (*back-calculation* con constante $T_t$), saturación del actuador y discretización bilineal (Tustin) para implementación digital.

---

## 3. Especificación de la Figura / Diagrama Maestro Agnóstico
Diagrama maestro vectorial en TikZ (`standalone`, monocromático, ruteo 100% ortogonal Manhattan, cero colisiones, capas PGF `background`/`main`/`foreground`) representando la arquitectura agnóstica completa de un lazo de control PID industrial: referencia $r(t)$, ponderación de setpoint, comparador de error $e(t)$, tres ramas en paralelo ($P: K_p$, $I: \frac{K_i}{s}$ con lazo anti-windup $1/T_t$, $D: \frac{K_d s}{1 + \tau_f s}$), saturador de actuador, planta genérica $G(s)$, inyección de perturbación $d(t)$, sensor $H(s)$ con ruido $n(t)$, y capa analítica `background` mostrando la descomposición visual de respuestas $P$, $PI$, $PD$ y $PID$ + ecuaciones canónicas.

---

## 4. Gemelos Digitales y Pruebas de Agnosticismo Paramétrico
Scripts reproducibles en `simulations/python/` (Python + SymPy/SciPy) y `simulations/matlab/` (MATLAB `.m` con comparación de sintonías Ziegler-Nichols / IMC y efecto anti-windup) demostrando que el mismo diagrama y algoritmo PID regula plantas arbitrarias (1er orden con retardo FOPDT, 2o orden subamortiguado y planta integradora) con métricas cuantificadas ($t_r, M_p, t_s, e_{ss}$, margen de fase/ganancia).

---

## 5. Fuentes Primarias Iniciales Recomendadas (`KnowledgeBase/`)
- Åström, K. J. & Hägglund, T. — *Advanced PID Control* (ISA)
- Ogata, K. — *Modern Control Engineering* (controladores PID y sintonización)
- Franklin, Powell & Emami-Naeini — *Feedback Control of Dynamic Systems*

---

## 6. Criterios de Aceptación (Gate `S7` HITL)
1. `KnowledgeBase/` poblado con catálogo de fuentes verificadas y notas técnicas.
2. `figures/tikz/` compila en modo `standalone` bajo LuaLaTeX con 0 colisiones visuales (inspección visual del PDF/PNG renderizado) y capas PGF separadas.
3. Scripts en `simulations/` se ejecutan sin errores y prueban agnosticismo paramétrico bajo múltiples juegos de parámetros; las métricas en tablas de `main.pdf` coinciden 1:1 con salidas reales.
4. `main.tex` compila limpiamente en LuaLaTeX a `main.pdf` con artefactos embebidos (`embedfile`), *overfull/underfull* < 5% y cero archivos temporales residuales.
5. Ciclo BRÚJULA `S0..S7` cumplido (incluyendo auditoría adversarial `S5`), listo para aprobación humana `bf approve TATTO-05` y `S8` commit + push a `https://github.com/alonsoalvaradohr/tatto-05-control-pid`.

---

## 7. Comando de Registro BRÚJULA v4.0 (`bf start`)
```powershell
E:\alons\Downloads\JardinZen_Digital\bf.cmd start --ticket TATTO-05 --kind BEHAVIORAL_CODE --repo "E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid" --observed "Andamiaje inicial en 05_diagrama_control_pid; 0 capitulos, 0 figuras standalone, 0 simulaciones ejecutadas y sin main.pdf compilado." --desired "Dossier tecnico autocontenido TATTO-05 (Control PID) compilado en LuaLaTeX (main.pdf) con KnowledgeBase verificada, demostracion simbolica agnostica, figura maestra vectorial standalone sin colisiones, simulaciones ejecutadas y embebidas ISO 32000-1." --allow "GOAL.md" "PLAN.md" "README.md" "TICKET.md" "main.tex" "KnowledgeBase/" "preamble/" "chapters/" "appendices/" "figures/" "simulations/" "attachments/" --test-cmd "lualatex --interaction=nonstopmode main.tex"
```

---

## 8. Prompt de Arranque para Chat Independiente
```text
Actúa bajo el Hard-Harness **BRÚJULA v4.0** (lee obligatoriamente `C:\Users\alons\.gemini\config\skills\brujula-local-agent\SKILL.md` antes de ejecutar cualquier herramienta de escritura) para ejecutar de principio a fin el tiquete **TATTO-05**: **Diagrama y Arquitectura Agnóstica de Control PID**.

### Contexto y Repositorio Exclusivo
- **Repositorio local (tu único sandbox de escritura):** `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid`
- **Repositorio GitHub propio:** `https://github.com/alonsoalvaradohr/tatto-05-control-pid`
- **Tiquete completo en disco:** `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid\TICKET.md` (léelo primero junto con `GOAL.md`, `PLAN.md` y `AGENTS.md`).
- **Referencia arquitectónica canónica (SOLO LECTURA):** `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\01_circuito_transformador_regulador_lineal` (`main.pdf`, `main.tex`, `preamble/`, `chapters/06_integrated_system_body.tex`, `appendices/A_digital_twins.tex`, `figures/tikz/master_integrated_system.tex`). Replicar exactamente esta filosofía, nivel de rigor, modularidad LuaLaTeX, estética monocromática vectorial, validación cruzada y embebido ISO 32000-1.

### Meta del Dossier (TATTO-05)
Construir un dossier técnico-científico autocontenido (`main.tex` -> `main.pdf` en LuaLaTeX) completamente análogo al Proyecto 01:
1. **Base de Conocimiento (`KnowledgeBase/`):** Investigar y catalogar fuentes primarias autoritativas del tema (`CATALOG_PRIMARY_SOURCES.md` + notas técnicas de síntesis).
2. **Formalización Matemática Agnóstica (`chapters/`):** Demostrar rigurosamente, justificar e interpretar:
   - Ley de control PID en tiempo continuo (forma paralela y estándar ISA): $u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt} = K_p\left(e(t) + \frac{1}{T_i}\int_0^t e(\tau)\,d\tau + T_d \frac{de(t)}{dt}\right)$.
   - Forma industrial filtrada en Laplace: $C(s) = K_p\left(1 + \frac{1}{T_i s} + \frac{T_d s}{1 + \frac{T_d}{N}s}\right)$, con filtro derivativo de orden $N$ y ponderación de consigna $(b, c)$.
   - Dinámica en lazo cerrado con planta genérica $G(s)$ y perturbación $d(t)$: $Y(s) = \frac{C(s)G(s)}{1+C(s)G(s)}R(s) + \frac{G(s)}{1+C(s)G(s)}D(s) - \frac{C(s)G(s)}{1+C(s)G(s)}N_s(s)$.
   - Esquema Anti-Windup (*back-calculation* con constante $T_t$), saturación del actuador y discretización bilineal (Tustin) para implementación digital.
3. **Figura / Diagrama Maestro Agnóstico (`figures/tikz/`):** Diagrama maestro vectorial en TikZ (`standalone`, monocromático, ruteo 100% ortogonal Manhattan, cero colisiones, capas PGF `background`/`main`/`foreground`) representando la arquitectura agnóstica completa de un lazo de control PID industrial: referencia $r(t)$, ponderación de setpoint, comparador de error $e(t)$, tres ramas en paralelo ($P: K_p$, $I: \frac{K_i}{s}$ con lazo anti-windup $1/T_t$, $D: \frac{K_d s}{1 + \tau_f s}$), saturador de actuador, planta genérica $G(s)$, inyección de perturbación $d(t)$, sensor $H(s)$ con ruido $n(t)$, y capa analítica `background` mostrando la descomposición visual de respuestas $P$, $PI$, $PD$ y $PID$ + ecuaciones canónicas.
4. **Gemelos Digitales y Pruebas Paramétricas (`simulations/`):** Scripts reproducibles en `simulations/python/` (Python + SymPy/SciPy) y `simulations/matlab/` (MATLAB `.m` con comparación de sintonías Ziegler-Nichols / IMC y efecto anti-windup) demostrando que el mismo diagrama y algoritmo PID regula plantas arbitrarias (1er orden con retardo FOPDT, 2o orden subamortiguado y planta integradora) con métricas cuantificadas ($t_r, M_p, t_s, e_{ss}$, margen de fase/ganancia). Todas las tablas/métricas del PDF deben provenir de salidas reales ejecutadas, probando el agnosticismo con múltiples juegos de parámetros.
5. **Empaquetado ISO 32000-1 (`appendices/A_digital_twins.tex`):** Embeber físicamente todos los scripts/netlists en `main.pdf` vía `embedfile` y compilar sin errores ni `overfull` críticos, purgando archivos temporales (`.aux`, `.log`, `.synctex.gz`).

### Protocolo Obligatorio BRÚJULA v4.0 (`S0..S8`)
1. Ejecuta `E:\alons\Downloads\JardinZen_Digital\bf.cmd preflight` y `E:\alons\Downloads\JardinZen_Digital\bf.cmd status` para localizar la corrida ya registrada del tiquete `TATTO-05`.
2. Sigue estrictamente la secuencia `S0 -> S1 -> S2 -> S3 -> S4 -> S5 (auditoría adversarial multi-proveedor) -> S6 (ejecución frugal dentro de E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid) -> S7 (verificación, compilación real de main.pdf, inspección visual de la figura compilada y guía HITL)`.
3. **NO auto-apruebes `S7`** ni ejecutes `bf approve`; al completar `S7` con `main.pdf` compilado, tests verdes y revisión visual sin colisiones, detente en el gate HITL entregando la evidencia verificada y los comandos exactos para que Alonso apruebe `S7` y cierre `S8` (commit + push a `https://github.com/alonsoalvaradohr/tatto-05-control-pid`).
```

> **PRIORIDAD DE EJECUCIÓN:** `P2` | **BRÚJULA `run_id`:** `RUN-20261218-7192392e`

---

## 9. Directriz Reforzada de Iteración Prioritaria (Deep Research + Auditoría Total)
1. **Dominio de Experto Absoluto y Deep Research Inicial (Fase `S3_EXTERNAL_RESEARCH`):**
   - Antes de redactar o codificar, realizar investigación profunda en internet (`search_web`) y literatura primaria de nivel posgrado/industrial, documentando todas las fuentes verificadas en `KnowledgeBase/` (incluyendo `CATALOG_PRIMARY_SOURCES.md`).
2. **Generalización Universal del Diagrama Maestro:**
   - El diagrama/gráfico principal debe representar el **universo completo y agnóstico** del dominio (siguiendo la filosofía de `01_circuito_transformador_regulador_lineal/main.pdf`), con máxima densidad informativa, rigor geométrico/vectorial, separación de capas PGF (`background`/`main`/`foreground`) y cero colisiones.
3. **Auditoría Obligatoria de Tolerancia Cero (CADA Elemento):**
   - Además de la auditoría adversarial multi-proveedor `S5` de BRÚJULA, cada **teorema, lema, corolario, demostración, ecuación, signo, índice, unidad, término, figura compilada y línea de código** (LaTeX, TikZ, Python, MATLAB/Simulink) DEBE ser fiscalizado por un subagente **Auditor** independiente (`invoke_subagent`) antes de darse por válido.
   - Inspección visual obligatoria de todas las figuras compiladas (render PDF -> PNG vía `pdftoppm` + revisión visual con `read_file`).
   - Correspondencia 1:1 verificada entre toda tabla/métrica del PDF y la ejecución real de los scripts en `simulations/`.
4. **Continuidad con Handoff BRÚJULA hasta Completar o Agotar Tokens:**
   - Trabajar de forma continua generando el dossier completo (`main.pdf`), simulaciones, gráficos, demostraciones y pruebas. Si se aproxima agotamiento de cuota/tokens, generar `bf.cmd handoff-pack <TICKET>` y reportar estado verificable para reanudación sin pérdida de contexto.
   - Entorno verificado en este equipo: `lualatex.exe`, `pdftoppm.exe` (TeX Live 2025), `matlab.exe` (R2026b), `C:\Python314\python.exe` (`numpy`, `scipy`, `matplotlib`; usar `scipy`/MATLAB o instalar paquetes si está permitido, verificando ejecución real).
