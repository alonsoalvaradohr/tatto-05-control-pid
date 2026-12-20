# GOAL.md — Proyecto 05: Diagrama y Arquitectura de Control PID

> **Estado:** Dossier completo compilado (`main.pdf`); Gates 0–3 completados; Gate 4 en re-auditoría adversarial / aprobación HITL (`TATTO-05`).

## 1. Meta Principal
Diagrama arquitectónico y formalización matemática del controlador Proporcional-Integral-Derivativo (PID) 2-DOF, filtro derivativo causal, anti-windup (*back-calculation*), discretización bilineal de Tustin, sintonización analítica y validación cruzada en lazo cerrado.

La entrega final es un dossier técnico autocontenido en LuaLaTeX (`main.pdf`) con diagramas vectoriales `standalone` en `figures/tikz/` y modelos de verificación reproducibles en `simulations/` embebidos bajo ISO 32000-1 (`embedfile`).

## 2. Criterios de Éxito (Heredados del Estándar Tatto)
- **Métrica 1 (Base de Conocimiento):** `KnowledgeBase/` poblado con fuentes primarias verificadas (`CATALOG_PRIMARY_SOURCES.md` y `01_pid_control_theory.md`).
- **Métrica 2 (Precisión Visual):** Figuras en `figures/tikz/` compiladas sin errores, sin colisiones y con capas PGF aisladas (`chassis`, `background`, `main`, `foreground`), más gráficos editoriales en `figures/`.
- **Métrica 3 (Agnosticismo Paramétrico):** Formulación simbólica general sin magnitudes arbitrarias quemadas en el modelo teórico ni en los diagramas canónicos.
- **Métrica 4 (Validación Computacional):** Modelos ejecutables en `simulations/` (MATLAB núcleo R2026b `.m` y Python/SciPy `.py`) consistentes 1:1 con el texto y tablas del dossier.
- **Métrica 5 (Compilación Modular):** `main.tex` compila limpiamente en LuaLaTeX con 0 errores, 0 `Overfull \hbox`, 0 `??` y artefactos embebidos con nombres exactos.

## 3. Restricciones Específicas
- Sin `git commit` ni `git push` hasta superar re-auditoría de tolerancia cero y gate HITL final.
- Todas las reglas globales de [../GOAL.md](../GOAL.md) y [../AGENTS.md](../AGENTS.md) aplican de forma vinculante.
