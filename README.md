# Proyecto 05: Diagrama y Arquitectura de Control PID

**Dominio:** Ingeniería de Control  
**Estado:** GATES 0–3 COMPLETADOS / GATE 4 EN RE-AUDITORÍA Y APROBACIÓN HITL (`TATTO-05`)  
**Gobernanza Raíz:** [../README.md](../README.md) | [../GOAL.md](../GOAL.md) | [../AGENTS.md](../AGENTS.md) | [../PLAN.md](../PLAN.md)

---

## 1. Alcance

Dossier técnico completo, autocontenido y verificable sobre la arquitectura universal de control PID 2-DOF, filtro derivativo causal, anti-windup por *back-calculation*, discretización bilineal de Tustin, sintonización analítica (Ziegler–Nichols, Tyreus–Luyben, IMC, SIMC) y validación cruzada en Python (`DOP853` + Tustin) y MATLAB núcleo R2026b (`ode45` + Tustin).

## 2. Estándares Aplicados

- **Motor documental:** LuaLaTeX modular (`main.tex` → `main.pdf`) con patrón `wrapper + body` y embebido ISO 32000-1 (`embedfile` con preservación literal de `_`).
- **Síntesis gráfica:** TikZ `standalone` monocromático y ortogonal Manhattan (`figures/tikz/master_pid_architecture.pdf`) con capas PGF aisladas (`chassis`, `background`, `main`, `foreground`), más figura editorial 300 dpi (`figures/validation_pid_benchmarks.png`).
- **Validación computacional:** Scripts ejecutables en `simulations/python/` y `simulations/matlab/` (sin *toolboxes* opcionales), correspondencia 1:1 con Tablas 4.1–4.4 del dossier.
- **Rigor paramétrico:** Formulación 100 % simbólica/agnóstica en teoría y figuras canónicas; valores concretos confinados a `simulations/` y Capítulo 4.

## 3. Estructura del Proyecto

```text
05_diagrama_control_pid/
├── README.md          # Esta ficha del proyecto
├── GOAL.md            # Meta, criterios verificables y restricciones
├── PLAN.md            # Plan táctico de capítulos y Phase Gates
├── KnowledgeBase/     # 12 fuentes primarias verificadas y síntesis teórica
├── preamble/          # Preámbulos modulares LaTeX (packages, tikz_styles, macros)
├── chapters/          # Capítulos 1–4 (patrón wrapper + body)
├── appendices/        # Apéndice A y modelos embebidos ISO 32000-1
├── figures/           # Figura editorial y subcarpeta tikz/ standalone
├── simulations/       # Gemelos digitales verificables (matlab/, python/)
└── attachments/       # Directorio reservado para entregables consolidados
```
