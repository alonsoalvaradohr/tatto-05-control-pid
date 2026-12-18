# Proyecto 05: Diagrama y Arquitectura de Control PID

**Dominio:** Ingeniería de Control  
**Estado:** FASE 1: ESTRUCTURA MINIMA CREADA / PENDIENTE DE ESPECIFICACION DETALLADA  
**Gobernanza Raíz:** [../README.md](../README.md) | [../GOAL.md](../GOAL.md) | [../AGENTS.md](../AGENTS.md) | [../PLAN.md](../PLAN.md)

---

## 1. Alcance Preliminar

Diagrama arquitectónico y formalización matemática del controlador Proporcional-Integral-Derivativo (PID), filtro derivativo, anti-windup, sintonización y validación en lazo cerrado.

## 2. Estándares Previstos

- **Motor documental:** LuaLaTeX modular (main.tex -> main.pdf) con patrón wrapper + body y embebido ISO 32000-1 (embedfile).
- **Síntesis gráfica:** TikZ (diagrama de bloques ortogonal IEEE/control) + PGFPlots (respuesta al escalón y Bode).
- **Validación computacional:** Scripts MATLAB/Simulink (.m) y Python/Control-SciPy (.py).
- **Rigor paramétrico:** Formulación 100% simbólica/agnóstica en teoría y figuras canónicas; valores concretos confinados a simulations/.

## 3. Estructura del Proyecto

```text
05_diagrama_control_pid/
├── README.md          # Esta ficha del proyecto
├── GOAL.md            # Meta, criterios verificables y restricciones (pendiente de detalle)
├── PLAN.md            # Plan táctico de capítulos y Phase Gates (pendiente de detalle)
├── KnowledgeBase/     # Fuentes primarias y catálogo de referencias
├── preamble/          # Preámbulos modulares LaTeX
├── chapters/          # Capítulos del dossier
├── appendices/        # Anexos y modelos embebidos ISO 32000-1
├── figures/tikz/      # Figuras vectoriales standalone
├── simulations/       # Modelos verificables (matlab, python)
└── attachments/       # Entregables consolidados
```