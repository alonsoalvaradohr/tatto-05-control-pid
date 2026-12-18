# GOAL.md — Proyecto 05: Diagrama y Arquitectura de Control PID

> **Estado:** Plantilla base creada en Fase 1. Pendiente de recibir especificaciones detalladas del usuario para congelar métricas finales.

## 1. Meta Principal
Diagrama arquitectónico y formalización matemática del controlador Proporcional-Integral-Derivativo (PID), filtro derivativo, anti-windup, sintonización y validación en lazo cerrado.

La entrega final será un dossier técnico autocontenido en LuaLaTeX (main.pdf) con diagramas vectoriales standalone en igures/tikz/ y modelos de verificación reproducibles en simulations/ embebidos bajo ISO 32000-1.

## 2. Criterios de Éxito (Heredados del Estándar Tatto)
- **Métrica 1 (Base de Conocimiento):** KnowledgeBase/ poblado con fuentes primarias verificadas.
- **Métrica 2 (Precisión Visual):** Figuras en igures/tikz/ compiladas sin errores, sin colisiones y con capas PGF aisladas (TikZ (diagrama de bloques ortogonal IEEE/control) + PGFPlots (respuesta al escalón y Bode)).
- **Métrica 3 (Agnosticismo Paramétrico):** Formulación simbólica general sin magnitudes arbitrarias quemadas en el modelo teórico ni en los diagramas canónicos.
- **Métrica 4 (Validación Computacional):** Modelos ejecutables en simulations/ (Scripts MATLAB/Simulink (.m) y Python/Control-SciPy (.py)) consistentes 1:1 con el texto y tablas del dossier.
- **Métrica 5 (Compilación Modular):** main.tex compila limpiamente en LuaLaTeX con *overfull/underfull* < 5% y artefactos embebidos.

## 3. Restricciones Específicas
- *Pendiente de detallar por el usuario en la fase de activación de este proyecto.*
- Todas las reglas globales de [../GOAL.md](../GOAL.md) y [../AGENTS.md](../AGENTS.md) aplican de forma vinculante.