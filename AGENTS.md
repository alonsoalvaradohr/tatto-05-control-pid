# AGENTS.md — TATTO-05: Diagrama y Arquitectura Agnóstica de Control PID

## DIRECTRICES DEL PROYECTO (2026 AGNOSTIC STANDARD + BRÚJULA v4.0 HARD-HARNESS)
- **Repositorio Local:** `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid`
- **Repositorio GitHub:** `https://github.com/alonsoalvaradohr/tatto-05-control-pid`
- **Tiquete BRÚJULA:** `TATTO-05`
- **Referencia Canónica de Diseño (Solo Lectura):** `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\01_circuito_transformador_regulador_lineal` (`main.pdf`, `main.tex`, `preamble/`, `chapters/06_integrated_system_body.tex`, `appendices/A_digital_twins.tex`, `figures/tikz/master_integrated_system.tex`).

## REGLAS OBLIGATORIAS
1. **BRÚJULA v4.0 Hard-Harness:** Seguir estrictamente la máquina de estados `S0..S8` (`bf.cmd preflight`, `bf.cmd status`, `bf.cmd resume`, auditoría adversarial `S5` de otra familia de proveedor, cero auto-aprobación en `S7` HITL).
2. **Sandbox Estricto:** Escribir únicamente dentro de `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\05_diagrama_control_pid`. No modificar `E:\OneDrive\08_Boveda_Historica_y_Archivos_Previos\Proyectos_Historicos_y_Disenos\Tatto\01_circuito_transformador_regulador_lineal` ni archivos de credenciales/sistema (`brujula_*.py`, `factory_state.sqlite3`, `.env*`, etc.).
3. **Agnosticismo Paramétrico Absoluto:** Ecuaciones y diagrama maestro 100% simbólicos/paramétricos; valores numéricos únicamente en `simulations/`.
4. **Anti-Hallucination Gate:** Todas las métricas y tablas del dossier deben provenir de ejecuciones reales de los scripts en `simulations/`.
5. **Empaquetado ISO 32000-1:** `main.pdf` compilado limpiamente con LuaLaTeX e incrustando los códigos de simulación vía `embedfile`.
