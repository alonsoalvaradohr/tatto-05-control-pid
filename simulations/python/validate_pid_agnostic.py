#!/usr/bin/env python3
"""
TATTO-05: Control Agnostico PID 2-DOF + Anti-Windup + Tustin
Validacion parametrica multi-planta (4 plantas fisicas arbitrarias)
y generacion de metricas JSON + figura editorial monocromatica (300 dpi).

Ejecucion:
    C:\\Python314\\python.exe -W error simulations/python/validate_pid_agnostic.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp


# ---------------------------------------------------------------------------
# Utilidades de algebra de control (sin dependencias opcionales)
# ---------------------------------------------------------------------------

def pade_delay_coeffs(theta: float, order: int = 4) -> tuple[np.ndarray, np.ndarray]:
    """Coeficientes (num, den) en potencias descendentes de s para Pade [m, m] de exp(-theta*s)."""
    if theta <= 0.0:
        return np.array([1.0]), np.array([1.0])
    m = order
    c = np.zeros(m + 1, dtype=float)
    for k in range(m + 1):
        c[k] = (
            math.factorial(2 * m - k)
            * math.factorial(m)
            / (math.factorial(2 * m) * math.factorial(k) * math.factorial(m - k))
        )
    # Potencias descendentes: s^m ... s^0
    num = np.array([((-1.0) ** k) * c[k] * (theta ** k) for k in range(m, -1, -1)], dtype=float)
    den = np.array([c[k] * (theta ** k) for k in range(m, -1, -1)], dtype=float)
    # Normalizar para que den[0] == 1
    lead = den[0]
    return num / lead, den / lead


def tf_to_ss_controllable(num: np.ndarray, den: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Convierte G(s) = num(s)/den(s) propia a espacio de estados (A, B, C, D) forma canonica controlable."""
    den = np.asarray(den, dtype=float)
    num = np.asarray(num, dtype=float)
    if den[0] != 1.0:
        num = num / den[0]
        den = den / den[0]
    n = len(den) - 1
    if len(num) > len(den):
        raise ValueError("Funcion de transferencia impropia.")
    num_pad = np.pad(num, (len(den) - len(num), 0), mode="constant")
    d = float(num_pad[0])
    num_strict = num_pad[1:] - d * den[1:]
    if n == 0:
        return np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), d
    A = np.zeros((n, n), dtype=float)
    if n > 1:
        A[:-1, 1:] = np.eye(n - 1)
    A[-1, :] = -den[n:0:-1]
    B = np.zeros((n, 1), dtype=float)
    B[-1, 0] = 1.0
    C = num_strict[::-1].reshape(1, n)
    return A, B, C, d


def series_tf_coeffs(num1: np.ndarray, den1: np.ndarray, num2: np.ndarray, den2: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Producto en serie de funciones de transferencia."""
    return np.convolve(num1, num2), np.convolve(den1, den2)


def pid_isa_to_parallel(Kc: float, Ti: float, Td: float) -> tuple[float, float, float]:
    """Convierte parametrizacion estandar ISA (Kc, Ti, Td) a paralela (Kp, Ki, Kd)."""
    Kp = float(Kc)
    Ki = 0.0 if (Ti is None or math.isinf(Ti) or Ti <= 0.0) else float(Kc / Ti)
    Kd = float(Kc * Td)
    return Kp, Ki, Kd


def pid_eval_fb(s: np.ndarray, Kc: float, Ti: float, Td: float, N: float) -> np.ndarray:
    """Evalua C_fb(s) = Kc * (1 + 1/(Ti*s) + Td*s/(1 + (Td/N)*s)) en el vector complejo s."""
    Kp, Ki, Kd = pid_isa_to_parallel(Kc, Ti, Td)
    tau_f = Td / N if (Td > 0.0 and N > 0.0) else 0.0
    C = np.full_like(s, Kp, dtype=np.complex128)
    if Ki > 0.0:
        C = C + Ki / s
    if Kd > 0.0:
        C = C + (Kd * s) / (1.0 + tau_f * s)
    return C


def eval_poly_tf(num: np.ndarray, den: np.ndarray, s: np.ndarray) -> np.ndarray:
    """Evalua num(s)/den(s) con np.polyval."""
    return np.polyval(num, s) / np.polyval(den, s)


def compute_freq_metrics(
    w: np.ndarray,
    G_jw: np.ndarray,
    C_fb_jw: np.ndarray,
) -> dict[str, Any]:
    """Calcula S, T, Ms, Mt, identidad ||S+T-1||_inf, Gm, Pm, w_gc, w_pc."""
    L = C_fb_jw * G_jw
    S = 1.0 / (1.0 + L)
    T = L / (1.0 + L)
    identity_err = float(np.max(np.abs(S + T - 1.0)))
    Ms_idx = int(np.argmax(np.abs(S)))
    Mt_idx = int(np.argmax(np.abs(T)))
    Ms = float(np.abs(S[Ms_idx]))
    Mt = float(np.abs(T[Mt_idx]))
    w_ms = float(w[Ms_idx])

    # Margen de fase: cruces |L| = 1
    mag = np.abs(L)
    phase_deg = np.unwrap(np.angle(L)) * 180.0 / math.pi
    log_mag = np.log10(np.maximum(mag, 1e-300))

    pm_candidates: list[tuple[float, float]] = []
    for k in range(len(w) - 1):
        if (log_mag[k] >= 0.0 and log_mag[k + 1] < 0.0) or (log_mag[k] <= 0.0 and log_mag[k + 1] > 0.0):
            alpha = -log_mag[k] / (log_mag[k + 1] - log_mag[k])
            wc = float(10.0 ** (math.log10(w[k]) + alpha * (math.log10(w[k + 1]) - math.log10(w[k]))))
            ph = float(phase_deg[k] + alpha * (phase_deg[k + 1] - phase_deg[k]))
            # Reducir fase a (-360, 0] para estabilidad de tipo 0/1/2
            while ph > 0.0:
                ph -= 360.0
            while ph <= -360.0:
                ph += 360.0
            pm = 180.0 + ph
            pm_candidates.append((pm, wc))

    if pm_candidates:
        pm_deg, w_gc = min(pm_candidates, key=lambda x: x[0])
    else:
        pm_deg, w_gc = float("inf"), 0.0

    # Margen de ganancia: cruces fase = -180 deg (+ k*360)
    gm_candidates: list[tuple[float, float]] = []
    ph_shift = phase_deg + 180.0
    for k in range(len(w) - 1):
        n0 = math.floor(ph_shift[k] / 360.0)
        n1 = math.floor(ph_shift[k + 1] / 360.0)
        if n0 != n1:
            target = (max(n0, n1)) * 360.0
            alpha = (target - ph_shift[k]) / (ph_shift[k + 1] - ph_shift[k])
            if 0.0 <= alpha <= 1.0:
                wp = float(10.0 ** (math.log10(w[k]) + alpha * (math.log10(w[k + 1]) - math.log10(w[k]))))
                mp = float(10.0 ** (log_mag[k] + alpha * (log_mag[k + 1] - log_mag[k])))
                if mp > 1e-12:
                    gm_candidates.append((1.0 / mp, wp))

    if gm_candidates:
        gm_lin, w_pc = min(gm_candidates, key=lambda x: x[0])
        gm_db = float(20.0 * math.log10(gm_lin))
    else:
        gm_lin, gm_db, w_pc = None, None, None

    # Cota garantizada por Ms
    pm_bound_ms_deg = float(2.0 * math.degrees(math.asin(1.0 / (2.0 * Ms)))) if Ms >= 0.5 else 180.0
    gm_bound_ms = float(Ms / (Ms - 1.0)) if Ms > 1.0 else None
    delay_margin_s = float(math.radians(pm_deg) / w_gc) if (w_gc > 0.0 and math.isfinite(pm_deg)) else None

    return {
        "Ms": Ms,
        "w_ms_rad_s": w_ms,
        "Mt": Mt,
        "identity_max_err": identity_err,
        "Pm_deg": pm_deg if math.isfinite(pm_deg) else None,
        "w_gc_rad_s": w_gc if w_gc > 0.0 else None,
        "Gm_lin": gm_lin,
        "Gm_dB": gm_db,
        "w_pc_rad_s": w_pc,
        "Pm_bound_from_Ms_deg": pm_bound_ms_deg,
        "Gm_bound_from_Ms_lin": gm_bound_ms,
        "delay_margin_s": delay_margin_s,
    }


def step_metrics(
    t: np.ndarray,
    y: np.ndarray,
    u_sat: np.ndarray,
    r_amp: float,
    t_dist: float | None = None,
) -> dict[str, float]:
    """Calcula metricas de escalon (tr 10-90%, Mp%, ts 2%, ess, ||u||_inf) antes de perturbacion."""
    if t_dist is not None:
        mask = t <= t_dist - 1e-9
    else:
        mask = np.ones_like(t, dtype=bool)
    tm = t[mask]
    ym = y[mask]
    um = u_sat[mask]

    # Rise time 10% -> 90%
    i10 = np.where(ym >= 0.1 * r_amp)[0]
    i90 = np.where(ym >= 0.9 * r_amp)[0]
    if len(i10) > 0 and len(i90) > 0:
        t10 = float(np.interp(0.1 * r_amp, [ym[i10[0] - 1], ym[i10[0]]], [tm[i10[0] - 1], tm[i10[0]]])) if i10[0] > 0 else float(tm[i10[0]])
        t90 = float(np.interp(0.9 * r_amp, [ym[i90[0] - 1], ym[i90[0]]], [tm[i90[0] - 1], tm[i90[0]]])) if i90[0] > 0 else float(tm[i90[0]])
        tr = t90 - t10
    else:
        tr = float("nan")

    y_peak = float(np.max(ym))
    Mp_pct = float(max(0.0, (y_peak - r_amp) / r_amp * 100.0))

    # Settling time al 2% de r_amp (respecto a r_amp)
    band = 0.02 * abs(r_amp)
    outside = np.where(np.abs(ym - r_amp) > band)[0]
    if len(outside) == 0:
        ts = 0.0
    elif outside[-1] == len(tm) - 1:
        ts = float("nan")
    else:
        ts = float(tm[outside[-1] + 1])

    ess = float(r_amp - ym[-1])
    u_inf = float(np.max(np.abs(um)))
    u_init = float(u_sat[0])

    # Max desviacion post-perturbacion y error final post-perturbacion
    out: dict[str, float] = {
        "tr_s": tr,
        "Mp_pct": Mp_pct,
        "ts_2pct_s": ts,
        "ess_pre_dist": ess,
        "u_inf": u_inf,
        "u_initial": u_init,
    }
    if t_dist is not None:
        md = t >= t_dist
        yd = y[md]
        out["dist_peak_dev"] = float(np.max(np.abs(yd - r_amp)))
        out["ess_final"] = float(r_amp - yd[-1])
        out["u_inf_total"] = float(np.max(np.abs(u_sat)))
    else:
        out["ess_final"] = ess
        out["u_inf_total"] = u_inf
    return out


# ---------------------------------------------------------------------------
# Motor generico 2-DOF PID + Anti-Windup (continuo DOP853 y discreto Tustin)
# ---------------------------------------------------------------------------

def simulate_pid_continuous(
    A: np.ndarray,
    B: np.ndarray,
    C: np.ndarray,
    D: float,
    Kc: float,
    Ti: float,
    Td: float,
    N: float,
    b: float,
    c: float,
    Tt: float | None,
    u_min: float | None,
    u_max: float | None,
    t_eval: np.ndarray,
    r_amp: float = 1.0,
    t_dist: float | None = None,
    d_amp: float = 0.0,
    max_step: float = 0.01,
) -> dict[str, np.ndarray]:
    """
    Motor agnostico 2-DOF PID en tiempo continuo (DOP853, segmentado en t_dist).
    Estado aumentado z = [x_plant (n), x_i (1), x_d (1)], donde:
        dx_i/dt = Ki * (r - y) + (1/Tt) * (u_sat - u)   (0 si Tt es None)
        dx_d/dt = (e_D - x_d) / tau_f,   u_D = (Kd / tau_f) * (e_D - x_d)
    """
    Kp, Ki, Kd = pid_isa_to_parallel(Kc, Ti, Td)
    use_d = Kd > 0.0
    tau_f = (Td / N) if use_d else 1.0
    use_i = Ki > 0.0
    aw_gain = (1.0 / Tt) if (Tt is not None and Tt > 0.0 and use_i) else 0.0
    n = A.shape[0]
    C_row = C.reshape(n)
    B_col = B.reshape(n)

    def eval_signals(z: np.ndarray, r_val: float, d_val: float) -> tuple[float, float, float, float]:
        xp = z[:n]
        xi = z[n]
        xd = z[n + 1]
        # Si D == 0 (estrictamente propia), y no depende de u
        if D == 0.0:
            y = float(C_row @ xp)
        else:
            # Resolver algebraico lineal si no hay saturacion; aqui nuestras 4 plantas son D==0
            raise ValueError("Este motor continuo requiere planta estrictamente propia (D=0).")
        eP = b * r_val - y
        e = r_val - y
        eD = c * r_val - y
        uP = Kp * eP
        uI = xi if use_i else 0.0
        uD = (Kd / tau_f) * (eD - xd) if use_d else 0.0
        u = uP + uI + uD
        u_sat = u
        if u_min is not None and u_sat < u_min:
            u_sat = u_min
        if u_max is not None and u_sat > u_max:
            u_sat = u_max
        return y, u, u_sat, e

    def make_rhs(r_val: float, d_val: float):
        def rhs(_t: float, z: np.ndarray) -> np.ndarray:
            y, u, u_sat, e = eval_signals(z, r_val, d_val)
            xp = z[:n]
            xd = z[n + 1]
            dz = np.zeros(n + 2, dtype=float)
            dz[:n] = A @ xp + B_col * (u_sat + d_val)
            if use_i:
                dz[n] = Ki * e + aw_gain * (u_sat - u)
            if use_d:
                eD = c * r_val - y
                dz[n + 1] = (eD - xd) / tau_f
            return dz
        return rhs

    z0 = np.zeros(n + 2, dtype=float)
    t_eval = np.asarray(t_eval, dtype=float)

    if t_dist is not None and t_eval[0] < t_dist < t_eval[-1]:
        idx1 = t_eval <= t_dist - 1e-12
        idx2 = t_eval >= t_dist + 1e-12
        t1 = t_eval[idx1]
        t2 = t_eval[idx2]
        # Integrar segmento 1 hasta exactamente t_dist
        t1_solve = np.append(t1, t_dist) if (len(t1) == 0 or t1[-1] < t_dist) else t1
        sol1 = solve_ivp(
            make_rhs(r_amp, 0.0),
            (float(t_eval[0]), float(t_dist)),
            z0,
            method="DOP853",
            t_eval=t1_solve,
            rtol=1e-9,
            atol=1e-11,
            max_step=max_step,
        )
        if not sol1.success:
            raise RuntimeError(f"DOP853 fallo en segmento 1: {sol1.message}")
        z_mid = sol1.y[:, -1].copy()
        t_out1 = sol1.t[:-1] if (len(t1) == 0 or t1[-1] < t_dist) else sol1.t
        y_out1 = sol1.y[:, :-1] if (len(t1) == 0 or t1[-1] < t_dist) else sol1.y

        # Integrar segmento 2 desde t_dist hasta t_end
        include_tdist = np.any(np.abs(t_eval - t_dist) <= 1e-12)
        t2_solve = np.insert(t2, 0, t_dist) if (include_tdist or len(t2) == 0 or t2[0] > t_dist) else t2
        sol2 = solve_ivp(
            make_rhs(r_amp, d_amp),
            (float(t_dist), float(t_eval[-1])),
            z_mid,
            method="DOP853",
            t_eval=t2_solve,
            rtol=1e-9,
            atol=1e-11,
            max_step=max_step,
        )
        if not sol2.success:
            raise RuntimeError(f"DOP853 fallo en segmento 2: {sol2.message}")
        if include_tdist:
            t_all = np.concatenate([t_out1, sol2.t])
            z_all = np.concatenate([y_out1, sol2.y], axis=1)
        else:
            t_all = np.concatenate([t_out1, sol2.t[1:]])
            z_all = np.concatenate([y_out1, sol2.y[:, 1:]], axis=1)
    else:
        sol = solve_ivp(
            make_rhs(r_amp, 0.0),
            (float(t_eval[0]), float(t_eval[-1])),
            z0,
            method="DOP853",
            t_eval=t_eval,
            rtol=1e-9,
            atol=1e-11,
            max_step=max_step,
        )
        if not sol.success:
            raise RuntimeError(f"DOP853 fallo: {sol.message}")
        t_all = sol.t
        z_all = sol.y

    m = len(t_all)
    y_arr = np.zeros(m, dtype=float)
    u_arr = np.zeros(m, dtype=float)
    usat_arr = np.zeros(m, dtype=float)
    xi_arr = z_all[n, :] if use_i else np.zeros(m, dtype=float)
    for k in range(m):
        d_val = d_amp if (t_dist is not None and t_all[k] >= t_dist - 1e-12) else 0.0
        yk, uk, usatk, _ = eval_signals(z_all[:, k], r_amp, d_val)
        y_arr[k] = yk
        u_arr[k] = uk
        usat_arr[k] = usatk

    return {"t": t_all, "y": y_arr, "u": u_arr, "u_sat": usat_arr, "x_i": xi_arr}


def simulate_pid_discrete_tustin(
    A: np.ndarray,
    B: np.ndarray,
    C: np.ndarray,
    Kc: float,
    Ti: float,
    Td: float,
    N: float,
    b: float,
    c: float,
    Tt: float | None,
    u_min: float | None,
    u_max: float | None,
    Ts: float,
    t_end: float,
    r_amp: float = 1.0,
    t_dist: float | None = None,
    d_amp: float = 0.0,
) -> dict[str, np.ndarray]:
    """
    Controlador PID 2-DOF discreto exacto por transformacion bilineal de Tustin
    con anti-windup back-calculation (retardo de 1 muestra para causalidad explicita).
    Planta discretizada con ZOH exacto mediante exponencial de matriz de bloque (scaling-and-squaring Pade).
    """
    from scipy.linalg import expm

    Kp, Ki, Kd = pid_isa_to_parallel(Kc, Ti, Td)
    use_i = Ki > 0.0
    use_d = Kd > 0.0
    tau_f = (Td / N) if use_d else 1.0
    aw_gain = (1.0 / Tt) if (Tt is not None and Tt > 0.0 and use_i) else 0.0

    # Discretizacion ZOH exacta de (A, B)
    n = A.shape[0]
    M = np.zeros((n + 1, n + 1), dtype=float)
    M[:n, :n] = A * Ts
    M[:n, n] = B.reshape(n) * Ts
    EM = expm(M)
    Ad = EM[:n, :n]
    Bd = EM[:n, n]
    C_row = C.reshape(n)

    # Coeficientes Tustin para derivada filtrada:
    # uD[k] = ad * uD[k-1] + bd * (eD[k] - eD[k-1])
    ad = (2.0 * tau_f - Ts) / (2.0 * tau_f + Ts) if use_d else 0.0
    bd = (2.0 * Kd) / (2.0 * tau_f + Ts) if use_d else 0.0

    n_steps = int(round(t_end / Ts)) + 1
    t = np.arange(n_steps, dtype=float) * Ts
    y = np.zeros(n_steps, dtype=float)
    u = np.zeros(n_steps, dtype=float)
    u_sat = np.zeros(n_steps, dtype=float)
    x_i_arr = np.zeros(n_steps, dtype=float)

    xp = np.zeros(n, dtype=float)
    xi = 0.0
    e_prev = 0.0
    aw_prev = 0.0
    aw_prev_2 = 0.0
    eD_prev = 0.0
    uD_prev = 0.0

    for k in range(n_steps):
        yk = float(C_row @ xp)
        eP = b * r_amp - yk
        e = r_amp - yk
        eD = c * r_amp - yk

        uP = Kp * eP
        if use_i:
            # Integrador trapezoidal (Tustin): x_i[k] = x_i[k-1] + (Ts/2)*(v[k] + v[k-1])
            # Con aw causal (muestra anterior): evita lazo algebraico implicito
            if k == 0:
                xi = 0.0
            else:
                xi = xi + 0.5 * Ts * (Ki * (e + e_prev) + aw_gain * (aw_prev + aw_prev_2))
        else:
            xi = 0.0

        uD = ad * uD_prev + bd * (eD - eD_prev) if use_d else 0.0
        uk = uP + xi + uD
        usatk = uk
        if u_min is not None and usatk < u_min:
            usatk = u_min
        if u_max is not None and usatk > u_max:
            usatk = u_max

        y[k] = yk
        u[k] = uk
        u_sat[k] = usatk
        x_i_arr[k] = xi

        d_val = d_amp if (t_dist is not None and t[k] >= t_dist - 1e-12) else 0.0
        xp = Ad @ xp + Bd * (usatk + d_val)

        aw_prev_2 = aw_prev if k > 0 else 0.0
        aw_prev = usatk - uk
        e_prev = e
        eD_prev = eD
        uD_prev = uD

    return {"t": t, "y": y, "u": u, "u_sat": u_sat, "x_i": x_i_arr}


# ---------------------------------------------------------------------------
# Ejecucion principal de los 4 benchmarks agnosticos
# ---------------------------------------------------------------------------

def main() -> None:
    root = Path(__file__).resolve().parents[2]
    out_json = Path(__file__).resolve().parent / "results_metrics.json"
    out_fig = root / "figures" / "validation_pid_benchmarks.png"

    w = np.logspace(-3, 3, 20001)
    s_jw = 1j * w

    # =======================================================================
    # PLANTA 1: FOPDT G1(s) = k * exp(-theta*s) / (tau*s + 1)
    # =======================================================================
    k1, tau1, theta1, pade_ord = 2.0, 4.0, 1.0, 4
    num_p, den_p = pade_delay_coeffs(theta1, order=pade_ord)
    num1, den1 = series_tf_coeffs(np.array([k1]), np.array([tau1, 1.0]), num_p, den_p)
    A1, B1, C1, D1 = tf_to_ss_controllable(num1, den1)
    G1_exact_jw = (k1 * np.exp(-s_jw * theta1)) / (tau1 * s_jw + 1.0)
    G1_pade_jw = eval_poly_tf(num1, den1, s_jw)

    t1 = np.linspace(0.0, 40.0, 801)  # dt = 0.05 s
    td1, da1 = 22.0, -0.35
    N1 = 10.0
    tau_c1 = theta1  # Regla SIMC recomendada: tau_c = theta
    lam1 = 1.2       # IMC-PID

    # Parametros ISA
    p1_specs = {
        "P": {
            "Kc": (1.0 / k1) * (tau1 / (tau_c1 + theta1)),
            "Ti": float("inf"),
            "Td": 0.0,
            "N": N1,
            "b": 1.0,
            "c": 0.0,
        },
        "SIMC_PI": {
            "Kc": (1.0 / k1) * (tau1 / (tau_c1 + theta1)),
            "Ti": min(tau1, 4.0 * (tau_c1 + theta1)),
            "Td": 0.0,
            "N": N1,
            "b": 1.0,
            "c": 0.0,
        },
        "IMC_PID": {
            "Kc": (tau1 + theta1 / 2.0) / (k1 * (lam1 + theta1 / 2.0)),
            "Ti": tau1 + theta1 / 2.0,
            "Td": (tau1 * theta1) / (2.0 * tau1 + theta1),
            "N": N1,
            "b": 1.0,
            "c": 0.0,
        },
        "ZN_PID": {
            "Kc": 1.2 * tau1 / (k1 * theta1),
            "Ti": 2.0 * theta1,
            "Td": 0.5 * theta1,
            "N": N1,
            "b": 1.0,
            "c": 0.0,
        },
    }

    p1_results: dict[str, Any] = {}
    p1_traces: dict[str, dict[str, np.ndarray]] = {}
    for name, sp in p1_specs.items():
        sim = simulate_pid_continuous(
            A1, B1, C1, D1,
            sp["Kc"], sp["Ti"], sp["Td"], sp["N"], sp["b"], sp["c"],
            None, None, None, t1, r_amp=1.0, t_dist=td1, d_amp=da1, max_step=0.01,
        )
        C_jw = pid_eval_fb(s_jw, sp["Kc"], sp["Ti"], sp["Td"], sp["N"])
        freq_exact = compute_freq_metrics(w, G1_exact_jw, C_jw)
        freq_pade = compute_freq_metrics(w, G1_pade_jw, C_jw)
        sm = step_metrics(sim["t"], sim["y"], sim["u_sat"], 1.0, t_dist=td1)
        p1_traces[name] = sim
        p1_results[name] = {
            "params": {
                "Kc": sp["Kc"],
                "Ti": None if math.isinf(sp["Ti"]) else sp["Ti"],
                "Td": sp["Td"],
                "N": sp["N"],
                "b": sp["b"],
                "c": sp["c"],
            },
            "time_metrics": sm,
            "freq_metrics_exact_delay": freq_exact,
            "freq_metrics_pade4": freq_pade,
        }

    # =======================================================================
    # PLANTA 2: 2o orden subamortiguado — 1-DOF vs 2-DOF (derivative kick)
    # =======================================================================
    K2, wn2, zeta2 = 1.0, 2.0, 0.25
    num2 = np.array([K2 * wn2 ** 2], dtype=float)
    den2 = np.array([1.0, 2.0 * zeta2 * wn2, wn2 ** 2], dtype=float)
    A2, B2, C2, D2 = tf_to_ss_controllable(num2, den2)
    G2_jw = eval_poly_tf(num2, den2, s_jw)

    Kc2, Ti2, Td2, N2 = 2.2, 1.1, 0.35, 10.0
    t2 = np.linspace(0.0, 14.0, 701)  # dt = 0.02 s
    td2, da2 = 8.0, -0.50

    p2_specs = {
        "PID_1DOF": {"b": 1.0, "c": 1.0},
        "PID_2DOF_c0": {"b": 1.0, "c": 0.0},
        "PID_2DOF_b065_c0": {"b": 0.65, "c": 0.0},
    }
    C2_jw = pid_eval_fb(s_jw, Kc2, Ti2, Td2, N2)
    freq2 = compute_freq_metrics(w, G2_jw, C2_jw)

    p2_results: dict[str, Any] = {}
    p2_traces: dict[str, dict[str, np.ndarray]] = {}
    for name, sp in p2_specs.items():
        sim = simulate_pid_continuous(
            A2, B2, C2, D2,
            Kc2, Ti2, Td2, N2, sp["b"], sp["c"],
            None, None, None, t2, r_amp=1.0, t_dist=td2, d_amp=da2, max_step=0.005,
        )
        sm = step_metrics(sim["t"], sim["y"], sim["u_sat"], 1.0, t_dist=td2)
        p2_traces[name] = sim
        p2_results[name] = {
            "params": {"Kc": Kc2, "Ti": Ti2, "Td": Td2, "N": N2, "b": sp["b"], "c": sp["c"]},
            "time_metrics": sm,
        }

    # Reduccion de pico de control 1-DOF vs 2-DOF
    u_peak_1dof = p2_results["PID_1DOF"]["time_metrics"]["u_inf_total"]
    u_peak_2dof_c0 = p2_results["PID_2DOF_c0"]["time_metrics"]["u_inf_total"]
    u_peak_2dof_bc = p2_results["PID_2DOF_b065_c0"]["time_metrics"]["u_inf_total"]
    kick_reduction_c0_pct = (1.0 - u_peak_2dof_c0 / u_peak_1dof) * 100.0
    kick_reduction_bc_pct = (1.0 - u_peak_2dof_bc / u_peak_1dof) * 100.0

    # =======================================================================
    # PLANTA 3: Planta integradora (tipo 1) G3(s) = kv / (s * (tau_p*s + 1))
    # =======================================================================
    kv3, taup3 = 1.0, 0.5
    num3 = np.array([kv3], dtype=float)
    den3 = np.array([taup3, 1.0, 0.0], dtype=float)
    A3, B3, C3, D3 = tf_to_ss_controllable(num3, den3)
    G3_jw = eval_poly_tf(num3, den3, s_jw)

    Kc3, Ti3, Td3, N3, b3, c3 = 2.0, 3.5, 0.45, 10.0, 1.0, 0.0
    t3 = np.linspace(0.0, 22.0, 1101)  # dt = 0.02 s
    td3, da3 = 12.0, -0.25

    # Polos en lazo cerrado via polinomio caracteristico de 1 + C_fb(s)*G3(s) = 0
    tau_f3 = Td3 / N3
    num_c3 = np.array([
        Kc3 * (tau_f3 + Td3) * Ti3,
        Kc3 * (Ti3 + tau_f3),
        Kc3,
    ], dtype=float)
    den_c3 = np.array([tau_f3 * Ti3, Ti3, 0.0], dtype=float)
    char_poly3 = np.polyadd(np.convolve(den_c3, den3), np.convolve(num_c3, num3))
    cl_poles3 = np.roots(char_poly3)
    max_re_pole3 = float(np.max(np.real(cl_poles3)))
    assert max_re_pole3 < 0.0, f"Planta 3 inestable: max Re(polo) = {max_re_pole3}"

    sim3 = simulate_pid_continuous(
        A3, B3, C3, D3,
        Kc3, Ti3, Td3, N3, b3, c3,
        None, None, None, t3, r_amp=1.0, t_dist=td3, d_amp=da3, max_step=0.005,
    )
    C3_jw = pid_eval_fb(s_jw, Kc3, Ti3, Td3, N3)
    freq3 = compute_freq_metrics(w, G3_jw, C3_jw)
    sm3 = step_metrics(sim3["t"], sim3["y"], sim3["u_sat"], 1.0, t_dist=td3)
    assert freq3["identity_max_err"] < 1e-14, f"Identidad S+T=1 excedida: {freq3['identity_max_err']}"

    # Verificar numericamente el tipo de sistema (multiplicidad del polo s=0 en L(s) = C_fb(s)*G3(s))
    open_loop_den3 = np.convolve(den_c3, den3)
    tol_zero = 1e-12 * float(np.max(np.abs(open_loop_den3)))
    ramp_type = 0
    while ramp_type < len(open_loop_den3) and abs(open_loop_den3[-(ramp_type + 1)]) <= tol_zero:
        ramp_type += 1
    assert ramp_type == 2, f"Se esperaba sistema tipo 2 para Planta 3, obtenido {ramp_type}"

    # =======================================================================
    # PLANTA 4: Saturacion severa — Anti-Windup + Discretizacion Tustin
    # =======================================================================
    num4 = np.array([1.0], dtype=float)
    den4 = np.convolve([2.0, 1.0], [1.0, 1.0])  # 2 s^2 + 3 s + 1
    A4, B4, C4, D4 = tf_to_ss_controllable(num4, den4)
    G4_jw = eval_poly_tf(num4, den4, s_jw)

    Kc4, Ti4, Td4, N4, b4, c4 = 4.0, 1.0, 0.25, 10.0, 1.0, 0.0
    Tt4 = math.sqrt(Ti4 * Td4)  # 0.50 s (Astrom & Hagglund)
    u_min4, u_max4 = -1.2, 1.2
    t4 = np.linspace(0.0, 20.0, 1001)  # dt = 0.02 s
    Ts4 = 0.01

    sim4_no_aw = simulate_pid_continuous(
        A4, B4, C4, D4,
        Kc4, Ti4, Td4, N4, b4, c4,
        None, u_min4, u_max4, t4, r_amp=1.0, max_step=0.005,
    )
    sim4_aw = simulate_pid_continuous(
        A4, B4, C4, D4,
        Kc4, Ti4, Td4, N4, b4, c4,
        Tt4, u_min4, u_max4, t4, r_amp=1.0, max_step=0.005,
    )
    sim4_tustin = simulate_pid_discrete_tustin(
        A4, B4, C4,
        Kc4, Ti4, Td4, N4, b4, c4,
        Tt4, u_min4, u_max4, Ts=Ts4, t_end=20.0, r_amp=1.0,
    )

    sm4_no_aw = step_metrics(sim4_no_aw["t"], sim4_no_aw["y"], sim4_no_aw["u_sat"], 1.0)
    sm4_aw = step_metrics(sim4_aw["t"], sim4_aw["y"], sim4_aw["u_sat"], 1.0)
    sm4_tustin = step_metrics(sim4_tustin["t"], sim4_tustin["y"], sim4_tustin["u_sat"], 1.0)

    # Error continuo vs discreto Tustin en la rejilla comun t4 (cada 2 muestras de Ts=0.01)
    idx_common = np.arange(0, len(sim4_tustin["t"]), 2)
    tustin_vs_cont_max_y = float(np.max(np.abs(sim4_tustin["y"][idx_common] - sim4_aw["y"])))
    tustin_vs_cont_max_usat = float(np.max(np.abs(sim4_tustin["u_sat"][idx_common] - sim4_aw["u_sat"])))
    tustin_vs_cont_rms_y = float(np.sqrt(np.mean((sim4_tustin["y"][idx_common] - sim4_aw["y"]) ** 2)))

    C4_jw = pid_eval_fb(s_jw, Kc4, Ti4, Td4, N4)
    freq4 = compute_freq_metrics(w, G4_jw, C4_jw)

    # Polos discretos Tustin del filtro derivativo
    tau_f4 = Td4 / N4
    z_pole_d4 = (2.0 * tau_f4 - Ts4) / (2.0 * tau_f4 + Ts4)

    # =======================================================================
    # Empaquetado JSON (metricas + trayectorias compactas para validacion MATLAB)
    # =======================================================================
    results: dict[str, Any] = {
        "metadata": {
            "ticket": "TATTO-05",
            "generator": "simulations/python/validate_pid_agnostic.py",
            "python_solver": "scipy.integrate.solve_ivp (DOP853, rtol=1e-9, atol=1e-11)",
            "freq_grid": {"w_min": float(w[0]), "w_max": float(w[-1]), "n_pts": int(len(w))},
        },
        "plant1_fopdt": {
            "model": {"k": k1, "tau": tau1, "theta": theta1, "pade_order": pade_ord, "num": num1.tolist(), "den": den1.tolist()},
            "scenario": {"r_amp": 1.0, "t_dist": td1, "d_amp": da1, "t_end": 40.0, "dt_eval": 0.05},
            "controllers": p1_results,
            "traces_y": {name: sim["y"].tolist() for name, sim in p1_traces.items()},
            "traces_usat": {name: sim["u_sat"].tolist() for name, sim in p1_traces.items()},
            "t": t1.tolist(),
        },
        "plant2_underdamped_2dof": {
            "model": {"K": K2, "wn": wn2, "zeta": zeta2, "num": num2.tolist(), "den": den2.tolist()},
            "scenario": {"r_amp": 1.0, "t_dist": td2, "d_amp": da2, "t_end": 14.0, "dt_eval": 0.02},
            "freq_metrics_common_fb": freq2,
            "controllers": p2_results,
            "kick_reduction_c0_pct": float(kick_reduction_c0_pct),
            "kick_reduction_b065_c0_pct": float(kick_reduction_bc_pct),
            "traces_y": {name: sim["y"].tolist() for name, sim in p2_traces.items()},
            "traces_usat": {name: sim["u_sat"].tolist() for name, sim in p2_traces.items()},
            "t": t2.tolist(),
        },
        "plant3_integrator": {
            "model": {"kv": kv3, "tau_p": taup3, "num": num3.tolist(), "den": den3.tolist()},
            "scenario": {"r_amp": 1.0, "t_dist": td3, "d_amp": da3, "t_end": 22.0, "dt_eval": 0.02},
            "params": {"Kc": Kc3, "Ti": Ti3, "Td": Td3, "N": N3, "b": b3, "c": c3},
            "closed_loop_poles_real": [float(np.real(p)) for p in cl_poles3],
            "closed_loop_poles_imag": [float(np.imag(p)) for p in cl_poles3],
            "max_real_pole": max_re_pole3,
            "system_type": ramp_type,
            "time_metrics": sm3,
            "freq_metrics": freq3,
            "t": t3.tolist(),
            "y": sim3["y"].tolist(),
            "u_sat": sim3["u_sat"].tolist(),
        },
        "plant4_saturation_antiwindup": {
            "model": {"num": num4.tolist(), "den": den4.tolist()},
            "scenario": {"r_amp": 1.0, "u_min": u_min4, "u_max": u_max4, "t_end": 20.0, "dt_eval": 0.02, "Ts_tustin": Ts4},
            "params": {"Kc": Kc4, "Ti": Ti4, "Td": Td4, "N": N4, "b": b4, "c": c4, "Tt": Tt4},
            "freq_metrics_linear": freq4,
            "tustin_deriv_pole_z": float(z_pole_d4),
            "no_antiwindup_metrics": sm4_no_aw,
            "backcalc_antiwindup_metrics": sm4_aw,
            "tustin_antiwindup_metrics": sm4_tustin,
            "tustin_vs_cont_max_abs_y": tustin_vs_cont_max_y,
            "tustin_vs_cont_rms_y": tustin_vs_cont_rms_y,
            "tustin_vs_cont_max_abs_usat": tustin_vs_cont_max_usat,
            "mp_reduction_pct": float(sm4_no_aw["Mp_pct"] - sm4_aw["Mp_pct"]),
            "ts_reduction_s": float(sm4_no_aw["ts_2pct_s"] - sm4_aw["ts_2pct_s"]),
            "t": t4.tolist(),
            "y_no_aw": sim4_no_aw["y"].tolist(),
            "usat_no_aw": sim4_no_aw["u_sat"].tolist(),
            "y_aw": sim4_aw["y"].tolist(),
            "usat_aw": sim4_aw["u_sat"].tolist(),
            "xi_no_aw": sim4_no_aw["x_i"].tolist(),
            "xi_aw": sim4_aw["x_i"].tolist(),
            "y_tustin": sim4_tustin["y"][idx_common].tolist(),
            "usat_tustin": sim4_tustin["u_sat"][idx_common].tolist(),
        },
    }

    out_json.write_text(json.dumps(results, indent=2), encoding="utf-8")

    # =======================================================================
    # Figura editorial monocromatica de alta resolucion (300 dpi, 2x2 panel)
    # =======================================================================
    plt.rcParams.update({
        "font.family": "serif",
        "font.size": 9,
        "axes.labelsize": 9.5,
        "axes.titlesize": 10,
        "axes.titleweight": "bold",
        "legend.fontsize": 7.6,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
        "axes.edgecolor": "0.15",
        "axes.linewidth": 0.8,
        "grid.color": "0.80",
        "grid.linestyle": ":",
        "grid.linewidth": 0.6,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
    })

    fig, axes = plt.subplots(2, 2, figsize=(11.8, 7.8), dpi=300)
    fig.subplots_adjust(left=0.065, right=0.975, top=0.91, bottom=0.08, wspace=0.20, hspace=0.31)
    fig.suptitle(
        "TATTO-05 — Validación Agnóstica de Control PID 2-DOF + Anti-Windup en Cuatro Plantas Físicas",
        fontsize=11.5, fontweight="bold", y=0.968, color="0.0",
    )

    # --- Panel (a): Planta 1 FOPDT (P / SIMC-PI / IMC-PID / ZN-PID) ---
    ax = axes[0, 0]
    ax.axhline(1.0, color="0.55", lw=0.8, ls=":", label="Consigna $r(t)$")
    ax.axvline(td1, color="0.65", lw=0.7, ls="-.")
    ax.text(td1 + 0.5, 1.56, "$d(t)=-0.35$", fontsize=7, color="0.25", va="center", ha="left")
    ax.plot(t1, p1_traces["P"]["y"], color="0.58", lw=1.1, ls="-", label="P ($e_{ss}\\neq 0$)")
    ax.plot(t1, p1_traces["SIMC_PI"]["y"], color="0.25", lw=1.35, ls="--", label="SIMC-PI")
    ax.plot(t1, p1_traces["IMC_PID"]["y"], color="0.00", lw=1.55, ls="-", label="IMC-PID")
    ax.plot(t1, p1_traces["ZN_PID"]["y"], color="0.15", lw=1.15, ls=":", label="ZN-PID")
    ax.set_title("(a) Planta 1 — FOPDT ($k=2,\\;\\tau=4\\,\\mathrm{s},\\;\\theta=1\\,\\mathrm{s}$)")
    ax.set_xlabel("Tiempo $t$ [s]")
    ax.set_ylabel("Salida $y(t)$")
    ax.set_xlim(0, 40)
    ax.set_ylim(-0.02, 1.72)
    ax.grid(True)
    ax.legend(loc="lower right", frameon=True, framealpha=0.96, edgecolor="0.7", ncol=2)

    # --- Panel (b): Planta 2 Subamortiguada (1-DOF vs 2-DOF) con inset de esfuerzo u(t) ---
    ax = axes[0, 1]
    ax.axhline(1.0, color="0.55", lw=0.8, ls=":")
    ax.axvline(td2, color="0.65", lw=0.7, ls="-.")
    ax.plot(t2, p2_traces["PID_1DOF"]["y"], color="0.45", lw=1.25, ls="--", label="1-DOF ($b=1, c=1$)")
    ax.plot(t2, p2_traces["PID_2DOF_c0"]["y"], color="0.15", lw=1.25, ls=":", label="2-DOF ($b=1, c=0$)")
    ax.plot(t2, p2_traces["PID_2DOF_b065_c0"]["y"], color="0.00", lw=1.55, ls="-", label="2-DOF ($b=0.65, c=0$)")
    ax.set_title("(b) Planta 2 — 2.$^\\mathrm{o}$ Orden Subamortiguado (1-DOF vs. 2-DOF)")
    ax.set_xlabel("Tiempo $t$ [s]")
    ax.set_ylabel("Salida $y(t)$")
    ax.set_xlim(0, 14)
    ax.set_ylim(-0.02, 1.44)
    ax.grid(True)
    ax.legend(loc="lower left", bbox_to_anchor=(0.075, 0.03), frameon=True, framealpha=0.96, edgecolor="0.7")

    # Inset: esfuerzo de control inicial mostrando eliminacion de derivative kick
    axins = ax.inset_axes([0.54, 0.17, 0.42, 0.36])
    axins.set_facecolor("white")
    m_ins = t2 <= 1.5
    axins.plot(t2[m_ins], p2_traces["PID_1DOF"]["u_sat"][m_ins], color="0.45", lw=1.1, ls="--")
    axins.plot(t2[m_ins], p2_traces["PID_2DOF_c0"]["u_sat"][m_ins], color="0.15", lw=1.1, ls=":")
    axins.plot(t2[m_ins], p2_traces["PID_2DOF_b065_c0"]["u_sat"][m_ins], color="0.00", lw=1.3, ls="-")
    axins.set_title("Pico $u(t)$ ($t\\leq 1.5\\,\\mathrm{s}$)", fontsize=7, fontweight="normal", pad=2.5)
    axins.set_xlim(0, 1.5)
    axins.set_ylim(-0.8, 26.0)
    axins.tick_params(labelsize=6.5)
    axins.grid(True)

    # --- Panel (c): Planta 3 Integradora — Respuesta + Sensibilidades |S(jw)|, |T(jw)| ---
    ax = axes[1, 0]
    w_plot = np.logspace(-2, 2, 1000)
    s_plot = 1j * w_plot
    L3_p = pid_eval_fb(s_plot, Kc3, Ti3, Td3, N3) * eval_poly_tf(num3, den3, s_plot)
    S3_mag = np.abs(1.0 / (1.0 + L3_p))
    T3_mag = np.abs(L3_p / (1.0 + L3_p))
    ax.semilogx(w_plot, S3_mag, color="0.00", lw=1.55, ls="-", label="$|S(j\\omega)|$ ($M_s=%.3f$)" % freq3["Ms"])
    ax.semilogx(w_plot, T3_mag, color="0.35", lw=1.35, ls="--", label="$|T(j\\omega)|$ ($M_t=%.3f$)" % freq3["Mt"])
    ax.axhline(1.0, color="0.65", lw=0.7, ls=":")
    ax.set_title("(c) Planta 3 — Integradora Tipo 1: $|S(j\\omega)|$ y $|T(j\\omega)|$")
    ax.set_xlabel("Frecuencia angular $\\omega$ [rad/s]")
    ax.set_ylabel("Magnitud lineal")
    ax.set_xlim(1e-2, 1e2)
    ax.set_ylim(0.0, 2.38)
    ax.grid(True, which="both")
    ax.legend(loc="upper left", frameon=True, framealpha=0.96, edgecolor="0.7")

    # Inset: respuesta temporal de Planta 3 ante escalon y perturbacion
    axins3 = ax.inset_axes([0.53, 0.59, 0.43, 0.33])
    axins3.set_facecolor("white")
    axins3.patch.set_alpha(1.0)
    axins3.axhline(1.0, color="0.60", lw=0.6, ls=":")
    axins3.axvline(td3, color="0.65", lw=0.6, ls="-.")
    axins3.plot(t3, sim3["y"], color="0.00", lw=1.25)
    axins3.set_title("$y(t)$ ($e_{ss}\\to 0$, $d=-0.25$)", fontsize=7, fontweight="normal", pad=2.5)
    axins3.set_xlim(0, 22)
    axins3.set_ylim(-0.02, 1.32)
    axins3.tick_params(labelsize=6.5)
    axins3.grid(True)

    # --- Panel (d): Planta 4 Saturacion — Sin AW vs Back-Calculation vs Tustin ---
    ax = axes[1, 1]
    ax.axhline(1.0, color="0.55", lw=0.8, ls=":")
    ax.plot(t4, sim4_no_aw["y"], color="0.50", lw=1.35, ls="--", label="Sin anti-windup")
    ax.plot(t4, sim4_aw["y"], color="0.00", lw=1.55, ls="-", label="Back-calc. continuo ($T_t=0.5\\,\\mathrm{s}$)")
    ax.plot(
        t4[::12], sim4_tustin["y"][idx_common][::12],
        color="0.15", marker="o", ms=2.8, mfc="white", mew=0.75, ls="none",
        label="Tustin discreto ($T_s=0.01\\,\\mathrm{s}$)",
    )
    ax.set_title("(d) Planta 4 — Saturación ($|u|\\leq 1.2$): Anti-Windup y Tustin")
    ax.set_xlabel("Tiempo $t$ [s]")
    ax.set_ylabel("Salida $y(t)$")
    ax.set_xlim(0, 20)
    ax.set_ylim(-0.02, 1.66)
    ax.grid(True)
    ax.legend(loc="upper right", frameon=True, framealpha=0.96, edgecolor="0.7")

    # Inset: comando saturado u_sat(t)
    axins4 = ax.inset_axes([0.50, 0.16, 0.46, 0.34])
    axins4.set_facecolor("white")
    axins4.axhline(u_max4, color="0.65", lw=0.6, ls=":")
    axins4.axhline(u_min4, color="0.65", lw=0.6, ls=":")
    axins4.plot(t4, sim4_no_aw["u_sat"], color="0.50", lw=1.0, ls="--")
    axins4.plot(t4, sim4_aw["u_sat"], color="0.00", lw=1.15, ls="-")
    axins4.set_title("$u_{\\mathrm{sat}}(t)$ [$u\\in[-1.2,1.2]$]", fontsize=7, fontweight="normal", pad=2)
    axins4.set_xlim(0, 14)
    axins4.set_ylim(-1.35, 1.38)
    axins4.tick_params(labelsize=6.5)
    axins4.grid(True)

    fig.savefig(out_fig, dpi=300, facecolor="white")
    plt.close(fig)

    # Resumen en consola
    print("=== TATTO-05 PYTHON VALIDATION PASS ===")
    print(f"JSON:   {out_json}")
    print(f"Figure: {out_fig}")
    print("\n[Planta 1 — FOPDT (exact delay freq metrics)]")
    for name, d in p1_results.items():
        tm = d["time_metrics"]
        fm = d["freq_metrics_exact_delay"]
        print(
            f"  {name:8s}: tr={tm['tr_s']:.3f}s  Mp={tm['Mp_pct']:.2f}%  "
            f"ts={tm['ts_2pct_s']:.3f}s  ess_pre={tm['ess_pre_dist']:+.4f}  "
            f"ess_fin={tm['ess_final']:+.4f}  d_peak={tm['dist_peak_dev']:.3f}  "
            f"Ms={fm['Ms']:.3f}  Pm={fm['Pm_deg']:.1f}deg  Gm={fm['Gm_dB']:.2f}dB"
        )
    print("\n[Planta 2 — 2nd Order Underdamped 1-DOF vs 2-DOF]")
    for name, d in p2_results.items():
        tm = d["time_metrics"]
        print(
            f"  {name:18s}: tr={tm['tr_s']:.3f}s  Mp={tm['Mp_pct']:.2f}%  "
            f"ts={tm['ts_2pct_s']:.3f}s  u_init={tm['u_initial']:.3f}  u_inf={tm['u_inf_total']:.3f}"
        )
    print(f"  Kick reduction (b=1, c=0):    {kick_reduction_c0_pct:.2f}%")
    print(f"  Kick reduction (b=0.65, c=0): {kick_reduction_bc_pct:.2f}%")
    gm2_str = f"{freq2['Gm_dB']:.2f}dB" if freq2["Gm_dB"] is not None else "inf"
    print(f"  Common fb loop: Ms={freq2['Ms']:.3f}  Pm={freq2['Pm_deg']:.2f}deg  Gm={gm2_str}")

    print("\n[Planta 3 — Integrator Type 1]")
    print(f"  max Re(cl_pole) = {max_re_pole3:.4f}")
    print(f"  tr={sm3['tr_s']:.3f}s  Mp={sm3['Mp_pct']:.2f}%  ts={sm3['ts_2pct_s']:.3f}s  ess_pre={sm3['ess_pre_dist']:+.2e}  ess_fin={sm3['ess_final']:+.2e}")
    gm3_str = f"{freq3['Gm_dB']:.2f}dB" if freq3["Gm_dB"] is not None else "inf"
    print(f"  Ms={freq3['Ms']:.3f}  Mt={freq3['Mt']:.3f}  Pm={freq3['Pm_deg']:.2f}deg  Gm={gm3_str}  ||S+T-1||_inf={freq3['identity_max_err']:.2e}")

    print("\n[Planta 4 — Saturation & Anti-Windup + Tustin]")
    print(f"  No AW:     Mp={sm4_no_aw['Mp_pct']:.2f}%  ts={sm4_no_aw['ts_2pct_s']:.3f}s  ess={sm4_no_aw['ess_final']:+.2e}")
    print(f"  Back-calc: Mp={sm4_aw['Mp_pct']:.2f}%  ts={sm4_aw['ts_2pct_s']:.3f}s  ess={sm4_aw['ess_final']:+.2e}")
    print(f"  Tustin:    Mp={sm4_tustin['Mp_pct']:.2f}%  ts={sm4_tustin['ts_2pct_s']:.3f}s  ess={sm4_tustin['ess_final']:+.2e}")
    print(f"  Tustin vs Cont: max|dy|={tustin_vs_cont_max_y:.5f}, rms|dy|={tustin_vs_cont_rms_y:.5f}, max|du|={tustin_vs_cont_max_usat:.5f}")
    # Guard Against NaN in print if any
    def _f(v: float | None, fmt: str = ".3f", suffix: str = "") -> str:
        return "inf" if v is None else f"{v:{fmt}}{suffix}"
    print(
        f"  P1 freq check Pade4 vs exact IMC_PID: "
        f"dMs={abs(p1_results['IMC_PID']['freq_metrics_pade4']['Ms'] - p1_results['IMC_PID']['freq_metrics_exact_delay']['Ms']):.2e}  "
        f"Gm_ex={_f(p1_results['IMC_PID']['freq_metrics_exact_delay']['Gm_dB'], '.2f', 'dB')}"
    )


if __name__ == "__main__":
    main()
