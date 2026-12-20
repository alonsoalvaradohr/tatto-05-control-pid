% =========================================================================
% TATTO-05: Validacion Cruzada MATLAB Nucleo (Sin Toolboxes Opcionales)
% Lee simulations/python/results_metrics.json, replica las 4 plantas con
% ode45 (RelTol=1e-9, AbsTol=1e-11), barrido frecuencial S/T/Ms/Pm/Gm y
% Tustin discreto; verifica concordancia cruzada Python vs. MATLAB y
% exporta simulations/matlab/results_metrics_matlab.json.
%
% Ejecucion:
%   matlab -batch "run('simulations/matlab/validate_pid_agnostic.m')"
% =========================================================================

clear; clc;

this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir)
    this_dir = pwd;
end
proj_root = fileparts(fileparts(this_dir));
py_json_path = fullfile(proj_root, 'simulations', 'python', 'results_metrics.json');
out_json_path = fullfile(this_dir, 'results_metrics_matlab.json');

fprintf('=== TATTO-05 MATLAB CROSS-VALIDATION ===\n');
fprintf('Reading: %s\n', py_json_path);
py = jsondecode(fileread(py_json_path));

% Rejilla frecuencial identica a Python
w = logspace(log10(py.metadata.freq_grid.w_min), ...
             log10(py.metadata.freq_grid.w_max), ...
             py.metadata.freq_grid.n_pts).';
s_jw = 1i * w;

tol_traj = 1e-5;
tol_freq = 1e-9;

% -------------------------------------------------------------------------
% PLANTA 1: FOPDT (Pade [4,4] en ode45 + retardo exacto en frecuencia)
% -------------------------------------------------------------------------
p1 = py.plant1_fopdt;
[A1, B1, C1] = tf_to_ss_ctrl(p1.model.num(:).', p1.model.den(:).');
t1 = p1.t(:);
G1_exact_jw = (p1.model.k .* exp(-s_jw .* p1.model.theta)) ./ (p1.model.tau .* s_jw + 1.0);
G1_pade_jw  = polyval(p1.model.num(:).', s_jw) ./ polyval(p1.model.den(:).', s_jw);

p1_names = fieldnames(p1.controllers);
p1_max_dy = 0.0;
p1_max_du = 0.0;
p1_max_dfreq = 0.0;
p1_out = struct();

for idx = 1:numel(p1_names)
    nm = p1_names{idx};
    sp = p1.controllers.(nm).params;
    Ti_val = sp.Ti;
    if isempty(Ti_val)
        Ti_val = Inf;
    end
    sim = sim_pid_cont(A1, B1, C1, sp.Kc, Ti_val, sp.Td, sp.N, sp.b, sp.c, ...
                       [], [], [], t1, p1.scenario.r_amp, p1.scenario.t_dist, ...
                       p1.scenario.d_amp, 0.01);
    dy = max(abs(sim.y - p1.traces_y.(nm)(:)));
    du = max(abs(sim.u_sat - p1.traces_usat.(nm)(:)));
    p1_max_dy = max(p1_max_dy, dy);
    p1_max_du = max(p1_max_du, du);

    C_jw = eval_pid_fb(s_jw, sp.Kc, Ti_val, sp.Td, sp.N);
    fm_ex = calc_freq_metrics(w, G1_exact_jw, C_jw);
    fm_py = p1.controllers.(nm).freq_metrics_exact_delay;
    df_ms = abs(fm_ex.Ms - fm_py.Ms);
    df_mt = abs(fm_ex.Mt - fm_py.Mt);
    df_id = abs(fm_ex.identity_max_err);
    p1_max_dfreq = max([p1_max_dfreq, df_ms, df_mt, df_id]);

    p1_out.(nm) = struct('max_abs_diff_y', dy, 'max_abs_diff_usat', du, ...
                         'Ms', fm_ex.Ms, 'Mt', fm_ex.Mt, ...
                         'Pm_deg', fm_ex.Pm_deg, 'Gm_dB', fm_ex.Gm_dB, ...
                         'identity_max_err', fm_ex.identity_max_err, ...
                         'diff_Ms', df_ms, 'diff_Mt', df_mt);
    fprintf('  P1 %-8s: max|dy|=%.3e  max|du|=%.3e  dMs=%.3e  Ms=%.4f  Pm=%.2f deg\n', ...
            nm, dy, du, df_ms, fm_ex.Ms, fm_ex.Pm_deg);
end

% -------------------------------------------------------------------------
% PLANTA 2: 2o orden subamortiguado (1-DOF vs 2-DOF)
% -------------------------------------------------------------------------
p2 = py.plant2_underdamped_2dof;
[A2, B2, C2] = tf_to_ss_ctrl(p2.model.num(:).', p2.model.den(:).');
t2 = p2.t(:);
G2_jw = polyval(p2.model.num(:).', s_jw) ./ polyval(p2.model.den(:).', s_jw);

p2_names = fieldnames(p2.controllers);
p2_max_dy = 0.0;
p2_max_du = 0.0;
p2_out = struct();
for idx = 1:numel(p2_names)
    nm = p2_names{idx};
    sp = p2.controllers.(nm).params;
    sim = sim_pid_cont(A2, B2, C2, sp.Kc, sp.Ti, sp.Td, sp.N, sp.b, sp.c, ...
                       [], [], [], t2, p2.scenario.r_amp, p2.scenario.t_dist, ...
                       p2.scenario.d_amp, 0.005);
    dy = max(abs(sim.y - p2.traces_y.(nm)(:)));
    du = max(abs(sim.u_sat - p2.traces_usat.(nm)(:)));
    p2_max_dy = max(p2_max_dy, dy);
    p2_max_du = max(p2_max_du, du);
    p2_out.(nm) = struct('max_abs_diff_y', dy, 'max_abs_diff_usat', du, ...
                         'u_initial', sim.u_sat(1), 'u_inf', max(abs(sim.u_sat)));
    fprintf('  P2 %-18s: max|dy|=%.3e  max|du|=%.3e  u(0+)=%.4f\n', ...
            nm, dy, du, sim.u_sat(1));
end
sp2 = p2.controllers.PID_1DOF.params;
fm2 = calc_freq_metrics(w, G2_jw, eval_pid_fb(s_jw, sp2.Kc, sp2.Ti, sp2.Td, sp2.N));
p2_df_ms = abs(fm2.Ms - p2.freq_metrics_common_fb.Ms);
p2_df_mt = abs(fm2.Mt - p2.freq_metrics_common_fb.Mt);

% -------------------------------------------------------------------------
% PLANTA 3: Integradora tipo 1
% -------------------------------------------------------------------------
p3 = py.plant3_integrator;
[A3, B3, C3] = tf_to_ss_ctrl(p3.model.num(:).', p3.model.den(:).');
t3 = p3.t(:);
sp3 = p3.params;
sim3 = sim_pid_cont(A3, B3, C3, sp3.Kc, sp3.Ti, sp3.Td, sp3.N, sp3.b, sp3.c, ...
                    [], [], [], t3, p3.scenario.r_amp, p3.scenario.t_dist, ...
                    p3.scenario.d_amp, 0.005);
p3_dy = max(abs(sim3.y - p3.y(:)));
p3_du = max(abs(sim3.u_sat - p3.u_sat(:)));
G3_jw = polyval(p3.model.num(:).', s_jw) ./ polyval(p3.model.den(:).', s_jw);
fm3 = calc_freq_metrics(w, G3_jw, eval_pid_fb(s_jw, sp3.Kc, sp3.Ti, sp3.Td, sp3.N));
p3_df_ms = abs(fm3.Ms - p3.freq_metrics.Ms);
p3_df_mt = abs(fm3.Mt - p3.freq_metrics.Mt);

% Polos en lazo cerrado
tau_f3 = sp3.Td / sp3.N;
num_c3 = [sp3.Kc * (tau_f3 + sp3.Td) * sp3.Ti, sp3.Kc * (sp3.Ti + tau_f3), sp3.Kc];
den_c3 = [tau_f3 * sp3.Ti, sp3.Ti, 0.0];
cp3 = poly_add(conv(den_c3, p3.model.den(:).'), conv(num_c3, p3.model.num(:).'));
poles3 = roots(cp3);
fprintf('  P3 Integrator: max|dy|=%.3e  max|du|=%.3e  dMs=%.3e  ||S+T-1||=%.3e  maxRe(p)=%.4f\n', ...
        p3_dy, p3_du, p3_df_ms, fm3.identity_max_err, max(real(poles3)));

% -------------------------------------------------------------------------
% PLANTA 4: Saturacion severa — Anti-Windup + Tustin discreto
% -------------------------------------------------------------------------
p4 = py.plant4_saturation_antiwindup;
[A4, B4, C4] = tf_to_ss_ctrl(p4.model.num(:).', p4.model.den(:).');
t4 = p4.t(:);
sp4 = p4.params;
umin4 = p4.scenario.u_min;
umax4 = p4.scenario.u_max;

sim4_no = sim_pid_cont(A4, B4, C4, sp4.Kc, sp4.Ti, sp4.Td, sp4.N, sp4.b, sp4.c, ...
                       [], umin4, umax4, t4, p4.scenario.r_amp, [], 0.0, 0.005);
sim4_aw = sim_pid_cont(A4, B4, C4, sp4.Kc, sp4.Ti, sp4.Td, sp4.N, sp4.b, sp4.c, ...
                       sp4.Tt, umin4, umax4, t4, p4.scenario.r_amp, [], 0.0, 0.005);
sim4_tu = sim_pid_tustin(A4, B4, C4, sp4.Kc, sp4.Ti, sp4.Td, sp4.N, sp4.b, sp4.c, ...
                         sp4.Tt, umin4, umax4, p4.scenario.Ts_tustin, ...
                         p4.scenario.t_end, p4.scenario.r_amp);

idx_c = 1:2:numel(sim4_tu.t);
p4_dy_no = max(abs(sim4_no.y - p4.y_no_aw(:)));
p4_du_no = max(abs(sim4_no.u_sat - p4.usat_no_aw(:)));
p4_dy_aw = max(abs(sim4_aw.y - p4.y_aw(:)));
p4_du_aw = max(abs(sim4_aw.u_sat - p4.usat_aw(:)));
p4_dy_tu = max(abs(sim4_tu.y(idx_c) - p4.y_tustin(:)));
p4_du_tu = max(abs(sim4_tu.u_sat(idx_c) - p4.usat_tustin(:)));

G4_jw = polyval(p4.model.num(:).', s_jw) ./ polyval(p4.model.den(:).', s_jw);
fm4 = calc_freq_metrics(w, G4_jw, eval_pid_fb(s_jw, sp4.Kc, sp4.Ti, sp4.Td, sp4.N));
p4_df_ms = abs(fm4.Ms - p4.freq_metrics_linear.Ms);
p4_df_mt = abs(fm4.Mt - p4.freq_metrics_linear.Mt);

fprintf('  P4 No-AW:      max|dy|=%.3e  max|du|=%.3e\n', p4_dy_no, p4_du_no);
fprintf('  P4 Back-Calc:  max|dy|=%.3e  max|du|=%.3e\n', p4_dy_aw, p4_du_aw);
fprintf('  P4 Tustin:     max|dy|=%.3e  max|du|=%.3e\n', p4_dy_tu, p4_du_tu);

global_max_traj = max([p1_max_dy, p1_max_du, p2_max_dy, p2_max_du, ...
                       p3_dy, p3_du, p4_dy_no, p4_du_no, p4_dy_aw, p4_du_aw, ...
                       p4_dy_tu, p4_du_tu]);
global_max_freq = max([p1_max_dfreq, p2_df_ms, p2_df_mt, p3_df_ms, p3_df_mt, ...
                       fm3.identity_max_err, p4_df_ms, p4_df_mt]);

all_pass = (global_max_traj < tol_traj) && (global_max_freq < tol_freq);

out = struct();
out.metadata = struct('matlab_version', version, ...
                      'solver', 'ode45 (RelTol=1e-9, AbsTol=1e-11)', ...
                      'tol_traj', tol_traj, 'tol_freq', tol_freq, ...
                      'global_max_traj_diff', global_max_traj, ...
                      'global_max_freq_diff', global_max_freq, ...
                      'status', ifelse_str(all_pass, 'PASS', 'FAIL'));
out.plant1_fopdt = struct('max_abs_diff_y', p1_max_dy, 'max_abs_diff_usat', p1_max_du, ...
                          'max_freq_diff', p1_max_dfreq, 'controllers', p1_out);
out.plant2_underdamped_2dof = struct('max_abs_diff_y', p2_max_dy, 'max_abs_diff_usat', p2_max_du, ...
                                     'diff_Ms', p2_df_ms, 'diff_Mt', p2_df_mt, ...
                                     'Ms', fm2.Ms, 'Mt', fm2.Mt, 'Pm_deg', fm2.Pm_deg, ...
                                     'Gm_dB', fm2.Gm_dB, 'controllers', p2_out);
out.plant3_integrator = struct('max_abs_diff_y', p3_dy, 'max_abs_diff_usat', p3_du, ...
                               'diff_Ms', p3_df_ms, 'diff_Mt', p3_df_mt, ...
                               'Ms', fm3.Ms, 'Mt', fm3.Mt, 'Pm_deg', fm3.Pm_deg, ...
                               'identity_max_err', fm3.identity_max_err, ...
                               'max_real_pole', max(real(poles3)));
out.plant4_saturation_antiwindup = struct('no_aw_diff_y', p4_dy_no, 'no_aw_diff_usat', p4_du_no, ...
                                          'aw_diff_y', p4_dy_aw, 'aw_diff_usat', p4_du_aw, ...
                                          'tustin_diff_y', p4_dy_tu, 'tustin_diff_usat', p4_du_tu, ...
                                          'diff_Ms', p4_df_ms, 'diff_Mt', p4_df_mt, ...
                                          'Ms', fm4.Ms, 'Mt', fm4.Mt, 'Pm_deg', fm4.Pm_deg);

fid = fopen(out_json_path, 'w');
if fid == -1
    error('Cannot write output JSON: %s', out_json_path);
end
fprintf(fid, '%s', jsonencode(out, 'PrettyPrint', true));
fclose(fid);

fprintf('Global max trajectory diff: %.3e (limit %.1e)\n', global_max_traj, tol_traj);
fprintf('Global max frequency diff:  %.3e (limit %.1e)\n', global_max_freq, tol_freq);
fprintf('Output JSON: %s\n', out_json_path);
fprintf('STATUS: %s\n', out.metadata.status);
if ~all_pass
    error('Cross-validation failed tolerance threshold!');
end

% =========================================================================
% FUNCIONES LOCALES (100% MATLAB Nucleo)
% =========================================================================

function s = ifelse_str(cond, a, b)
    if cond, s = a; else, s = b; end
end

function p = poly_add(p1, p2)
    n = max(numel(p1), numel(p2));
    p = [zeros(1, n - numel(p1)), p1] + [zeros(1, n - numel(p2)), p2];
end

function [A, B, C] = tf_to_ss_ctrl(num, den)
    num = num / den(1);
    den = den / den(1);
    n = numel(den) - 1;
    num_pad = [zeros(1, numel(den) - numel(num)), num];
    if abs(num_pad(1)) > 0
        error('Strictly proper plant (D=0) expected.');
    end
    A = zeros(n, n);
    if n > 1
        A(1:n-1, 2:n) = eye(n - 1);
    end
    A(n, :) = -den(end:-1:2);
    B = zeros(n, 1);
    B(n) = 1.0;
    C = num_pad(end:-1:2);
end

function C_jw = eval_pid_fb(s, Kc, Ti, Td, N)
    Kp = Kc;
    if isinf(Ti) || Ti <= 0
        Ki = 0.0;
    else
        Ki = Kc / Ti;
    end
    Kd = Kc * Td;
    C_jw = Kp * ones(size(s));
    if Ki > 0
        C_jw = C_jw + Ki ./ s;
    end
    if Kd > 0
        tau_f = Td / N;
        C_jw = C_jw + (Kd .* s) ./ (1.0 + tau_f .* s);
    end
end

function fm = calc_freq_metrics(w, G_jw, C_jw)
    L = C_jw .* G_jw;
    S = 1.0 ./ (1.0 + L);
    T = L ./ (1.0 + L);
    fm.identity_max_err = max(abs(S + T - 1.0));
    fm.Ms = max(abs(S));
    fm.Mt = max(abs(T));

    mag = abs(L);
    ph = unwrap(angle(L)) * 180.0 / pi;
    lm = log10(max(mag, 1e-300));
    pm_list = [];
    for k = 1:(numel(w) - 1)
        if (lm(k) >= 0 && lm(k+1) < 0) || (lm(k) <= 0 && lm(k+1) > 0)
            a = -lm(k) / (lm(k+1) - lm(k));
            pk = ph(k) + a * (ph(k+1) - ph(k));
            while pk > 0, pk = pk - 360.0; end
            while pk <= -360.0, pk = pk + 360.0; end
            pm_list(end+1) = 180.0 + pk; %#ok<AGROW>
        end
    end
    if isempty(pm_list), fm.Pm_deg = []; else, fm.Pm_deg = min(pm_list); end

    gm_list = [];
    ps = ph + 180.0;
    for k = 1:(numel(w) - 1)
        n0 = floor(ps(k) / 360.0);
        n1 = floor(ps(k+1) / 360.0);
        if n0 ~= n1
            tgt = max(n0, n1) * 360.0;
            a = (tgt - ps(k)) / (ps(k+1) - ps(k));
            if a >= 0 && a <= 1
                mp = 10^(lm(k) + a * (lm(k+1) - lm(k)));
                if mp > 1e-12
                    gm_list(end+1) = 1.0 / mp; %#ok<AGROW>
                end
            end
        end
    end
    if isempty(gm_list), fm.Gm_dB = []; else, fm.Gm_dB = 20.0 * log10(min(gm_list)); end
end

function res = sim_pid_cont(A, B, C, Kc, Ti, Td, N, b, c, Tt, umin, umax, t_eval, r_amp, t_dist, d_amp, max_step)
    Kp = Kc;
    use_i = (~isinf(Ti)) && (Ti > 0);
    if use_i, Ki = Kc / Ti; else, Ki = 0.0; end
    Kd = Kc * Td;
    use_d = Kd > 0;
    if use_d, tau_f = Td / N; else, tau_f = 1.0; end
    if ~isempty(Tt) && Tt > 0 && use_i
        aw_gain = 1.0 / Tt;
    else
        aw_gain = 0.0;
    end
    n = size(A, 1);
    opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-11, 'MaxStep', max_step);
    z0 = zeros(n + 2, 1);

    function [y, u, usat, e] = sigs(z, rv)
        xp = z(1:n); xi = z(n+1); xd = z(n+2);
        y = C * xp;
        eP = b * rv - y;
        e  = rv - y;
        eD = c * rv - y;
        uP = Kp * eP;
        if use_i, uI = xi; else, uI = 0.0; end
        if use_d, uD = (Kd / tau_f) * (eD - xd); else, uD = 0.0; end
        u = uP + uI + uD;
        usat = u;
        if ~isempty(umin) && usat < umin, usat = umin; end
        if ~isempty(umax) && usat > umax, usat = umax; end
    end

    function dz = rhs(~, z, rv, dv)
        [y, u, usat, e] = sigs(z, rv);
        xp = z(1:n); xd = z(n+2);
        dz = zeros(n + 2, 1);
        dz(1:n) = A * xp + B * (usat + dv);
        if use_i
            dz(n+1) = Ki * e + aw_gain * (usat - u);
        end
        if use_d
            dz(n+2) = ((c * rv - y) - xd) / tau_f;
        end
    end

    if ~isempty(t_dist) && t_eval(1) < t_dist && t_dist < t_eval(end)
        idx1 = t_eval <= t_dist - 1e-12;
        idx2 = t_eval >= t_dist + 1e-12;
        t1 = t_eval(idx1);
        t2 = t_eval(idx2);
        t1s = t1;
        if isempty(t1s) || t1s(end) < t_dist
            t1s = [t1s; t_dist];
        end
        [~, Z1] = ode45(@(t, z) rhs(t, z, r_amp, 0.0), t1s, z0, opts);
        z_mid = Z1(end, :).';
        if isempty(t1) || t1(end) < t_dist
            Z1_out = Z1(1:end-1, :);
        else
            Z1_out = Z1;
        end
        has_td = any(abs(t_eval - t_dist) <= 1e-12);
        t2s = t2;
        if has_td || isempty(t2s) || t2s(1) > t_dist
            t2s = [t_dist; t2s];
        end
        [~, Z2] = ode45(@(t, z) rhs(t, z, r_amp, d_amp), t2s, z_mid, opts);
        if has_td
            Z_all = [Z1_out; Z2];
        else
            Z_all = [Z1_out; Z2(2:end, :)];
        end
    else
        [~, Z_all] = ode45(@(t, z) rhs(t, z, r_amp, 0.0), t_eval, z0, opts);
    end

    m = numel(t_eval);
    y_arr = zeros(m, 1);
    u_arr = zeros(m, 1);
    us_arr = zeros(m, 1);
    for k = 1:m
        [yk, uk, usk, ~] = sigs(Z_all(k, :).', r_amp);
        y_arr(k) = yk;
        u_arr(k) = uk;
        us_arr(k) = usk;
    end
    res = struct('t', t_eval, 'y', y_arr, 'u', u_arr, 'u_sat', us_arr);
end

function res = sim_pid_tustin(A, B, C, Kc, Ti, Td, N, b, c, Tt, umin, umax, Ts, t_end, r_amp)
    Kp = Kc;
    Ki = Kc / Ti;
    Kd = Kc * Td;
    tau_f = Td / N;
    aw_gain = 1.0 / Tt;
    n = size(A, 1);

    M = zeros(n + 1, n + 1);
    M(1:n, 1:n) = A * Ts;
    M(1:n, n+1) = B * Ts;
    EM = expm(M);
    Ad = EM(1:n, 1:n);
    Bd = EM(1:n, n+1);

    ad = (2.0 * tau_f - Ts) / (2.0 * tau_f + Ts);
    bd = (2.0 * Kd) / (2.0 * tau_f + Ts);

    n_steps = round(t_end / Ts) + 1;
    t = (0:n_steps-1).' * Ts;
    y = zeros(n_steps, 1);
    u_sat = zeros(n_steps, 1);

    xp = zeros(n, 1);
    xi = 0.0;
    e_prev = 0.0;
    aw_prev = 0.0;
    aw_prev_2 = 0.0;
    eD_prev = 0.0;
    uD_prev = 0.0;

    for k = 1:n_steps
        yk = C * xp;
        eP = b * r_amp - yk;
        e  = r_amp - yk;
        eD = c * r_amp - yk;
        uP = Kp * eP;
        if k > 1
            xi = xi + 0.5 * Ts * (Ki * (e + e_prev) + aw_gain * (aw_prev + aw_prev_2));
        end
        uD = ad * uD_prev + bd * (eD - eD_prev);
        uk = uP + xi + uD;
        usatk = min(max(uk, umin), umax);
        y(k) = yk;
        u_sat(k) = usatk;
        xp = Ad * xp + Bd * usatk;
        if k > 1
            aw_prev_2 = aw_prev;
        else
            aw_prev_2 = 0.0;
        end
        aw_prev = usatk - uk;
        e_prev = e;
        eD_prev = eD;
        uD_prev = uD;
    end
    res = struct('t', t, 'y', y, 'u_sat', u_sat);
end
