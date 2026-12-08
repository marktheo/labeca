// =====================================================================
//  COE482 - Trabalho 2026 - Parte V.c
//  PID-real x PI-D-real com ruído de medição de alta frequência e
//  distúrbio de 0.5 aplicado 3 s após o degrau de referência.
//  Comparação da ação de controle com a simulação do V.b (sem ruído e
//  sem distúrbio).
//
//  Planta:  G(s) = K/(T s + 1),  K = 1.55 V/V,  T = 0.105 s
//  Parâmetros (IV.d): Kp = 13.4557, TI = 15.094 ms, TD = 1.822 ms, N = 200
//  PID-real : U = C_PID (R - Ym)
//  PI-D-real: U = C_PI R - C_PID Ym ,   Ym = Y + n
//
//  Ruído de medição n(t): gaussiano, média zero, desvio-padrão sigma_n,
//  mantido constante a cada Ts_n (equivale ao RAND_m do Xcos com um
//  CLOCK_c de período Ts_n). Espectro útil até ~pi/Ts_n = 3142 rad/s,
//  bem acima da banda da malha (~100 rad/s): ruído de "alta frequência".
//  Distúrbio: d = -0.5 (frenamento) somado a u em t_d = t_ref + 3 s.
//
//  Integração: Runge-Kutta 4 de passo fixo h (múltiplo de Ts_n), com o
//  saturador [0, 20] V dentro da malha.
//
//  Execução:  no console do Scilab ->  exec("V_c_ruido_disturbio.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Planta, cenário e parâmetros
// ---------------------------------------------------------------------
K = 1.55;  T = 0.105;
r0 = 2;  r1 = 3;  t_ref = 1;
D_amp = 0.5;  D_sinal = -1;  t_d = t_ref + 3;
u_min = 0;  u_max = 20;
t_f = 6;

Kp = 13.4557;  TI = 0.015094;  TD = 0.001822;  N = 200;

sigma_n = 0.03;     // desvio-padrão do ruído de medição [V]
Ts_n    = 1e-3;     // período de retenção do ruído [s]
semente = 2026;     // semente do gerador (resultado reprodutível)
h       = 5e-5;     // passo do RK4 [s] (Ts_n/h inteiro)

// ---------------------------------------------------------------------
// 2) Sinais de entrada na grade de integração
// ---------------------------------------------------------------------
t   = 0:h:t_f;
nt  = length(t);
r   = r0*ones(t);  r(t >= t_ref - h/2) = r1;
d   = zeros(t);    d(t >= t_d - h/2)   = D_sinal*D_amp;
grand("setsd", semente);
nn  = grand(1, ceil(t_f/Ts_n) + 1, "nor", 0, sigma_n);
ruido = nn(floor(t/Ts_n + 1e-9) + 1);              // retenção de ordem zero

// ---------------------------------------------------------------------
// 3) Simulador RK4 das duas arquiteturas
//    arq = 1: PID-real   x = [y; xI; xD]  (xI após Kp, ramo D sobre Kp*e)
//    arq = 2: PI-D-real  x = [y; xI; xD]  (xI antes do Kp, ramo D sobre ym)
// ---------------------------------------------------------------------
function [dx, u] = f_malha(x, r_, d_, n_, arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_)
    ym = x(1) + n_;
    e  = r_ - ym;
    if arq == 1 then
        vD = N_*(TD_*Kp_*e - x(3));
        u  = min(max(Kp_*e + x(2) + vD, umin_), umax_);
        dx = [(-x(1) + K_*(u + d_))/T_; Kp_*e/TI_; vD];
    else
        vD = N_*(TD_*ym - x(3));
        u  = min(max(Kp_*(e + x(2) - vD), umin_), umax_);
        dx = [(-x(1) + K_*(u + d_))/T_; e/TI_; vD];
    end
endfunction

function [X, U, Uns] = simula_rk4(x0, t_, r_, d_, n_, arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_)
    h_ = t_(2) - t_(1);
    nt_ = length(t_);
    X = zeros(3, nt_);  U = zeros(1, nt_);  Uns = zeros(1, nt_);
    x = x0;
    for k = 1:nt_
        X(:, k) = x;
        [k1, U(k)] = f_malha(x, r_(k), d_(k), n_(k), arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        Uns(k) = f_u_nsat(x, r_(k), n_(k), arq, Kp_, TD_, N_);
        if k == nt_ then break; end
        // entradas constantes dentro do passo (degrau, distúrbio e ruído
        // mudam só nos instantes da grade)
        k2 = f_malha(x + h_/2*k1, r_(k), d_(k), n_(k), arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        k3 = f_malha(x + h_/2*k2, r_(k), d_(k), n_(k), arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        k4 = f_malha(x + h_*k3,   r_(k), d_(k), n_(k), arq, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        x = x + h_/6*(k1 + 2*k2 + 2*k3 + k4);
    end
endfunction

// ação de controle antes do saturador (para medir a saturação)
function u = f_u_nsat(x, r_, n_, arq, Kp_, TD_, N_)
    ym = x(1) + n_;
    e  = r_ - ym;
    if arq == 1 then
        u = Kp_*e + x(2) + N_*(TD_*Kp_*e - x(3));
    else
        u = Kp_*(e + x(2) - N_*(TD_*ym - x(3)));
    end
endfunction

u_eq0 = r0/K;
x0A = [r0; u_eq0; 0];          // PID-real em equilíbrio
x0B = [r0; u_eq0/Kp; TD*r0];   // PI-D-real em equilíbrio
zer = zeros(t);

mprintf("\n=========== V.c - Ruído de medição + distúrbio ===========\n");
mprintf("Ruído: gaussiano, sigma = %.3f V, retido a cada %.1f ms (semente %d)\n", sigma_n, 1000*Ts_n, semente);
mprintf("Simulando (RK4, h = %.0e s, %d passos por caso)...\n", h, nt);
tic();
[XAb, UAb]       = simula_rk4(x0A, t, r, zer, zer, 1, Kp, TI, TD, N, K, T, u_min, u_max);   // V.b
[XBb, UBb]       = simula_rk4(x0B, t, r, zer, zer, 2, Kp, TI, TD, N, K, T, u_min, u_max);   // V.b
[XAc, UAc, UAcn] = simula_rk4(x0A, t, r, d, ruido, 1, Kp, TI, TD, N, K, T, u_min, u_max);  // V.c
[XBc, UBc, UBcn] = simula_rk4(x0B, t, r, d, ruido, 2, Kp, TI, TD, N, K, T, u_min, u_max);  // V.c
mprintf("Tempo de simulação: %.1f s\n", toc());

// ---------------------------------------------------------------------
// 4) Métricas
// ---------------------------------------------------------------------
function v = rms_(x)
    v = sqrt(mean(x.^2));
endfunction

// janelas de regime (sem transitórios de degrau e distúrbio)
j1 = find(t >= 2.0 & t < t_d);          // após o degrau, antes do distúrbio
j2 = find(t >= t_d + 0.5 & t <= t_f);   // após o distúrbio
jd = find(t >= t_d & t < t_d + 0.3);    // transitório do distúrbio

function m = metr(t_, y_, u_, ub_, ucn_, umax_, umin_, j1_, j2_)
    m.umax  = max(u_);  m.umin = min(u_);
    m.rms1  = rms_(u_(j1_) - ub_(j1_));                  // flutuação de u causada pelo ruído
    m.du2   = mean(u_(j2_)) - mean(ub_(j2_));            // mudança média de u após o distúrbio
    m.pp1   = max(u_(j1_)) - min(u_(j1_));               // pico a pico em regime
    m.sat   = 100*length(find(ucn_ > umax_ | ucn_ < umin_))/length(ucn_);
    m.tv    = sum(abs(diff(u_)))/(t_($) - t_(1));        // variação total por segundo [V/s]
endfunction

mAb = metr(t, XAb(1,:), UAb, UAb, UAb, u_max, u_min, j1, j2);
mBb = metr(t, XBb(1,:), UBb, UBb, UBb, u_max, u_min, j1, j2);
mAc = metr(t, XAc(1,:), UAc, UAb, UAcn, u_max, u_min, j1, j2);
mBc = metr(t, XBc(1,:), UBc, UBb, UBcn, u_max, u_min, j1, j2);

mprintf("\n%-40s %10s %10s %10s %10s\n", "Ação de controle", "PID V.b", "PID V.c", "PI-D V.b", "PI-D V.c");
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "u máximo [V]", mAb.umax, mAc.umax, mBb.umax, mBc.umax);
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "u mínimo [V]", mAb.umin, mAc.umin, mBb.umin, mBc.umin);
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "RMS da flutuação de u em regime [V]", mAb.rms1, mAc.rms1, mBb.rms1, mBc.rms1);
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "Pico a pico de u em regime [V]", mAb.pp1, mAc.pp1, mBb.pp1, mBc.pp1);
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "Variação de u média após o dist. [V]", mAb.du2, mAc.du2, mBb.du2, mBc.du2);
mprintf("%-40s %10.3f %10.3f %10.3f %10.3f\n", "Tempo saturado [%]", mAb.sat, mAc.sat, mBb.sat, mBc.sat);
mprintf("%-40s %10.1f %10.1f %10.1f %10.1f\n", "Variação total de u por segundo [V/s]", mAb.tv, mAc.tv, mBb.tv, mBc.tv);

// Onde o saturador atua no V.c
for nome = ["A", "B"]
    if nome == "A" then un = UAcn; else un = UBcn; end
    ib = find(un < u_min);  ia = find(un > u_max);
    mprintf("Arquitetura %s: abaixo de 0 V em %d amostras (%.2f%% antes do degrau, %.2f%% entre degrau e distúrbio, %.2f%% após o distúrbio); acima de 20 V em %d amostras\n", ..
            nome, length(ib), 100*length(find(t(ib) < t_ref))/max(1, length(ib)), ..
            100*length(find(t(ib) >= t_ref & t(ib) < t_d))/max(1, length(ib)), ..
            100*length(find(t(ib) >= t_d))/max(1, length(ib)), length(ia));
end
mprintf("u não saturado: mínimo PID %.3f V, PI-D %.3f V; máximo PID %.3f V, PI-D %.3f V\n", min(UAcn), min(UBcn), max(UAcn), max(UBcn));

// Saída: efeito do ruído e do distúrbio
yAc = XAc(1,:);  yBc = XBc(1,:);
mprintf("\nRMS do ruído de medição n = %.4f V\n", rms_(ruido(j1)));
mprintf("RMS de (y_V.c - y_V.b) em regime: PID %.4f V, PI-D %.4f V  (o ruído quase não chega à saída real)\n", ..
        rms_(yAc(j1) - XAb(1, j1)), rms_(yBc(j1) - XBb(1, j1)));
mprintf("Desvio mínimo pelo distúrbio (y_V.c - y_V.b): PID %.4f V, PI-D %.4f V\n", ..
        min(yAc(jd) - XAb(1, jd)), min(yBc(jd) - XBb(1, jd)));
mprintf("u médio final: PID %.4f V, PI-D %.4f V (teórico (r1 - K d)/K = %.4f V)\n", ..
        mean(UAc(j2)), mean(UBc(j2)), r1/K - D_sinal*D_amp);

// Superposição: (u_V.c - u_V.b) deve ser o mesmo nas duas arquiteturas,
// pois U/N e U/D são iguais (só U/R difere) -- vale enquanto não saturar.
dAB = (UAc - UAb) - (UBc - UBb);
mprintf("\nmax |(uA_c - uA_b) - (uB_c - uB_b)| fora do 1o 0,1 s após o degrau = %.2e V\n", ..
        max(abs(dAB(find(t < t_ref | t > t_ref + 0.1)))));
mprintf("max |(uA_c - uA_b) - (uB_c - uB_b)| no 1o 0,1 s após o degrau  = %.3f V\n", ..
        max(abs(dAB(find(t >= t_ref & t <= t_ref + 0.1)))));

// Previsão teórica do ganho do ruído em u
s = poly(0, "s");
G = K/(T*s + 1);
C_PID = Kp*(1 + 1/(TI*s) + TD*N*s/(s + N));
Tun = syslin("c", -C_PID/(1 + C_PID*G));
mprintf("|U/N| em alta frequência = Kp(1+TD N) = %.3f  ->  limite ~ %.3f x sigma_n = %.3f V RMS\n", ..
        Kp*(1 + TD*N), Kp*(1 + TD*N), Kp*(1 + TD*N)*sigma_n);

// ---------------------------------------------------------------------
// 5) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("V_c_ruido_disturbio.sce") + "figuras";
if ~isdir(dir_fig) then mkdir(dir_fig); end

function estiliza(a, titulo, xl, yl)
    a.title.text = titulo;  a.title.font_size = 3;
    a.x_label.text = xl;    a.x_label.font_size = 3;
    a.y_label.text = yl;    a.y_label.font_size = 3;
    a.font_size = 2;
    a.grid = [1 1] * color("gray85");
    for i = 1:size(a.children, "*")
        if a.children(i).type == "Compound" then
            for j = 1:size(a.children(i).children, "*")
                if a.children(i).children(j).type == "Polyline" then
                    a.children(i).children(j).thickness = 1;
                end
            end
        end
    end
endfunction

// subamostragem para os gráficos de 6 s (1 ponto a cada 0,25 ms)
ss = 1:5:nt;

// --- Figura 1: cenário completo do V.c ----------------------------------
f1 = scf(1); clf(f1);
f1.figure_size = [900 1000];
f1.background = color("white");
subplot(4,1,1);
plot(t(ss), r(ss), "k--", t(ss), yAc(ss), "b-", t(ss), yBc(ss), "r-");
a = gca(); estiliza(a, "V.c: referência e saída real y (com ruído de medição e distúrbio)", "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.8; t_f, 3.3];
legend(["r(t)"; "y(t) PID-real"; "y(t) PI-D-real"], 4);
subplot(4,1,2);
plot(t(ss), UAc(ss), "b-", t(ss), UBc(ss), "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle", "t [s]", "u(t) [V]");
a.data_bounds = [0, -1; t_f, 22];
legend(["u(t) PID-real"; "u(t) PI-D-real"; "limite 20 V"], 1);
subplot(4,1,3);
plot(t(ss), d(ss), "m-");
a = gca(); estiliza(a, "Distúrbio (frenamento)", "t [s]", "d(t)");
a.data_bounds = [0, -0.7; t_f, 0.2];
subplot(4,1,4);
plot(t(ss), ruido(ss), "g-");
a = gca(); estiliza(a, msprintf("Ruído de medição n(t): gaussiano, σ = %.2f V, retido a cada %g ms", sigma_n, 1000*Ts_n), "t [s]", "n(t) [V]");
a.data_bounds = [0, -0.15; t_f, 0.15];
xs2png(f1, dir_fig + "/fig1_cenario_Vc.png");

// --- Figura 2: ação de controle V.b x V.c (6 s) -------------------------
f2 = scf(2); clf(f2);
f2.figure_size = [900 750];
f2.background = color("white");
subplot(2,1,1);
plot(t(ss), UAc(ss), "c-", t(ss), UAb(ss), "b-");
a = gca(); estiliza(a, "PID-real: ação de controle V.b (sem n, d) x V.c (com n, d)", "t [s]", "u(t) [V]");
a.data_bounds = [0, 0; t_f, 5];
legend(["V.c"; "V.b"], 1);
subplot(2,1,2);
plot(t(ss), UBc(ss), "m-", t(ss), UBb(ss), "r-");
a = gca(); estiliza(a, "PI-D-real: ação de controle V.b (sem n, d) x V.c (com n, d)", "t [s]", "u(t) [V]");
a.data_bounds = [0, 0; t_f, 5];
legend(["V.c"; "V.b"], 1);
xs2png(f2, dir_fig + "/fig2_u_Vb_x_Vc.png");

// --- Figura 3: detalhes (degrau e distúrbio) ----------------------------
iS = find(t >= t_ref - 0.01 & t <= t_ref + 0.1);
iD = find(t >= t_d - 0.05 & t <= t_d + 0.3);
f3 = scf(3); clf(f3);
f3.figure_size = [1000 750];
f3.background = color("white");
subplot(2,2,1);
plot(1000*(t(iS) - t_ref), UAc(iS), "c-", 1000*(t(iS) - t_ref), UAb(iS), "b-", [-10 100], [20 20], "k:");
a = gca(); estiliza(a, "PID-real: u no degrau", "t - t_ref [ms]", "u [V]");
a.data_bounds = [-10, 0; 100, 21];
legend(["V.c"; "V.b"], 1);
subplot(2,2,2);
plot(1000*(t(iS) - t_ref), UBc(iS), "m-", 1000*(t(iS) - t_ref), UBb(iS), "r-", [-10 100], [20 20], "k:");
a = gca(); estiliza(a, "PI-D-real: u no degrau", "t - t_ref [ms]", "u [V]");
a.data_bounds = [-10, 0; 100, 21];
legend(["V.c"; "V.b"], 1);
subplot(2,2,3);
plot(1000*(t(iD) - t_d), UAc(iD), "c-", 1000*(t(iD) - t_d), UAb(iD), "b-");
a = gca(); estiliza(a, "PID-real: u no distúrbio", "t - t_d [ms]", "u [V]");
a.data_bounds = [-50, 0; 300, 5];
subplot(2,2,4);
plot(1000*(t(iD) - t_d), UBc(iD), "m-", 1000*(t(iD) - t_d), UBb(iD), "r-");
a = gca(); estiliza(a, "PI-D-real: u no distúrbio", "t - t_d [ms]", "u [V]");
a.data_bounds = [-50, 0; 300, 5];
xs2png(f3, dir_fig + "/fig3_detalhes.png");

// --- Figura 4: ganho do ruído na ação de controle |U/N(jw)| -------------
w = logspace(0, 5, 800);
C_id = Kp*(1 + 1/(TI*s) + TD*s);                    // derivada ideal (N -> inf)
Tun_id = -C_id/(1 + C_id*G);
mUN    = 20*log10(abs(horner(Tun, %i*w)));
mUN_id = 20*log10(abs(horner(Tun_id, %i*w)));
f4 = scf(4); clf(f4);
f4.figure_size = [900 480];
f4.background = color("white");
plot2d("ln", w', [mUN_id', mUN'], [5 2]);
a = gca(); estiliza(a, "Ganho do ruído de medição na ação de controle |U/N(jω)| (igual nas duas arquiteturas)", "ω [rad/s]", "[dB]");
plot([%pi/Ts_n %pi/Ts_n], [-10 60], "k:");
a.data_bounds = [1, -10; 1e5, 60];
legend(["derivada ideal (N → ∞)"; msprintf("derivada real (N = %g): satura em %.1f dB", N, 20*log10(Kp*(1 + TD*N)));
        "π/Ts_n (banda do ruído)"], 2);
xs2png(f4, dir_fig + "/fig4_ganho_ruido.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
