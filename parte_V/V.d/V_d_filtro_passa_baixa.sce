// =====================================================================
//  COE482 - Trabalho 2026 - Parte V.d
//  Filtro passa-baixa de 1ª ordem na realimentação:
//        F(s) = wf/(s + wf) = 1/(tau_f s + 1)
//  aplicado à medição ruidosa ym = y + n, antes do controlador:
//        PID-real : U = C_PID (R - F Ym)
//        PI-D-real: U = C_PI R - C_PID F Ym
//  Comparação da ação de controle e da saída com a simulação do V.c
//  (mesmo ruído, mesmo distúrbio, sem filtro).
//
//  Planta:  G(s) = K/(T s + 1),  K = 1.55 V/V,  T = 0.105 s
//  Parâmetros (IV.d): Kp = 13.4557, TI = 15.094 ms, TD = 1.822 ms, N = 200
//  Ruído (V.c): gaussiano, sigma = 0.03 V, retido a cada 1 ms, semente 2026
//  Distúrbio  : d = -0.5 em t = 4 s.   Saturador [0, 20] V.
//
//  Projeto do filtro: o polo -wf entra na malha (1 + C G F = 0) e custa
//  margem de fase; quanto menor wf, menos ruído chega a u, mas maior o
//  sobressinal. Critério: wf ~ 4x a frequência de cruzamento da malha
//  (perda de margem de fase ~ 13 graus), o que mantém a resposta ao
//  degrau próxima da especificação do IV.d.
//
//  Execução:  no console do Scilab ->  exec("V_d_filtro_passa_baixa.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Planta, cenário, controlador, ruído
// ---------------------------------------------------------------------
K = 1.55;  T = 0.105;
r0 = 2;  r1 = 3;  t_ref = 1;
D_amp = 0.5;  D_sinal = -1;  t_d = t_ref + 3;
u_min = 0;  u_max = 20;
t_f = 6;

Kp = 13.4557;  TI = 0.015094;  TD = 0.001822;  N = 200;

sigma_n = 0.03;  Ts_n = 1e-3;  semente = 2026;
h = 5e-5;                         // passo do RK4 [s]

wf_proj = 1000;                   // corte do filtro escolhido [rad/s]
tau_f   = 1/wf_proj;

s = poly(0, "s");
G     = K/(T*s + 1);
C_PI  = Kp*(1 + 1/(TI*s));
C_PID = Kp*(1 + 1/(TI*s) + TD*N*s/(s + N));

// ---------------------------------------------------------------------
// 2) Funções de análise linear
// ---------------------------------------------------------------------
function F = filtro(wf_)
    s_ = poly(0, "s");
    if wf_ <= 0 then F = 1 + 0*s_; else F = wf_/(s_ + wf_); end
endfunction

function [Mp_, ts_] = degrau(Tyr)
    tt_ = 0:1e-5:0.3;
    yy = csim("step", tt_, Tyr);
    Mp_ = 100*max(0, max(yy) - 1);
    fora = find(abs(yy - 1) > 0.02);
    ts_ = 1000*tt_(fora($) + 1);
endfunction

// ---------------------------------------------------------------------
// 3) Simulador RK4 (estados: y, xI, xD, xf)
//    xf: saída do filtro, dxf/dt = wf (y + n - xf); sem filtro: ym = y + n
// ---------------------------------------------------------------------
function [dx, u] = f_malha(x, r_, d_, n_, arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_)
    if wf_ > 0 then
        ym = x(4);  dxf = wf_*(x(1) + n_ - x(4));
    else
        ym = x(1) + n_;  dxf = 0;
    end
    e = r_ - ym;
    if arq == 1 then
        vD = N_*(TD_*Kp_*e - x(3));
        u  = min(max(Kp_*e + x(2) + vD, umin_), umax_);
        dx = [(-x(1) + K_*(u + d_))/T_; Kp_*e/TI_; vD; dxf];
    else
        vD = N_*(TD_*ym - x(3));
        u  = min(max(Kp_*(e + x(2) - vD), umin_), umax_);
        dx = [(-x(1) + K_*(u + d_))/T_; e/TI_; vD; dxf];
    end
endfunction

function [X, U] = simula_rk4(x0, t_, r_, d_, n_, arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_)
    h_ = t_(2) - t_(1);  nt_ = length(t_);
    X = zeros(4, nt_);  U = zeros(1, nt_);
    x = x0;
    for k = 1:nt_
        X(:, k) = x;
        [k1, U(k)] = f_malha(x, r_(k), d_(k), n_(k), arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        if k == nt_ then break; end
        k2 = f_malha(x + h_/2*k1, r_(k), d_(k), n_(k), arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        k3 = f_malha(x + h_/2*k2, r_(k), d_(k), n_(k), arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        k4 = f_malha(x + h_*k3,   r_(k), d_(k), n_(k), arq, wf_, Kp_, TI_, TD_, N_, K_, T_, umin_, umax_);
        x = x + h_/6*(k1 + 2*k2 + 2*k3 + k4);
    end
endfunction

function v = rms_(x)
    v = sqrt(mean((x - mean(x)).^2));
endfunction

grand("setsd", semente);
nn = grand(1, ceil(t_f/Ts_n) + 1, "nor", 0, sigma_n);

mprintf("\n=========== V.d - Filtro passa-baixa na realimentação ===========\n");

// ---------------------------------------------------------------------
// 4) Varredura do corte do filtro (justificativa do projeto)
//    - Mp, ts: resposta linear ao degrau (sem ruído), PID-real e PI-D-real
//    - margem de fase da malha L = C_PID G F
//    - ruído em u: RK4 de 2 s em regime (r = 3 V, d = 0), PID-real
// ---------------------------------------------------------------------
wf_lista = [0, 3000, 2000, 1000, 700, 500, 300];     // 0 = sem filtro
tv = 0:h:2;
rv = r1*ones(tv);  zv = zeros(tv);
nv = nn(floor(tv/Ts_n + 1e-9) + 1);
iv = find(tv >= 0.5);
tab = [];
mprintf("\nVarredura de wf (0 = sem filtro):\n");
mprintf("   wf[rad/s]  PM[graus]  Mp_PID[%%]  ts_PID[ms]  Mp_PI-D[%%]  ts_PI-D[ms]  u_rms[V]  TV_u[V/s]\n");
for wf_ = wf_lista
    F = filtro(wf_);
    L = syslin("c", C_PID*G*F);
    [pm, fpm] = p_margin(L);
    [MpA, tsA] = degrau(syslin("c", C_PID*G/(1 + C_PID*G*F)));
    [MpB, tsB] = degrau(syslin("c", C_PI*G/(1 + C_PID*G*F)));
    [Xv, Uv] = simula_rk4([r1; r1/K; 0; r1], tv, rv, zv, nv, 1, wf_, Kp, TI, TD, N, K, T, -%inf, %inf);
    urms = rms_(Uv(iv));  tvu = sum(abs(diff(Uv(iv))))/(tv($) - tv(iv(1)));
    tab = [tab; wf_, pm, MpA, tsA, MpB, tsB, urms, tvu];
    mprintf("   %9g  %9.1f  %9.2f  %10.2f  %10.2f  %11.2f  %8.3f  %9.0f\n", wf_, pm, MpA, tsA, MpB, tsB, urms, tvu);
end
[pm0, wc0] = p_margin(syslin("c", C_PID*G));
mprintf("Frequência de cruzamento sem filtro: wc = %.1f rad/s (%.1f Hz), PM = %.1f graus\n", 2*%pi*wc0, wc0, pm0);
mprintf("Filtro escolhido: wf = %g rad/s = %.2f wc  (tau_f = %.4f s, fc = %.1f Hz)\n", ..
        wf_proj, wf_proj/(2*%pi*wc0), tau_f, wf_proj/(2*%pi));

// Polos e zeros com o filtro escolhido
Ff = filtro(wf_proj);
TyrA_f = syslin("c", C_PID*G/(1 + C_PID*G*Ff));  TyrB_f = syslin("c", C_PI*G/(1 + C_PID*G*Ff));
TyrA_0 = syslin("c", C_PID*G/(1 + C_PID*G));     TyrB_0 = syslin("c", C_PI*G/(1 + C_PID*G));
Delta_f = TI*s*(s + N)*(T*s + 1)*(s + wf_proj) + K*Kp*wf_proj*(TI*(1 + TD*N)*s^2 + (TI*N + 1)*s + N);
pf = roots(Delta_f);                // polinômio característico com o filtro (4ª ordem)
mprintf("Polos de MF com filtro: "); mprintf("%.1f%+.1fj  ", real(pf), imag(pf)); mprintf("\n");

// ---------------------------------------------------------------------
// 5) Cenário completo: V.c (sem filtro) x V.d (com filtro), duas arquiteturas
// ---------------------------------------------------------------------
t  = 0:h:t_f;  nt = length(t);
r  = r0*ones(t);  r(t >= t_ref - h/2) = r1;
d  = zeros(t);    d(t >= t_d - h/2)   = D_sinal*D_amp;
ruido = nn(floor(t/Ts_n + 1e-9) + 1);
u_eq0 = r0/K;
x0A = [r0; u_eq0; 0; r0];
x0B = [r0; u_eq0/Kp; TD*r0; r0];

mprintf("\nSimulando o cenário completo (4 casos, %d passos cada)...\n", nt);
tic();
[XAc, UAc] = simula_rk4(x0A, t, r, d, ruido, 1, 0,       Kp, TI, TD, N, K, T, u_min, u_max);
[XBc, UBc] = simula_rk4(x0B, t, r, d, ruido, 2, 0,       Kp, TI, TD, N, K, T, u_min, u_max);
[XAd, UAd] = simula_rk4(x0A, t, r, d, ruido, 1, wf_proj, Kp, TI, TD, N, K, T, u_min, u_max);
[XBd, UBd] = simula_rk4(x0B, t, r, d, ruido, 2, wf_proj, Kp, TI, TD, N, K, T, u_min, u_max);
mprintf("Tempo de simulação: %.1f s\n", toc());

j0 = find(t >= 0.2 & t < t_ref);        // regime antes do degrau
j1 = find(t >= 2.0 & t < t_d);          // regime após o degrau
j2 = find(t >= t_d + 0.5);              // regime após o distúrbio
jd = find(t >= t_d & t < t_d + 0.3);
jS = find(t >= t_ref & t < t_ref + 0.1);

function m = metr(t_, y_, u_, j0_, j1_, j2_, jd_, jS_, umin_)
    m.rms   = rms_(u_(j1_));
    m.pp    = max(u_(j1_)) - min(u_(j1_));
    m.tv    = sum(abs(diff(u_(j1_))))/(t_(j1_($)) - t_(j1_(1)));
    m.umax  = max(u_(jS_));
    m.sat   = 100*length(find(u_ <= umin_ + 1e-12))/length(u_);
    m.u2    = mean(u_(j2_));
    m.yrms  = rms_(y_(j1_));
    m.ypk   = max(y_(jS_));
    m.ydip  = min(y_(jd_));
endfunction

mAc = metr(t, XAc(1,:), UAc, j0, j1, j2, jd, jS, u_min);
mBc = metr(t, XBc(1,:), UBc, j0, j1, j2, jd, jS, u_min);
mAd = metr(t, XAd(1,:), UAd, j0, j1, j2, jd, jS, u_min);
mBd = metr(t, XBd(1,:), UBd, j0, j1, j2, jd, jS, u_min);
[MpAc, tsAc] = degrau(TyrA_0);  [MpAd, tsAd] = degrau(TyrA_f);
[MpBc, tsBc] = degrau(TyrB_0);  [MpBd, tsBd] = degrau(TyrB_f);

mprintf("\n%-42s %10s %10s %10s %10s\n", "", "PID V.c", "PID V.d", "PI-D V.c", "PI-D V.d");
mprintf("%-42s %10.3f %10.3f %10.3f %10.3f\n", "RMS da flutuação de u em regime [V]", mAc.rms, mAd.rms, mBc.rms, mBd.rms);
mprintf("%-42s %10.3f %10.3f %10.3f %10.3f\n", "Pico a pico de u em regime [V]", mAc.pp, mAd.pp, mBc.pp, mBd.pp);
mprintf("%-42s %10.1f %10.1f %10.1f %10.1f\n", "Variação total de u em regime [V/s]", mAc.tv, mAd.tv, mBc.tv, mBd.tv);
mprintf("%-42s %10.3f %10.3f %10.3f %10.3f\n", "u máximo no degrau [V]", mAc.umax, mAd.umax, mBc.umax, mBd.umax);
mprintf("%-42s %10.3f %10.3f %10.3f %10.3f\n", "Tempo saturado em 0 V [%]", mAc.sat, mAd.sat, mBc.sat, mBd.sat);
mprintf("%-42s %10.4f %10.4f %10.4f %10.4f\n", "u médio após o distúrbio [V]", mAc.u2, mAd.u2, mBc.u2, mBd.u2);
mprintf("%-42s %10.4f %10.4f %10.4f %10.4f\n", "RMS da flutuação de y em regime [V]", mAc.yrms, mAd.yrms, mBc.yrms, mBd.yrms);
mprintf("%-42s %10.2f %10.2f %10.2f %10.2f\n", "Mp sem ruído (linear) [%]", MpAc, MpAd, MpBc, MpBd);
mprintf("%-42s %10.2f %10.2f %10.2f %10.2f\n", "ts sem ruído (linear) [ms]", tsAc, tsAd, tsBc, tsBd);
mprintf("%-42s %10.4f %10.4f %10.4f %10.4f\n", "y mínimo no distúrbio (com ruído) [V]", mAc.ydip, mAd.ydip, mBc.ydip, mBd.ydip);
mprintf("Redução da flutuação de u: PID %.1f %%, PI-D %.1f %%;  da variação total: PID %.1f %%, PI-D %.1f %%\n", ..
        100*(1 - mAd.rms/mAc.rms), 100*(1 - mBd.rms/mBc.rms), 100*(1 - mAd.tv/mAc.tv), 100*(1 - mBd.tv/mBc.tv));

// Desvio linear causado pelo distúrbio, com e sem filtro
tdd = 0:1e-5:0.3;
dy0 = D_sinal*D_amp*csim("step", tdd, syslin("c", G/(1 + C_PID*G)));
dyf = D_sinal*D_amp*csim("step", tdd, syslin("c", G/(1 + C_PID*G*Ff)));
mprintf("Desvio máximo por d (linear, sem ruído): sem filtro %.4f V, com filtro %.4f V\n", min(dy0), min(dyf));

// ---------------------------------------------------------------------
// 6) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("V_d_filtro_passa_baixa.sce") + "figuras";
if ~isdir(dir_fig) then mkdir(dir_fig); end

function estiliza(a, titulo, xl, yl, esp)
    a.title.text = titulo;  a.title.font_size = 3;
    a.x_label.text = xl;    a.x_label.font_size = 3;
    a.y_label.text = yl;    a.y_label.font_size = 3;
    a.font_size = 2;
    a.grid = [1 1] * color("gray85");
    for i = 1:size(a.children, "*")
        if a.children(i).type == "Compound" then
            for j = 1:size(a.children(i).children, "*")
                if a.children(i).children(j).type == "Polyline" then
                    a.children(i).children(j).thickness = esp;
                end
            end
        end
    end
endfunction

// --- Figura 1: compromisso do corte do filtro ---------------------------
wv = tab(2:$, 1);
f1 = scf(1); clf(f1);
f1.figure_size = [900 750];
f1.background = color("white");
subplot(2,1,1);
plot(wv, tab(2:$, 3), "b-o", wv, tab(2:$, 5), "r-s", [200 3200], [tab(1,3) tab(1,3)], "b:", ..
     [200 3200], [tab(1,5) tab(1,5)], "r:", [wf_proj wf_proj], [0 40], "k--");
a = gca(); estiliza(a, "Sobressinal ao degrau em função do corte do filtro", "ωf [rad/s]", "Mp [%]", 2);
a.data_bounds = [200, 0; 3200, 40];
legend(["PID-real"; "PI-D-real"; "PID-real sem filtro"; "PI-D-real sem filtro"; msprintf("escolhido: ωf = %g", wf_proj)], 1);
subplot(2,1,2);
plot(wv, tab(2:$, 7), "k-o", [200 3200], [tab(1,7) tab(1,7)], "k:", [wf_proj wf_proj], [0 0.6], "k--");
a = gca(); estiliza(a, "Flutuação de u causada pelo ruído (regime)", "ωf [rad/s]", "RMS [V]", 2);
a.data_bounds = [200, 0; 3200, 0.6];
legend(["com filtro"; "sem filtro (V.c)"; "escolhido"], 4);
xs2png(f1, dir_fig + "/fig1_compromisso_filtro.png");

ss = 1:5:nt;
// --- Figura 2: ação de controle V.c x V.d ------------------------------
f2 = scf(2); clf(f2);
f2.figure_size = [900 750];
f2.background = color("white");
subplot(2,1,1);
plot(t(ss), UAc(ss), "c-", t(ss), UAd(ss), "b-");
a = gca(); estiliza(a, "PID-real: ação de controle V.c (sem filtro) x V.d (com filtro)", "t [s]", "u(t) [V]", 1);
a.data_bounds = [0, 0; t_f, 5];
legend(["V.c"; "V.d"], 1);
subplot(2,1,2);
plot(t(ss), UBc(ss), "m-", t(ss), UBd(ss), "r-");
a = gca(); estiliza(a, "PI-D-real: ação de controle V.c (sem filtro) x V.d (com filtro)", "t [s]", "u(t) [V]", 1);
a.data_bounds = [0, 0; t_f, 5];
legend(["V.c"; "V.d"], 1);
xs2png(f2, dir_fig + "/fig2_u_Vc_x_Vd.png");

// --- Figura 3: zoom de 50 ms em regime ---------------------------------
iz = find(t >= 3.0 & t <= 3.05);
f3 = scf(3); clf(f3);
f3.figure_size = [900 450];
f3.background = color("white");
plot(1000*(t(iz) - 3), UAc(iz), "c-", 1000*(t(iz) - 3), UAd(iz), "b-");
a = gca(); estiliza(a, "PID-real: u em regime, janela de 50 ms (t = 3 s)", "t - 3 s [ms]", "u [V]", 2);
a.data_bounds = [0, 0; 50, 4];
legend(["V.c: degraus a cada 1 ms (ruído x 18,4)"; "V.d: filtrado"], 1);
xs2png(f3, dir_fig + "/fig3_zoom_regime.png");

// --- Figura 4: saída -- degrau e distúrbio, V.c x V.d -------------------
f4 = scf(4); clf(f4);
f4.figure_size = [1000 750];
f4.background = color("white");
subplot(2,2,1);
plot(1000*(t(jS) - t_ref), XAc(1, jS), "c-", 1000*(t(jS) - t_ref), XAd(1, jS), "b-");
a = gca(); estiliza(a, "PID-real: y no degrau", "t - t_ref [ms]", "y [V]", 1);
a.data_bounds = [0, 1.95; 100, 3.2];
legend(["V.c"; "V.d"], 4);
subplot(2,2,2);
plot(1000*(t(jS) - t_ref), XBc(1, jS), "m-", 1000*(t(jS) - t_ref), XBd(1, jS), "r-");
a = gca(); estiliza(a, "PI-D-real: y no degrau", "t - t_ref [ms]", "y [V]", 1);
a.data_bounds = [0, 1.95; 100, 3.2];
legend(["V.c"; "V.d"], 4);
subplot(2,2,3);
plot(1000*tdd, 3 + dy0, "k-", 1000*tdd, 3 + dyf, "b--");
a = gca(); estiliza(a, "Efeito do distúrbio (linear, sem ruído)", "t - t_d [ms]", "y [V]", 2);
a.data_bounds = [0, 2.96; 300, 3.005];
legend(["sem filtro"; "com filtro"], 4);
subplot(2,2,4);
iy = find(t >= 2.5 & t < 3.5);
plot(t(iy), XAc(1, iy), "c-", t(iy), XAd(1, iy), "b-");
a = gca(); estiliza(a, "PID-real: y em regime (ruído na saída real)", "t [s]", "y [V]", 1);
a.data_bounds = [2.5, 2.95; 3.5, 3.05];
legend(["V.c"; "V.d"], 4);
xs2png(f4, dir_fig + "/fig4_saida_Vc_x_Vd.png");

// --- Figura 5: |U/N| e |Y/R| com e sem filtro ---------------------------
w = logspace(0, 5, 800);
UN0 = syslin("c", C_PID/(1 + C_PID*G));
UNf = syslin("c", C_PID*Ff/(1 + C_PID*G*Ff));
f5 = scf(5); clf(f5);
f5.figure_size = [900 750];
f5.background = color("white");
subplot(2,1,1);
plot2d("ln", w', [20*log10(abs(horner(UN0, %i*w)))', 20*log10(abs(horner(UNf, %i*w)))'], [2 5]);
a = gca(); estiliza(a, "Ganho do ruído na ação de controle |U/N(jω)|", "ω [rad/s]", "[dB]", 2);
a.data_bounds = [1, -10; 1e5, 30];
legend(["sem filtro (V.c)"; msprintf("com filtro ωf = %g (V.d)", wf_proj)], 3);
subplot(2,1,2);
plot2d("ln", w', [20*log10(abs(horner(TyrA_0, %i*w)))', 20*log10(abs(horner(TyrA_f, %i*w)))'], [2 5]);
a = gca(); estiliza(a, "PID-real: |Y/R(jω)|", "ω [rad/s]", "[dB]", 2);
a.data_bounds = [1, -40; 1e5, 5];
legend(["sem filtro"; "com filtro"], 3);
xs2png(f5, dir_fig + "/fig5_frequencia.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
