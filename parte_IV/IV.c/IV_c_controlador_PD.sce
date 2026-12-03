// =====================================================================
//  COE482 - Trabalho 2026 - Parte IV.c
//  Projeto de um controlador do tipo PD (arquitetura PID-real)
//
//  Planta (motor + gerador-tacômetro):  G(s) = K / (T s + 1)
//        K = 1.55 V/V ,  T = 0.105 s
//  Controlador PD-real (ramos P e D do PID-real da Figura 1):
//        C(s) = Kp * ( 1 + TD*N*s/(s + N) )
//             = Kp * ((1 + TD*N) s + N) / (s + N)
//  (o ramo D da Figura 1 -- TD, somador, ganho N e integrador 1/s na
//   realimentação -- implementa TD*N*s/(s+N), a derivada filtrada)
//
//  Requisito: tempo de subida = metade do tempo de subida do IV.a (P).
//  Escolhas de projeto:
//    - Kp igual ao do IV.a (o ramo D não altera o erro em regime, que
//      continua em 5%), para que a comparação seja direta;
//    - zero do PD cancelando o polo da planta: TD = T - 1/N
//      => Y/R = Kp*K / (s/N + 1 + Kp*K): 1ª ordem com polo -N(1+Kp*K)
//    - N escolhido para que tau_mf = tau_P/2.
//    - Como a ação de controle inicial passa de 20 V, o saturador atua.
//      N é recalculado numericamente para que, COM saturação, o tempo
//      de subida seja o requerido.
//
//  Cenário de simulação (mesmo dos itens anteriores):
//    - referência: degrau de 2 V -> 3 V em t_ref = 1 s
//    - distúrbio : frenamento, d = -0.5 somado a u, 3 s após o degrau
//    - saturador : u limitado a [0, 20] V
//    - condição inicial: equilíbrio com r = 2 V
//
//  Execução:  no console do Scilab ->  exec("IV_c_controlador_PD.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Parâmetros da planta e do cenário
// ---------------------------------------------------------------------
K = 1.55;          // ganho estático da planta [V/V]
T = 0.105;         // constante de tempo [s]

r0    = 2;  r1 = 3;  t_ref = 1;          // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;   // distúrbio (frenamento)
u_min = 0;  u_max = 20;                  // saturador (PWM 0..20 V)
t_f   = 6;                               // tempo final [s]
dt    = 1e-4;                            // amostragem da simulação longa [s]

s = poly(0, "s");
G = syslin("c", K / (T*s + 1));

// ---------------------------------------------------------------------
// 2) Referência: controlador P do item IV.a
// ---------------------------------------------------------------------
Kp    = (1/0.05 - 1) / K;          // = 12.258  (erro em regime de 5%)
tauP  = T / (1 + Kp*K);            // = 5.25 ms
trP   = tauP * log(9);             // = 11.54 ms
tr_req = trP / 2;                  // requisito do IV.c: 5.77 ms

// ---------------------------------------------------------------------
// 3) Projeto linear do PD-real (sem saturação)
//    Com TD = T - 1/N:  C(s)G(s) = Kp*K*N/(s + N)
//    Y/R = Kp*K*N / (s + N(1 + Kp*K))  ->  tau_mf = 1/(N(1+Kp*K))
//    tau_mf = tauP/2 = T/(2(1+Kp*K))   =>   N = 2/T,  TD = T/2
// ---------------------------------------------------------------------
N_lin  = 2 / T;
TD_lin = T - 1/N_lin;
tau_lin = 1 / (N_lin*(1 + Kp*K));
tr_lin  = tau_lin * log(9);
ts_lin  = tau_lin * log(50);
p_mf_lin = -N_lin*(1 + Kp*K);

y_eq0 = Kp*K/(1 + Kp*K) * r0;      // = 1.9 V (equilíbrio antes do degrau)
e_eq0 = r0 - y_eq0;                // = 0.1 V
// Salto da ação de controle no degrau: C(inf) = Kp(1 + TD*N) = Kp*N*T
u0_lin = Kp*e_eq0 + Kp*(1 + TD_lin*N_lin)*(r1 - r0);  // u(0-) + C(inf)*Δr

mprintf("\n================ IV.c - Controlador PD-real ================\n");
mprintf("Referência (IV.a): Kp = %.4f, tau = %.4f ms, tr = %.4f ms\n", Kp, 1000*tauP, 1000*trP);
mprintf("Requisito: tr = tr_P/2 = %.4f ms\n", 1000*tr_req);
mprintf("\n--- Projeto linear (sem saturação) ---\n");
mprintf("N  = 2/T                      = %.4f rad/s\n", N_lin);
mprintf("TD = T - 1/N = T/2            = %.5f s\n", TD_lin);
mprintf("Zero do PD = -N/(1+TD*N)      = %.4f rad/s (cancela o polo da planta %.4f)\n", -N_lin/(1 + TD_lin*N_lin), -1/T);
mprintf("Polo de malha fechada (r->y)  = %.4f rad/s\n", p_mf_lin);
mprintf("tau_mf                        = %.4f ms\n", 1000*tau_lin);
mprintf("tr (10-90%%)                   = %.4f ms\n", 1000*tr_lin);
mprintf("ts (2%%)                       = %.4f ms\n", 1000*ts_lin);
mprintf("u logo após o degrau (linear) = %.4f V  -> excede 20 V: saturador atua!\n", u0_lin);

// ---------------------------------------------------------------------
// 4) Simulação não linear
//    Estados: x(1) = y ;  x(2) = xD (integrador da realimentação do ramo D)
//    Ramo D (Figura 1):  vD = N*(TD*Kp*e - xD),  dxD/dt = vD
//    u = sat(Kp*e + vD);  dy/dt = (-y + K(u + d))/T
// ---------------------------------------------------------------------
function dx = malha_pd(t, x, Kp_, TD_, N_, r_, d_, K_, T_, umin_, umax_)
    e  = r_ - x(1);
    vD = N_*(TD_*Kp_*e - x(2));
    u  = min(max(Kp_*e + vD, umin_), umax_);
    dx = [(-x(1) + K_*(u + d_)) / T_;
          vD];
endfunction

function [t, X] = simula(Kp_, TD_, N_, x0, tseg, rseg, dseg, K_, T_, umin_, umax_, dt_)
    t = []; X = [];
    xi = x0;
    for k = 1:length(tseg)-1
        tk = tseg(k):dt_:tseg(k+1);
        if tk($) < tseg(k+1) then tk = [tk, tseg(k+1)]; end
        Xk = ode(xi, tk(1), tk, list(malha_pd, Kp_, TD_, N_, rseg(k), dseg(k), K_, T_, umin_, umax_));
        if k > 1 then tk = tk(2:$); Xk = Xk(:, 2:$); end
        t = [t, tk]; X = [X, Xk];
        xi = X(:, $);
    end
endfunction

function u = acao(Kp_, TD_, N_, r, y, xD, umin_, umax_)
    e = r - y;
    u = min(max(Kp_*e + N_*(TD_*Kp_*e - xD), umin_), umax_);
endfunction

// Métricas do degrau 2 -> 3 V com simulação fina (passo 1 us), a partir do equilíbrio
function [tr, ts, Mp, umax_, ys] = metricas_degrau(Kp_, N_, K_, T_, umin_, umax_, r0_, r1_)
    TD_ = T_ - 1/N_;
    y0  = Kp_*K_/(1 + Kp_*K_)*r0_;
    x0  = [y0; TD_*Kp_*(r0_ - y0)];       // equilíbrio: vD = 0
    tt  = 0:1e-6:0.06;
    XX  = ode(x0, 0, tt, list(malha_pd, Kp_, TD_, N_, r1_, 0, K_, T_, umin_, umax_));
    ys  = XX(1, :);
    yf  = Kp_*K_/(1 + Kp_*K_)*r1_;
    dY  = yf - y0;
    i10 = find(ys >= y0 + 0.1*dY, 1);  i90 = find(ys >= y0 + 0.9*dY, 1);
    if i10 == [] | i90 == [] then tr = %inf; else tr = tt(i90) - tt(i10); end
    fora = find(abs(ys - yf) > 0.02*dY);
    if fora == [] then ts = 0; elseif fora($) == length(tt) then ts = %inf; else ts = tt(fora($) + 1); end
    Mp  = max(0, max(ys) - yf) / dY;
    umax_ = max(acao(Kp_, TD_, N_, r1_, XX(1,:), XX(2,:), umin_, umax_));
endfunction

// 4.1) Projeto linear simulado com saturação
[tr_s1, ts_s1, Mp_s1, um_s1] = metricas_degrau(Kp, N_lin, K, T, u_min, u_max, r0, r1);
[tr_ns, ts_ns, Mp_ns, um_ns] = metricas_degrau(Kp, N_lin, K, T, -%inf, %inf, r0, r1);
mprintf("\n--- Verificação do projeto linear (N = 2/T) ---\n");
mprintf("Sem saturador : tr = %.4f ms, ts = %.4f ms, u_max = %.3f V\n", 1000*tr_ns, 1000*ts_ns, um_ns);
mprintf("Com saturador : tr = %.4f ms, ts = %.4f ms, u_max = %.3f V, Mp = %.3f %%\n", ..
        1000*tr_s1, 1000*ts_s1, um_s1, 100*Mp_s1);

// 4.2) Recalcula N (mantendo TD = T - 1/N) para tr = tr_req COM saturação
//      Busca por bisseção: tr é decrescente em N.
Na = N_lin; Nb = 1.5*N_lin;   // o saturador só atrasa um pouco: intervalo estreito basta
for it = 1:30
    Nm = (Na + Nb)/2;
    trm = metricas_degrau(Kp, Nm, K, T, u_min, u_max, r0, r1);
    if trm > tr_req then Na = Nm; else Nb = Nm; end
end
N  = (Na + Nb)/2;
TD = T - 1/N;
[tr_s2, ts_s2, Mp_s2, um_s2] = metricas_degrau(Kp, N, K, T, u_min, u_max, r0, r1);
tau_2 = 1/(N*(1 + Kp*K));
mprintf("\n--- Projeto recalculado (com saturação) ---\n");
mprintf("N  = %.4f rad/s  (= %.4f/T)\n", N, N*T);
mprintf("TD = T - 1/N = %.5f s\n", TD);
mprintf("Polo linear de MF (r->y) = %.4f rad/s  (tau = %.4f ms, tr linear = %.4f ms)\n", ..
        -N*(1 + Kp*K), 1000*tau_2, 1000*tau_2*log(9));
mprintf("Com saturador : tr = %.4f ms, ts = %.4f ms, u_max = %.3f V, Mp = %.3f %%\n", ..
        1000*tr_s2, 1000*ts_s2, um_s2, 100*Mp_s2);

// 4.3) Simulação completa (cenário de 6 s) com o projeto final
tseg = [0, t_ref, t_d, t_f];
rseg = [r0, r1, r1];
dseg = [0, 0, D_sinal*D_amp];
x0 = [y_eq0; TD*Kp*e_eq0];
[t, X] = simula(Kp, TD, N, x0, tseg, rseg, dseg, K, T, u_min, u_max, dt);
y = X(1, :);
r = r0*ones(t);  r(t >= t_ref) = r1;
d = zeros(t);    d(t >= t_d)   = D_sinal*D_amp;
e = r - y;
u_nsat = Kp*e + N*(TD*Kp*e - X(2, :));
u = min(max(u_nsat, u_min), u_max);
isat = find(u_nsat > u_max);

// Efeito do distúrbio: Y/D = G/(1 + CG) = (K/T)(s + N) / ((s + 1/T)(s + N(1+KpK)))
dy_dist = K/(1 + Kp*K) * D_sinal*D_amp;
idd = find(t >= t_d);
mprintf("\n--- Simulação completa ---\n");
mprintf("y antes do degrau             = %.4f V\n", y(find(t >= t_ref, 1) - 1));
mprintf("y antes do distúrbio          = %.4f V (erro %.4f V = %.2f%%)\n", y(idd(1)-1), r1 - y(idd(1)-1), 100*(r1 - y(idd(1)-1))/r1);
mprintf("y final                       = %.4f V (desvio teórico do distúrbio = %.4f V)\n", y($), dy_dist);
mprintf("u máximo (antes do saturador) = %.4f V\n", max(u_nsat));
mprintf("tempo em saturação            = %.3f ms\n", 1000*length(isat)*dt);
mprintf("u final                       = %.4f V\n", u($));

// ---------------------------------------------------------------------
// 5) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("IV_c_controlador_PD.sce") + "figuras";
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
                    a.children(i).children(j).thickness = 2;
                end
            end
        end
    end
endfunction

function remove_legenda(a)
    for i = size(a.children, "*"):-1:1
        if a.children(i).type == "Legend" then delete(a.children(i)); end
    end
endfunction

// --- Figura 1: referência, saída, ação de controle e distúrbio -------
f1 = scf(1); clf(f1);
f1.figure_size = [900 900];
f1.background = color("white");
subplot(3,1,1);
plot(t, r, "k--", t, y, "b-");
a = gca(); estiliza(a, msprintf("Referência e saída (PD-real: Kp = %.3f, TD = %.4f s, N = %.2f)", Kp, TD, N), "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.6; t_f, 3.3];
legend(["r(t)"; "y(t)"], 4);
subplot(3,1,2);
plot(t, u, "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle (após o saturador)", "t [s]", "u(t) [V]");
a.data_bounds = [0, -1; t_f, 22];
legend(["u(t)"; "limite 20 V"], 1);
subplot(3,1,3);
plot(t, d, "m-");
a = gca(); estiliza(a, "Distúrbio (frenamento)", "t [s]", "d(t)");
a.data_bounds = [0, -0.7; t_f, 0.2];
xs2png(f1, dir_fig + "/fig1_resposta_PD.png");

// --- Figura 2: detalhe do degrau -- P (IV.a) x PD linear x PD final ---
tt = 0:1e-6:0.04;
// P do IV.a (não satura)
yP  = y_eq0 + (r1 - r0)*Kp*K/(1 + Kp*K)*(1 - exp(-tt/tauP));
uP  = Kp*(r1 - yP);
// PD com N = 2/T, sem e com saturador; PD final com saturador
function [y_, u_] = degrau_pd(Kp_, N_, K_, T_, umin_, umax_, r0_, r1_, tt_)
    TD_ = T_ - 1/N_;
    y0  = Kp_*K_/(1 + Kp_*K_)*r0_;
    XX  = ode([y0; TD_*Kp_*(r0_ - y0)], 0, tt_, list(malha_pd, Kp_, TD_, N_, r1_, 0, K_, T_, umin_, umax_));
    y_  = XX(1, :);
    u_  = acao(Kp_, TD_, N_, r1_, XX(1,:), XX(2,:), umin_, umax_);
endfunction
[yL, uL] = degrau_pd(Kp, N_lin, K, T, -%inf, %inf, r0, r1, tt);
[yS, uS] = degrau_pd(Kp, N_lin, K, T, u_min, u_max, r0, r1, tt);
[yF, uF] = degrau_pd(Kp, N,     K, T, u_min, u_max, r0, r1, tt);

f2 = scf(2); clf(f2);
f2.figure_size = [900 800];
f2.background = color("white");
ms = 1000*tt;
subplot(2,1,1);
plot(ms, yP, "k-", ms, yL, "c-", ms, yS, "m-", ms, yF, "b-");
a = gca(); estiliza(a, "Degrau 2 V -> 3 V: P (IV.a) x PD-real", "t - t_ref [ms]", "y(t) [V]");
a.data_bounds = [0, 1.85; 40, 2.9];
legend([msprintf("P (IV.a): tr = %.2f ms", 1000*trP);
        msprintf("PD N=2/T, sem saturador: tr = %.2f ms", 1000*tr_ns);
        msprintf("PD N=2/T, com saturador: tr = %.2f ms", 1000*tr_s1);
        msprintf("PD N=%.1f, com saturador: tr = %.2f ms", N, 1000*tr_s2)], 4);
subplot(2,1,2);
plot(ms, uP, "k-", ms, uL, "c-", ms, uS, "m-", ms, uF, "b-", [0 40], [20 20], "r:");
a = gca(); estiliza(a, "Ação de controle", "t - t_ref [ms]", "u(t) [V]");
a.data_bounds = [0, 0; 40, 30];
legend(["P (IV.a)"; "PD N=2/T, sem saturador"; "PD N=2/T, com saturador"; "PD final, com saturador"; "limite 20 V"], 1);
xs2png(f2, dir_fig + "/fig2_comparacao_degrau.png");

// --- Figura 3: resposta ao distúrbio -- P x PD ------------------------
td_ = 0:1e-4:0.6;
Td_P  = syslin("c", K / (T*s + 1 + Kp*K));
Td_PD = syslin("c", (K/T)*(s + N) / ((s + 1/T)*(s + N*(1 + Kp*K))));
f3 = scf(3); clf(f3);
f3.figure_size = [900 450];
f3.background = color("white");
plot(td_, D_sinal*D_amp*csim("step", td_, Td_P), "k-", td_, D_sinal*D_amp*csim("step", td_, Td_PD), "b-");
a = gca(); estiliza(a, "Desvio da saída causado pelo distúrbio d = -0.5", "t - t_d [s]", "Δy(t) [V]");
a.data_bounds = [0, -0.045; 0.6, 0.002];
legend(["P (IV.a)"; "PD-real"], 1);
xs2png(f3, dir_fig + "/fig3_disturbio.png");

// --- Figura 4: lugar das raízes ---------------------------------------
//  L(s) = Kp * [K ((1 + TD N) s + N) / ((s + N)(T s + 1))]   (TD, N fixos)
Lk = syslin("c", K*((1 + TD*N)*s + N) / ((s + N)*(T*s + 1)));
p_mf = -N*(1 + Kp*K);
f4 = scf(4); clf(f4);
f4.figure_size = [900 500];
f4.background = color("white");
evans(Lk, 40);
a = gca(); remove_legenda(a);
plot([-1/T, p_mf], [0, 0], "bo");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot([-1/T, -N], [0, 0], "rx");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
estiliza(a, "Lugar das raízes do PD-real (TD e N fixos, Kp variável)", "Real", "Imaginário");
a.data_bounds = [-1.15*abs(p_mf), -20; 20, 20];
xstring(-1/T - 20, 3, msprintf("-1/T = zero = %.2f", -1/T));
xstring(-N - 25, -6, msprintf("-N = %.1f", -N));
xstring(p_mf - 30, 3, msprintf("Kp = %.2f: %.0f", Kp, p_mf));
xstring(p_mf/2, -12, "<-- Kp crescente");
xs2png(f4, dir_fig + "/fig4_lugar_raizes.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
