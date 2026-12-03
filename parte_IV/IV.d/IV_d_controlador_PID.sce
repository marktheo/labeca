// =====================================================================
//  COE482 - Trabalho 2026 - Parte IV.d
//  Projeto de um controlador do tipo PID (arquitetura PID-real)
//
//  Planta (motor + gerador-tacômetro):  G(s) = K / (T s + 1)
//        K = 1.55 V/V ,  T = 0.105 s
//  Controlador PID-real (Figura 1):
//        C(s) = Kp * ( 1 + 1/(TI s) + TD*N*s/(s + N) )
//             = Kp * [TI(1+TD N) s^2 + (TI N + 1) s + N] / (TI s (s + N))
//
//  Requisitos: tempo de acomodação (2%) = 0.05 s e sobressinal de 10 %
//  (o enunciado permite 5, 7 ou 10 %; mude Mp_req abaixo para testar).
//
//  Método:
//    1) ζ a partir de Mp, σ = 4/ts  -> par dominante desejado;
//    2) alocação de polos: a malha fechada é de 3ª ordem;
//       Δ(s) = (s^2 + 2ζωn s + ωn^2)(s + p), com p = 5σ (polo não dominante)
//       e N fixado (grau de liberdade restante) -> Kp, TI, TD;
//    3) os zeros do PID e a aproximação ts ≈ 4/σ fazem a resposta real
//       fugir das metas -> ζ e σ são corrigidos numericamente (fsolve)
//       até que Mp e ts da resposta simulada sejam exatamente os pedidos;
//    4) verificação do esforço de controle (limite de 20 V).
//
//  Cenário de simulação (mesmo dos itens anteriores):
//    - referência: degrau de 2 V -> 3 V em t_ref = 1 s
//    - distúrbio : frenamento, d = -0.5 somado a u, 3 s após o degrau
//    - saturador : u limitado a [0, 20] V
//    - condição inicial: equilíbrio com r = 2 V
//
//  Execução:  no console do Scilab ->  exec("IV_d_controlador_PID.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Parâmetros da planta, do cenário e dos requisitos
// ---------------------------------------------------------------------
K = 1.55;          // ganho estático da planta [V/V]
T = 0.105;         // constante de tempo [s]

r0    = 2;  r1 = 3;  t_ref = 1;          // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;   // distúrbio (frenamento)
u_min = 0;  u_max = 20;                  // saturador (PWM 0..20 V)
t_f   = 6;                               // tempo final [s]
dt    = 1e-4;                            // amostragem da simulação longa [s]

ts_req = 0.05;     // tempo de acomodação (critério de 2 %) [s]
Mp_req = 0.10;     // sobressinal escolhido (0.05, 0.07 ou 0.10)
m_p    = 5;        // polo não dominante: p = m_p * σ
N      = 200;      // polo do filtro derivativo [rad/s] (grau de liberdade)

s = poly(0, "s");

// ---------------------------------------------------------------------
// 2) Funções de projeto e de análise
// ---------------------------------------------------------------------
// Alocação de polos: dados ζ, σ, p e N, devolve Kp, TI, TD.
//   Δ(s) = s^3 + (N + 1/T + K Kp (1+TD N)/T) s^2
//              + (N/T + K Kp (N + 1/TI)/T) s + K Kp N/(T TI)
function [Kp_, TI_, TD_] = aloca(zeta_, sig_, p_, N_, K_, T_)
    wn_ = sig_/zeta_;
    a2 = 2*sig_ + p_;
    a1 = wn_^2 + 2*sig_*p_;
    a0 = wn_^2*p_;
    Kp_ = (a1 - N_/T_ - a0/N_)*T_/(K_*N_);
    TI_ = Kp_*K_*N_/(a0*T_);
    TD_ = ((a2 - N_ - 1/T_)*T_/(K_*Kp_) - 1)/N_;
endfunction

// Funções de transferência de malha fechada r->y e r->u
function [Tyr, Tur, Q, Den] = malha_fechada(Kp_, TI_, TD_, N_, K_, T_)
    s_ = poly(0, "s");
    Q   = TI_*(1 + TD_*N_)*s_^2 + (TI_*N_ + 1)*s_ + N_;   // numerador do PID (x Kp/TI)
    Den = TI_*s_*(s_ + N_)*(s_ + 1/T_) + (K_/T_)*Kp_*Q;
    Tyr = syslin("c", (K_/T_)*Kp_*Q, Den);
    Tur = syslin("c", Kp_*Q*(s_ + 1/T_), Den);
endfunction

// Métricas da resposta ao degrau unitário (linear): Mp, ts(2%), tr(10-90%), u(0+)
function [Mp_, ts_, tr_, tp_, u0_] = metricas(Kp_, TI_, TD_, N_, K_, T_)
    [Tyr, Tur] = malha_fechada(Kp_, TI_, TD_, N_, K_, T_);
    tt = 0:2e-6:0.2;
    yy = csim("step", tt, Tyr);
    [ymax, ip] = max(yy);
    Mp_ = max(0, ymax - 1);  tp_ = tt(ip);
    fora = find(abs(yy - 1) > 0.02);
    if fora == [] then ts_ = 0; elseif fora($) == length(tt) then ts_ = %inf; else ts_ = tt(fora($) + 1); end
    i10 = find(yy >= 0.1, 1); i90 = find(yy >= 0.9, 1);
    tr_ = tt(i90) - tt(i10);
    u0_ = Kp_*(1 + TD_*N_);           // C(inf): salto de u por volt de degrau
endfunction

// Erros relativos de Mp e ts (para o fsolve)
function f = erro_specs(v, Mpr, tsr, m_, N_, K_, T_)
    [Kp_, TI_, TD_] = aloca(v(1), v(2), m_*v(2), N_, K_, T_);
    if Kp_ <= 0 | TI_ <= 0 | TD_ < 0 then f = [10; 10]; return; end
    [Mp_, ts_] = metricas(Kp_, TI_, TD_, N_, K_, T_);
    f = [(Mp_ - Mpr)/Mpr; (ts_ - tsr)/tsr];
endfunction

// Projeto completo para um dado Mp: nominal + corrigido
function [zeta0, sig0, zeta_c, sig_c, Kp_, TI_, TD_] = projeta(Mpr, tsr, m_, N_, K_, T_)
    zeta0 = -log(Mpr)/sqrt(%pi^2 + log(Mpr)^2);
    sig0  = 4/tsr;
    deff("f = g(v)", "f = erro_specs(v, " + string(Mpr) + ", " + string(tsr) + ", " + ..
         string(m_) + ", " + string(N_) + ", " + string(K_) + ", " + string(T_) + ")");
    melhor = %inf;
    for z_ini = [zeta0, zeta0 + 0.1, zeta0 + 0.2]
        for s_ini = [0.65, 0.8, 1]*sig0
            [v, fv] = fsolve([z_ini; s_ini], g);
            if norm(fv) < melhor then melhor = norm(fv); vbest = v; end
            if melhor < 1e-3 then break; end
        end
        if melhor < 1e-3 then break; end
    end
    zeta_c = vbest(1); sig_c = vbest(2);
    [Kp_, TI_, TD_] = aloca(zeta_c, sig_c, m_*sig_c, N_, K_, T_);
endfunction

// ---------------------------------------------------------------------
// 3) Projeto nominal (fórmulas de 2ª ordem)
// ---------------------------------------------------------------------
zeta0 = -log(Mp_req)/sqrt(%pi^2 + log(Mp_req)^2);
sig0  = 4/ts_req;
wn0   = sig0/zeta0;
p0    = m_p*sig0;
[Kp0, TI0, TD0] = aloca(zeta0, sig0, p0, N, K, T);
[Mp0, ts0, tr0, tp0, C0] = metricas(Kp0, TI0, TD0, N, K, T);

mprintf("\n================ IV.d - Controlador PID-real ================\n");
mprintf("Requisitos: ts(2%%) = %.3f s, Mp = %.0f %%\n", ts_req, 100*Mp_req);
mprintf("\n--- Projeto nominal (2ª ordem) ---\n");
mprintf("zeta = %.4f, sigma = 4/ts = %.2f, wn = %.2f rad/s, wd = %.2f rad/s\n", ..
        zeta0, sig0, wn0, wn0*sqrt(1 - zeta0^2));
mprintf("Polos desejados: -%.2f +/- j%.2f  e  p = -%.1f;  N = %.1f rad/s\n", sig0, wn0*sqrt(1-zeta0^2), p0, N);
mprintf("Kp = %.4f, TI = %.5f s, TD = %.6f s\n", Kp0, TI0, TD0);
mprintf("Simulado: Mp = %.2f %%, ts = %.2f ms, tr = %.2f ms  -> fora das metas\n", 100*Mp0, 1000*ts0, 1000*tr0);

// Faixa admissível de N (Kp > 0 e TD >= 0) para os polos nominais
Nv = 10:1:2000; ok = [];
for Ni = Nv
    [a, b, c] = aloca(zeta0, sig0, p0, Ni, K, T);
    if a > 0 & b > 0 & c >= 0 then ok = [ok, Ni]; end
end
mprintf("Faixa de N com Kp > 0 e TD >= 0 (polos nominais): %.0f a %.0f rad/s\n", min(ok), max(ok));

// ---------------------------------------------------------------------
// 4) Projeto corrigido: Mp e ts exatos
// ---------------------------------------------------------------------
[z0_, s0_, zeta_c, sig_c, Kp, TI, TD] = projeta(Mp_req, ts_req, m_p, N, K, T);
wn_c = sig_c/zeta_c;  wd_c = wn_c*sqrt(1 - zeta_c^2);  p_c = m_p*sig_c;
[Mp_c, ts_c, tr_c, tp_c, C_c] = metricas(Kp, TI, TD, N, K, T);
[Tyr, Tur, Q, Den] = malha_fechada(Kp, TI, TD, N, K, T);
polos_mf = roots(Den);
zeros_c  = roots(Q);

mprintf("\n--- Projeto corrigido ---\n");
mprintf("zeta = %.4f, sigma = %.3f, wn = %.3f rad/s, wd = %.3f rad/s, p = -%.2f\n", zeta_c, sig_c, wn_c, wd_c, p_c);
mprintf("Kp = %.4f\nTI = %.6f s\nTD = %.6f s\nN  = %.1f rad/s\n", Kp, TI, TD, N);
mprintf("Ki = Kp/TI = %.3f,  Kd = Kp*TD = %.6f\n", Kp/TI, Kp*TD);
mprintf("Polos de MF: "); mprintf("%.3f%+.3fj  ", real(polos_mf), imag(polos_mf)); mprintf("\n");
mprintf("Zeros do PID: "); mprintf("%.3f%+.3fj  ", real(zeros_c), imag(zeros_c)); mprintf("\n");
mprintf("Simulado: Mp = %.3f %%, ts = %.3f ms, tr = %.3f ms, tp = %.3f ms\n", 100*Mp_c, 1000*ts_c, 1000*tr_c, 1000*tp_c);
u_eq0 = r0/K;
mprintf("u em equilíbrio (r=2) = %.4f V;  u(0+) no degrau = %.4f V\n", u_eq0, u_eq0 + C_c*(r1 - r0));

// ---------------------------------------------------------------------
// 5) Comparação entre as três opções de sobressinal (mesmas regras)
// ---------------------------------------------------------------------
mprintf("\n--- Comparação: Mp = 5, 7 e 10 %% (p = %g sigma, N = %g) ---\n", m_p, N);
mprintf("  Mp   zeta_c  sigma_c     Kp       TI[ms]   TD[ms]   u(0+)[V]\n");
opcoes = [0.05, 0.07, 0.10];
tab = [];
for Mpi = opcoes
    [a1_, a2_, zc, sc, Kpi, TIi, TDi] = projeta(Mpi, ts_req, m_p, N, K, T);
    ui = u_eq0 + Kpi*(1 + TDi*N)*(r1 - r0);
    tab = [tab; 100*Mpi, zc, sc, Kpi, 1000*TIi, 1000*TDi, ui];
    mprintf(" %3.0f%%   %.4f  %7.3f  %8.4f  %7.3f  %7.4f   %6.2f\n", 100*Mpi, zc, sc, Kpi, 1000*TIi, 1000*TDi, ui);
end

// ---------------------------------------------------------------------
// 6) Simulação não linear (com saturador)
//    Estados: x(1) = y ; x(2) = xI (saída do ramo integral) ;
//             x(3) = xD (integrador da realimentação do ramo D)
//    Ramo I : dxI/dt = Kp*e/TI
//    Ramo D : vD = N*(TD*Kp*e - xD),  dxD/dt = vD
//    u = sat(Kp*e + xI + vD);  dy/dt = (-y + K(u + d))/T
// ---------------------------------------------------------------------
function dx = malha_pid(t, x, Kp_, TI_, TD_, N_, r_, d_, K_, T_, umin_, umax_)
    e  = r_ - x(1);
    vD = N_*(TD_*Kp_*e - x(3));
    u  = min(max(Kp_*e + x(2) + vD, umin_), umax_);
    dx = [(-x(1) + K_*(u + d_)) / T_;
          Kp_*e/TI_;
          vD];
endfunction

function [t, X] = simula(Kp_, TI_, TD_, N_, x0, tseg, rseg, dseg, K_, T_, umin_, umax_, dt_)
    t = []; X = [];
    xi = x0;
    for k = 1:length(tseg)-1
        tk = tseg(k):dt_:tseg(k+1);
        if tk($) < tseg(k+1) then tk = [tk, tseg(k+1)]; end
        Xk = ode(xi, tk(1), tk, list(malha_pid, Kp_, TI_, TD_, N_, rseg(k), dseg(k), K_, T_, umin_, umax_));
        if k > 1 then tk = tk(2:$); Xk = Xk(:, 2:$); end
        t = [t, tk]; X = [X, Xk];
        xi = X(:, $);
    end
endfunction

function u = acao(Kp_, TI_, TD_, N_, r, X, umin_, umax_)
    e = r - X(1, :);
    u = min(max(Kp_*e + X(2, :) + N_*(TD_*Kp_*e - X(3, :)), umin_), umax_);
endfunction

// Equilíbrio com r = r0: e = 0, y = r0, xI = u = r0/K, xD = 0
x0 = [r0; u_eq0; 0];

// 6.1) Verificação fina do degrau (passo 1 us) com o saturador
tt = 0:1e-6:0.1;
XX = ode(x0, 0, tt, list(malha_pid, Kp, TI, TD, N, r1, 0, K, T, u_min, u_max));
yy = XX(1, :);
uu_ns = Kp*(r1 - yy) + XX(2, :) + N*(TD*Kp*(r1 - yy) - XX(3, :));
dY = r1 - r0;
Mp_nl = max(0, max(yy) - r1)/dY;
fora = find(abs(yy - r1) > 0.02*dY);
ts_nl = tt(fora($) + 1);
mprintf("\n--- Verificação não linear (ode, passo 1 us) ---\n");
mprintf("Mp = %.3f %%, ts = %.3f ms, u máx = %.3f V, u mín = %.3f V\n", ..
        100*Mp_nl, 1000*ts_nl, max(uu_ns), min(uu_ns));
if max(uu_ns) <= u_max & min(uu_ns) >= u_min then
    mprintf("A ação de controle fica dentro de [0, 20] V: o saturador não atua.\n");
else
    mprintf("ATENÇÃO: a ação de controle sai de [0, 20] V; o saturador atua.\n");
end

// 6.2) Cenário completo de 6 s
tseg = [0, t_ref, t_d, t_f];
rseg = [r0, r1, r1];
dseg = [0, 0, D_sinal*D_amp];
[t, X] = simula(Kp, TI, TD, N, x0, tseg, rseg, dseg, K, T, u_min, u_max, dt);
y = X(1, :);
r = r0*ones(t);  r(t >= t_ref) = r1;
d = zeros(t);    d(t >= t_d)   = D_sinal*D_amp;
u = acao(Kp, TI, TD, N, r, X, u_min, u_max);

// Distúrbio: Y/D = G/(1+CG) = (K/T) TI s (s+N) / Den  -> zero na origem: rejeição total
Tyd = syslin("c", (K/T)*TI*s*(s + N), Den);
tdd = 0:1e-5:0.3;
dyd = D_sinal*D_amp*csim("step", tdd, Tyd);
[dmin, idm] = min(dyd);
fora_d = find(abs(dyd) > 0.02*abs(dmin));
idd = find(t >= t_d);
mprintf("\n--- Simulação completa ---\n");
mprintf("y antes do degrau      = %.4f V\n", y(find(t >= t_ref, 1) - 1));
mprintf("y antes do distúrbio   = %.4f V\n", y(idd(1) - 1));
mprintf("y final                = %.4f V (erro nulo: ação integral)\n", y($));
mprintf("Desvio máximo pelo distúrbio = %.4f V em %.2f ms; volta a 2%% do pico em %.1f ms\n", ..
        dmin, 1000*tdd(idm), 1000*tdd(fora_d($) + 1));
mprintf("u: antes do degrau %.4f V, máx %.4f V, antes do dist. %.4f V, final %.4f V\n", ..
        u(find(t >= t_ref, 1) - 1), max(u), u(idd(1) - 1), u($));

// ---------------------------------------------------------------------
// 7) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("IV_d_controlador_PID.sce") + "figuras";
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
a = gca(); estiliza(a, msprintf("Referência e saída (PID-real: Kp = %.3f, TI = %.2f ms, TD = %.3f ms, N = %g)", ..
                    Kp, 1000*TI, 1000*TD, N), "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.8; t_f, 3.3];
legend(["r(t)"; "y(t)"], 4);
subplot(3,1,2);
plot(t, u, "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle", "t [s]", "u(t) [V]");
a.data_bounds = [0, -1; t_f, 22];
legend(["u(t)"; "limite 20 V"], 1);
subplot(3,1,3);
plot(t, d, "m-");
a = gca(); estiliza(a, "Distúrbio (frenamento)", "t [s]", "d(t)");
a.data_bounds = [0, -0.7; t_f, 0.2];
xs2png(f1, dir_fig + "/fig1_resposta_PID.png");

// --- Figura 2: detalhe do degrau -- projeto nominal x corrigido -------
td2 = 0:1e-5:0.1;
[Tyr0, Tur0] = malha_fechada(Kp0, TI0, TD0, N, K, T);
y_nom = r0 + dY*csim("step", td2, Tyr0);  u_nom = u_eq0 + dY*csim("step", td2, Tur0);
y_cor = r0 + dY*csim("step", td2, Tyr);   u_cor = u_eq0 + dY*csim("step", td2, Tur);
// 2ª ordem pura com os polos nominais (referência)
T2 = syslin("c", wn0^2/(s^2 + 2*zeta0*wn0*s + wn0^2));
y_2a = r0 + dY*csim("step", td2, T2);
ms = 1000*td2;
f2 = scf(2); clf(f2);
f2.figure_size = [900 850];
f2.background = color("white");
subplot(2,1,1);
plot(ms, y_2a, "k--", ms, y_nom, "m-", ms, y_cor, "b-", ..
     [0 100], (r1 + 0.02*dY)*[1 1], "g:", [0 100], (r1 - 0.02*dY)*[1 1], "g:", ..
     [0 100], (r1 + Mp_req*dY)*[1 1], "r:", [50 50], [1.9 3.3], "k:");
a = gca(); estiliza(a, "Degrau 2 V -> 3 V: projeto nominal x corrigido", "t - t_ref [ms]", "y(t) [V]");
a.data_bounds = [0, 1.95; 100, 3.25];
legend([msprintf("2ª ordem pura (ζ = %.3f, σ = %.0f)", zeta0, sig0);
        msprintf("PID nominal: Mp = %.1f %%, ts = %.1f ms", 100*Mp0, 1000*ts0);
        msprintf("PID corrigido: Mp = %.1f %%, ts = %.1f ms", 100*Mp_c, 1000*ts_c);
        "faixa de ±2 %"; ""; "sobressinal de 10 %"; "t = 50 ms"], 4);
subplot(2,1,2);
plot(ms, u_nom, "m-", ms, u_cor, "b-", [0 100], [20 20], "r:");
a = gca(); estiliza(a, "Ação de controle", "t - t_ref [ms]", "u(t) [V]");
a.data_bounds = [0, -2; 100, 32];
legend(["PID nominal"; "PID corrigido"; "limite 20 V"], 1);
xs2png(f2, dir_fig + "/fig2_degrau_nominal_corrigido.png");

// --- Figura 3: resposta ao distúrbio -- P (IV.a) x PID -----------------
KpP = (1/0.05 - 1)/K;
Td_P = syslin("c", K/(T*s + 1 + KpP*K));
f3 = scf(3); clf(f3);
f3.figure_size = [900 450];
f3.background = color("white");
plot(1000*tdd, D_sinal*D_amp*csim("step", tdd, Td_P), "k-", 1000*tdd, dyd, "b-");
a = gca(); estiliza(a, "Desvio da saída causado pelo distúrbio d = -0.5", "t - t_d [ms]", "Δy(t) [V]");
a.data_bounds = [0, -0.045; 150, 0.005];
legend(["P (IV.a): erro permanente"; "PID-real: erro nulo"], 4);
xs2png(f3, dir_fig + "/fig3_disturbio.png");

// --- Figura 4: lugar das raízes (Kp variável; TI, TD, N fixos) --------
//  L(s) = Kp * K Q(s) / (T TI s (s+N)(s+1/T))
Lk = syslin("c", K*Q, T*TI*s*(s + N)*(s + 1/T));
f4 = scf(4); clf(f4);
f4.figure_size = [900 650];
f4.background = color("white");
evans(Lk, 200);
a = gca(); remove_legenda(a);
plot(real(polos_mf), imag(polos_mf), "bo");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot([0, -N, -1/T], [0, 0, 0], "rx");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot(real(zeros_c), imag(zeros_c), "ko");
e = gce(); e.children.mark_size = 8; e.children.thickness = 1;
// reta de ζ constante e limite σ (ts)
rr = 0:1:400;
plot(-rr*zeta_c, rr*sqrt(1 - zeta_c^2), "g--", -rr*zeta_c, -rr*sqrt(1 - zeta_c^2), "g--");
plot([-sig_c -sig_c], [-200 200], "c:");
estiliza(a, "Lugar das raízes do PID-real (TI, TD e N fixos; Kp variável)", "Real", "Imaginário");
a.data_bounds = [-1.15*p_c, -150; 20, 150];
xstring(real(polos_mf(1)) + 5, 5, "");
xs2png(f4, dir_fig + "/fig4_lugar_raizes.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
