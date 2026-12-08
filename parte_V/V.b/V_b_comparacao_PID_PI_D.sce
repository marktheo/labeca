// =====================================================================
//  COE482 - Trabalho 2026 - Parte V.b
//  Comparação PID-real x PI-D-real, sem ruído (N(s) = 0) e sem distúrbio
//  (D(s) = 0), com os mesmos parâmetros do PID projetado no IV.d.
//
//  Planta:  G(s) = K/(T s + 1),  K = 1.55 V/V,  T = 0.105 s
//  PID-real  (Fig. 1):  U = C_PID (R - Y)
//  PI-D-real (V.a)   :  U = C_PI R - C_PID Y
//      C_PI  = Kp (1 + 1/(TI s))
//      C_PID = Kp (1 + 1/(TI s) + TD N s/(s+N))
//
//  Cenário: equilíbrio em r = 2 V; degrau 2 -> 3 V em t_ref = 1 s;
//           d = 0 e n = 0; saturador [0, 20] V; t_f = 2 s.
//
//  Execução:  no console do Scilab ->  exec("V_b_comparacao_PID_PI_D.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Planta, cenário e parâmetros (IV.d)
// ---------------------------------------------------------------------
K = 1.55;  T = 0.105;
r0 = 2;  r1 = 3;  t_ref = 1;
u_min = 0;  u_max = 20;
t_f = 2;

Kp = 13.4557;  TI = 0.015094;  TD = 0.001822;  N = 200;
u_eq0 = r0/K;  u_eqf = r1/K;
dY = r1 - r0;

s = poly(0, "s");
G     = K/(T*s + 1);
C_PI  = Kp*(1 + 1/(TI*s));
C_PID = Kp*(1 + 1/(TI*s) + TD*N*s/(s + N));
Sns   = 1/(1 + C_PID*G);
Tyr_A = syslin("c", C_PID*G*Sns);   Tur_A = syslin("c", C_PID*Sns);   // PID-real
Tyr_B = syslin("c", C_PI*G*Sns);    Tur_B = syslin("c", C_PI*Sns);    // PI-D-real

// ---------------------------------------------------------------------
// 2) Modelos não lineares (com saturador)
//    PID-real : x = [y; xI; xD],  xI = saída do ramo I (após Kp), ramo D sobre Kp*e
//    PI-D-real: x = [y; xI; xD],  xI = saída de 1/(TI s) (antes do Kp), ramo D sobre y
// ---------------------------------------------------------------------
function [u, uP, uI, uD] = lei_pid(x, r_, Kp_, TI_, TD_, N_, umin_, umax_)
    e  = r_ - x(1, :);
    uP = Kp_*e;
    uI = x(2, :);
    uD = N_*(TD_*Kp_*e - x(3, :));
    u  = min(max(uP + uI + uD, umin_), umax_);
endfunction

function [u, uP, uI, uD] = lei_pi_d(x, r_, Kp_, TI_, TD_, N_, umin_, umax_)
    e  = r_ - x(1, :);
    uP = Kp_*e;
    uI = Kp_*x(2, :);
    uD = -Kp_*N_*(TD_*x(1, :) - x(3, :));
    u  = min(max(uP + uI + uD, umin_), umax_);
endfunction

function dx = malha_pid(t, x, Kp_, TI_, TD_, N_, r_, K_, T_, umin_, umax_)
    e  = r_ - x(1);
    vD = N_*(TD_*Kp_*e - x(3));
    u  = min(max(Kp_*e + x(2) + vD, umin_), umax_);
    dx = [(-x(1) + K_*u)/T_; Kp_*e/TI_; vD];
endfunction

function dx = malha_pi_d(t, x, Kp_, TI_, TD_, N_, r_, K_, T_, umin_, umax_)
    e  = r_ - x(1);
    vD = N_*(TD_*x(1) - x(3));
    u  = min(max(Kp_*(e + x(2) - vD), umin_), umax_);
    dx = [(-x(1) + K_*u)/T_; e/TI_; vD];
endfunction

// Condições iniciais de equilíbrio (r = r0, e = 0)
x0_A = [r0; u_eq0; 0];              // PID-real
x0_B = [r0; u_eq0/Kp; TD*r0];       // PI-D-real

// ---------------------------------------------------------------------
// 3) Simulação fina do degrau (passo 1 us, 0,2 s após o degrau)
// ---------------------------------------------------------------------
tt = 0:1e-6:0.2;
XA = ode(x0_A, 0, tt, list(malha_pid,  Kp, TI, TD, N, r1, K, T, u_min, u_max));
XB = ode(x0_B, 0, tt, list(malha_pi_d, Kp, TI, TD, N, r1, K, T, u_min, u_max));
[uA, uPA, uIA, uDA] = lei_pid(XA,  r1, Kp, TI, TD, N, u_min, u_max);
[uB, uPB, uIB, uDB] = lei_pi_d(XB, r1, Kp, TI, TD, N, u_min, u_max);
yA = XA(1, :);  yB = XB(1, :);

function m = metricas(tt_, y_, u_, r0_, r1_, ueqf_)
    dY_ = r1_ - r0_;
    [ymx, ip] = max(y_);
    fora = find(abs(y_ - r1_) > 0.02*dY_);
    i10 = find(y_ >= r0_ + 0.1*dY_, 1);  i90 = find(y_ >= r0_ + 0.9*dY_, 1);
    h = tt_(2) - tt_(1);
    e_ = r1_ - y_;
    m.Mp   = 100*(ymx - r1_)/dY_;
    m.tp   = 1000*tt_(ip);
    m.tr   = 1000*(tt_(i90) - tt_(i10));
    m.ts   = 1000*tt_(fora($) + 1);
    m.umax = max(u_);
    m.umin = min(u_);
    m.IAE  = sum(abs(e_))*h;                    // integral do |erro| [V.s]
    m.ISE  = sum(e_.^2)*h;                      // integral do erro^2 [V^2.s]
    m.Eu   = sum((u_ - ueqf_).^2)*h;            // "energia" do esforço acima do regime [V^2.s]
    m.TVu  = sum(abs(diff(u_)));                // variação total de u após o salto [V]
endfunction

mA = metricas(tt, yA, uA, r0, r1, u_eqf);
mB = metricas(tt, yB, uB, r0, r1, u_eqf);
// salto inicial de u (u(0+) - u(0-)) e variação total incluindo o salto
jA = uA(1) - u_eq0;  jB = uB(1) - u_eq0;
mA.TVu = mA.TVu + abs(jA);  mB.TVu = mB.TVu + abs(jB);

mprintf("\n============ V.b - PID-real x PI-D-real (n = 0, d = 0) ============\n");
mprintf("Parâmetros (IV.d): Kp = %.4f, TI = %.6f s, TD = %.6f s, N = %g rad/s\n", Kp, TI, TD, N);
mprintf("\n%-34s %12s %12s\n", "Grandeza", "PID-real", "PI-D-real");
mprintf("%-34s %12.2f %12.2f\n", "Sobressinal Mp [%]",            mA.Mp,  mB.Mp);
mprintf("%-34s %12.2f %12.2f\n", "Tempo de pico tp [ms]",          mA.tp,  mB.tp);
mprintf("%-34s %12.2f %12.2f\n", "Tempo de subida tr 10-90% [ms]", mA.tr,  mB.tr);
mprintf("%-34s %12.2f %12.2f\n", "Tempo de acomodação ts 2% [ms]", mA.ts,  mB.ts);
mprintf("%-34s %12.4f %12.4f\n", "Salto de u no degrau [V]",       jA,     jB);
mprintf("%-34s %12.4f %12.4f\n", "u máximo [V]",                   mA.umax, mB.umax);
mprintf("%-34s %12.4f %12.4f\n", "u mínimo após o degrau [V]",     mA.umin, mB.umin);
mprintf("%-34s %12.5f %12.5f\n", "IAE [V.s]",                      mA.IAE, mB.IAE);
mprintf("%-34s %12.6f %12.6f\n", "ISE [V^2.s]",                    mA.ISE, mB.ISE);
mprintf("%-34s %12.5f %12.5f\n", "Int (u - u_final)^2 [V^2.s]",    mA.Eu,  mB.Eu);
mprintf("%-34s %12.3f %12.3f\n", "Variação total de u [V]",        mA.TVu, mB.TVu);
mprintf("u final (regime) = %.4f V nas duas;  saturador atua? PID: %s, PI-D: %s\n", u_eqf, ..
        string(mA.umax >= u_max), string(mB.umax >= u_max));

// Parcelas da ação de controle logo após o degrau (t = 0+)
mprintf("\nParcelas de u em t = 0+ (variação em relação ao equilíbrio):\n");
mprintf("  PID-real : P = %+.3f, I = %+.3f, D = %+.3f V\n", uPA(1), uIA(1) - u_eq0, uDA(1));
mprintf("  PI-D-real: P = %+.3f, I = %+.3f, D = %+.3f V\n", uPB(1), uIB(1) - u_eq0, uDB(1));
[dminB, idB] = min(uDB);
mprintf("Parcela D do PI-D-real: mínimo de %.3f V em %.2f ms (freia a subida de y)\n", dminB, 1000*tt(idB));

// Conferência com as funções de transferência lineares
yA_l = r0 + dY*csim("step", tt, Tyr_A);  yB_l = r0 + dY*csim("step", tt, Tyr_B);
mprintf("Diferença máx. ode x FT linear: PID %.1e V, PI-D %.1e V\n", max(abs(yA - yA_l)), max(abs(yB - yB_l)));

// Ganhos de alta frequência de U/R
mprintf("|U/R| em alta frequência: PID %.3f (%.1f dB), PI-D %.3f (%.1f dB)\n", ..
        abs(horner(Tur_A, 1e9)), 20*log10(abs(horner(Tur_A, 1e9))), ..
        abs(horner(Tur_B, 1e9)), 20*log10(abs(horner(Tur_B, 1e9))));

// ---------------------------------------------------------------------
// 4) Cenário de 2 s (amostragem 1e-4) para a visão geral
// ---------------------------------------------------------------------
dt = 1e-4;
t1 = 0:dt:t_ref;  t2 = t_ref:dt:t_f;
XA1 = ode(x0_A, 0, t1, list(malha_pid,  Kp, TI, TD, N, r0, K, T, u_min, u_max));
XB1 = ode(x0_B, 0, t1, list(malha_pi_d, Kp, TI, TD, N, r0, K, T, u_min, u_max));
XA2 = ode(XA1(:, $), t_ref, t2, list(malha_pid,  Kp, TI, TD, N, r1, K, T, u_min, u_max));
XB2 = ode(XB1(:, $), t_ref, t2, list(malha_pi_d, Kp, TI, TD, N, r1, K, T, u_min, u_max));
t  = [t1, t2(2:$)];
XA_ = [XA1, XA2(:, 2:$)];  XB_ = [XB1, XB2(:, 2:$)];
r  = r0*ones(t);  r(t >= t_ref) = r1;
uA_ = []; uB_ = [];
for k = 1:length(t)
    uA_(k) = lei_pid(XA_(:, k), r(k), Kp, TI, TD, N, u_min, u_max);
    uB_(k) = lei_pi_d(XB_(:, k), r(k), Kp, TI, TD, N, u_min, u_max);
end
mprintf("\nCenário de 2 s: y final PID = %.4f V, PI-D = %.4f V; u final = %.4f / %.4f V\n", ..
        XA_(1, $), XB_(1, $), uA_($), uB_($));

// ---------------------------------------------------------------------
// 5) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("V_b_comparacao_PID_PI_D.sce") + "figuras";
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

// --- Figura 1: visão geral (2 s) ---------------------------------------
f1 = scf(1); clf(f1);
f1.figure_size = [900 700];
f1.background = color("white");
subplot(2,1,1);
plot(t, r, "k--", t, XA_(1, :), "b-", t, XB_(1, :), "r-");
a = gca(); estiliza(a, "Referência e saída (n = 0, d = 0, mesmos Kp, TI, TD, N)", "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.8; t_f, 3.3];
legend(["r(t)"; "y(t) PID-real"; "y(t) PI-D-real"], 4);
subplot(2,1,2);
plot(t, uA_', "b-", t, uB_', "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle", "t [s]", "u(t) [V]");
a.data_bounds = [0, -1; t_f, 22];
legend(["u(t) PID-real"; "u(t) PI-D-real"; "limite 20 V"], 1);
xs2png(f1, dir_fig + "/fig1_visao_geral.png");

// --- Figura 2: detalhe do degrau (0 a 100 ms) --------------------------
ms = 1000*tt;
f2 = scf(2); clf(f2);
f2.figure_size = [900 800];
f2.background = color("white");
subplot(2,1,1);
plot(ms, yA, "b-", ms, yB, "r-", [0 100], (r1 + 0.02*dY)*[1 1], "g:", [0 100], (r1 - 0.02*dY)*[1 1], "g:");
a = gca(); estiliza(a, "Saída após o degrau 2 V -> 3 V", "t - t_ref [ms]", "y(t) [V]");
a.data_bounds = [0, 1.95; 100, 3.2];
legend([msprintf("PID-real: Mp = %.1f %%, ts = %.1f ms", mA.Mp, mA.ts);
        msprintf("PI-D-real: Mp = %.1f %%, ts = %.1f ms", mB.Mp, mB.ts); "faixa de ±2 %"], 4);
subplot(2,1,2);
plot(ms, uA, "b-", ms, uB, "r-", [0 100], [u_eqf u_eqf], "k--", [0 100], [20 20], "k:");
a = gca(); estiliza(a, "Ação de controle", "t - t_ref [ms]", "u(t) [V]");
a.data_bounds = [0, 0; 100, 21];
legend([msprintf("PID-real: pico %.2f V", mA.umax); msprintf("PI-D-real: pico %.2f V", mB.umax);
        "regime (r1/K)"; "limite 20 V"], 1);
xs2png(f2, dir_fig + "/fig2_detalhe_degrau.png");

// --- Figura 3: parcelas P, I e D da ação de controle --------------------
f3 = scf(3); clf(f3);
f3.figure_size = [900 800];
f3.background = color("white");
subplot(2,1,1);
plot(ms, uPA, "b-", ms, uIA, "g-", ms, uDA, "m-", ms, uA, "k-");
a = gca(); estiliza(a, "PID-real: parcelas de u", "t - t_ref [ms]", "[V]");
a.data_bounds = [0, -6; 60, 21];
legend(["P = Kp e"; "I"; "D (sobre o erro)"; "u = P + I + D"], 1);
subplot(2,1,2);
plot(ms, uPB, "b-", ms, uIB, "g-", ms, uDB, "m-", ms, uB, "k-");
a = gca(); estiliza(a, "PI-D-real: parcelas de u", "t - t_ref [ms]", "[V]");
a.data_bounds = [0, -6; 60, 21];
legend(["P = Kp e"; "I"; "D (sobre a saída)"; "u = P + I + D"], 1);
xs2png(f3, dir_fig + "/fig3_parcelas_u.png");

// --- Figura 4: resposta em frequência de Y/R e U/R ---------------------
w = logspace(0, 5, 800);
function m = mag_db(H, w_)
    m = 20*log10(abs(horner(H, %i*w_)));
endfunction
f4 = scf(4); clf(f4);
f4.figure_size = [900 800];
f4.background = color("white");
subplot(2,1,1);
plot2d("ln", w', [mag_db(Tyr_A, w)', mag_db(Tyr_B, w)'], [2 5]);
a = gca(); estiliza(a, "|Y/R(jω)|", "ω [rad/s]", "[dB]");
a.data_bounds = [1, -40; 1e5, 5];
legend(["PID-real"; "PI-D-real"], 3);
subplot(2,1,2);
plot2d("ln", w', [mag_db(Tur_A, w)', mag_db(Tur_B, w)'], [2 5]);
a = gca(); estiliza(a, "|U/R(jω)|: esforço de controle por volt de referência", "ω [rad/s]", "[dB]");
a.data_bounds = [1, -10; 1e5, 30];
legend([msprintf("PID-real -> %.1f dB", 20*log10(Kp*(1 + TD*N))); msprintf("PI-D-real -> %.1f dB", 20*log10(Kp))], 4);
xs2png(f4, dir_fig + "/fig4_resposta_frequencia.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
