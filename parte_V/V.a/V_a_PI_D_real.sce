// =====================================================================
//  COE482 - Trabalho 2026 - Parte V.a
//  Abstração da arquitetura PI-D-real
//
//  Planta (motor + gerador-tacômetro):  G(s) = K / (T s + 1)
//        K = 1.55 V/V ,  T = 0.105 s
//
//  PI-D ideal (Figura 2 do enunciado): a ação derivativa atua só sobre a
//  saída medida ym = y + n, não sobre o erro:
//        U = Kp * [ (1 + 1/(TI s)) E  -  TD s Ym ]
//
//  PI-D-real: o derivador ideal TD*s é trocado pelo ramo D "real" da
//  Figura 1 (TD -> somador -> N, com integrador 1/s na realimentação),
//  que implementa a derivada filtrada TD*N*s/(s+N):
//        U = Kp * [ (1 + 1/(TI s)) (R - Ym)  -  TD N s/(s+N) Ym ]
//          = C_PI(s) R  -  C_PID(s) Ym
//  com C_PI  = Kp (1 + 1/(TI s))                       (só na referência)
//      C_PID = Kp (1 + 1/(TI s) + TD N s/(s+N))        (= PID-real do IV.d)
//
//  Consequências verificadas aqui:
//    - mesmo polinômio característico do PID-real (mesmos polos de MF);
//    - Y/D, Y/N e U/N idênticos aos do PID-real;
//    - só Y/R e U/R mudam: sem "chute derivativo" no degrau.
//  Parâmetros: os do PID projetado no IV.d (pedido no V.b).
//
//  Cenário de simulação (mesmo da Parte IV):
//    - referência: degrau de 2 V -> 3 V em t_ref = 1 s
//    - distúrbio : frenamento, d = -0.5 somado a u, 3 s após o degrau
//    - ruído de medição: n = 0 (será tratado no V.c)
//    - saturador : u limitado a [0, 20] V
//    - condição inicial: equilíbrio com r = 2 V
//
//  Execução:  no console do Scilab ->  exec("V_a_PI_D_real.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Planta, cenário e parâmetros do controlador (IV.d)
// ---------------------------------------------------------------------
K = 1.55;  T = 0.105;

r0    = 2;  r1 = 3;  t_ref = 1;
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;
u_min = 0;  u_max = 20;
t_f   = 6;
dt    = 1e-4;

Kp = 13.4557;      // IV.d (ts = 50 ms, Mp = 10 % com o PID-real)
TI = 0.015094;     // [s]
TD = 0.001822;     // [s]
N  = 200;          // polo do filtro derivativo [rad/s]

s = poly(0, "s");
G = K/(T*s + 1);

// ---------------------------------------------------------------------
// 2) Funções de transferência: PID-real x PI-D-real
// ---------------------------------------------------------------------
C_PI  = Kp*(1 + 1/(TI*s));
C_D   = Kp*TD*N*s/(s + N);          // ramo D real (com o Kp que vem depois)
C_PID = C_PI + C_D;                  // controlador da realimentação

// PID-real: U = C_PID (R - Ym)    | PI-D-real: U = C_PI R - C_PID Ym
S    = 1/(1 + C_PID*G);              // função de sensibilidade (igual nos dois)
Tyr_PID  = syslin("c", C_PID*G*S);
Tyr_PID_D = syslin("c", C_PI*G*S);
Tur_PID  = syslin("c", C_PID*S);
Tur_PID_D = syslin("c", C_PI*S);
Tyd      = syslin("c", G*S);         // igual nas duas arquiteturas
Tyn      = syslin("c", -C_PID*G*S);  // igual nas duas arquiteturas
Tun      = syslin("c", -C_PID*S);    // igual nas duas arquiteturas

den_PID  = Tyr_PID.den / coeff(Tyr_PID.den, degree(Tyr_PID.den));
den_PID_D = Tyr_PID_D.den / coeff(Tyr_PID_D.den, degree(Tyr_PID_D.den));

mprintf("\n================ V.a - Arquitetura PI-D-real ================\n");
mprintf("Parâmetros (IV.d): Kp = %.4f, TI = %.6f s, TD = %.6f s, N = %g rad/s\n", Kp, TI, TD, N);
mprintf("\nPolos de MF (PID-real)  : "); mprintf("%.3f%+.3fj  ", real(roots(den_PID)), imag(roots(den_PID)));
mprintf("\nPolos de MF (PI-D-real) : "); mprintf("%.3f%+.3fj  ", real(roots(den_PID_D)), imag(roots(den_PID_D)));
mprintf("\nZeros de Y/R (PID-real) : "); mprintf("%.3f%+.3fj  ", real(roots(Tyr_PID.num)), imag(roots(Tyr_PID.num)));
mprintf("\nZeros de Y/R (PI-D-real): "); mprintf("%.3f%+.3fj  ", real(roots(Tyr_PID_D.num)), imag(roots(Tyr_PID_D.num)));
mprintf("\n-1/TI = %.3f ;  -N = %g\n", -1/TI, -N);

// Ganho de alta frequência de U/R: salto de u no degrau (Teorema do Valor Inicial)
uinf_PID  = horner(Tur_PID,  1e9);
uinf_PID_D = horner(Tur_PID_D, 1e9);
mprintf("\nSalto de u por volt de degrau: PID-real = %.4f V (= Kp(1+TD N)),  PI-D-real = %.4f V (= Kp)\n", ..
        uinf_PID, uinf_PID_D);
mprintf("Ganho de alta frequência do ruído em u (|U/N|, s -> inf) = %.4f (igual nas duas)\n", abs(horner(Tun, 1e9)));

// ---------------------------------------------------------------------
// 3) Simulação não linear do PI-D-real (fiel à Figura 2 + ramo D real)
//    Estados: x(1) = y ; x(2) = xI (saída de 1/(TI s), antes do Kp) ;
//             x(3) = xD (integrador da realimentação do ramo D)
//    ym = y + n ;  e = r - ym
//    vD = N*(TD*ym - xD),  dxD/dt = vD      (derivada filtrada de ym)
//    dxI/dt = e/TI
//    u = sat( Kp*(e + xI - vD) ) ;  dy/dt = (-y + K(u + d))/T
// ---------------------------------------------------------------------
function dx = malha_pid_d(t, x, Kp_, TI_, TD_, N_, r_, d_, n_, K_, T_, umin_, umax_)
    ym = x(1) + n_;
    e  = r_ - ym;
    vD = N_*(TD_*ym - x(3));
    u  = min(max(Kp_*(e + x(2) - vD), umin_), umax_);
    dx = [(-x(1) + K_*(u + d_)) / T_;
          e/TI_;
          vD];
endfunction

function [t, X] = simula(Kp_, TI_, TD_, N_, x0, tseg, rseg, dseg, K_, T_, umin_, umax_, dt_)
    t = []; X = [];
    xi = x0;
    for k = 1:length(tseg)-1
        tk = tseg(k):dt_:tseg(k+1);
        if tk($) < tseg(k+1) then tk = [tk, tseg(k+1)]; end
        Xk = ode(xi, tk(1), tk, list(malha_pid_d, Kp_, TI_, TD_, N_, rseg(k), dseg(k), 0, K_, T_, umin_, umax_));
        if k > 1 then tk = tk(2:$); Xk = Xk(:, 2:$); end
        t = [t, tk]; X = [X, Xk];
        xi = X(:, $);
    end
endfunction

function u = acao(Kp_, TI_, TD_, N_, r, X, umin_, umax_)
    ym = X(1, :);
    e  = r - ym;
    u  = min(max(Kp_*(e + X(2, :) - N_*(TD_*ym - X(3, :))), umin_), umax_);
endfunction

// Equilíbrio com r = r0: e = 0, y = r0, Kp*xI = u = r0/K, vD = 0 -> xD = TD*y
u_eq0 = r0/K;
x0 = [r0; u_eq0/Kp; TD*r0];
mprintf("\nCondições iniciais (equilíbrio): y0 = %.4f V, xI0 = u0/Kp = %.6f, xD0 = TD*y0 = %.6f\n", x0(1), x0(2), x0(3));

// 3.1) Verificação fina do degrau (passo 1 us)
tt = 0:1e-6:0.12;
XX = ode(x0, 0, tt, list(malha_pid_d, Kp, TI, TD, N, r1, 0, 0, K, T, u_min, u_max));
yy = XX(1, :);
uu = acao(Kp, TI, TD, N, r1*ones(tt), XX, -%inf, %inf);
dY = r1 - r0;
[ymx, ip] = max(yy);
fora = find(abs(yy - r1) > 0.02*dY);
i10 = find(yy >= r0 + 0.1*dY, 1); i90 = find(yy >= r0 + 0.9*dY, 1);
Mp_nl = (ymx - r1)/dY;  ts_nl = tt(fora($) + 1);  tr_nl = tt(i90) - tt(i10);
mprintf("\n--- Degrau 2 -> 3 V (simulação não linear, PI-D-real) ---\n");
mprintf("Mp = %.2f %%, tp = %.2f ms, ts = %.2f ms, tr = %.2f ms\n", 100*Mp_nl, 1000*tt(ip), 1000*ts_nl, 1000*tr_nl);
mprintf("u: antes = %.4f V, máx = %.4f V, mín = %.4f V\n", u_eq0, max(uu), min(uu));
// Conferência com a função de transferência linear
yl = r0 + dY*csim("step", tt, Tyr_PID_D);
mprintf("Diferença máxima entre ode e Y/R linear = %.2e V\n", max(abs(yl - yy)));

// 3.2) Cenário completo de 6 s
tseg = [0, t_ref, t_d, t_f];
rseg = [r0, r1, r1];
dseg = [0, 0, D_sinal*D_amp];
[t, X] = simula(Kp, TI, TD, N, x0, tseg, rseg, dseg, K, T, u_min, u_max, dt);
y = X(1, :);
r = r0*ones(t);  r(t >= t_ref) = r1;
d = zeros(t);    d(t >= t_d)   = D_sinal*D_amp;
u = acao(Kp, TI, TD, N, r, X, u_min, u_max);
idd = find(t >= t_d);
mprintf("\n--- Cenário completo ---\n");
mprintf("y antes do degrau = %.4f V; antes do distúrbio = %.4f V; final = %.4f V\n", ..
        y(find(t >= t_ref, 1) - 1), y(idd(1) - 1), y($));
mprintf("u máx = %.4f V; u antes do distúrbio = %.4f V; u final = %.4f V\n", max(u), u(idd(1) - 1), u($));
tdd = 0:1e-5:0.3;
dyd = D_sinal*D_amp*csim("step", tdd, Tyd);
[dmin, idm] = min(dyd);
mprintf("Desvio máximo pelo distúrbio = %.4f V em %.2f ms (igual ao PID-real)\n", dmin, 1000*tdd(idm));

// ---------------------------------------------------------------------
// 4) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("V_a_PI_D_real.sce") + "figuras";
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

// --- Figura 1: cenário completo com o PI-D-real ------------------------
f1 = scf(1); clf(f1);
f1.figure_size = [900 900];
f1.background = color("white");
subplot(3,1,1);
plot(t, r, "k--", t, y, "b-");
a = gca(); estiliza(a, msprintf("Referência e saída (PI-D-real: Kp = %.3f, TI = %.2f ms, TD = %.3f ms, N = %g)", ..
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
xs2png(f1, dir_fig + "/fig1_resposta_PI_D_real.png");

// --- Figura 2: derivador ideal x real (ramo D) -------------------------
w  = logspace(0, 5, 600);           // rad/s
Hid = TD*w;                          // |TD jw|
Hre = TD*N*w ./ sqrt(w.^2 + N^2);    // |TD N jw/(jw + N)|
f2 = scf(2); clf(f2);
f2.figure_size = [900 450];
f2.background = color("white");
plot2d("ln", w', [20*log10(Hid)', 20*log10(Hre)'], [2 5]);
a = gca(); estiliza(a, "Ramo derivativo: ideal TD s x real TD N s/(s+N)", "ω [rad/s]", "|H(jω)| [dB]");
plot([N N], [-40 20], "k:");
a.data_bounds = [1, -60; 1e5, 50];
legend(["ideal: cresce 20 dB/déc sem limite"; msprintf("real: satura em TD·N = %.3f (%.1f dB)", TD*N, 20*log10(TD*N)); msprintf("ω = N = %g rad/s", N)], 2);
xs2png(f2, dir_fig + "/fig2_derivador_ideal_real.png");

// --- Figura 3: mapa de polos e zeros de Y/R ----------------------------
pp = roots(den_PID);
z1 = roots(Tyr_PID.num); z2 = roots(Tyr_PID_D.num);
f3 = scf(3); clf(f3);
f3.figure_size = [900 500];
f3.background = color("white");
plot(real(pp), imag(pp), "kx");
e = gce(); e.children.mark_size = 12; e.children.thickness = 2;
plot(real(z1), imag(z1), "bo");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot(real(z2), imag(z2), "rs");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
a = gca(); estiliza(a, "Y/R: mesmos polos, zeros diferentes", "Real", "Imaginário");
a.data_bounds = [-380, -80; 10, 80];
legend(["polos de MF (iguais nas duas)"; "zeros de Y/R: PID-real"; "zeros de Y/R: PI-D-real"], 2);
xs2png(f3, dir_fig + "/fig3_polos_zeros.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
