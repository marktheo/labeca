// =====================================================================
//  COE482 - Trabalho 2026 - Parte IV.b
//  Projeto de um controlador do tipo PI
//
//  Planta (motor + gerador-tacômetro):  G(s) = K / (T s + 1)
//        K = 1.55 V/V ,  T = 0.105 s
//  Controlador PI (ramos P e I do PID-real da Figura 1):
//        C(s) = Kp * (1 + 1/(TI s)) = Kp * (TI s + 1) / (TI s)
//
//  Requisitos:
//    - o sistema nunca deve oscilar, qualquer que seja Kp
//      -> zero do PI entre os polos de malha aberta: T < TI
//    - tempo de acomodação (2%) em torno de 2 s
//      -> polo dominante em s = -p1, com p1 = 4/ts = 2 rad/s
//    - um polo 5 vezes maior que o polo mais próximo do eixo imaginário
//      -> segundo polo em s = -p2 = -5*p1 = -10 rad/s
//
//  Cenário de simulação (mesmo do IV.a):
//    - referência: degrau de 2 V -> 3 V em t_ref = 1 s
//    - distúrbio : frenamento, d = -0.5 somado a u, 3 s após o degrau
//    - saturador : u limitado a [0, 20] V (PWM de 20 V)
//    - condição inicial: equilíbrio com r = 2 V
//
//  Execução:  no console do Scilab ->  exec("IV_b_controlador_PI.sce", -1)
//  As figuras são salvas em ./figuras/ (PNG).
// =====================================================================

clear; clc;
close(winsid());

// ---------------------------------------------------------------------
// 1) Parâmetros da planta e do cenário
// ---------------------------------------------------------------------
K = 1.55;          // ganho estático da planta [V/V]
T = 0.105;         // constante de tempo [s]

r0    = 2;         // valor inicial da referência [V]
r1    = 3;         // valor final da referência [V]
t_ref = 1;         // instante do degrau de referência [s]

D_amp   = 0.5;     // amplitude do distúrbio
D_sinal = -1;      // -1: frenamento (reduz a velocidade); +1: soma direta
t_d     = t_ref + 3;   // distúrbio 3 s após o degrau de referência [s]

u_min = 0;         // limites do saturador (PWM 0..20 V)
u_max = 20;

t_f = 6;           // tempo final de simulação [s]
dt  = 1e-3;        // passo de amostragem da saída [s]

s = poly(0, "s");
G = syslin("c", K / (T*s + 1));

// ---------------------------------------------------------------------
// 2) Projeto de Kp e TI por alocação de polos
//    Eq. característica: 1 + Kp*K*(TI s + 1)/(TI s (T s + 1)) = 0
//      => s^2 + (1 + Kp*K)/T s + Kp*K/(T*TI) = 0
//    Polos desejados: -p1 e -p2  =>  s^2 + (p1+p2) s + p1*p2 = 0
//      (1 + Kp*K)/T  = p1 + p2   =>  Kp = (T*(p1+p2) - 1)/K
//      Kp*K/(T*TI)   = p1*p2     =>  TI = Kp*K/(T*p1*p2)
// ---------------------------------------------------------------------
ts_req = 2;                 // tempo de acomodação desejado [s]
p1 = 4 / ts_req;            // polo dominante (critério 2%: ts ~ 4/p1)
p2 = 5 * p1;                // segundo polo, 5x mais rápido

Kp = (T*(p1 + p2) - 1) / K;
TI = Kp*K / (T*p1*p2);
z  = -1/TI;                 // zero do PI

// Condição de "nunca oscilar para qualquer Kp": zero entre 0 e -1/T
nao_oscila = (TI > T);

// Funções de transferência de malha fechada (sem saturação)
C   = syslin("c", Kp*(TI*s + 1)/(TI*s));
L   = C*G;
Tr  = syslin("c", Kp*K*(TI*s + 1) / (T*TI*s^2 + TI*(1 + Kp*K)*s + Kp*K));  // Y/R
Td  = syslin("c", K*TI*s          / (T*TI*s^2 + TI*(1 + Kp*K)*s + Kp*K));  // Y/D
Tu  = syslin("c", Kp*(TI*s + 1)*(T*s + 1) / (T*TI*s^2 + TI*(1 + Kp*K)*s + Kp*K)); // U/R
polos_mf = roots(T*TI*s^2 + TI*(1 + Kp*K)*s + Kp*K);

// Resposta ao degrau unitário em forma fechada (frações parciais)
//   y(t) = 1 + A1 e^{-p1 t} + A2 e^{-p2 t}
A1 = p1*p2*(1 - TI*p1) / ((-p1)*(p2 - p1));
A2 = p1*p2*(1 - TI*p2) / ((-p2)*(p1 - p2));

// Tempo de acomodação (2%) e de subida (10-90%) teóricos, por busca numérica
tt = 0:1e-5:5;
yy_u = 1 + A1*exp(-p1*tt) + A2*exp(-p2*tt);
fora_u = find(abs(yy_u - 1) > 0.02);
ts_teo = tt(fora_u($) + 1);                       // 1º instante após sair da faixa pela última vez
tr_teo = tt(find(yy_u >= 0.9, 1)) - tt(find(yy_u >= 0.1, 1));
Mp_teo = max(0, max(yy_u) - 1);

// Equilíbrios e esforço de controle
u_eq0  = r0 / K;                       // PI: erro nulo  =>  y = r, u = r/K
u_eq1  = r1 / K;
u_eq2  = (r1 - K*D_sinal*D_amp) / K;   // u compensa o distúrbio:  K(u + d) = r
u_salto = Kp*(r1 - r0);                // salto instantâneo de u (ramo proporcional)

// Efeito do distúrbio: Y/D = (K/T) s / ((s+p1)(s+p2))
//   y_d(t) = d*(K/T)*(e^{-p1 t} - e^{-p2 t})/(p2 - p1)
t_pico_d  = log(p2/p1) / (p2 - p1);
dy_pico_d = D_sinal*D_amp*(K/T)*(exp(-p1*t_pico_d) - exp(-p2*t_pico_d))/(p2 - p1);

mprintf("\n================ IV.b - Controlador PI ================\n");
mprintf("Polos desejados               = %.2f e %.2f rad/s\n", -p1, -p2);
mprintf("Kp                            = %.5f\n", Kp);
mprintf("TI                            = %.5f s\n", TI);
mprintf("Ki = Kp/TI                    = %.5f 1/s\n", Kp/TI);
mprintf("Zero do PI                    = %.4f rad/s\n", z);
mprintf("Polos de malha aberta         = 0 e %.4f rad/s\n", -1/T);
mprintf("TI > T (zero entre os polos)? = %s  -> nunca oscila\n", string(nao_oscila));
mprintf("Polos de malha fechada        = %.4f e %.4f rad/s\n", polos_mf(1), polos_mf(2));
mprintf("Resposta ao degrau unitário   : y(t) = 1 %+.4f e^(-%gt) %+.4f e^(-%gt)\n", A1, p1, A2, p2);
mprintf("Tempo de acomodação 2%% (teo.) = %.4f s\n", ts_teo);
mprintf("Tempo de subida 10-90%% (teo.) = %.4f s\n", tr_teo);
mprintf("Sobressinal (teo.)            = %.4f %%\n", 100*Mp_teo);
mprintf("Erro em regime (degrau)       = 0 (ação integral, sistema tipo 1)\n");
mprintf("\n--- Esforço de controle ---\n");
mprintf("u antes do degrau             = %.4f V\n", u_eq0);
mprintf("salto de u no degrau          = %.4f V\n", u_salto);
mprintf("u em regime após o degrau     = %.4f V\n", u_eq1);
mprintf("u em regime com distúrbio     = %.4f V\n", u_eq2);
mprintf("\n--- Distúrbio ---\n");
mprintf("Pico do desvio de y           = %.4f V em %.4f s após o distúrbio\n", dy_pico_d, t_pico_d);
mprintf("Desvio em regime              = 0 V (ação integral)\n");

// ---------------------------------------------------------------------
// 3) Simulação no tempo (não linear por causa do saturador)
//    Estados: x(1) = y (saída da planta)
//             x(2) = uI (saída do ramo integral, Kp/TI * integral de e)
//    u = sat(Kp*e + uI);   dy/dt = (-y + K(u + d))/T;   duI/dt = Kp*e/TI
// ---------------------------------------------------------------------
function dx = malha_pi(t, x, Kp_, TI_, r_, d_, K_, T_, umin_, umax_)
    e  = r_ - x(1);
    u  = min(max(Kp_*e + x(2), umin_), umax_);
    dx = [(-x(1) + K_*(u + d_)) / T_;
          Kp_*e / TI_];
endfunction

function [t, X] = simula(Kp_, TI_, x0, tseg, rseg, dseg, K_, T_, umin_, umax_, dt_)
    t = []; X = [];
    xi = x0;
    for k = 1:length(tseg)-1
        tk = tseg(k):dt_:tseg(k+1);
        if tk($) < tseg(k+1) then tk = [tk, tseg(k+1)]; end
        Xk = ode(xi, tk(1), tk, list(malha_pi, Kp_, TI_, rseg(k), dseg(k), K_, T_, umin_, umax_));
        if k > 1 then tk = tk(2:$); Xk = Xk(:, 2:$); end
        t = [t, tk]; X = [X, Xk];
        xi = X(:, $);
    end
endfunction

tseg = [0, t_ref, t_d, t_f];
rseg = [r0, r1, r1];
dseg = [0, 0, D_sinal*D_amp];

// Condição inicial: equilíbrio com r = r0  ->  y = r0, uI = r0/K
x0 = [r0; u_eq0];
[t, X] = simula(Kp, TI, x0, tseg, rseg, dseg, K, T, u_min, u_max, dt);
y  = X(1, :);
uI = X(2, :);

r = r0*ones(t);  r(t >= t_ref) = r1;
d = zeros(t);    d(t >= t_d)   = D_sinal*D_amp;
u_nsat = Kp*(r - y) + uI;
u = min(max(u_nsat, u_min), u_max);

// Métricas extraídas da simulação (transição 2 V -> 3 V, antes do distúrbio)
idx = find(t >= t_ref & t < t_d);
ty  = t(idx) - t_ref;  yy = y(idx);
dY  = r1 - r0;                                   // valor final teórico = r1
t10 = ty(find(yy >= r0 + 0.1*dY, 1));
t90 = ty(find(yy >= r0 + 0.9*dY, 1));
fora = find(abs(yy - r1) > 0.02*dY);
ts_sim = ty(fora($) + 1);
idd = find(t >= t_d);
[ymin_d, imin] = min(y(idd));

mprintf("\n--- Métricas da simulação ---\n");
mprintf("Tempo de subida (sim.)        = %.4f s\n", t90 - t10);
mprintf("Tempo de acomodação 2%% (sim.) = %.4f s\n", ts_sim);
mprintf("Sobressinal (sim.)            = %.4f %%\n", 100*max(0, max(yy) - r1)/dY);
mprintf("y antes do distúrbio          = %.4f V (erro = %.2e V)\n", y(idd(1)-1), r1 - y(idd(1)-1));
mprintf("y mínimo após distúrbio       = %.4f V em t = %.3f s\n", ymin_d, t(idd(imin)));
mprintf("y final (sim.)                = %.4f V\n", y($));
mprintf("u máximo (sim.)               = %.4f V  (limite %g V)\n", max(u), u_max);
mprintf("u final (sim.)                = %.4f V\n", u($));
mprintf("Saturador atuou?              = %s\n", string(or(u_nsat > u_max | u_nsat < u_min)));

// ---------------------------------------------------------------------
// 4) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("IV_b_controlador_PI.sce") + "figuras";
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
a = gca(); estiliza(a, msprintf("Referência e saída (PI: Kp = %.4f, TI = %.4f s)", Kp, TI), "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.8; t_f, 3.2];
legend(["r(t)"; "y(t)"], 4);

subplot(3,1,2);
plot(t, u, "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle", "t [s]", "u(t) [V]");
a.data_bounds = [0, 0; t_f, 21];
legend(["u(t)"; "limite 20 V"], 1);

subplot(3,1,3);
plot(t, d, "m-");
a = gca(); estiliza(a, "Distúrbio (frenamento)", "t [s]", "d(t)");
a.data_bounds = [0, -0.7; t_f, 0.2];

xs2png(f1, dir_fig + "/fig1_resposta_PI.png");

// --- Figura 2: detalhe do degrau, com faixa de 2% e ação de controle --
f2 = scf(2); clf(f2);
f2.figure_size = [900 700];
f2.background = color("white");
iz = find(t >= t_ref - 0.2 & t <= t_d);
subplot(2,1,1);
plot(t(iz) - t_ref, r(iz), "k--", t(iz) - t_ref, y(iz), "b-");
plot([-0.2 3], [1 1]*(r1 + 0.02*dY), "g--", [-0.2 3], [1 1]*(r1 - 0.02*dY), "g--");
plot([ts_sim ts_sim], [1.9 r1 - 0.02*dY], "m--");
a = gca(); estiliza(a, msprintf("Degrau 2 V -> 3 V: tr = %.3f s, ts(2%%) = %.3f s", t90 - t10, ts_sim), ..
                    "t - t_ref [s]", "Tensão [V]");
a.data_bounds = [-0.2, 1.9; 3, 3.1];
legend(["r(t)"; "y(t)"; "faixa de 2%"], 4);
subplot(2,1,2);
plot(t(iz) - t_ref, u(iz), "r-");
a = gca(); estiliza(a, "Ação de controle no degrau", "t - t_ref [s]", "u(t) [V]");
a.data_bounds = [-0.2, 1.2; 3, 2.2];
xs2png(f2, dir_fig + "/fig2_detalhe_degrau.png");

// --- Figura 3: família de respostas para vários Kp (TI fixo) ----------
//  Demonstra que, com TI > T, o sistema não oscila para nenhum Kp.
Kp_lista = [0.02, 0.05, Kp, 1, 5];
cores    = ["c", "g", "b", "m", "r"];
tc = 0:1e-3:3;
f3 = scf(3); clf(f3);
f3.figure_size = [900 500];
f3.background = color("white");
leg = [];
for i = 1:length(Kp_lista)
    kk = Kp_lista(i);
    Tri = syslin("c", kk*K*(TI*s + 1) / (T*TI*s^2 + TI*(1 + kk*K)*s + kk*K));
    plot(tc, csim("step", tc, Tri), cores(i) + "-");
    leg = [leg; msprintf("Kp = %.3g", kk)];
end
plot([0 3], [1 1], "k--");
a = gca(); estiliza(a, msprintf("Resposta ao degrau unitário para vários Kp (TI = %.4f s fixo)", TI), "t [s]", "y(t)");
a.data_bounds = [0, 0; 3, 1.1];
legend(leg, 4);
xs2png(f3, dir_fig + "/fig3_familia_Kp.png");

// --- Figura 4: lugar das raízes ---------------------------------------
//  L(s) = Kp * [K (TI s + 1) / (TI s (T s + 1))]
Lk = syslin("c", K*(TI*s + 1) / (TI*s*(T*s + 1)));
f4 = scf(4); clf(f4);
f4.figure_size = [900 500];
f4.background = color("white");
evans(Lk, 50);
a = gca(); remove_legenda(a);
plot(real(polos_mf), imag(polos_mf), "bo");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot([0, -1/T], [0, 0], "rx");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot(z, 0, "ko");
e = gce(); e.children.mark_size = 8;
estiliza(a, "Lugar das raízes do PI (TI fixo, Kp variável)", "Real", "Imaginário");
a.data_bounds = [-24, -4; 2, 4];
xstring(-2.6, 0.6,  "-2");
xstring(-10.6, 0.6, "-10");
xstring(-9.8, -1.0, msprintf("MA: %.2f", -1/T));
xstring(z - 0.3, -1.6, msprintf("zero: %.2f", z));
xstring(-0.4, -1.0, "MA: 0");
xstring(-21, 1.8, "<-- Kp crescente");
xs2png(f4, dir_fig + "/fig4_lugar_raizes.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
