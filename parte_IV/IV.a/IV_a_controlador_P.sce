// =====================================================================
//  COE482 - Trabalho 2026 - Parte IV.a
//  Projeto de um controlador do tipo P (proporcional)
//
//  Planta (motor + gerador-tacômetro):  G(s) = K / (T s + 1)
//        K = 1.55 V/V ,  T = 0.105 s
//
//  Requisito: erro em regime permanente = 5% da amplitude do degrau.
//
//  Cenário de simulação (enunciado da Parte IV):
//    - referência: degrau de 2 V -> 3 V (em t = t_ref)
//    - distúrbio : frenamento do motor, degrau de amplitude 0.5
//                  aplicado 3 s após a mudança da referência,
//                  somado à ação de controle na entrada da planta
//    - saturador : ação de controle limitada a [0, 20] V (PWM de 20 V)
//
//  Execução:  no console do Scilab ->  exec("IV_a_controlador_P.sce", -1)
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
dt  = 1e-4;        // passo de amostragem da saída [s]

s = poly(0, "s");
G = syslin("c", K / (T*s + 1));

// ---------------------------------------------------------------------
// 2) Projeto do ganho Kp
//    Planta tipo 0  ->  Kpos = lim_{s->0} Kp*G(s) = Kp*K
//    e_ss = A / (1 + Kp*K)  =  0.05*A   =>   Kp = (1/0.05 - 1)/K
// ---------------------------------------------------------------------
e_req = 0.05;
Kp = (1/e_req - 1) / K;

// Malha fechada com controlador P:
//   Y/R = Kp*K / (T s + 1 + Kp*K) = Kmf / (Tmf s + 1)
Kmf = Kp*K / (1 + Kp*K);
Tmf = T / (1 + Kp*K);
p_mf = -1 / Tmf;

tr_mf = Tmf * log(9);    // tempo de subida 10%-90% (= 2.197*Tmf)
ts_mf = Tmf * log(50);   // tempo de acomodação, critério 2% (~ 3.91*Tmf)

// Malha aberta, sem controlador (u = r aplicado diretamente na planta)
e_ma  = 1 - K;           // erro relativo (r - y)/r em regime
tr_ma = T * log(9);
ts_ma = T * log(50);

// Malha fechada sem controlador (realimentação unitária, Kp = 1)
Kmf1  = K / (1 + K);
Tmf1  = T / (1 + K);
e_mf1 = 1 / (1 + K);
tr_mf1 = Tmf1 * log(9);
ts_mf1 = Tmf1 * log(50);

// Estimativas do esforço de controle e do efeito do distúrbio
y_eq0   = Kmf * r0;                          // equilíbrio antes do degrau
u_pico  = Kp * (r1 - y_eq0);                 // ação no instante do degrau
y_eq1   = Kmf * r1;                          // equilíbrio após o degrau
dy_dist = K / (1 + Kp*K) * D_sinal * D_amp;  // desvio causado pelo distúrbio
y_eq2   = y_eq1 + dy_dist;
u_eq2   = Kp * (r1 - y_eq2);

mprintf("\n================ IV.a - Controlador P ================\n");
mprintf("Kp                           = %.4f\n", Kp);
mprintf("Polo de malha aberta         = %.4f rad/s\n", -1/T);
mprintf("Polo de malha fechada        = %.4f rad/s\n", p_mf);
mprintf("Ganho DC de malha fechada    = %.4f\n", Kmf);
mprintf("Constante de tempo MF (Tmf)  = %.5f s\n", Tmf);
mprintf("Tempo de subida 10-90%%       = %.5f s  (%.2f ms)\n", tr_mf, 1000*tr_mf);
mprintf("Tempo de acomodação (2%%)     = %.5f s  (%.2f ms)\n", ts_mf, 1000*ts_mf);
mprintf("\n--- Comparação de erros em regime (degrau unitário) ---\n");
mprintf("Malha aberta sem controle    : e = %+.2f%%  (y = %.2f*r)\n", 100*e_ma, K);
mprintf("Malha fechada sem controle   : e = %+.2f%%\n", 100*e_mf1);
mprintf("Malha fechada com P          : e = %+.2f%%\n", 100*(1-Kmf));
mprintf("\n--- Tempos (subida / acomodação 2%%) ---\n");
mprintf("Malha aberta                 : %.4f s / %.4f s\n", tr_ma, ts_ma);
mprintf("Malha fechada sem controle   : %.4f s / %.4f s\n", tr_mf1, ts_mf1);
mprintf("Malha fechada com P          : %.4f s / %.4f s\n", tr_mf, ts_mf);
mprintf("\n--- Esforço de controle / distúrbio ---\n");
mprintf("y antes do degrau            = %.4f V\n", y_eq0);
mprintf("u máximo (no degrau)         = %.4f V  (limite: %g V)\n", u_pico, u_max);
mprintf("y após degrau (sem dist.)    = %.4f V\n", y_eq1);
mprintf("Desvio por distúrbio         = %+.4f V\n", dy_dist);
mprintf("y final (com distúrbio)      = %.4f V\n", y_eq2);
mprintf("u final (com distúrbio)      = %.4f V\n", u_eq2);

// ---------------------------------------------------------------------
// 3) Simulação no tempo (não linear por causa do saturador)
//    dy/dt = ( -y + K*( sat(Kp*(r - y)) + d ) ) / T
//    Integração por trechos, entre as descontinuidades de r(t) e d(t).
// ---------------------------------------------------------------------
function dy = planta_mf(t, y, Kp_, r_, d_, K_, T_, umin_, umax_)
    u  = min(max(Kp_*(r_ - y), umin_), umax_);
    dy = (-y + K_*(u + d_)) / T_;
endfunction

function [t, y] = simula(Kp_, y0, tseg, rseg, dseg, K_, T_, umin_, umax_, dt_)
    // tseg: [t0 t1 ... tn]; rseg/dseg: valores constantes em cada trecho
    t = []; y = [];
    yi = y0;
    for k = 1:length(tseg)-1
        tk = tseg(k):dt_:tseg(k+1);
        if tk($) < tseg(k+1) then tk = [tk, tseg(k+1)]; end
        yk = ode(yi, tk(1), tk, list(planta_mf, Kp_, rseg(k), dseg(k), K_, T_, umin_, umax_));
        if k > 1 then  // evita duplicar o ponto de fronteira
            tk = tk(2:$); yk = yk(2:$);
        end
        t = [t, tk]; y = [y, yk];
        yi = y($);
    end
endfunction

tseg = [0, t_ref, t_d, t_f];
rseg = [r0, r1, r1];
dseg = [0, 0, D_sinal*D_amp];

// Condição inicial: sistema em equilíbrio com r = r0 (antes do degrau)
[t, y] = simula(Kp, y_eq0, tseg, rseg, dseg, K, T, u_min, u_max, dt);

r = r0*ones(t);  r(t >= t_ref) = r1;
d = zeros(t);    d(t >= t_d)   = D_sinal*D_amp;
u = min(max(Kp*(r - y), u_min), u_max);

// Métricas extraídas da simulação (transição 2 V -> 3 V, sem distúrbio)
idx  = find(t >= t_ref & t < t_d);
ty   = t(idx) - t_ref;
yy   = y(idx);
yi_  = yy(1);  yf_ = yy($);
dY   = yf_ - yi_;
t10  = ty(find(yy >= yi_ + 0.1*dY, 1));
t90  = ty(find(yy >= yi_ + 0.9*dY, 1));
fora = find(abs(yy - yf_) > 0.02*abs(dY));
ts_sim = ty(fora($) + 1);
e_sim = (r1 - yf_);

mprintf("\n--- Métricas da simulação ---\n");
mprintf("Tempo de subida (sim.)       = %.5f s\n", t90 - t10);
mprintf("Tempo de acomodação 2%% (sim) = %.5f s\n", ts_sim);
mprintf("Erro antes do distúrbio      = %.4f V  (%.2f%% de r = %g V; %.2f%% do degrau de %g V)\n", ..
        e_sim, 100*e_sim/r1, r1, 100*(r1 - r0 - dY)/(r1 - r0), r1 - r0);
mprintf("u máximo (sim.)              = %.4f V\n", max(u));
mprintf("Saturador atuou?             = %s\n", string(or(Kp*(r - y) > u_max | Kp*(r - y) < u_min)));
mprintf("y final (sim.)               = %.4f V\n", y($));

// ---------------------------------------------------------------------
// 4) Figuras
// ---------------------------------------------------------------------
dir_fig = get_absolute_file_path("IV_a_controlador_P.sce") + "figuras";
if ~isdir(dir_fig) then mkdir(dir_fig); end

function estiliza(a, titulo, xl, yl)
    a.title.text = titulo;  a.title.font_size = 3;
    a.x_label.text = xl;    a.x_label.font_size = 3;
    a.y_label.text = yl;    a.y_label.font_size = 3;
    a.font_size = 2;
    a.grid = [1 1] * color("gray85");
    // engrossa todas as curvas do eixo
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

// --- Figura 1: referência, saída, ação de controle e distúrbio -------
f1 = scf(1); clf(f1);
f1.figure_size = [900 900];
f1.background = color("white");

subplot(3,1,1);
plot(t, r, "k--", t, y, "b-");
a = gca(); estiliza(a, "Referência e saída (controlador P, Kp = " + msprintf("%.3f", Kp) + ")", "t [s]", "Tensão [V]");
a.data_bounds = [0, 1.6; t_f, 3.3];
legend(["r(t)"; "y(t)"], 4);

subplot(3,1,2);
plot(t, u, "r-", [0 t_f], [u_max u_max], "k:");
a = gca(); estiliza(a, "Ação de controle", "t [s]", "u(t) [V]");
a.data_bounds = [0, -1; t_f, 21];
legend(["u(t)"; "limite 20 V"], 1);

subplot(3,1,3);
plot(t, d, "m-");
a = gca(); estiliza(a, "Distúrbio (frenamento)", "t [s]", "d(t)");
a.data_bounds = [0, -0.7; t_f, 0.2];

xs2png(f1, dir_fig + "/fig1_resposta_P.png");

// --- Figura 2: zoom no degrau, com marcas de 10% e 90% ---------------
f2 = scf(2); clf(f2);
f2.figure_size = [900 500];
f2.background = color("white");
iz = find(t >= t_ref - 0.01 & t <= t_ref + 0.06);
plot(t(iz) - t_ref, r(iz), "k--", t(iz) - t_ref, y(iz), "b-");
y10 = yi_ + 0.1*dY; y90 = yi_ + 0.9*dY;
plot([t10 t10], [1.8 y10], "g--", [t90 t90], [1.8 y90], "g--");
plot([-0.01 0.06], [y10 y10], "g--", [-0.01 0.06], [y90 y90], "g--");
a = gca(); estiliza(a, "Zoom no degrau 2 V -> 3 V: tr = " + msprintf("%.2f ms", 1000*(t90-t10)), "t - t_ref [s]", "Tensão [V]");
a.data_bounds = [-0.01, 1.8; 0.06, 3.1];
legend(["r(t)"; "y(t)"; "níveis 10% / 90%"], 4);
xs2png(f2, dir_fig + "/fig2_zoom_subida.png");

// --- Figura 3: comparação MA x MF sem controle x MF com P ------------
//  (degrau 2 V -> 3 V a partir do equilíbrio, sem distúrbio)
tc = 0:dt:1;
y_ma  = csim("step", tc, G)                    * (r1 - r0) + K*r0;
y_mf1 = csim("step", tc, syslin("c", K/(T*s + 1 + K)))   * (r1 - r0) + Kmf1*r0;
y_mfp = csim("step", tc, syslin("c", Kp*K/(T*s + 1 + Kp*K))) * (r1 - r0) + Kmf*r0;
f3 = scf(3); clf(f3);
f3.figure_size = [900 500];
f3.background = color("white");
plot(tc, r1*ones(tc), "k--", tc, y_ma, "r-", tc, y_mf1, "m-", tc, y_mfp, "b-");
a = gca(); estiliza(a, "Comparação: degrau de referência 2 V -> 3 V", "t [s]", "y(t) [V]");
a.data_bounds = [0, 0.5; 1, 5];
legend(["r = 3 V"; "Malha aberta (sem controle)"; "Malha fechada sem controle"; "Malha fechada com P"], 4);
xs2png(f3, dir_fig + "/fig3_comparacao.png");

// --- Figura 4: lugar das raízes ---------------------------------------
f4 = scf(4); clf(f4);
f4.figure_size = [900 500];
f4.background = color("white");
evans(G, 15);
a = gca();
for i = size(a.children, "*"):-1:1   // remove a legenda padrão (em inglês)
    if a.children(i).type == "Legend" then delete(a.children(i)); end
end
plot(p_mf, 0, "bo");
e = gce(); e.children.mark_size = 10; e.children.thickness = 2;
plot(-1/T, 0, "rx");
a = gca(); estiliza(a, "Lugar das raízes de Kp*G(s)", "Real", "Imaginário");
a.data_bounds = [-220, -20; 10, 20];
xstring(p_mf - 5, 3, msprintf("Kp = %.2f: s = %.1f", Kp, p_mf));
xstring(-1/T - 5, 3, msprintf("MA: s = %.2f", -1/T));
xstring(-110, -8, "<-- sentido de Kp crescente");
xs2png(f4, dir_fig + "/fig4_lugar_raizes.png");

mprintf("\nFiguras salvas em: %s\n", dir_fig);
