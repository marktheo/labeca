// =====================================================================
//  COE482 - Parte IV.a - Gera o diagrama Xcos do controlador P
//
//  Monta programaticamente o mesmo diagrama descrito em xcos.md,
//  salva em IV_a_controlador_P.zcos e o simula, comparando o resultado
//  com o do script IV_a_controlador_P.sce.
//
//  Execução:  exec("IV_a_gera_xcos.sce", -1)
//  Depois, para abrir o diagrama:  xcos("IV_a_controlador_P.zcos")
// =====================================================================

clear;
loadXcosLibs(); loadScicos();

dir_base = get_absolute_file_path("IV_a_gera_xcos.sce");
arq_zcos = dir_base + "IV_a_controlador_P.zcos";

// ---------------------------------------------------------------------
// Contexto do diagrama (Simulação -> Definir contexto)
// ---------------------------------------------------------------------
contexto = [
    "K = 1.55;          // ganho da planta [V/V]"
    "T = 0.105;         // constante de tempo [s]"
    "Kp = (1/0.05 - 1)/K;  // ganho do controlador P"
    "r0 = 2; r1 = 3; t_ref = 1;   // degrau de referência"
    "D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio"
    "u_min = 0; u_max = 20;       // saturador (PWM 20 V)"
    "y0 = Kp*K/(1 + Kp*K)*r0;     // equilíbrio inicial da saída"
];

scs_m = scicos_diagram();
scs_m.props.title = "IV_a_controlador_P";
scs_m.props.tf = 6;
scs_m.props.context = contexto;
scs_m.props.tol = [1e-6; 1e-8; 1e-10; 1e-3; 0; 0; 0];  // atol rtol ttol deltat scale solver(0=LSodar) hmax

// Utilitários --------------------------------------------------------
function blk = posiciona(blk, x, y, w, h)
    blk.graphics.orig = [x, y];
    blk.graphics.sz   = [w, h];
endfunction

function blk = degrau(tstep, vi, vf)
    // STEP_FUNCTION é um superbloco; o bloco STEP fica dentro dele
    blk = STEP_FUNCTION("define");
    sb  = blk.model.rpar;
    st  = sb.objs(1);
    st.graphics.exprs = [tstep; vi; vf];
    sb.objs(1) = st;
    blk.model.rpar = sb;
endfunction

function blk = portas_entrada(blk, tam)
    // ajusta o número de portas de entrada (modelo + parte gráfica)
    n = size(tam, "*");
    gr = blk.graphics;
    gr.pin = zeros(n, 1);
    gr.in_implicit = emptystr(n, 1) + "E";
    blk.graphics = gr;
    md = blk.model;
    md.in = tam(:); md.in2 = ones(n, 1); md.intyp = ones(n, 1);
    blk.model = md;
endfunction

// Blocos --------------------------------------------------------------
// 1  Referência r(t): 2 V -> 3 V em t_ref
b = degrau("t_ref", "r0", "r1");             b = posiciona(b,  40, 200, 40, 40);  scs_m.objs(1) = b;
// 2  Split de r
b = SPLIT_f("define");                       b = posiciona(b, 110, 220, 7, 7);    scs_m.objs(2) = b;
// 3  Somador do erro e = r - y
b = SUMMATION("define"); b.graphics.exprs = ["1"; "[1;-1]"; "0"];
                                              b = posiciona(b, 160, 200, 40, 40);  scs_m.objs(3) = b;
// 4  Ganho Kp
b = GAINBLK_f("define"); b.graphics.exprs = "Kp";
                                              b = posiciona(b, 240, 200, 40, 40);  scs_m.objs(4) = b;
// 5  Saturador [u_min, u_max]
b = SATURATION("define"); b.graphics.exprs = ["u_max"; "u_min"; "1"];
                                              b = posiciona(b, 320, 200, 40, 40);  scs_m.objs(5) = b;
// 6  Split de u
b = SPLIT_f("define");                       b = posiciona(b, 390, 220, 7, 7);    scs_m.objs(6) = b;
// 7  Distúrbio d(t): 0 -> D_sinal*D_amp em t_d
b = degrau("t_d", "0", "D_sinal*D_amp");     b = posiciona(b, 400, 320, 40, 40);  scs_m.objs(7) = b;
// 8  Split de d
b = SPLIT_f("define");                       b = posiciona(b, 450, 300, 7, 7);    scs_m.objs(8) = b;
// 9  Somador u + d
b = SUMMATION("define"); b.graphics.exprs = ["1"; "[1;1]"; "0"];
                                              b = posiciona(b, 440, 200, 40, 40);  scs_m.objs(9) = b;
// 10 Planta G(s) = K/(T s + 1) em espaço de estados, com x0 = y0
b = CLSS("define"); b.graphics.exprs = ["-1/T"; "K/T"; "1"; "0"; "y0"];
                                              b = posiciona(b, 520, 200, 60, 40);  scs_m.objs(10) = b;
// 11 Split de y
b = SPLIT_f("define");                       b = posiciona(b, 620, 220, 7, 7);    scs_m.objs(11) = b;
// 12 MUX [r; y] para o primeiro eixo do scope
b = MUX("define"); b.graphics.exprs = "2";    b = posiciona(b, 680, 130, 10, 40);  scs_m.objs(12) = b;
// 13 Scope de 3 eixos: [r y], u, d
b = CMSCOPE("define");
b.graphics.exprs = ["2 1 1"; "1 3 5 2"; "-1"; "[]"; "[]"; ..
                    "1.5 -1 -0.7"; "3.5 21 0.2"; "6 6 6"; "20000"; "0"; "IV.a - controlador P"];
b = portas_entrada(b, [2; 1; 1]);   // 3 portas de entrada
                                              b = posiciona(b, 760, 100, 40, 60);  scs_m.objs(13) = b;
// 14 Relógio do scope
b = CLOCK_c("define");
sb = b.model.rpar; ev = sb.objs(2); ev.graphics.exprs = ["0.001"; "0"]; sb.objs(2) = ev;
b.model.rpar = sb; b.graphics.exprs = ["0.001"; "0"];
                                              b = posiciona(b, 760, 260, 40, 40);  scs_m.objs(14) = b;
// 15 MUX [r; y; u; d] para exportar ao workspace (opcional)
b = MUX("define"); b.graphics.exprs = "4"; b = portas_entrada(b, -[1:4]'); b.model.ipar = 4;    b = posiciona(b, 680, 20, 10, 60);   scs_m.objs(15) = b;
// 16 To workspace (variável "sinais_IVa")
b = TOWS_c("define"); b.graphics.exprs = ["20000"; "sinais_IVa"; "0"];
                                              b = posiciona(b, 760, 20, 40, 40);   scs_m.objs(16) = b;
// 17 Relógio do To workspace
b = CLOCK_c("define");
sb = b.model.rpar; ev = sb.objs(2); ev.graphics.exprs = ["0.001"; "0"]; sb.objs(2) = ev;
b.model.rpar = sb; b.graphics.exprs = ["0.001"; "0"];
                                              b = posiciona(b, 840, 60, 40, 40);   scs_m.objs(17) = b;

// Ligações -------------------------------------------------------------
function scs_m = liga(scs_m, de, pde, para, ppara, evento)
    if evento then ct = [5, -1]; else ct = [1, 1]; end
    l = scicos_link(xx = [], yy = [], ct = ct, from = [de, pde, 0], to = [para, ppara, 1]);
    scs_m.objs($+1) = l;
endfunction

scs_m = liga(scs_m,  1, 1,  2, 1, %f);   // r -> split r
scs_m = liga(scs_m,  2, 1,  3, 1, %f);   // r -> somador (+)
scs_m = liga(scs_m,  2, 2, 12, 1, %f);   // r -> MUX scope
scs_m = liga(scs_m,  2, 3, 15, 1, %f);   // r -> MUX workspace
scs_m = liga(scs_m,  3, 1,  4, 1, %f);   // e -> Kp
scs_m = liga(scs_m,  4, 1,  5, 1, %f);   // Kp*e -> saturador
scs_m = liga(scs_m,  5, 1,  6, 1, %f);   // u -> split u
scs_m = liga(scs_m,  6, 1,  9, 1, %f);   // u -> somador u+d
scs_m = liga(scs_m,  6, 2, 13, 2, %f);   // u -> scope (eixo 2)
scs_m = liga(scs_m,  6, 3, 15, 3, %f);   // u -> MUX workspace
scs_m = liga(scs_m,  7, 1,  8, 1, %f);   // d -> split d
scs_m = liga(scs_m,  8, 1,  9, 2, %f);   // d -> somador u+d
scs_m = liga(scs_m,  8, 2, 13, 3, %f);   // d -> scope (eixo 3)
scs_m = liga(scs_m,  8, 3, 15, 4, %f);   // d -> MUX workspace
scs_m = liga(scs_m,  9, 1, 10, 1, %f);   // u+d -> planta
scs_m = liga(scs_m, 10, 1, 11, 1, %f);   // y -> split y
scs_m = liga(scs_m, 11, 1,  3, 2, %f);   // y -> somador (-)
scs_m = liga(scs_m, 11, 2, 12, 2, %f);   // y -> MUX scope
scs_m = liga(scs_m, 11, 3, 15, 2, %f);   // y -> MUX workspace
scs_m = liga(scs_m, 12, 1, 13, 1, %f);   // [r y] -> scope (eixo 1)
scs_m = liga(scs_m, 15, 1, 16, 1, %f);   // [r y u d] -> workspace
scs_m = liga(scs_m, 14, 1, 13, 1, %t);   // relógio -> scope
scs_m = liga(scs_m, 17, 1, 16, 1, %t);   // relógio -> workspace

// Salva o diagrama -----------------------------------------------------
xcosDiagramToScilab(arq_zcos, scs_m);
mprintf("Diagrama salvo em: %s\n", arq_zcos);

// Simula (sem abrir a interface) ---------------------------------------
Info = scicos_simulate(scs_m, list(), "nw");

if isdef("sinais_IVa") then
    tx = sinais_IVa.time;  X = sinais_IVa.values;    // colunas: r y u d
    rx = X(:,1); yx = X(:,2); ux = X(:,3);
    mprintf("\n--- Resultado da simulação Xcos ---\n");
    mprintf("y antes do degrau (t=0.9 s)  = %.4f V\n", yx(find(tx >= 0.9, 1)));
    mprintf("y antes do dist. (t=3.9 s)   = %.4f V\n", yx(find(tx >= 3.9, 1)));
    mprintf("y final (t=6 s)              = %.4f V\n", yx($));
    mprintf("u máximo                     = %.4f V\n", max(ux));
    i1 = find(tx >= 1 & tx < 4); t1 = tx(i1) - 1; y1 = yx(i1);
    dY = y1($) - y1(1);
    mprintf("tempo de subida 10-90%%       = %.4f s (resolução de 1 ms)\n", ..
            t1(find(y1 >= y1(1) + 0.9*dY, 1)) - t1(find(y1 >= y1(1) + 0.1*dY, 1)));
end
