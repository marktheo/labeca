# V.b — Montagem da comparação PID-real × PI-D-real no Xcos

A ideia é montar **as duas malhas no mesmo diagrama**, alimentadas pela mesma referência, e
comparar $y$ e $u$ nos mesmos eixos do scope. Cada malha tem a sua própria cópia da planta. Não
há distúrbio nem ruído, então os somadores de $d$ e $n$ podem ser omitidos.

- **Malha A, PID-real:** é a montagem do [IV.d/xcos.md](../../parte_IV/IV.d/xcos.md) sem o
  somador do distúrbio.
- **Malha B, PI-D-real:** é a montagem do [V.a/xcos.md](../V.a/xcos.md) sem o somador do
  distúrbio e sem o somador do ruído.

## 1. Diagrama de blocos

```
                       Malha A: PID-real (IV.d, sem distúrbio)
               ┌──►( + )──►[ PID-real: Kp → P / I / D ]──►[SAT]──●──►[ CLSS A ]──●──► yA
               │     ▲ −                                         │ uA             │
               │     └───────────────────────────────────────────┼────────────────┘
 r(t)          │
STEP ──────────●       Malha B: PI-D-real (V.a, sem distúrbio e sem ruído)
 2→3 V         ├──►( + )──►[ direto + 1/TI ]──►( + )──►[ Kp ]──►[SAT]──●──►[ CLSS B ]──●──► yB
               │     ▲ −                         ▲ − vD                 │ uB             │
               │     │                  [ ramo D real ]◄────────────────┼────────────────┤
               │     └──────────────────────────────────────────────────┼────────────────┘
               │
               └──► r

   r, yA, yB ─►[MUX 3]─► CMSCOPE eixo 1          uA, uB ─►[MUX 2]─► CMSCOPE eixo 2
```

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** e cole:

```scilab
K = 1.55;  T = 0.105;            // planta
Kp = 13.4557;                    // mesmos parâmetros do PID-real (IV.d)
TI = 0.015094;                   // s
TD = 0.001822;                   // s
N  = 200;                        // rad/s
r0 = 2; r1 = 3; t_ref = 1;       // degrau de referência
u_min = 0; u_max = 20;           // saturador (PWM 20 V)
y0 = r0;                         // equilíbrio (erro nulo nas duas)
// Malha A (PID-real): Kp ANTES dos ramos, ramo D sobre o erro
xIA0 = r0/K;                     // integrador do ramo I
xDA0 = 0;                        // integrador do filtro D
// Malha B (PI-D-real): Kp DEPOIS do somador, ramo D sobre a saída
xIB0 = r0/(K*Kp);                // integrador de 1/TI
xDB0 = TD*y0;                    // integrador do filtro D
```

## 3. Blocos

**Comuns às duas malhas:**

| Bloco | Parâmetros |
|---|---|
| **STEP_FUNCTION** (referência) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| **MUX** (saídas) | Number of input ports = `3` |
| **MUX** (ações de controle) | Number of input ports = `2` |
| **CMSCOPE** | ver abaixo |
| **CLOCK_c** | Period = `1e-4`; Initialisation Time = `0` |
| **TOWS_c** *(opcional, um por sinal)* | Buffer size = `30000`; Variable name = `yA`, `yB`, `uA`, `uB`; Inherit = `0` (ligados ao mesmo CLOCK_c) |

**Malha A (PID-real)**, igual ao IV.d:

| Bloco | Parâmetros |
|---|---|
| SUMMATION (erro) | `[1;-1]` |
| GAINBLK_f ($K_p$) | `Kp` |
| GAINBLK_f ($1/T_I$) → INTEGRAL_m | `1/TI`; Initial Condition = `xIA0` |
| GAINBLK_f ($T_D$) → SUMMATION `[1;-1]` → GAINBLK_f ($N$), com INTEGRAL_m na realimentação | `TD`; `N`; Initial Condition = `xDA0` |
| SUMMATION (P + I + D) | `[1;1;1]` |
| SATURATION | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| CLSS A | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |

**Malha B (PI-D-real)**, igual ao V.a:

| Bloco | Parâmetros |
|---|---|
| SUMMATION (erro) | `[1;-1]` |
| GAINBLK_f ($1/T_I$) → INTEGRAL_m | `1/TI`; Initial Condition = `xIB0` |
| GAINBLK_f ($T_D$) → SUMMATION `[1;-1]` → GAINBLK_f ($N$), com INTEGRAL_m na realimentação, **alimentado por $y_B$** | `TD`; `N`; Initial Condition = `xDB0` |
| SUMMATION (PI + D) | `[1;1;-1]`, com as entradas erro, $x_I$ e $v_D$ |
| GAINBLK_f ($K_p$) | `Kp` |
| SATURATION | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| CLSS B | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |

**Parâmetros do CMSCOPE:**

| Campo | Valor |
|---|---|
| Input ports sizes | `3 2` |
| Curves styles | `1 2 5 2 5` |
| Output window number | `-1` |
| Ymin vector | `1.8 -1` |
| Ymax vector | `3.3 22` |
| Refresh periods | `2 2` |
| Buffer size | `30000` |
| Accept herited events | `0` |

As cores ficam:
- **eixo 1:** $r$ em preto, $y_A$ em azul e $y_B$ em vermelho;
- **eixo 2:** $u_A$ em azul e $u_B$ em vermelho.

## 4. Ligações

1. A saída do STEP se divide em três: entrada **+** do erro da malha A, entrada **+** do erro da
   malha B e entrada 1 do MUX das saídas.
2. Malha A: siga as ligações 1 a 4 e 7 do [IV.d/xcos.md](../../parte_IV/IV.d/xcos.md), com a
   saída do SATURATION indo **direto** para o CLSS A, porque não há distúrbio.
3. Malha B: siga as ligações 2 a 4, 7 e 8 do [V.a/xcos.md](../V.a/xcos.md), com:
   - a saída do SATURATION indo direto para o CLSS B;
   - a saída do CLSS B ($y_B$) indo direto para a entrada **−** do erro e para o $T_D$ do ramo D,
     porque não há ruído.
4. $y_A$ → entrada 2 e $y_B$ → entrada 3 do MUX das saídas → CMSCOPE entrada 1.
5. $u_A$ (saída do SATURATION A) → entrada 1 e $u_B$ → entrada 2 do outro MUX → CMSCOPE
   entrada 2.
6. CLOCK_c → entrada de evento do CMSCOPE e dos TOWS_c.

## 5. Configuração e execução

1. **Simulação → Configuração**: Final integration time = `2`; **Maximum step size** = `1e-5`.
2. Clique em **Iniciar** (▶). Na escala de 2 s, os transitórios parecem degraus. Para ver o
   detalhe, use a lupa do scope em torno de $t = 1$ s ou faça os gráficos com os dados do TOWS_c:

```scilab
t = yA.time - 1;  i = find(t >= 0 & t <= 0.1);
subplot(2,1,1); plot(1000*t(i), yA.values(i), "b", 1000*t(i), yB.values(i), "r");
subplot(2,1,2); plot(1000*t(i), uA.values(i), "b", 1000*t(i), uB.values(i), "r");
```

## 6. Resultados esperados (checagem)

| Grandeza | PID-real (A) | PI-D-real (B) |
|---|---|---|
| Pico de $y$ | 3,100 V em 22,5 ms | 3,133 V em 24,5 ms |
| $t_s$ (2 %) | 50,0 ms | 54,6 ms |
| $u$ logo após o degrau | 19,65 V | 14,75 V |
| $u$ final | 1,935 V | 1,935 V |
| Saturador atua? | não | não |
