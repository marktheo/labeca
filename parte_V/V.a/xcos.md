# V.a — Montagem do controlador PI-D-real no Xcos

O diagrama segue a Figura 2 do enunciado, com o derivador ideal $T_Ds$ trocado pelo ramo D
"real" da Figura 1. As diferenças em relação ao PID-real do IV.d são três:

- O ramo D recebe a **saída medida** $y_m = y + n$, e não o erro. Ele entra com sinal **−** no
  somador.
- O ganho $K_p$ fica **depois** do somador (PI + D), como na Figura 2. Por isso o ramo integral
  tem ganho $1/T_I$ sem $K_p$.
- Já existe um somador para o ruído de medição $n(t)$. Neste item $n = 0$; o ruído será usado no
  V.c.

## 1. Diagrama de blocos

```
                         ┌────────────────────────────────┐ (ramo direto)
                         │                                ▼ +                    d(t) (0 -> -0.5 em t_d)
 r(t)        e(t)        │                                                         │
STEP ──►( + )────────────●──►[ 1/TI ]──►[ ∫ ]──────────►( + )──►[ Kp ]──►[SAT]──►( + )──►[ CLSS ]──●──► y
 2→3 V    ▲ −                      (INTEGRAL_m,  xI   +   ▲ −              0..20 V  u  +            │
          │                          x0 = xI0)            │ vD                                      │
          │              ┌────────────────────────────────┘                                         │
          │              │                                                                         │
          │      [ N ]◄──( + )◄──[ TD ]◄──┐                                                        │
          │        │      ▲ −             │ ym                                                     │
          │        ●──►[ ∫ ]┘ (x0 = xD0)  │                                                        │
          │        └──────► vD            │                                                        │
          └───────────────────────────────●◄──────────────( + )◄───────────────────────────────────┘
                                                            ▲ +
                                                          n(t) (CONST_m = 0 neste item)
   r, y ─►[MUX 2]─► CMSCOPE eixo 1      u ─► CMSCOPE eixo 2      d ─► CMSCOPE eixo 3
```

O somador (PI + D) tem três entradas, com sinais `[1;1;-1]`:

1. o erro $e$ (ramo direto);
2. a saída do integrador $x_I$;
3. a saída $v_D$ do ramo D.

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** (*Simulation → Set Context*) e cole:

```scilab
K = 1.55;  T = 0.105;            // planta
// mesmos parâmetros do PID-real projetado no IV.d
Kp = 13.4557;
TI = 0.015094;                   // s
TD = 0.001822;                   // s
N  = 200;                        // rad/s (polo do filtro do ramo D)
r0 = 2; r1 = 3; t_ref = 1;       // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio (frenamento)
u_min = 0; u_max = 20;           // saturador (PWM 20 V)
y0  = r0;                        // equilíbrio da saída (erro nulo)
xI0 = r0/(K*Kp);                 // = 0.0959: Kp*xI0 = u0 = r0/K (Kp vem DEPOIS do integrador)
xD0 = TD*y0;                     // = 0.003644: ramo D em repouso com ym = y0 constante
```

## 3. Blocos e parâmetros

| # | Bloco | Paleta | Parâmetros (duplo clique) |
|---|---|---|---|
| 1 | **STEP_FUNCTION** (referência) | Fontes (*Sources*) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| 2 | **SUMMATION** (erro) | Operações matemáticas | sign vector = `[1;-1]` |
| 3 | **GAINBLK_f** ($1/T_I$) | Operações matemáticas | Gain = `1/TI` |
| 4 | **INTEGRAL_m** (ramo I) | Sistemas contínuos | Initial Condition = `xI0`; re-initialization = `0`; saturation = `0`; Upper limit = `1`; Lower limit = `-1` |
| 5 | **GAINBLK_f** ($T_D$) | Operações matemáticas | Gain = `TD` |
| 6 | **SUMMATION** (malha do filtro) | Operações matemáticas | sign vector = `[1;-1]` |
| 7 | **GAINBLK_f** ($N$) | Operações matemáticas | Gain = `N` |
| 8 | **INTEGRAL_m** (realimentação do filtro) | Sistemas contínuos | Initial Condition = `xD0`; re-initialization = `0`; saturation = `0`; Upper limit = `1`; Lower limit = `-1` |
| 9 | **SUMMATION** (PI + D) | Operações matemáticas | sign vector = `[1;1;-1]` |
| 10 | **GAINBLK_f** ($K_p$) | Operações matemáticas | Gain = `Kp` |
| 11 | **SATURATION** | Descontinuidades (*Discontinuities*) | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| 12 | **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| 13 | **SUMMATION** (u + d) | Operações matemáticas | sign vector = `[1;1]` |
| 14 | **CLSS** (planta) | Sistemas contínuos | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |
| 15 | **CONST_m** (ruído $n$, por enquanto nulo) | Fontes | Constant Value = `0` |
| 16 | **SUMMATION** (y + n) | Operações matemáticas | sign vector = `[1;1]` |
| 17 | **MUX** | Roteamento de sinais | Number of input ports = `2` |
| 18 | **CMSCOPE** | Receptores (*Sinks*) | ver abaixo |
| 19 | **CLOCK_c** | Fontes | Period = `0.001`; Initialisation Time = `0` |
| 20 | **TOWS_c** *(opcional)* | Receptores | Buffer size = `200000`; Variable name = `sinais_Va`; Inherit = `0` (com um CLOCK_c de período `1e-5`) |

Nos blocos SUMMATION, os demais campos ficam no padrão: Datatype = `1` e Saturation = `0`.

**Parâmetros do CMSCOPE:**

| Campo | Valor |
|---|---|
| Input ports sizes | `2 1 1` |
| Curves styles | `1 2 5 6` |
| Output window number | `-1` |
| Ymin vector | `1.8 -1 -0.7` |
| Ymax vector | `3.3 22 0.2` |
| Refresh periods | `6 6 6` |
| Buffer size | `20000` |
| Accept herited events | `0` |

### Por que essas condições iniciais?

O sistema começa em equilíbrio com $r = 2$ V, e o erro é nulo: $y_0 = 2$ V.

- **Ramo D:** a entrada é $y_m = y_0 = 2$ V, um valor **constante, mas não nulo**. Para a saída
  $v_D = N(T_Dy_m - x_D)$ ser zero, o integrador do filtro deve começar em $x_{D0} = T_Dy_0$. No
  PID-real esse valor era 0, porque lá o ramo D recebia o erro, que é nulo. Se $x_D$ começar em 0,
  surge em $t=0$ um pulso espúrio $v_D = NT_Dy_0 \approx 0{,}73$. Multiplicado por $K_p$, ele
  empurra $u$ para cerca de −8,5 V, e o saturador corta em 0. Esse transitório não faz parte do
  problema.
- **Ramo I:** com $e = 0$ e $v_D = 0$, a ação de equilíbrio $u_0 = r_0/K = 1{,}29$ V vem toda do
  integrador. Como $K_p$ fica depois dele, $x_{I0} = u_0/K_p = 0{,}0959$.

## 4. Ligações

1. STEP (referência) → entrada **+** do SUMMATION do erro.
2. Saída do erro → entrada 1 do SUMMATION (PI + D). Este é o ramo direto.
3. Puxe uma derivação do erro → GAINBLK_f ($1/T_I$) → INTEGRAL_m (ramo I) → entrada 2 do
   SUMMATION (PI + D).
4. SUMMATION (PI + D) → GAINBLK_f ($K_p$) → SATURATION → entrada 1 do SUMMATION (u + d).
5. STEP (distúrbio) → entrada 2 do SUMMATION (u + d) → CLSS.
6. Saída do CLSS ($y$) → entrada 1 do SUMMATION (y + n). CONST_m ($n$) → entrada 2. A saída
   desse somador é $y_m$.
7. $y_m$ → entrada **−** do SUMMATION do erro.
8. Ramo D, a partir de uma derivação de $y_m$:
   - → GAINBLK_f ($T_D$) → entrada **+** do SUMMATION do filtro → GAINBLK_f ($N$);
   - saída de $N$ ($v_D$) → entrada 3 (**−**) do SUMMATION (PI + D);
   - puxe uma derivação de $v_D$ → INTEGRAL_m (filtro) → entrada **−** do SUMMATION do filtro.
9. Scope: $r$ e $y$ (a saída do CLSS, sem ruído) → MUX → CMSCOPE entrada 1; $u$ (saída do
   SATURATION) → entrada 2; $d$ → entrada 3. Ligue o CLOCK_c à entrada de evento do CMSCOPE.

> **Dica para o V.b:** para comparar com o PID-real no mesmo diagrama, você pode duplicar a
> planta e montar o PID-real do IV.d ao lado, alimentado pela mesma referência. Para o V.c,
> basta trocar o CONST_m por uma fonte de ruído, por exemplo **RAND_m** ou **GENSIN_f**.

## 5. Configuração e execução

1. **Simulação → Configuração** (*Simulation → Setup*): Final integration time = `6`. Solver:
   LSodar (padrão). Para não "pular" o transitório de milissegundos, defina
   **Maximum step size** = `1e-4`.
2. Clique em **Iniciar** (▶).
3. O que você deve ver no CMSCOPE:
   - **Eixo 1:** $y$ vai de 2 a 3 V em cerca de 55 ms, com um "bico" de sobressinal de cerca de
     13 %. Em $t = 4$ s, há um afundamento de cerca de 0,02 V, e $y$ volta a 3 V.
   - **Eixo 2:** $u$ tem um pico de cerca de **14,7 V**, menor que os 19,6 V do PID-real, porque
     não há chute derivativo. Depois se estabiliza em 1,94 V e, após o distúrbio, vai para
     2,44 V.
   - **Eixo 3:** $d$ passa de 0 a −0,5 em $t = 4$ s.

## 6. Resultados esperados (checagem)

| Grandeza | Valor |
|---|---|
| $y$ antes do degrau | 2,000 V |
| Sobressinal | ≈ 13,3 % (pico em ≈ 24,5 ms) |
| Tempo de acomodação (2 %) | ≈ 54,6 ms |
| Tempo de subida (10–90 %) | ≈ 8,9 ms |
| $u$ logo após o degrau | 1,29 + $K_p$ ≈ 14,75 V (é o máximo) |
| Desvio máximo pelo distúrbio | ≈ −0,023 V, em ≈ 10 ms (igual ao PID-real) |
| $y$ final (com distúrbio) | 3,000 V (erro nulo) |
| $u$ final | 2,435 V |
