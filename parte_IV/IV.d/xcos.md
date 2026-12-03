# IV.d — Montagem do controlador PID-real no Xcos

O diagrama segue a Figura 1 do enunciado. O erro passa por $K_p$ e depois se divide em três
ramos:

- **Ramo P:** vai direto para o somador final.
- **Ramo I:** passa por $1/T_I$ e por um integrador, formando $1/(T_Is)$.
- **Ramo D:** passa por $T_D$ e por uma malha interna com ganho $N$ e integrador $1/s$ na
  realimentação. Essa malha forma a derivada filtrada, $T_DNs/(s+N)$.

Parte da montagem é igual à do IV.c: os blocos do ramo D, o saturador, o distúrbio e a planta.
O que muda:

- foi acrescentado o ramo integral;
- os parâmetros são outros;
- as condições iniciais são outras.

## 1. Diagrama de blocos

```
                                 ┌──►[ 1/TI ]──►[ ∫ ]─────────────────────┐ (ramo I)
                                 │          (INTEGRAL_m, x0 = xI0)        │ xI
                                 │  ┌─────────────────────────────────────┤ (ramo P)    d(t) (0 -> -0.5 em t_d)
 r(t)       e(t)                 │  │                                     ▼ +                │
STEP ──►( + )──►[ Kp ]───────────●──●──►[ TD ]──►( + )──►[ N ]──●──────►( + )──►[SAT]──●──►( + )──►[ CLSS ]──●──► y
 2→3 V    ▲ −                                     ▲ −           │ vD    + + 0..20 V   │ u       +             │
          │                                       └───[ ∫ ]◄────┘ (ramo D)                                    │
          │                                      (INTEGRAL_m, x0 = 0)                                         │
          └───────────────────────────────────────────────────────────────────────────────────────────────────┘
   r, y ─►[MUX 2]─► CMSCOPE eixo 1      u ─► CMSCOPE eixo 2      d ─► CMSCOPE eixo 3
```

O somador final (P + I + D) tem três entradas, todas com sinal **+**.

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** (*Simulation → Set Context*) e cole:

```scilab
K = 1.55;  T = 0.105;            // planta
// PID-real projetado (ts = 0.05 s, Mp = 10 %) -- valores do script IV_d_controlador_PID.sce
Kp = 13.4557;
TI = 0.015094;                   // s
TD = 0.001822;                   // s
N  = 200;                        // rad/s (polo do filtro do ramo D)
r0 = 2; r1 = 3; t_ref = 1;       // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio (frenamento)
u_min = 0; u_max = 20;           // saturador (PWM 20 V)
y0  = r0;                        // equilíbrio da saída (erro nulo graças ao integrador)
xI0 = r0/K;                      // = 1.2903 V: saída do ramo I em equilíbrio (= u)
xD0 = 0;                         // ramo D em repouso (e = 0)
```

## 3. Blocos e parâmetros

| # | Bloco | Paleta | Parâmetros (duplo clique) |
|---|---|---|---|
| 1 | **STEP_FUNCTION** (referência) | Fontes (*Sources*) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| 2 | **SUMMATION** (erro) | Operações matemáticas | sign vector = `[1;-1]` |
| 3 | **GAINBLK_f** ($K_p$) | Operações matemáticas | Gain = `Kp` |
| 4 | **GAINBLK_f** ($1/T_I$) | Operações matemáticas | Gain = `1/TI` |
| 5 | **INTEGRAL_m** (ramo I) | Sistemas contínuos | Initial Condition = `xI0`; re-initialization = `0`; saturation = `0`; Upper limit = `1`; Lower limit = `-1` |
| 6 | **GAINBLK_f** ($T_D$) | Operações matemáticas | Gain = `TD` |
| 7 | **SUMMATION** (malha do filtro) | Operações matemáticas | sign vector = `[1;-1]` |
| 8 | **GAINBLK_f** ($N$) | Operações matemáticas | Gain = `N` |
| 9 | **INTEGRAL_m** (realimentação do filtro) | Sistemas contínuos | Initial Condition = `xD0`; re-initialization = `0`; saturation = `0`; Upper limit = `1`; Lower limit = `-1` |
| 10 | **SUMMATION** (P + I + D) | Operações matemáticas | sign vector = `[1;1;1]` |
| 11 | **SATURATION** | Descontinuidades (*Discontinuities*) | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| 12 | **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| 13 | **SUMMATION** (u + d) | Operações matemáticas | sign vector = `[1;1]` |
| 14 | **CLSS** (planta) | Sistemas contínuos | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |
| 15 | **MUX** | Roteamento de sinais | Number of input ports = `2` |
| 16 | **CMSCOPE** | Receptores (*Sinks*) | ver abaixo |
| 17 | **CLOCK_c** | Fontes | Period = `0.001`; Initialisation Time = `0` |
| 18 | **TOWS_c** *(opcional)* | Receptores | Buffer size = `200000`; Variable name = `sinais_IVd`; Inherit = `0` (com um CLOCK_c de período `1e-5`) |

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

O sistema começa em equilíbrio com $r = 2$ V. Como há ação integral, o erro em regime é **nulo**:

- **Planta:** $y_0 = r_0 = 2$ V, logo $e_0 = 0$.
- **Ramos P e D:** com $e = 0$, os dois são nulos. Por isso $x_{D0} = 0$.
- **Ramo I:** ele sozinho fornece toda a ação de controle de equilíbrio,
  $u_0 = y_0/K = r_0/K = 1{,}29$ V. Esse é o valor inicial do integrador do ramo I, `xI0`.

Se o integrador do ramo I começasse em 0, a simulação teria um transitório inicial espúrio: $y$
partiria de 2 V, cairia e voltaria lentamente para 2 V antes do degrau.

## 4. Ligações

1. STEP (referência) → entrada **+** do SUMMATION do erro → GAINBLK_f ($K_p$).
2. Saída de $K_p$ → entrada 1 do SUMMATION (P + I + D). Este é o ramo P.
3. Para o ramo I, puxe uma derivação da saída de $K_p$ → GAINBLK_f ($1/T_I$) → INTEGRAL_m (ramo I)
   → entrada 2 do SUMMATION (P + I + D).
4. Para o ramo D, puxe outra derivação da saída de $K_p$:
   - → GAINBLK_f ($T_D$) → entrada **+** do SUMMATION do filtro → GAINBLK_f ($N$);
   - saída de $N$ → entrada 3 do SUMMATION (P + I + D);
   - puxe uma derivação da saída de $N$ → INTEGRAL_m (filtro) → entrada **−** do SUMMATION do
     filtro.
5. SUMMATION (P + I + D) → SATURATION → entrada 1 do SUMMATION (u + d).
6. STEP (distúrbio) → entrada 2 do SUMMATION (u + d) → CLSS.
7. Saída do CLSS → entrada **−** do SUMMATION do erro.
8. Scope: $r$ e $y$ → MUX → CMSCOPE entrada 1; $u$ → entrada 2; $d$ → entrada 3. Ligue o
   CLOCK_c à entrada de evento do CMSCOPE.

> **Variante compacta:** o controlador inteiro (blocos 3 a 10) equivale a um **CLR** com
> Numerador `Kp*(TI*(1+TD*N)*s^2 + (TI*N+1)*s + N)` e Denominador `TI*s*(s+N)`. O CLR, porém,
> começa com estado nulo, ou seja, com o integrador do ramo I em 0, e causa o transitório inicial
> descrito acima. Ele só é equivalente se a simulação começar de $r_0 = 0$ e $y_0 = 0$. Por isso
> preferimos a montagem fiel à Figura 1.

## 5. Configuração e execução

1. **Simulação → Configuração** (*Simulation → Setup*): Final integration time = `6`. Solver:
   LSodar (padrão). Para não "pular" o transitório de milissegundos, defina
   **Maximum step size** = `1e-4`.
2. Clique em **Iniciar** (▶).
3. O que você deve ver no CMSCOPE:
   - **Eixo 1:** $y$ vai de 2 a 3 V em cerca de 50 ms. Na escala de 6 s isso parece um degrau,
     com um pequeno "bico" de sobressinal. Em $t = 4$ s, há um afundamento de cerca de 0,02 V, e
     $y$ volta a 3 V.
   - **Eixo 2:** $u$ tem um pico de cerca de **19,6 V**, abaixo do limite, e se estabiliza em
     1,94 V. Depois do distúrbio, vai para 2,44 V, pois o integrador compensa o frenamento.
   - **Eixo 3:** $d$ passa de 0 a −0,5 em $t = 4$ s.

### Para medir o sobressinal e o tempo de acomodação

Ative o TOWS_c com um CLOCK_c de período `1e-5` (ou mude o período do clock do scope para
`1e-5`, com Refresh period `0.1` e Final integration time `1.1`). Depois, no console:

```scilab
t = sinais_IVd.time; y = sinais_IVd.values(:,2);
i = find(t >= 1 & t < 1.1); ty = t(i) - 1; yy = y(i);
Mp = (max(yy) - 3)/1                                   // ~0.10
fora = find(abs(yy - 3) > 0.02); ts = ty(fora($) + 1)   // ~0.050 s
```

## 6. Resultados esperados (checagem)

| Grandeza | Valor |
|---|---|
| $y$ antes do degrau | 2,000 V |
| Sobressinal | 10,0 % (pico de 3,10 V em ≈ 22,5 ms) |
| Tempo de acomodação (2 %) | 50,0 ms |
| Tempo de subida (10–90 %) | ≈ 7,3 ms |
| $u$ máximo | ≈ 19,65 V (o saturador não atua) |
| Desvio máximo pelo distúrbio | ≈ −0,023 V, em ≈ 10 ms |
| $y$ final (com distúrbio) | 3,000 V (erro nulo) |
| $u$ final | 2,435 V |
