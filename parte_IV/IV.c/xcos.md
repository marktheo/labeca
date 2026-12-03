# IV.c — Montagem do controlador PD-real no Xcos

O diagrama segue os ramos P e D do PID-real da Figura 1 do enunciado. O erro passa por $K_p$ e
depois se divide em dois ramos:

- **Ramo P:** vai direto para o somador final.
- **Ramo D:** passa por $T_D$ e por uma malha interna com ganho $N$ e integrador $1/s$ na
  realimentação. Essa malha forma a derivada filtrada, $T_DNs/(s+N)$.

## 1. Diagrama de blocos

```
                                                                         d(t) (0 -> -0.5 em t_d)
                    ┌─────────────────────────────────────────┐ (ramo P)        │
 r(t)       e(t)    │                                         ▼ +              ▼ +           y(t)
STEP ──►( + )──►[ Kp ]──●──►[ TD ]──►( + )──►[ N ]──●──────►( + )──►[SAT]──●──►( + )──►[ CLSS ]──●──► y
 2→3 V    ▲ −                        ▲ −            │ vD     +      0..20 V│ u                    │
          │                          └───[ ∫ ]◄─────┘                      │                      │
          │                          (INTEGRAL_m, x0 = xD0)                │                      │
          └────────────────────────────────────────────────────────────────────────────────────────┘
   r, y ─►[MUX 2]─► CMSCOPE eixo 1      u ─► CMSCOPE eixo 2      d ─► CMSCOPE eixo 3
```

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** (*Simulation → Set Context*) e cole:

```scilab
K = 1.55;  T = 0.105;            // planta
Kp = (1/0.05 - 1)/K;             // = 12.258 (mesmo do IV.a: erro de 5%)
N  = 19.2682;                    // filtro do ramo D (recalculado c/ saturação; linear: 2/T = 19.048)
TD = T - 1/N;                    // = 0.05310 s  (zero do PD cancela o polo da planta)
r0 = 2; r1 = 3; t_ref = 1;       // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio (frenamento)
u_min = 0; u_max = 20;           // saturador (PWM 20 V)
y0  = Kp*K/(1 + Kp*K)*r0;        // = 1.9 V  (equilíbrio da saída)
xD0 = TD*Kp*(r0 - y0);           // estado inicial do integrador do ramo D (saída do ramo D = 0)
```

## 3. Blocos e parâmetros

| # | Bloco | Paleta | Parâmetros (duplo clique) |
|---|---|---|---|
| 1 | **STEP_FUNCTION** (referência) | Fontes (*Sources*) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| 2 | **SUMMATION** (erro) | Operações matemáticas | sign vector = `[1;-1]` |
| 3 | **GAINBLK_f** ($K_p$) | Operações matemáticas | Gain = `Kp` |
| 4 | **GAINBLK_f** ($T_D$) | Operações matemáticas | Gain = `TD` |
| 5 | **SUMMATION** (malha do filtro) | Operações matemáticas | sign vector = `[1;-1]` |
| 6 | **GAINBLK_f** ($N$) | Operações matemáticas | Gain = `N` |
| 7 | **INTEGRAL_m** (realimentação do filtro) | Sistemas contínuos | Initial Condition = `xD0`; re-initialization = `0`; saturation = `0`; Upper limit = `1`; Lower limit = `-1` |
| 8 | **SUMMATION** (P + D) | Operações matemáticas | sign vector = `[1;1]` |
| 9 | **SATURATION** | Descontinuidades (*Discontinuities*) | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| 10 | **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| 11 | **SUMMATION** (u + d) | Operações matemáticas | sign vector = `[1;1]` |
| 12 | **CLSS** (planta) | Sistemas contínuos | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |
| 13 | **MUX** | Roteamento de sinais | Number of input ports = `2` |
| 14 | **CMSCOPE** | Receptores (*Sinks*) | ver abaixo |
| 15 | **CLOCK_c** | Fontes | Period = `0.001`; Initialisation Time = `0` |
| 16 | **TOWS_c** *(opcional)* | Receptores | Buffer size = `200000`; Variable name = `sinais_IVc`; Inherit = `0` (com um CLOCK_c de período `1e-5`) |

Nos blocos SUMMATION, os demais campos ficam no padrão: Datatype = `1` e Saturation = `0`.

**Parâmetros do CMSCOPE:**

| Campo | Valor |
|---|---|
| Input ports sizes | `2 1 1` |
| Curves styles | `1 2 5 6` |
| Output window number | `-1` |
| Ymin vector | `1.6 -1 -0.7` |
| Ymax vector | `3.3 22 0.2` |
| Refresh periods | `6 6 6` |
| Buffer size | `20000` |
| Accept herited events | `0` |

### Por que essas condições iniciais?

O sistema começa em equilíbrio com $r = 2$ V:

- **Planta:** $y_0 = 1{,}9$ V. O erro em regime do P é de 5 %, então $e_0 = 0{,}1$ V.
- **Ramo D:** em equilíbrio, a saída $v_D = N(T_DK_pe - x_D)$ deve ser zero, porque a derivada de
  um sinal constante é nula. Isso exige $x_D(0) = T_DK_pe_0 = $ `xD0` ≈ 0,065.

Se o INTEGRAL_m começasse em 0, o ramo D daria um "chute" espúrio de $N\cdot x_{D0} \approx 1{,}25$ V
em $t=0$, que decai com constante de tempo $1/N \approx 52$ ms. Esse transitório não faz parte do
problema.

## 4. Ligações

1. STEP (referência) → entrada **+** do SUMMATION do erro → GAINBLK_f ($K_p$).
2. Saída de $K_p$ → entrada 1 do SUMMATION (P + D). Este é o ramo P.
3. Para o ramo D, puxe uma derivação do link do passo 2:
   - saída de $K_p$ → GAINBLK_f ($T_D$) → entrada **+** do SUMMATION do filtro → GAINBLK_f ($N$);
   - saída de $N$ → entrada 2 do SUMMATION (P + D);
   - puxe uma derivação da saída de $N$ → INTEGRAL_m → entrada **−** do SUMMATION do filtro.
4. SUMMATION (P + D) → SATURATION → entrada 1 do SUMMATION (u + d).
5. STEP (distúrbio) → entrada 2 do SUMMATION (u + d) → CLSS.
6. Saída do CLSS → entrada **−** do SUMMATION do erro.
7. Scope: $r$ e $y$ → MUX → CMSCOPE entrada 1; $u$ → entrada 2; $d$ → entrada 3. Ligue o
   CLOCK_c à entrada de evento do CMSCOPE.

> **Variante compacta:** o ramo D inteiro (blocos 4 a 7) equivale a um **CLR** com Numerador
> `TD*N*s` e Denominador `s + N`. O CLR, porém, começa com estado nulo, o que corresponde a
> $x_D(0)=0$, e causa o "chute" inicial descrito acima. Por isso preferimos a montagem fiel à
> Figura 1.

## 5. Configuração e execução

1. **Simulação → Configuração** (*Simulation → Setup*): Final integration time = `6`. Solver:
   LSodar (padrão). Para não "pular" o transitório de milissegundos, defina
   **Maximum step size** = `1e-4`.
2. Clique em **Iniciar** (▶).
3. O que você deve ver no CMSCOPE:
   - **Eixo 1:** $y$ vai de 1,90 a 2,85 V praticamente instantaneamente na escala de 6 s
     ($t_s \approx 10$ ms). Em $t = 4$ s cai para 2,81 V.
   - **Eixo 2:** $u$ tem um pico que **bate em 20 V**, por cerca de 0,9 ms, e se estabiliza em
     1,84 V. Depois do distúrbio, vai para 2,31 V.
   - **Eixo 3:** $d$ passa de 0 a −0,5 em $t = 4$ s.

### Para ver o tempo de subida (≈ 5,77 ms)

Ative o TOWS_c com um CLOCK_c de período `1e-5` (ou mude o período do clock do scope para
`1e-5`, com Refresh period `0.05` e Final integration time `1.05`). Depois, no console:

```scilab
t = sinais_IVc.time; y = sinais_IVc.values(:,2);
i = find(t >= 1 & t < 1.05); ty = t(i) - 1; yy = y(i);
y0 = 1.9; yf = 2.85; dY = yf - y0;
tr = ty(find(yy >= y0 + 0.9*dY, 1)) - ty(find(yy >= y0 + 0.1*dY, 1))   // ~5.77e-3 s
```

Para comparar com o projeto linear, troque `N = 2/T` no contexto. O tempo de subida passa para
cerca de 5,83 ms com o saturador; sem ele, seria 5,77 ms.

## 6. Resultados esperados (checagem)

| Grandeza | Valor |
|---|---|
| $y$ antes do degrau | 1,900 V |
| $y$ em regime após o degrau | 2,850 V (erro de 5 %) |
| Tempo de subida 10–90 % | ≈ 5,77 ms (metade dos 11,54 ms do IV.a) |
| Tempo de acomodação 2 % | ≈ 10,4 ms |
| $u$ máximo | 20 V (saturado por ≈ 0,9 ms) |
| $y$ final (com distúrbio) | 2,811 V |
