# IV.b — Montagem do controlador PI no Xcos

O diagrama segue os ramos P e I do PID-real da Figura 1 do enunciado. O erro passa por $K_p$ e
depois se divide em um ramo direto e um ramo integral, $1/(T_Is)$. A soma dos dois vai para o
saturador.

## 1. Diagrama de blocos

```
                                                              d(t) (STEP_FUNCTION: 0 -> -0.5 em t_d)
                          ┌──────────────────────────┐            │
 r(t)          e(t)       │ (ramo P)                 ▼ +          ▼ +           y(t)
STEP ──►( + )────►[ Kp ]──●──►[ 1/TI ]──►[ ∫ ]──►( + )──►[SAT]──●──►( + )──►[ CLSS: G(s) ]──●──► y
 2→3 V    ▲ −                                      +       0..20 V │                         │
          │                                                        u                         │
          └──────────────────────────────────────────────────────────────────────────────────┘
   r, y ─►[MUX 2]─► CMSCOPE eixo 1      u ─► CMSCOPE eixo 2      d ─► CMSCOPE eixo 3
   CLOCK_c (0.001 s) ─► CMSCOPE
```

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** (*Simulation → Set Context*) e cole:

```scilab
K = 1.55;  T = 0.105;            // planta
p1 = 2; p2 = 5*p1;               // polos de malha fechada desejados (ts ~ 4/p1 = 2 s)
Kp = (T*(p1 + p2) - 1)/K;        // = 0.16774
TI = Kp*K/(T*p1*p2);             // = 0.12381 s
r0 = 2; r1 = 3; t_ref = 1;       // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio (frenamento)
u_min = 0; u_max = 20;           // saturador (PWM 20 V)
```

## 3. Blocos e parâmetros

| # | Bloco | Paleta | Parâmetros (duplo clique) |
|---|---|---|---|
| 1 | **STEP_FUNCTION** (referência) | Fontes (*Sources*) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| 2 | **SUMMATION** (erro) | Operações matemáticas (*Mathematical Operations*) | Datatype = `1`; sign vector = `[1;-1]`; Saturation = `0` |
| 3 | **GAINBLK_f** ($K_p$) | Operações matemáticas | Gain = `Kp` |
| 4 | **GAINBLK_f** ($1/T_I$) | Operações matemáticas | Gain = `1/TI` |
| 5 | **INTEGRAL_m** | Sistemas contínuos (*Continuous time systems*) | Initial Condition = `r0/K`; With re-initialization = `0`; With saturation = `0`; Upper limit = `1`; Lower limit = `-1` (os limites são ignorados quando a saturação vale 0) |
| 6 | **SUMMATION** (P + I) | Operações matemáticas | Datatype = `1`; sign vector = `[1;1]`; Saturation = `0` |
| 7 | **SATURATION** | Descontinuidades (*Discontinuities*) | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| 8 | **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| 9 | **SUMMATION** (u + d) | Operações matemáticas | Datatype = `1`; sign vector = `[1;1]`; Saturation = `0` |
| 10 | **CLSS** (planta) | Sistemas contínuos | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `r0` |
| 11 | **MUX** | Roteamento de sinais (*Signal Routing*) | Number of input ports = `2` |
| 12 | **CMSCOPE** | Receptores (*Sinks*) | ver abaixo |
| 13 | **CLOCK_c** | Fontes | Period = `0.001`; Initialisation Time = `0` |
| 14 | **TOWS_c** *(opcional)* | Receptores | Buffer size = `20000`; Variable name = `sinais_IVb`; Inherit = `0` (ligue também a um CLOCK_c) |

**Parâmetros do CMSCOPE:**

| Campo | Valor |
|---|---|
| Input ports sizes | `2 1 1` |
| Curves styles | `1 2 5 6` (preto = r, azul = y, vermelho = u, magenta = d) |
| Output window number | `-1` |
| Ymin vector | `1.8 0 -0.7` |
| Ymax vector | `3.2 3 0.2` |
| Refresh periods | `6 6 6` |
| Buffer size | `20000` |
| Accept herited events | `0` |

O eixo de $u$ vai até 3 V, para que a forma da ação de controle fique visível. O valor máximo
(≈ 2,43 V) está bem abaixo do limite de 20 V.

### Condições iniciais (simulação a partir do equilíbrio)

Com ação integral, o erro em regime é nulo. Assim, com $r = 2$ V, o equilíbrio é:

- **Saída da planta:** $y_0 = r_0 = 2$ V. É o *Initial state* do CLSS.
- **Ação de controle:** $u_0 = r_0/K = 1{,}290$ V. Como o erro é zero, toda a ação vem do ramo
  integral, então a saída do INTEGRAL_m começa em `r0/K`.

Com integrador e planta começando do zero (CLR e INTEGRAL_m com condição inicial 0), o sistema
levaria cerca de 2 s para sair de 0 e chegar a 2 V antes do degrau. Esse transitório não faz parte
do problema.

## 4. Ligações

1. STEP (referência) → entrada **+** do SUMMATION do erro.
2. SUMMATION do erro → GAINBLK_f ($K_p$).
3. Saída de $K_p$ → entrada 1 do SUMMATION (P + I). Este é o ramo proporcional.
4. Para criar a derivação, puxe um link a partir do link do passo 3: saída de $K_p$ → GAINBLK_f
   ($1/T_I$) → INTEGRAL_m → entrada 2 do SUMMATION (P + I). Este é o ramo integral.
5. SUMMATION (P + I) → SATURATION → entrada 1 do SUMMATION (u + d).
6. STEP (distúrbio) → entrada 2 do SUMMATION (u + d).
7. SUMMATION (u + d) → CLSS.
8. Saída do CLSS → entrada **−** do SUMMATION do erro (realimentação unitária).
9. Scope:
   - $r$ e $y$ → MUX → CMSCOPE entrada 1;
   - $u$ (saída do SATURATION) → CMSCOPE entrada 2;
   - $d$ → CMSCOPE entrada 3.
10. CLOCK_c (saída de evento) → entrada de evento do CMSCOPE.

> **Variante equivalente:** o ramo P + I inteiro pode ser trocado por um único **CLR** com
> Numerador `Kp*(TI*s + 1)` e Denominador `TI*s`. O CLR, porém, não aceita condição inicial: o
> integrador começaria em zero, e a simulação partiria fora do equilíbrio. Por isso preferimos os
> blocos separados.

## 5. Configuração e execução

1. **Simulação → Configuração** (*Simulation → Setup*): Final integration time = `6`. Solver:
   LSodar (padrão).
2. Clique em **Iniciar** (▶).
3. O que você deve ver no CMSCOPE:
   - **Eixo 1:** $y$ começa em 2 V. Depois do degrau em $t=1$ s, sobe para 3 V sem sobressinal e
     entra na faixa de 2 % em cerca de 1,93 s (perto de $t = 2{,}93$ s). Em $t=4$ s cai até cerca de
     2,51 V, por volta de $t = 4{,}2$ s, e volta para 3 V.
   - **Eixo 2:** $u$ começa em 1,29 V, salta 0,17 V no degrau e sobe suavemente até 1,94 V. Depois
     do distúrbio, vai para cerca de 2,43 V.
   - **Eixo 3:** $d$ passa de 0 a −0,5 em $t=4$ s.

### Para medir $t_s$ e $t_r$

Use o TOWS_c, ligando a ele $[r; y; u; d]$ por meio de um MUX de 4 entradas. Depois da simulação,
no console:

```scilab
t = sinais_IVb.time; y = sinais_IVb.values(:,2);
i = find(t >= 1 & t < 4); ty = t(i) - 1; yy = y(i);
fora = find(abs(yy - 3) > 0.02); ts = ty(fora($) + 1)        // ~1.93 s
tr = ty(find(yy >= 2.9, 1)) - ty(find(yy >= 2.1, 1))         // ~1.08 s
```

## 6. Resultados esperados (checagem)

| Grandeza | Valor |
|---|---|
| $y$ antes do degrau | 2,000 V |
| $y$ em regime após o degrau | 3,000 V (erro nulo) |
| Tempo de acomodação 2 % | ≈ 1,93 s |
| Tempo de subida 10–90 % | ≈ 1,08 s |
| Sobressinal | 0 % |
| $u_{\max}$ | ≈ 2,43 V |
| $y$ mínimo após o distúrbio | ≈ 2,505 V, em $t \approx 4{,}20$ s |
