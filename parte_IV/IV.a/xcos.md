# IV.a — Montagem do controlador P no Xcos

> **Atalho:** o diagrama pronto está em [IV_a_controlador_P.zcos](IV_a_controlador_P.zcos).
> Ele foi gerado por [IV_a_gera_xcos.sce](IV_a_gera_xcos.sce) e testado no Scilab 2024.0.
> Para abrir: `xcos("IV_a_controlador_P.zcos")`.
> As instruções abaixo mostram como montar o mesmo diagrama à mão.

## 1. Diagrama de blocos

```
                                              d(t) (STEP_FUNCTION: 0 -> -0.5 em t_d)
                                                 │
 r(t)          e(t)         Kp·e        u(t)     ▼ +          y(t)
STEP ──►( + )──────►[ Kp ]──────►[SAT]────●───►( + )──►[ CLSS: G(s) ]───●──► y
 2→3 V    ▲ −                  0..20 V     │                             │
          │                                │                             │
          └────────────────────────────────┼─────────────────────────────┘ (realimentação unitária)
                                           │
   r ─┐                                    │
   y ─┴─►[MUX 2]──► CMSCOPE eixo 1 (r, y)  │
   u ──────────────► CMSCOPE eixo 2 ◄──────┘
   d ──────────────► CMSCOPE eixo 3
   CLOCK_c (0.001 s) ──► CMSCOPE
```

## 2. Contexto da simulação

Abra o menu **Simulação → Definir contexto** (*Simulation → Set Context*) e cole:

```scilab
K = 1.55;          // ganho da planta [V/V]
T = 0.105;         // constante de tempo [s]
Kp = (1/0.05 - 1)/K;  // ganho do controlador P (= 12.258)
r0 = 2; r1 = 3; t_ref = 1;   // degrau de referência
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;  // distúrbio (frenamento)
u_min = 0; u_max = 20;       // saturador (PWM 20 V)
y0 = Kp*K/(1 + Kp*K)*r0;     // equilíbrio inicial da saída (= 1.9 V)
```

Com essas variáveis no contexto, os parâmetros dos blocos podem ser digitados pelo nome.

## 3. Blocos e parâmetros

| # | Bloco | Paleta | Parâmetros (duplo clique) |
|---|---|---|---|
| 1 | **STEP_FUNCTION** (referência) | Fontes (*Sources*) | Step Time = `t_ref`; Initial Value = `r0`; Final Value = `r1` |
| 2 | **SUMMATION** (erro) | Operações matemáticas (*Mathematical Operations*) | Datatype = `1`; Number of inputs or sign vector = `[1;-1]`; Saturation = `0` |
| 3 | **GAINBLK_f** (ganho $K_p$) | Operações matemáticas | Gain = `Kp` |
| 4 | **SATURATION** | Descontinuidades (*Discontinuities*) | Upper limit = `u_max`; Lower limit = `u_min`; zero crossing = `1` |
| 5 | **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| 6 | **SUMMATION** (u + d) | Operações matemáticas | Datatype = `1`; sign vector = `[1;1]`; Saturation = `0` |
| 7 | **CLSS** (planta) | Sistemas contínuos (*Continuous time systems*) | A = `-1/T`; B = `K/T`; C = `1`; D = `0`; Initial state = `y0` |
| 8 | **MUX** | Roteamento de sinais (*Signal Routing*) | Number of input ports = `2` |
| 9 | **CMSCOPE** | Receptores (*Sinks*) | ver abaixo |
| 10 | **CLOCK_c** | Fontes | Period = `0.001`; Initialisation Time = `0` |
| 11 | **TOWS_c** *(opcional)* | Receptores | Buffer size = `20000`; Variable name = `sinais_IVa`; Inherit = `0` (ligue também a um CLOCK_c) |

**Parâmetros do CMSCOPE:**

| Campo | Valor |
|---|---|
| Input ports sizes | `2 1 1` |
| Curves styles | `1 3 5 2` (preto = r, verde = y, vermelho = u, azul = d) |
| Output window number | `-1` |
| Ymin vector | `1.5 -1 -0.7` |
| Ymax vector | `3.5 21 0.2` |
| Refresh periods | `6 6 6` |
| Buffer size | `20000` |
| Accept herited events | `0` |

### Por que CLSS e não CLR?

O bloco **CLR**, com Numerador = `K` e Denominador = `T*s+1`, implementa a mesma $G(s)$, mas sempre
parte do estado nulo ($y(0)=0$). Com $r(0)=2$ V, isso daria $u(0) = K_p\cdot 2 = 24{,}5$ V e o
saturador atuaria nos primeiros milissegundos, durante a "partida" do motor de 0 até 1,9 V. Esse
transitório não faz parte do problema. O **CLSS** permite fixar o estado inicial em
$y_0 = 1{,}9$ V, de modo que o sistema já começa em equilíbrio e a única transição analisada é o
degrau 2 V → 3 V. Na forma de estados, com $x = y$:

$$\dot x = -\tfrac{1}{T}x + \tfrac{K}{T}u, \qquad y = x.$$

Se preferir usar o CLR, a resposta a partir de $t = 1$ s é a mesma. Só aparece um pico saturado em $t \approx 0$.

## 4. Ligações

1. STEP (referência) → entrada **+** do SUMMATION do erro.
2. SUMMATION do erro → GAINBLK_f ($K_p$) → SATURATION.
3. SATURATION → entrada 1 do SUMMATION (u + d).
4. STEP (distúrbio) → entrada 2 do SUMMATION (u + d).
5. SUMMATION (u + d) → CLSS.
6. Saída do CLSS → entrada **−** do SUMMATION do erro (realimentação unitária).
7. Para criar uma derivação (*split*), comece um novo link a partir de um link existente:
   - $r$ → MUX entrada 1; $y$ → MUX entrada 2; MUX → CMSCOPE entrada 1;
   - $u$ (saída do SATURATION) → CMSCOPE entrada 2;
   - $d$ (saída do STEP de distúrbio) → CMSCOPE entrada 3.
8. CLOCK_c (saída de evento, em vermelho) → entrada de evento do CMSCOPE.

## 5. Configuração e execução

1. **Simulação → Configuração** (*Simulation → Setup*):
   - Final integration time = `6`
   - Solver: `LSodar` (padrão). Tolerâncias: atol = `1e-6`, rtol = `1e-8`.
2. Clique em **Iniciar** (▶).
3. O CMSCOPE mostra três eixos:
   - **Eixo 1:** $r$ sobe de 2 para 3 V em $t=1$ s. $y$ vai de 1,90 V a 2,85 V em cerca de 20 ms e cai para 2,81 V em $t=4$ s.
   - **Eixo 2:** $u$ dá um pico de 13,48 V no degrau, abaixo do limite de 20 V, e se estabiliza em 1,84 V (2,31 V depois do distúrbio).
   - **Eixo 3:** $d$ passa de 0 a −0,5 em $t=4$ s.

### Para medir o tempo de subida

O tempo de subida (≈ 11,5 ms) é pequeno demais para ler no scope com escala de 6 s. Opções:

- Use o TOWS_c e, depois da simulação, no console:
  ```scilab
  t = sinais_IVa.time; y = sinais_IVa.values(:,2);
  plot(t, y); a = gca(); a.data_bounds = [0.99 1.8; 1.06 3];
  ```
  Para mais resolução, reduza o período do CLOCK_c para `1e-4`.
- Ou execute [IV_a_controlador_P.sce](IV_a_controlador_P.sce), que calcula as métricas automaticamente.

## 6. Resultados esperados (checagem)

| Grandeza | Valor |
|---|---|
| $y$ antes do degrau | 1,900 V |
| $y$ em regime após o degrau | 2,850 V (erro de 0,15 V = 5 %) |
| Tempo de subida 10–90 % | 11,5 ms |
| $u_{\max}$ | 13,48 V |
| $y$ final (com distúrbio) | 2,811 V |
