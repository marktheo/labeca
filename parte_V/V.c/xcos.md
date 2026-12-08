# V.c — Ruído de medição e distúrbio no Xcos

Partimos do diagrama do [V.b](../V.b/xcos.md), que tem as duas malhas lado a lado (A: PID-real,
B: PI-D-real). Acrescentamos, **nas duas malhas**:

- um **distúrbio** $d$ somado a $u$, entre o saturador e a planta;
- um **ruído de medição** $n$ somado a $y$, na realimentação.

As duas malhas recebem **os mesmos** sinais $d$ e $n$, vindos de uma única fonte de cada, para a
comparação ser justa. Salve o diagrama do V.b com outro nome antes de mexer, porque ele ainda
serve para a comparação "V.b × V.c".

## 1. Onde entram $d$ e $n$ (em cada malha)

```
                               d(t)                                   n(t)
                                │ +                                    │ +
 ... ──►[SAT]──● u ──►( + )──►[ CLSS ]──●──► y (saída real, para o scope)
                                        │
                                        └──►( + )──● ym (medição ruidosa)
                                                   │
                     erro (entrada −)  ◄───────────┤
                     ramo D (só na malha B) ◄──────┘
```

Atenção a quem recebe $y_m$, e não $y$:

- **Malha A (PID-real):** a entrada **−** do somador do erro.
- **Malha B (PI-D-real):** a entrada **−** do somador do erro **e** a entrada do ganho $T_D$ do
  ramo D.

O scope continua mostrando a saída **real** $y$, que é a saída do CLSS.

## 2. Contexto da simulação

Use o contexto do V.b e acrescente:

```scilab
D_amp = 0.5; D_sinal = -1; t_d = t_ref + 3;   // distúrbio (frenamento) em t = 4 s
sigma_n = 0.03;                               // desvio-padrão do ruído [V]
Ts_n    = 1e-3;                               // período de retenção do ruído [s]
```

## 3. Blocos novos

| Bloco | Paleta | Parâmetros |
|---|---|---|
| **STEP_FUNCTION** (distúrbio) | Fontes | Step Time = `t_d`; Initial Value = `0`; Final Value = `D_sinal*D_amp` |
| **RAND_m** (ruído) | Fontes | Datatype = `1`; flag = `1` (normal); A = `0` (média); B = `sigma_n` (desvio-padrão); SEED = `[2026 0]` |
| **CLOCK_c** (do ruído) | Fontes | Period = `Ts_n`; Initialisation Time = `0` |
| **SUMMATION** (u + d), um por malha | Operações matemáticas | sign vector = `[1;1]` |
| **SUMMATION** (y + n), um por malha | Operações matemáticas | sign vector = `[1;1]` |
| **MUX** (d, n) *(opcional)* | Roteamento de sinais | Number of input ports = `2` |

O RAND_m só gera um valor novo a cada evento. Ligue o CLOCK_c de período `Ts_n` à sua entrada de
evento: o ruído fica constante a cada 1 ms, igual ao do script.

## 4. Ligações (repita nas malhas A e B)

1. Remova o link SATURATION → CLSS. Ligue SATURATION → entrada 1 do SUMMATION (u + d) → CLSS.
   STEP (distúrbio) → entrada 2 do SUMMATION (u + d).
2. Remova o(s) link(s) que levavam $y$ de volta ao controlador. Ligue a saída do CLSS → entrada 1
   do SUMMATION (y + n). RAND_m → entrada 2. A saída desse somador é $y_m$.
3. $y_m$ → entrada **−** do somador do erro. Na malha B, ligue também $y_m$ → GAINBLK_f ($T_D$)
   do ramo D.
4. Mantenha $y_A$ e $y_B$, que são as saídas dos CLSS, no MUX do scope.

## 5. Scope

Para ver também $d$ e $n$, troque o CMSCOPE por um com três eixos:

| Campo | Valor |
|---|---|
| Input ports sizes | `3 2 2` |
| Curves styles | `1 2 5 2 5 6 3` |
| Ymin vector | `1.8 -1 -0.7` |
| Ymax vector | `3.3 22 0.2` |
| Refresh periods | `6 6 6` |
| Buffer size | `60000` |

Os eixos ficam assim:
- **eixo 1:** $r$, $y_A$ e $y_B$;
- **eixo 2:** $u_A$ e $u_B$;
- **eixo 3:** $d$ e $n$, pelo MUX opcional.

Use para o scope um CLOCK_c de período `1e-4` (o do ruído é outro, de `1e-3`).

## 6. Configuração e execução

1. **Simulação → Configuração:** Final integration time = `6`; **Maximum step size** = `5e-5`
   (menor que o período do ruído).
2. Clique em **Iniciar** (▶).
3. O que você deve ver:
   - **$y_A$ e $y_B$:** quase sem ruído (cerca de 0,01 V RMS). No degrau, se comportam como no
     V.b. Em $t = 4$ s, há um pequeno afundamento.
   - **$u_A$ e $u_B$:** uma "faixa" de ruído de cerca de ±2 V em torno do valor médio. O valor
     médio é 1,29 V antes do degrau, 1,94 V depois e 2,44 V após o distúrbio. Antes do degrau,
     a faixa encosta em **0 V**, onde o saturador corta. O pico no degrau continua por volta de
     19,5 V (A) e 14,5 V (B).

> O gerador do Xcos é diferente do `grand` do script. Por isso a realização do ruído não é a
> mesma, mas as estatísticas são: RMS da flutuação de $u$ ≈ 0,53 V e pico a pico ≈ 4 V.

## 7. Comparação V.b × V.c

Rode os dois diagramas, ou desative os blocos de $d$ e $n$ pondo `D_amp = 0` e `sigma_n = 0` no
contexto, e compare $u$. Com o TOWS_c gravando $u_A$ nos dois casos, o RMS da flutuação em regime
é:

```scilab
t = uA.time; i = find(t >= 2 & t < 4);
rms_ruido = sqrt(mean((uA.values(i) - mean(uA.values(i))).^2))   // ~0.53 V em V.c, 0 em V.b
```

| Grandeza | V.b | V.c (A e B) |
|---|---|---|
| RMS da flutuação de $u$ em regime | 0 | ≈ 0,53 V |
| $u$ mínimo | 1,29 V | 0 V (saturado) |
| $u$ médio final | 1,935 V | 2,435 V |
