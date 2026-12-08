# V.d — Filtro passa-baixa na realimentação, no Xcos

Partimos do diagrama do [V.c](../V.c/xcos.md): as duas malhas, PID-real (A) e PI-D-real (B), com
ruído $n$ e distúrbio $d$. Em cada malha, inserimos o filtro $F(s) = \omega_f/(s+\omega_f)$ logo
depois do somador ($y + n$). Assim, **tudo** o que o controlador recebe passa a ser a medição
filtrada $y_f$. Salve o diagrama do V.c com outro nome antes, porque ele serve para a comparação
"V.c × V.d".

## 1. Onde entra o filtro (em cada malha)

```
                                             n(t)
                                              │ +
 ... ──►[ CLSS ]──●──► y (saída real, para o scope)
                  │
                  └──►( + )──► ym ──►[ F(s): CLSS, x0 = r0 ]──● yf
                                                              │
                    erro (entrada −)  ◄───────────────────────┤
                    ramo D, só na malha B (entrada do TD) ◄───┘
```

Na malha A (PID-real), $y_f$ vai só para a entrada **−** do erro. Na malha B (PI-D-real), vai
para o erro **e** para o $T_D$ do ramo D.

## 2. Contexto da simulação

Use o contexto do V.c e acrescente:

```scilab
wf = 1000;          // corte do filtro passa-baixa [rad/s]  (tau_f = 1 ms, fc ~ 159 Hz)
```

## 3. Bloco novo (um por malha)

| Bloco | Paleta | Parâmetros |
|---|---|---|
| **CLSS** (filtro $F$) | Sistemas contínuos | A = `-wf`; B = `wf`; C = `1`; D = `0`; Initial state = `r0` |

**Por que CLSS, e não CLR `wf/(s+wf)`?** O CLR começa com estado nulo. O filtro diria então ao
controlador que $y_f(0) = 0$, quando na verdade $y = 2$ V. Isso geraria um erro inicial de 2 V e
um transitório espúrio enorme: $u$ bateria em 20 V. Com o CLSS e o estado inicial $r_0$, o filtro
já começa em equilíbrio. O mesmo cuidado foi tomado com a planta desde a Parte IV.

## 4. Ligações (repita nas malhas A e B)

1. Remova os links que saíam do SUMMATION ($y + n$) para o controlador.
2. Ligue o SUMMATION ($y + n$) → CLSS (filtro). A saída do filtro é $y_f$.
3. $y_f$ → entrada **−** do somador do erro. Na malha B, ligue também $y_f$ → GAINBLK_f ($T_D$).
4. O scope continua com $y$ (saída do CLSS da planta) e $u$ (saída do SATURATION).

> Dica: para ver o que o filtro faz com a medição, ligue $y_m$ e $y_f$ a um CMSCOPE extra. A
> medição bruta mostra os degraus de 1 ms do ruído, e a filtrada é contínua.

## 5. Configuração e execução

1. **Simulação → Configuração:** Final integration time = `6`; **Maximum step size** = `5e-5`.
2. Clique em **Iniciar** (▶).
3. O que você deve ver, comparando com o V.c:
   - **$u$:** a "faixa" de ruído fica mais estreita, cerca de ±1,4 V em vez de ±2 V, e deixa de
     encostar em 0 V antes do degrau. Com zoom, $u$ deixa de ter degraus a cada 1 ms e fica
     contínuo.
   - **$y$:** praticamente igual ao V.c. O sobressinal do degrau sobe cerca de 1 ponto percentual.

## 6. Resultados esperados (checagem)

Os valores são os mesmos nas duas malhas, exceto o pico de $u$ no degrau:

| Grandeza | V.c | V.d |
|---|---|---|
| RMS da flutuação de $u$ em regime | ≈ 0,53 V | ≈ 0,33 V |
| Pico a pico de $u$ em regime | ≈ 4 V | ≈ 2,8 V |
| $u$ satura em 0 V? | sim (raramente) | não |
| Pico de $u$ no degrau, A / B | ≈ 19,5 / 14,5 V | ≈ 19,8 / 15,0 V |
| Sobressinal, A / B (sem ruído) | 10,0 / 13,4 % | 11,1 / 14,4 % |
| $u$ médio final | 2,435 V | 2,435 V |

Como o gerador de ruído do Xcos é diferente do `grand` do script, os valores de ruído batem só em
estatística.

Para repetir a varredura de $\omega_f$, mude `wf` no contexto, por exemplo 300, 500 ou 3000, e
observe o compromisso: menos ruído em $u$, mas mais sobressinal.
