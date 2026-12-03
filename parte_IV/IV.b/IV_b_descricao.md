# IV.b — Projeto de um controlador do tipo PI

## Enunciado

> **Projeto de um controlador do tipo PI:** Calcule os parâmetros $K_p$ e $T_I$ para que o sistema
> nunca oscile, independente do ganho $K_p$. O tempo de acomodação deve ser em torno de 2 s. Se
> possível, faça com que um polo seja cinco vezes maior que o polo mais próximo do eixo real.

Condições gerais da Parte IV que também se aplicam:

- Planta: $G(s) = \dfrac{K}{Ts+1}$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.
- Referência: degrau de 2 V para 3 V.
- Distúrbio: frenamento, degrau de amplitude 0,5 aplicado 3 s após a mudança da referência.
- A ação de controle não pode passar de 20 V; se passar, é preciso pôr um saturador na malha.
- Analisar a resposta pela posição dos polos de malha fechada (lugar das raízes).

> **Leitura do enunciado:** "o polo mais próximo do eixo real" foi lido como *o polo mais próximo do
> eixo imaginário*, ou seja, o polo dominante. Todos os polos deste projeto estão sobre o eixo real,
> então a leitura literal não distinguiria nenhum polo dos demais.

## Metodologia

1. **Controlador.** O PI corresponde aos ramos P e I do PID-real da Figura 1:
   $C(s) = K_p\left(1 + \dfrac{1}{T_Is}\right) = K_p\dfrac{T_Is + 1}{T_Is}$.
   Ele acrescenta um polo na origem e um zero em $s = -1/T_I$.
2. **Equação característica.** $1 + C(s)G(s) = 0$ dá
   $$s^2 + \frac{1+K_pK}{T}\,s + \frac{K_pK}{T\,T_I} = 0.$$
3. **Condição de "nunca oscilar para qualquer $K_p$".** As raízes precisam ser reais para todo
   $K_p>0$, isto é, o discriminante deve ser $\ge 0$. Com $a = K_pK$, isso exige
   $(1+a)^2 \ge 4aT/T_I$ para todo $a>0$. O mínimo de $(1+a)^2/a$ é 4, em $a = 1$. Logo,
   $$T_I \ge T.$$
   No lugar das raízes, isso significa que o zero do PI fica **entre** os polos de malha aberta
   ($0$ e $-1/T$). Os dois ramos ficam então inteiramente sobre o eixo real.
4. **Tempo de acomodação.** Para ter $t_s \approx 2$ s (critério de 2 %), o polo dominante fica em
   $s = -p_1$, com $p_1 = 4/t_s = 2$ rad/s.
5. **Segundo polo, 5 vezes maior.** $p_2 = 5p_1 = 10$ rad/s.
6. **Alocação de polos.** Comparando com $(s+p_1)(s+p_2) = s^2 + 12s + 20$:
   - $\dfrac{1+K_pK}{T} = 12 \Rightarrow K_p = \dfrac{12T - 1}{K} = 0{,}16774$
   - $\dfrac{K_pK}{T\,T_I} = 20 \Rightarrow T_I = \dfrac{K_pK}{20T} = 0{,}12381$ s
   - Verificação: $T_I = 0{,}1238 > T = 0{,}105$. A condição do passo 3 vale e o zero fica em $-8{,}08$, entre $0$ e $-9{,}52$.
7. **Resposta teórica.** Por frações parciais, $y(t) = 1 - 0{,}9405\,e^{-2t} - 0{,}0595\,e^{-10t}$
   para um degrau unitário. Daí saem $t_s = 1{,}925$ s, $t_r = 1{,}077$ s e nenhum sobressinal.
   O erro em regime é nulo, porque o sistema passa a ser de tipo 1.
8. **Esforço de controle.** O ramo proporcional dá um salto de $K_p\Delta r = 0{,}168$ V no degrau.
   Depois, o integrador leva $u$ até $r/K$. O máximo é cerca de 2,43 V, já com o distúrbio, muito
   abaixo de 20 V. O saturador $[0, 20]$ V fica na malha, mas não atua.
9. **Distúrbio.** $Y/D = \dfrac{(K/T)\,s}{(s+2)(s+10)}$. O zero na origem faz o desvio em regime
   ser **nulo**. O pico transitório, para $d = -0{,}5$, é de $-0{,}494$ V e ocorre 0,20 s depois do
   distúrbio.
10. **Simulação.** A malha não linear, por causa do saturador, é integrada com `ode` no Scilab, a
    partir do equilíbrio: $y_0 = 2$ V e saída do integrador $u_I = 2/K$.
11. **Lugar das raízes e família de respostas.** O script desenha o lugar das raízes com $T_I$ fixo
    e as respostas ao degrau para vários $K_p$. Todas são sem oscilação, o que confirma o passo 3.

### Alternativa considerada

O cancelamento polo-zero ($T_I = T$) também nunca oscila: a malha fechada vira de 1ª ordem, com
polo em $-K_pK/T$. Para $t_s = 2$ s, bastaria $K_p = 0{,}1355$. Mas aí só resta um polo, e o
requisito "um polo cinco vezes maior que o outro" não pode ser atendido. Por isso foi escolhida a
alocação com zero entre os polos.

### Convenções (as mesmas do IV.a)

- A simulação começa no equilíbrio com $r = 2$ V. O degrau de referência ocorre em $t = 1$ s e o
  distúrbio em $t = 4$ s. A simulação vai até 6 s.
- O distúrbio entra somado a $u$, com $d = -0{,}5$ (frenamento). Para usar $+0{,}5$, basta mudar `D_sinal`.

## Resultados principais

| Grandeza | Valor |
|---|---|
| $K_p$ | 0,16774 |
| $T_I$ | 0,12381 s ($K_i = K_p/T_I = 1{,}355$ s⁻¹) |
| Zero do PI | $-8{,}08$ rad/s |
| Polos de malha fechada | $-2$ e $-10$ rad/s |
| Tempo de acomodação (2 %) | 1,925 s (simulado: 1,926 s) |
| Tempo de subida (10–90 %) | 1,077 s |
| Sobressinal | 0 % |
| Erro em regime | 0 |
| $u_{\max}$ | 2,43 V (o saturador não atua) |
| Pico do desvio pelo distúrbio | $-0{,}494$ V, que se recupera em cerca de 2 s |

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [IV_b_descricao.md](IV_b_descricao.md) | Este arquivo: enunciado e metodologia |
| [IV_b_controlador_PI.sce](IV_b_controlador_PI.sce) | Script Scilab: projeto, métricas, simulação e figuras |
| [xcos.md](xcos.md) | Passo a passo para montar o diagrama no Xcos |
| [IV_b_solucao.pdf](IV_b_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
