# V.b — Comparação entre PI-D-real e PID-real (sem ruído e sem distúrbio)

## Enunciado

> **V.b)** Considerando que não há ruído de medição ($N(s) = 0$) nem distúrbios ($D(s) = 0$) e
> usando os mesmos parâmetros do controlador PID, compare a saída do sistema e esforço de
> controle entre as arquiteturas PI-D-real e PID-real.

- Planta: $G(s) = K/(Ts+1)$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.
- Parâmetros: os do PID-real projetado no IV.d, $K_p = 13{,}4557$, $T_I = 15{,}094$ ms,
  $T_D = 1{,}822$ ms e $N = 200$ rad/s.

## Metodologia

1. **As duas leis de controle**, deduzidas no V.a:
   - PID-real: $U = C_{PID}(R - Y)$;
   - PI-D-real: $U = C_{PI}R - C_{PID}Y$.

   Aqui $C_{PI} = K_p(1+1/(T_Is))$ e $C_{PID} = K_p(1+1/(T_Is)+T_DNs/(s+N))$. Como a realimentação
   é a mesma, os polos de malha fechada são iguais. Com $n = d = 0$, a única excitação é a
   referência, então **toda** a diferença está em $Y/R$ e $U/R$.
2. **Cenário.** Começa em equilíbrio com $r = 2$ V, e o degrau para 3 V ocorre em $t = 1$ s. Não
   há distúrbio nem ruído. O saturador $[0, 20]$ V fica na malha, mas não atua em nenhuma das
   duas. Para cada arquitetura, as condições iniciais de equilíbrio são as do IV.d e do V.a.
3. **Simulação.** As duas malhas não lineares são integradas com `ode`:
   - uma visão geral de 0 a 2 s, com amostragem de 0,1 ms;
   - uma simulação fina do degrau, com passo de 1 µs e duração de 200 ms.

   Os modelos foram conferidos contra as funções de transferência lineares, com diferença máxima
   de $5\cdot10^{-5}$ V.
4. **Métricas.**
   - Saída: $M_p$, $t_p$, $t_r$ (10–90 %), $t_s$ (2 %), IAE e ISE.
   - Esforço de controle: o salto de $u$ no degrau, $u_{\max}$, $\int(u-u_\infty)^2dt$ e a
     variação total $\sum|\Delta u|$.
5. **Decomposição de $u$** em parcelas P, I e D, para mostrar de onde vem a diferença.
6. **Resposta em frequência** de $|Y/R|$ e $|U/R|$. O ganho de $U/R$ em alta frequência é
   o salto de $u$ por volt de degrau.

## Resultados principais

| Grandeza | PID-real | PI-D-real |
|---|---|---|
| Sobressinal $M_p$ | **10,0 %** | 13,3 % |
| Tempo de pico $t_p$ | 22,5 ms | 24,5 ms |
| Tempo de subida $t_r$ | **7,3 ms** | 8,9 ms |
| Tempo de acomodação $t_s$ | **50,0 ms** | 54,6 ms |
| IAE / ISE | **0,0061 V·s / 0,0020 V²·s** | 0,0079 V·s / 0,0028 V²·s |
| Salto de $u$ no degrau | 18,36 V | **13,46 V** |
| $u_{\max}$ | 19,65 V | **14,75 V** (−25 %) |
| $\int(u-u_\infty)^2dt$ | 0,602 V²·s | **0,459 V²·s** (−24 %) |
| Variação total de $u$ | 36,5 V | **26,8 V** (−26 %) |
| $|U/R|$ em alta frequência | 25,3 dB | **22,6 dB** |
| Erro em regime / $u$ final | 0 / 1,935 V | 0 / 1,935 V |

**Parcelas de $u$ em $t = 0^+$:**
- **Parcela P:** é a mesma nas duas, +13,46 V.
- **Parcela D no PID-real:** dá um "chute" de $K_pT_DN\cdot\Delta r = +4{,}90$ V no instante do
  degrau.
- **Parcela D no PI-D-real:** começa em zero e fica **negativa**, com mínimo de −1,84 V em 5,5 ms.
  Ela freia a subida de $y$ em vez de empurrá-la.

**Conclusão:** com os mesmos parâmetros, o PI-D-real usa cerca de 25 % menos esforço de controle
e elimina o salto derivativo. Em troca, a resposta fica um pouco mais lenta e com mais sobressinal.
A causa é o zero em $-1/T_I = -66{,}3$, mais próximo dos polos dominantes ($-68{,}6 \pm j54{,}4$)
do que os zeros do PID ($-97{,}6 \pm j13{,}8$). Por isso, o PI-D-real deixa de cumprir exatamente
as metas do IV.d, que eram $M_p = 10\,\%$ e $t_s = 50$ ms. Para cumpri-las, seria preciso
reajustar os parâmetros, o que fica fora do pedido do item.

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [V_b_descricao.md](V_b_descricao.md) | Este arquivo: enunciado e metodologia |
| [V_b_comparacao_PID_PI_D.sce](V_b_comparacao_PID_PI_D.sce) | Script Scilab: simulação das duas arquiteturas, métricas e figuras |
| [xcos.md](xcos.md) | Passo a passo para montar as duas malhas lado a lado no Xcos |
| [V_b_solucao.pdf](V_b_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
