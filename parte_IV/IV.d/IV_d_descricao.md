# IV.d — Projeto de um controlador do tipo PID

## Enunciado

> **Projete um controlador do tipo PID:** Calcule os parâmetros $K_p$, $T_I$ e $T_D$ para que o
> sistema controlado possua tempo de acomodação igual a 0,05 s. Escolha o percentual de
> overshooting para ser 5 %, 7 % ou 10 %.

Condições gerais da Parte IV que também se aplicam:

- Planta: $G(s) = \dfrac{K}{Ts+1}$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.
- O controlador segue o esquema do **PID-real** (Figura 1). O erro passa por $K_p$ e se divide em
  três ramos: direto (P), $1/(T_Is)$ (I) e o ramo D com o filtro de ganho $N$.
- Referência: degrau de 2 V para 3 V. Distúrbio: frenamento de 0,5, aplicado 3 s depois.
- A ação de controle não pode passar de 20 V. Se passar, é preciso pôr um saturador e, se
  necessário, recalcular os parâmetros.

**Sobressinal escolhido: 10 %.** Com as mesmas regras de projeto, é a única das três opções em que
a ação de controle fica abaixo de 20 V. Com 5 % e 7 % o pico de $u$ seria de 25,9 V e 23,6 V
(ver a tabela abaixo). O script aceita qualquer uma delas: basta mudar `Mp_req`.

## Metodologia

1. **Controlador PID-real.**
   $$C(s) = K_p\left(1+\frac{1}{T_Is}+\frac{T_DNs}{s+N}\right)
   = K_p\,\frac{T_I(1+T_DN)\,s^2 + (T_IN+1)\,s + N}{T_I\,s\,(s+N)}.$$
   Com a planta de 1ª ordem, a malha fechada é de **3ª ordem** e tem os **dois zeros do PID**.
2. **Especificações → polos dominantes.** Pelas fórmulas de 2ª ordem:
   - $\zeta = \dfrac{-\ln M_p}{\sqrt{\pi^2+\ln^2M_p}} = 0{,}591$;
   - $\sigma = \zeta\omega_n = 4/t_s = 80$ s⁻¹;
   - $\omega_n = 135{,}3$ rad/s, com polos em $-80 \pm j109{,}2$.
3. **Alocação de polos.** O polinômio característico desejado é
   $\Delta(s) = (s^2+2\zeta\omega_ns+\omega_n^2)(s+p)$, com o terceiro polo em $p = 5\sigma$
   (não dominante). Igualando os coeficientes, obtemos 3 equações para 4 incógnitas
   ($K_p$, $T_I$, $T_D$ e $N$). Fixamos $N = 200$ rad/s, perto do meio da faixa em que
   $K_p>0$ e $T_D\ge 0$ (90 a 400 rad/s), e resolvemos para $K_p$, $T_I$ e $T_D$ em forma fechada.
4. **Verificação.** O projeto nominal dá $M_p = 14{,}8\,\%$ e $t_s = 30{,}4$ ms. As metas não são
   atingidas por dois motivos:
   - os zeros do PID ($\approx -100$) ficam próximos dos polos dominantes, o que acelera a subida e
     aumenta o sobressinal;
   - $t_s \approx 4/\sigma$ é só uma estimativa pela envoltória. Mesmo uma 2ª ordem pura com
     esses polos acomoda em cerca de 32 ms.

   Além disso, o pico de $u$ chegaria a 25 V.
5. **Correção numérica.** Mantendo as regras ($p = 5\sigma$ e $N = 200$), usamos `fsolve` para
   ajustar $\zeta$ e $\sigma$ dos polos dominantes até que a resposta **simulada** tenha
   $M_p = 10\,\%$ e $t_s = 50$ ms exatamente. Resultado: $\zeta = 0{,}784$ e $\sigma = 68{,}6$.
6. **Esforço de controle.** O salto de $u$ no degrau é $C(\infty)\Delta r = K_p(1+T_DN)\cdot 1$ V.
   Assim, $u$ vai de 1,29 V a **19,65 V**, dentro do limite. O saturador fica na malha, mas não
   atua, e não é preciso recalcular.
7. **Distúrbio.** $Y/D = G/(1+CG)$ tem um zero na origem, que vem do integrador. O desvio
   causado pelo frenamento é eliminado: pico de $-0{,}023$ V em cerca de 10 ms, com retorno em
   cerca de 50 ms.
8. **Simulação.** A malha não linear é integrada com `ode`. Os estados são:
   - $y$;
   - $x_I$, a saída do ramo integral;
   - $x_D$, o integrador do filtro do ramo D.

   A simulação começa no equilíbrio, com $r = 2$ V: $y_0 = 2$ V (erro nulo), $x_{I0} = r_0/K$ e
   $x_{D0} = 0$.
9. **Lugar das raízes.** Com $T_I$, $T_D$ e $N$ fixos e $K_p$ variável:
   - os ramos que saem de $0$ e $-1/T$ se encontram, formam um par complexo e terminam nos zeros
     complexos do PID;
   - o ramo que sai de $-N$ vai para $-\infty$.

   O $K_p$ projetado coloca o par na reta $\zeta = 0{,}784$.

### Convenções (as mesmas dos itens anteriores)

- A simulação começa no equilíbrio com $r = 2$ V. O degrau ocorre em $t = 1$ s e o distúrbio
  $d = -0{,}5$ em $t = 4$ s. A simulação vai até 6 s.
- $t_s$ usa o critério de 2 % da amplitude do degrau. $M_p$ é medido em relação à amplitude do
  degrau.

## Resultados principais

| Grandeza | Nominal | **Corrigido (final)** |
|---|---|---|
| $\zeta$, $\sigma$ | 0,591; 80 | **0,784; 68,6** |
| Polos de MF | $-80\pm j109{,}2$; $-400$ | $-68{,}6\pm j54{,}4$; $-343{,}3$ |
| $K_p$ | 14,829 | **13,456** |
| $T_I$ | 5,98 ms | **15,09 ms** |
| $T_D$ | 3,005 ms | **1,822 ms** |
| $N$ | 200 rad/s | **200 rad/s** |
| Zeros do PID | — | $-97{,}6 \pm j13{,}8$ |
| $M_p$ | 14,8 % | **10,0 %** |
| $t_s$ (2 %) | 30,4 ms | **50,0 ms** |
| $t_r$ (10–90 %) | 4,8 ms | 7,3 ms |
| $u$ máximo | 25,0 V | **19,65 V** (não satura) |
| Erro em regime (degrau e distúrbio) | 0 | 0 |

**Comparação das três opções de sobressinal** (mesmas regras: $p=5\sigma$, $N=200$):

| $M_p$ | $\zeta$ corrigido | $\sigma$ corrigido | $K_p$ | $T_I$ [ms] | $T_D$ [ms] | $u$ máx [V] |
|---|---|---|---|---|---|---|
| 5 % | 1,077 | 81,9 | 20,015 | 24,95 | 1,155 | 25,9 |
| 7 % | 0,926 | 76,9 | 17,223 | 19,21 | 1,463 | 23,6 |
| **10 %** | **0,784** | **68,6** | **13,456** | **15,09** | **1,822** | **19,65** |

Para 5 %, $\zeta>1$: os polos dominantes ficam reais e todo o sobressinal vem dos zeros.

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [IV_d_descricao.md](IV_d_descricao.md) | Este arquivo: enunciado e metodologia |
| [IV_d_controlador_PID.sce](IV_d_controlador_PID.sce) | Script Scilab: projeto nominal, correção, comparação, simulação e figuras |
| [xcos.md](xcos.md) | Passo a passo para montar o diagrama no Xcos |
| [IV_d_solucao.pdf](IV_d_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
