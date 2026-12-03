# IV.c — Projeto de um controlador do tipo PD

## Enunciado

> **Projete um controlador do tipo PD:** Calcule os parâmetros $K_p$ e $T_D$ tal que o tempo de
> subida do sistema sob controle PD seja metade do tempo de subida do sistema controlado conforme
> **IV.a**.

Condições gerais da Parte IV que também se aplicam:

- Planta: $G(s) = \dfrac{K}{Ts+1}$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.
- O controlador deve seguir o esquema do **PID-real** (Figura 1). O ramo derivativo é filtrado pelo
  ganho $N$ com o integrador na realimentação.
- Referência: degrau de 2 V para 3 V. Distúrbio: frenamento de 0,5, aplicado 3 s depois.
- A ação de controle não pode passar de 20 V. Se passar, é preciso pôr um saturador e, se
  necessário, recalcular os parâmetros.

## Metodologia

1. **Controlador PD-real.** O ramo D da Figura 1 é $T_D$ seguido de uma malha com ganho $N$ e
   integrador $1/s$ na realimentação. Ele implementa $\dfrac{T_DNs}{s+N}$, a derivada filtrada.
   O controlador completo é
   $$C(s) = K_p\left(1 + \frac{T_DNs}{s+N}\right) = K_p\,\frac{(1+T_DN)\,s + N}{s+N}.$$
2. **Requisito.** No IV.a, $t_r = \tau_P\ln 9 = 11{,}54$ ms, com $\tau_P = 5{,}25$ ms. Logo,
   $t_r^{PD} = 5{,}77$ ms, o que equivale a $\tau_{mf} = 2{,}625$ ms.
3. **Escolha de $K_p$.** A ação derivativa não altera o ganho DC, então o erro em regime é
   $1/(1+K_pK)$, como no P. Mantemos $K_p = 12{,}258$ do IV.a. Com isso o erro continua em 5 %, e a
   comparação isola o efeito do ramo D.
4. **Cancelamento polo-zero.** O zero do PD fica em $-N/(1+T_DN)$. Escolhendo
   $T_D = T - 1/N$, ele cancela o polo da planta em $-1/T$, e
   $$C(s)G(s) = \frac{K_pKN}{s+N} \;\Rightarrow\; \frac{Y(s)}{R(s)} = \frac{K_pKN}{s + N(1+K_pK)}.$$
   A malha fechada é de 1ª ordem, sem sobressinal, com $\tau_{mf} = 1/[N(1+K_pK)]$. Na prática,
   o polo lento da planta é substituído pelo polo do filtro, $-N$, que a realimentação empurra
   20 vezes mais para a esquerda.
5. **Projeto linear.** De $\tau_{mf} = \tau_P/2$ sai $N = 2/T = 19{,}05$ rad/s e $T_D = T/2 = 0{,}0525$ s.
6. **Esforço de controle.** O salto de $u$ no degrau vale $u(0^-) + C(\infty)\Delta r$, com
   $C(\infty) = K_p(1+T_DN) = K_pNT$. Isso dá $1{,}23 + 24{,}5 = 25{,}7$ V, **acima de 20 V**.
   O saturador $[0, 20]$ V passa a atuar.
7. **Recálculo com saturação.** Com o saturador, o projeto linear dá $t_r = 5{,}83$ ms, cerca de
   1 % acima do requisito. Mantendo o cancelamento ($T_D = T - 1/N$), recalculamos $N$ por bisseção
   sobre a simulação não linear, até que $t_r = 5{,}77$ ms **com** saturação. Resultado:
   $N = 19{,}27$ rad/s e $T_D = 0{,}0531$ s.
8. **Distúrbio.** No caminho $d \to y$, o polo da planta **não** é cancelado:
   $$\frac{Y}{D} = \frac{(K/T)(s+N)}{(s+1/T)(s+N(1+K_pK))}.$$
   O desvio em regime é o mesmo do P ($-0{,}0388$ V). Mas cerca de metade dele aparece com a
   constante de tempo da própria planta ($T = 105$ ms). A recuperação é mais lenta que no P.
9. **Simulação.** A malha não linear é integrada com `ode`. Os estados são $y$ e o integrador do
   ramo D, $x_D$. A simulação começa no equilíbrio: $y_0 = 1{,}9$ V e
   $x_{D0} = T_DK_p(r_0 - y_0)$, que faz a saída do ramo D valer zero. As métricas do degrau
   saem de uma simulação fina, com passo de 1 µs.
10. **Lugar das raízes.** Com $T_D$ e $N$ fixos, o polo em $-1/T$ fica parado sobre o zero, que o
    cancela. O polo do filtro vai de $-N$ a $-\infty$. A resposta nunca oscila.

### Convenções (as mesmas dos itens anteriores)

- A simulação começa no equilíbrio com $r = 2$ V. O degrau ocorre em $t = 1$ s e o distúrbio
  $d = -0{,}5$ em $t = 4$ s. A simulação vai até 6 s.

## Resultados principais

| Grandeza | P (IV.a) | PD linear ($N=2/T$) | **PD final (com saturação)** |
|---|---|---|---|
| $K_p$ | 12,258 | 12,258 | **12,258** |
| $T_D$ | — | 0,0525 s | **0,0531 s** |
| $N$ | — | 19,05 rad/s | **19,27 rad/s** |
| Polo de MF ($r\to y$) | $-190{,}5$ | $-381{,}0$ | $-385{,}4$ |
| $t_r$ (10–90 %) | 11,54 ms | 5,77 ms (5,83 ms com saturador) | **5,77 ms** |
| $t_s$ (2 %) | 20,5 ms | 10,3 ms | 10,4 ms |
| Erro em regime | 5 % | 5 % | 5 % |
| $u$ no degrau (antes do saturador) | 13,5 V | 25,7 V | 26,0 V, saturado por cerca de 0,9 ms |
| Desvio pelo distúrbio | $-0{,}039$ V em ≈ 20 ms | — | $-0{,}039$ V em ≈ 0,4 s |

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [IV_c_descricao.md](IV_c_descricao.md) | Este arquivo: enunciado e metodologia |
| [IV_c_controlador_PD.sce](IV_c_controlador_PD.sce) | Script Scilab: projeto, recálculo com saturação, simulação e figuras |
| [xcos.md](xcos.md) | Passo a passo para montar o diagrama no Xcos |
| [IV_c_solucao.pdf](IV_c_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
