# IV.a — Projeto de um controlador do tipo P

## Enunciado

> **Projeto de um controlador do tipo P:** Calcule o parâmetro $K_p$ para que o erro em regime
> permanente/estacionário seja igual a 5% da amplitude do degrau de entrada. Apresente o tempo de
> subida esperado. Compare o erro do sistema controlado em malha fechada com o erro do sistema não
> controlado em malha aberta.

Condições gerais da Parte IV que também se aplicam:

- Planta (motor + gerador-tacômetro): $G(s) = \dfrac{K}{Ts+1}$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.
- Referência: degrau de 2 V para 3 V (tensão no gerador-tacômetro).
- Distúrbio: frenamento do motor, degrau de amplitude 0,5 aplicado 3 s após a mudança da referência.
- A ação de controle (PWM de 20 V) não pode passar de 20 V. Se passar, é preciso pôr um saturador na malha.
- Apresentar referência, saída, distúrbio e ação de controle, e analisar a resposta pela posição dos polos (lugar das raízes).

## Metodologia

1. **Tipo do sistema e erro em regime.** A planta é de tipo 0, sem integrador. Com realimentação
   unitária e controlador $C(s)=K_p$, o Teorema do Valor Final dá, para um degrau de amplitude $A$:
   $$e_{ss} = \frac{A}{1+K_pK}.$$
2. **Cálculo de $K_p$.** Impondo $e_{ss} = 0{,}05A$:
   $1+K_pK = 20 \Rightarrow K_p = 19/1{,}55 \approx 12{,}258$.
3. **Malha fechada.** $\dfrac{Y(s)}{R(s)} = \dfrac{K_pK}{Ts + 1 + K_pK}$. O sistema continua de
   primeira ordem, com ganho DC $0{,}95$, constante de tempo $T/20 = 5{,}25$ ms e polo em
   $s = -190{,}5$ rad/s.
4. **Tempos.** Para um sistema de 1ª ordem, o tempo de subida (10–90 %) é $t_r = \tau\ln 9 \approx 2{,}2\tau$
   e o tempo de acomodação (2 %) é $t_s = \tau\ln 50 \approx 4\tau$.
5. **Comparação.** Calculamos o erro e os tempos para:
   (i) malha aberta sem controlador ($u=r$);
   (ii) malha fechada sem controlador ($K_p = 1$);
   (iii) malha fechada com o controlador P projetado.
6. **Verificação dos limites.** Partindo do equilíbrio em $r=2$ V ($y=1{,}9$ V), o pico da ação de controle
   no degrau é $K_p(3-1{,}9) = 13{,}48$ V, abaixo de 20 V. Mesmo assim, a simulação inclui um saturador
   $[0, 20]$ V, que representa o PWM unidirecional (L_PWM aterrado). Ele não chega a atuar.
7. **Distúrbio.** Calculamos o desvio em regime causado pelo frenamento:
   $\Delta y = \dfrac{K}{1+K_pK}\,d = -0{,}0388$ V. Com controle P sobra erro residual, pois não há ação integral.
8. **Simulação.** A malha fechada não linear (por causa do saturador) é integrada com `ode` no Scilab
   ([IV_a_controlador_P.sce](IV_a_controlador_P.sce)) e também no Xcos
   ([IV_a_controlador_P.zcos](IV_a_controlador_P.zcos), gerado por
   [IV_a_gera_xcos.sce](IV_a_gera_xcos.sce)). As duas simulações dão os mesmos resultados.
9. **Lugar das raízes.** O polo de malha fechada percorre o eixo real de $-9{,}52$ até $-\infty$ conforme
   $K_p$ cresce. A resposta nunca oscila; aumentar $K_p$ só a torna mais rápida e reduz o erro.

### Convenções adotadas

- **Condição inicial:** a simulação começa com o sistema em equilíbrio para $r = 2$ V ($y_0 = 1{,}9$ V).
  O degrau de referência ocorre em $t = 1$ s e o distúrbio em $t = 4$ s. A simulação vai até 6 s.
- **Sinal do distúrbio:** $D(s)$ entra no somador "+" da entrada da planta, como na Figura 2 do
  enunciado. Como representa um *frenamento*, que reduz a velocidade, usamos $d = -0{,}5$. Para usar
  $+0{,}5$, basta mudar `D_sinal = +1` no script ou no contexto do Xcos.
- **"5 % da amplitude do degrau":** como o sistema é linear, o erro é 5 % tanto do incremento de 1 V
  (0,05 V) quanto do valor total de 3 V (0,15 V).

## Resultados principais

| Grandeza | Malha aberta (sem controle) | Malha fechada sem controle ($K_p=1$) | Malha fechada com P |
|---|---|---|---|
| Polo | $-9{,}52$ | $-24{,}29$ | $-190{,}48$ |
| Ganho DC | 1,55 | 0,608 | 0,95 |
| Erro em regime | $-55\,\%$ (saída acima de $r$) | $+39{,}2\,\%$ | $+5\,\%$ |
| Tempo de subida (10–90 %) | 230,7 ms | 90,5 ms | **11,5 ms** |
| Tempo de acomodação (2 %) | 410,8 ms | 161,1 ms | 20,5 ms |

- $K_p = 12{,}258$
- $u_{\max} = 13{,}48$ V (< 20 V, o saturador não atua)
- Saída final com distúrbio: 2,811 V (erro de 0,189 V, ou 6,3 % de 3 V)

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [IV_a_descricao.md](IV_a_descricao.md) | Este arquivo: enunciado e metodologia |
| [IV_a_controlador_P.sce](IV_a_controlador_P.sce) | Script Scilab: cálculo de $K_p$, métricas, simulação e figuras |
| [IV_a_gera_xcos.sce](IV_a_gera_xcos.sce) | Script que gera e simula o diagrama Xcos |
| [IV_a_controlador_P.zcos](IV_a_controlador_P.zcos) | Diagrama Xcos pronto |
| [xcos.md](xcos.md) | Passo a passo para montar o diagrama no Xcos |
| [IV_a_solucao.pdf](IV_a_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
