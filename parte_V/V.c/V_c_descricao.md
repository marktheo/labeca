# V.c — Ruído de medição e distúrbio: efeito na ação de controle

## Enunciado

> **V.c)** Adicione um ruído de medição $N(s)$ de alta frequência e um distúrbio $D(s)$ de
> amplitude 0,5 aplicado 3 s após degrau no sinal de referência. Compare a ação de controle das
> simulações **V.b** e **V.c**.

Usamos as mesmas duas arquiteturas do V.b, PID-real e PI-D-real, com os parâmetros do IV.d:
$K_p = 13{,}4557$, $T_I = 15{,}094$ ms, $T_D = 1{,}822$ ms e $N = 200$ rad/s. A planta é
$G(s) = K/(Ts+1)$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.

## Escolhas de modelagem

- **Ruído de medição $n(t)$:** o enunciado não especifica o ruído. Adotamos ruído gaussiano de
  média zero e desvio-padrão $\sigma_n = 0{,}03$ V, cerca de 1 % do sinal de 3 V, mantido
  constante a cada $T_{s,n} = 1$ ms.
  - O espectro útil vai até $\approx\pi/T_{s,n} \approx 3100$ rad/s, bem acima da banda da malha,
    de cerca de 100 rad/s. Por isso é um ruído de "alta frequência".
  - É exatamente o que o bloco **RAND_m** do Xcos gera com um relógio de 1 ms.
  - A semente é fixa (2026), então o resultado é reprodutível.
  - O ruído entra na **medição**, $y_m = y + n$, como na Figura 2. A planta não sofre o ruído
    diretamente.
- **Distúrbio:** frenamento $d = -0{,}5$, somado a $u$ em $t = 4$ s, 3 s após o degrau. É a mesma
  convenção da Parte IV.
- **Cenário:**
  - começa em equilíbrio com $r = 2$ V;
  - o degrau para 3 V ocorre em $t = 1$ s;
  - a simulação vai até 6 s;
  - o saturador $[0, 20]$ V fica na malha.
- **Integração:** como o ruído é constante por trechos, usamos Runge-Kutta 4 de passo fixo,
  $h = 50$ µs, alinhado com os instantes de troca do ruído. O mesmo integrador reproduz o V.b,
  com $n = d = 0$, para a comparação ser feita na mesma grade de tempo.

## Metodologia

1. **Teoria.** Pelo V.a, $U/N = -C_{PID}/(1+C_{PID}G)$ e $U/D = -C_{PID}G/(1+C_{PID}G)$ são
   **iguais nas duas arquiteturas**. Logo, a parcela de $u$ causada por $n$ e $d$ também é igual.
   Em alta frequência, $|U/N| \to K_p(1+T_DN) = 18{,}36$ (25,3 dB). A flutuação de $u$ deve ficar
   perto de $18{,}36\,\sigma_n \approx 0{,}55$ V RMS.
2. **Simulação** das duas arquiteturas em dois casos: V.b ($n = d = 0$) e V.c (com $n$ e $d$).
3. **Métricas da ação de controle:**
   - RMS e pico a pico da flutuação de $u$ em regime;
   - $u$ máximo e mínimo;
   - tempo em saturação;
   - variação total por segundo;
   - mudança média de $u$ após o distúrbio.
4. **Verificação da superposição:** conferimos que $(u_{V.c} - u_{V.b})$ é o mesmo nas duas
   arquiteturas.
5. **Ganho do ruído em frequência:** comparamos $|U/N(j\omega)|$ com derivada real ($N = 200$) e
   com derivada ideal ($N \to \infty$), para mostrar o papel do filtro.

## Resultados principais

| Ação de controle | PID V.b | PID V.c | PI-D V.b | PI-D V.c |
|---|---|---|---|---|
| RMS da flutuação de $u$ em regime | 0 | **0,53 V** | 0 | **0,53 V** |
| Pico a pico de $u$ em regime | 0 | 4,04 V | 0 | 4,04 V |
| $u$ máximo (no degrau) | 19,65 V | 19,45 V | 14,75 V | 14,55 V |
| $u$ mínimo | 1,29 V | **0 V (satura)** | 1,29 V | **0 V (satura)** |
| Tempo saturado (em 0 V) | 0 | 0,12 % | 0 | 0,12 % |
| Variação total de $u$ | 6 V/s | **733 V/s** | 4,5 V/s | **731 V/s** |
| Mudança média de $u$ após o distúrbio | — | +0,500 V | — | +0,500 V |

Observações:

- **O ruído domina a ação de controle.** Em regime, $u$ passa a oscilar cerca de ±2 V em torno do
  valor médio: 0,53 V RMS, próximo do limite teórico de 0,55 V. A variação total sobe cerca de
  120 vezes. Para o PWM e o motor, isso significa chaveamento, aquecimento e desgaste
  desnecessários.
- **Saturação inferior.** Antes do degrau, $u$ médio é só 1,29 V. Por isso o ruído leva $u$ a
  pedir até −0,76 V, e o saturador corta em 0 V: 84 % das saturações ocorrem nesse trecho, e o
  restante entre o degrau e o distúrbio. Depois do distúrbio, $u$ médio é 2,44 V, e não há mais
  saturação.
- **O PI-D não ajuda contra o ruído.** A flutuação de $u$ é idêntica nas duas arquiteturas, e
  $(u_{V.c}-u_{V.b})$ coincide nelas com erro de $2\cdot10^{-13}$ V. A vantagem do PI-D-real
  continua sendo só a resposta ao degrau: pico de 14,5 V contra 19,5 V.
- **O filtro $N$ é o que limita o estrago.** Com derivada ideal, $|U/N|$ seria de cerca de 35 dB
  em $\pi/T_{s,n}$ e continuaria crescendo. Com $N = 200$, ele satura em 25,3 dB.
- **Distúrbio:** as duas arquiteturas o rejeitam igualmente. O desvio teórico é de −0,023 V, que
  com o ruído aparece como cerca de −0,03 V. O integrador aumenta $u$ médio em exatamente
  +0,500 V para compensar o frenamento ($u_\infty$ = 2,435 V).
- **Saída real:** o ruído chega pouco a $y$ (0,011 V RMS, contra 0,031 V em $n$). A planta e a
  malha filtram as altas frequências. Quem "sofre" é a ação de controle.

Esses resultados motivam o V.d: um filtro passa-baixa na realimentação para reduzir o ruído que
chega ao controlador.

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [V_c_descricao.md](V_c_descricao.md) | Este arquivo: enunciado, modelagem e metodologia |
| [V_c_ruido_disturbio.sce](V_c_ruido_disturbio.sce) | Script Scilab: geração do ruído, simulação RK4 (V.b e V.c), métricas e figuras |
| [xcos.md](xcos.md) | Passo a passo para acrescentar ruído e distúrbio ao diagrama do V.b no Xcos |
| [V_c_solucao.pdf](V_c_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
