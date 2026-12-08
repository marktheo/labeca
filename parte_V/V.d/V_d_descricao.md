# V.d — Filtro passa-baixa de primeira ordem na realimentação

## Enunciado

> **V.d)** Por fim, projete um filtro passa-baixa de primeira ordem e o adicione à realimentação
> do sistema. Compare a ação de controle e a saída do sistema da simulação **V.c** e **V.d**.

O cenário é o do V.c, nas duas arquiteturas, com os parâmetros do IV.d:

| Elemento | Valor |
|---|---|
| Planta | $G(s) = K/(Ts+1)$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s |
| Controlador | $K_p = 13{,}4557$, $T_I = 15{,}094$ ms, $T_D = 1{,}822$ ms, $N = 200$ rad/s |
| Ruído de medição | gaussiano, $\sigma_n = 0{,}03$ V, retido a cada 1 ms, semente 2026 (o mesmo do V.c) |
| Distúrbio | $d = -0{,}5$ em $t = 4$ s |
| Saturador | $[0, 20]$ V |

## Filtro projetado

$$F(s) = \frac{\omega_f}{s+\omega_f} = \frac{1}{\tau_fs+1},\qquad
\boxed{\omega_f = 1000\ \text{rad/s}}\ (\tau_f = 1\ \text{ms},\ f_c \approx 159\ \text{Hz}).$$

O filtro atua sobre a medição ruidosa, antes do controlador. Com ele, as leis de controle ficam:

- PID-real: $U = C_{PID}\,(R - F\,Y_m)$;
- PI-D-real: $U = C_{PI}R - C_{PID}\,F\,Y_m$, em que o erro **e** o ramo D recebem a medição
  filtrada.

## Metodologia

1. **O filtro entra na malha.** A equação característica passa a ser $1 + C_{PID}GF = 0$, de 4ª
   ordem. O filtro não é só um tratamento do sinal: o polo $-\omega_f$ atrasa a fase da malha.
   Quanto menor $\omega_f$, menos ruído chega a $u$, mas menor a margem de fase e maior o
   sobressinal. O ganho DC continua unitário, porque $F(0)=1$, e o erro em regime continua nulo.
2. **Varredura de $\omega_f$.** Para $\omega_f$ entre 300 e 3000 rad/s, calculamos:
   - a margem de fase de $L = C_{PID}GF$;
   - $M_p$ e $t_s$ do degrau sem ruído, nas duas arquiteturas;
   - o RMS e a variação total da flutuação de $u$ causada pelo ruído, numa simulação de 2 s em
     regime.
3. **Critério de projeto.** Sem filtro, a frequência de cruzamento é $\omega_c = 242$ rad/s, com
   margem de fase de 87,8°. Escolhemos $\omega_f \approx 4\,\omega_c$, o que dá:
   - perda de margem de fase de 13,5°;
   - $M_p$ do PID-real de 10 % para 11,1 %, ainda perto da especificação do IV.d;
   - $t_s$ continuando abaixo de 50 ms.

   Abaixo de cerca de 700 rad/s, o sobressinal dispara: 15 % em 500 rad/s e 33 % em 300 rad/s.
4. **Simulação.** O mesmo RK4 de passo fixo do V.c, agora com o estado do filtro,
   $\dot x_f = \omega_f(y + n - x_f)$ e $x_f(0) = y_0$. Usamos o **mesmo ruído** do V.c, para a
   comparação ponto a ponto.
5. **Comparação V.c × V.d.**
   - Ação de controle: RMS, pico a pico e variação total da flutuação, pico no degrau, saturação
     e valor médio após o distúrbio.
   - Saída: $M_p$, $t_s$, flutuação em regime e afundamento no distúrbio.

## Resultados principais

**Varredura** (PID-real; o $M_p$ do PI-D-real está entre parênteses):

| $\omega_f$ [rad/s] | MF [°] | $M_p$ | $t_s$ [ms] | RMS de $u$ por ruído [V] | Variação total de $u$ [V/s] |
|---|---|---|---|---|---|
| sem filtro | 87,8 | 10,0 % (13,4 %) | 50,0 | 0,509 | 707 |
| 3000 | 83,2 | 10,3 % (13,7 %) | 49,1 | 0,439 | 561 |
| 2000 | 80,9 | 10,5 % (13,8 %) | 48,6 | 0,405 | 502 |
| **1000** | **74,3** | **11,1 % (14,4 %)** | **47,1** | **0,331** | **343** |
| 700 | 69,1 | 11,8 % (15,1 %) | 45,8 | 0,289 | 262 |
| 500 | 63,1 | 15,3 % (16,1 %) | 43,9 | 0,251 | 198 |
| 300 | 52,0 | 32,8 % (28,4 %) | 39,2 | 0,198 | 125 |

**V.c × V.d** (cenário completo; os valores de ruído e distúrbio são iguais nas duas
arquiteturas):

| Grandeza | V.c (sem filtro) | V.d (com filtro) |
|---|---|---|
| RMS da flutuação de $u$ em regime | 0,530 V | **0,334 V (−37 %)** |
| Pico a pico de $u$ em regime | 4,04 V | **2,76 V** |
| Variação total de $u$ | 757 V/s | **360 V/s (−52 %)** |
| Tempo com $u$ saturado em 0 V | 0,12 % | **0** |
| Pico de $u$ no degrau: PID / PI-D | 19,45 / 14,55 V | 19,83 / 14,98 V |
| $u$ médio após o distúrbio | 2,435 V | 2,435 V |
| $M_p$ / $t_s$ do PID-real (sem ruído) | 10,0 % / 50,0 ms | 11,1 % / 47,1 ms |
| $M_p$ / $t_s$ do PI-D-real (sem ruído) | 13,4 % / 54,7 ms | 14,4 % / 52,0 ms |
| Afundamento por $d$ (linear) | −0,0230 V | −0,0248 V |
| RMS da flutuação de $y$ em regime | 0,0106 V | 0,0110 V |
| Polos de MF | $-68{,}6\pm j54{,}4$; $-343$ | $-71{,}6\pm j55{,}3$; $-533\pm j193$ |

**Conclusões:**

- **Ação de controle.** O filtro remove os degraus que o ruído retido provocava em $u$ a cada 1 ms,
  e $u$ fica contínuo e mais suave. A variação total cai pela metade e a saturação inferior some.
- **Por que não reduz mais.** $|U/N|$ já passa de cerca de 17 dB a partir de 100 rad/s, e o
  filtro só atenua acima de $\omega_f$. A parte do ruído entre 100 e 1000 rad/s continua
  chegando a $u$. Baixar $\omega_f$ reduziria mais o ruído, mas comprometeria a resposta. Ir além
  exigiria reprojetar o controlador já com o filtro na malha, por exemplo com $N$ menor.
- **Saída.** A saída quase não muda:
  - o sobressinal sobe cerca de 1 ponto percentual;
  - o $t_s$ cai cerca de 3 ms, porque o par dominante fica um pouco mais rápido e menos amortecido;
  - o afundamento pelo distúrbio aumenta 8 %;
  - a flutuação de $y$ sobe levemente, pela pequena ressonância que o filtro cria em $|Y/N|$.

  O ruído na saída real nunca foi o problema: a malha já o filtrava.
- **Arquiteturas.** Como no V.c, o efeito de $n$ e $d$ é o mesmo no PID-real e no PI-D-real. O
  filtro beneficia as duas igualmente. O PI-D-real continua com o pico de $u$ menor no degrau.

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [V_d_descricao.md](V_d_descricao.md) | Este arquivo: enunciado, projeto do filtro e metodologia |
| [V_d_filtro_passa_baixa.sce](V_d_filtro_passa_baixa.sce) | Script Scilab: varredura de $\omega_f$, simulação V.c × V.d, métricas e figuras |
| [xcos.md](xcos.md) | Como inserir o filtro no diagrama do V.c no Xcos |
| [V_d_solucao.pdf](V_d_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
