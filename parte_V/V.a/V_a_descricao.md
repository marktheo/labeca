# V.a — Abstração de uma arquitetura PI-D-real

## Enunciado

> **Parte V — Simulação e projeto de controladores utilizando a arquitetura de PI-D.** Para
> evitar o salto do valor de referência, podemos adicionar a ação derivativa somente sobre a
> realimentação/saída em vez do erro. Esta nova arquitetura de controle é conhecida por PI-D,
> conforme mostrado na Figura 2.
>
> **V.a)** Abstraia uma arquitetura PI-D-real.

Na Figura 2, o erro $E = R - Y_m$ passa pelo ramo direto e por $1/(T_Is)$. O derivador ideal
$T_Ds$ atua sobre a **saída medida** $Y_m = Y + N(s)$ e entra com sinal **−** no somador. O ganho
$K_p$ vem depois desse somador. O distúrbio $D(s)$ é somado a $U$ antes da planta.

Planta: $G(s) = K/(Ts+1)$, com $K = 1{,}55$ V/V e $T = 0{,}105$ s.

## Metodologia

1. **Do PI-D ideal ao PI-D-real.** O PI-D ideal é
   $$U = K_p\left[\Bigl(1+\tfrac{1}{T_Is}\Bigr)E - T_Ds\,Y_m\right].$$
   Ele tem dois problemas: $T_Ds$ não é causal, e seu ganho cresce sem limite com a frequência.
   Isso amplifica muito o ruído de medição $N(s)$, que agora entra **direto** no derivador.
   A versão "real" troca $T_Ds$ pelo mesmo ramo D do PID-real da Figura 1: $T_D$, um somador e o
   ganho $N$, com um integrador $1/s$ na realimentação. Esse ramo implementa
   $$\frac{V_D}{Y_m} = \frac{T_D\,N}{1+N/s} = \frac{T_DN\,s}{s+N},$$
   uma derivada filtrada cujo ganho em alta frequência fica limitado a $T_DN$.
2. **Lei de controle do PI-D-real.**
   $$U = K_p\Bigl(1+\tfrac{1}{T_Is}\Bigr)R \;-\; K_p\Bigl(1+\tfrac{1}{T_Is}+\tfrac{T_DNs}{s+N}\Bigr)Y_m
       = C_{PI}(s)\,R - C_{PID}(s)\,Y_m.$$
   É um controlador de **dois graus de liberdade**:
   - a realimentação $C_{PID}$ é **idêntica** ao PID-real da Parte IV;
   - a referência passa só pela parte PI.
3. **Consequências, com as funções de transferência derivadas a partir dessa forma:**
   - $1 + C_{PID}G$ é o mesmo nas duas arquiteturas. Logo, os **polos de malha fechada são os
     mesmos**, e $Y/D$, $Y/N$, $U/D$ e $U/N$ também são iguais.
   - Só $Y/R$ e $U/R$ mudam. No PID-real os zeros de $Y/R$ são os do PID. No PI-D-real são
     $-1/T_I$ e $-N$.
   - **Sem chute derivativo:** no degrau, $u$ salta só $K_p\Delta r$, em vez de
     $K_p(1+T_DN)\Delta r$.
   - **Ruído:** o PI-D **não** reduz a sensibilidade ao ruído, porque $U/N = -C_{PID}/(1+C_{PID}G)$
     é igual nas duas arquiteturas. O que limita o ruído é o filtro $N$, ou seja, o "real" do nome.
4. **Parâmetros.** Usamos os do PID projetado no IV.d, como o V.b pede: $K_p = 13{,}4557$,
   $T_I = 15{,}094$ ms, $T_D = 1{,}822$ ms e $N = 200$ rad/s.
5. **Simulação.** A malha não linear é fiel à Figura 2 com o ramo D real. Os estados são:
   - $y$;
   - $x_I$, a saída de $1/(T_Is)$, antes do $K_p$;
   - $x_D$, o integrador do filtro D.

   O cenário é o da Parte IV, ainda sem ruído ($n = 0$). As condições iniciais de equilíbrio
   mudam em relação ao PID-real:
   - $x_{I0} = u_0/K_p = r_0/(KK_p)$, porque $K_p$ vem **depois** do integrador;
   - $x_{D0} = T_D\,y_0$, porque o ramo D recebe $y$, que é constante e não nulo, em vez do erro,
     que é nulo.

   O modelo não linear foi conferido contra a função de transferência linear $Y/R$: a diferença
   máxima é de $1{,}4\cdot10^{-5}$ V.

## Resultados principais

| Grandeza | PID-real (IV.d) | **PI-D-real** |
|---|---|---|
| Polos de MF | $-68{,}6\pm j54{,}4$; $-343{,}3$ | **os mesmos** |
| Zeros de $Y/R$ | $-97{,}6\pm j13{,}8$ | $-66{,}3$ ($=-1/T_I$) e $-200$ ($=-N$) |
| Salto de $u$ por volt de degrau | $K_p(1+T_DN) = 18{,}36$ V | $K_p = 13{,}46$ V |
| $u$ máximo no degrau 2→3 V | 19,65 V | **14,75 V** |
| $M_p$ / $t_s$ / $t_r$ | 10,0 % / 50,0 ms / 7,3 ms | 13,3 % / 54,6 ms / 8,9 ms |
| Desvio pelo distúrbio $d=-0{,}5$ | $-0{,}023$ V em 9,7 ms | **igual** |
| Ganho do ruído em $u$ em alta frequência | 18,36 | **igual** |
| Erro em regime | 0 | 0 |

O sobressinal maior do PI-D-real com os mesmos parâmetros vem do zero em $-1/T_I = -66{,}3$, que
fica mais perto dos polos dominantes. A comparação detalhada é o assunto do V.b.

## Arquivos

| Arquivo | Conteúdo |
|---|---|
| [V_a_descricao.md](V_a_descricao.md) | Este arquivo: enunciado e metodologia |
| [V_a_PI_D_real.sce](V_a_PI_D_real.sce) | Script Scilab: funções de transferência, verificação dos polos, simulação e figuras |
| [xcos.md](xcos.md) | Passo a passo para montar o PI-D-real no Xcos |
| [V_a_solucao.pdf](V_a_solucao.pdf) | Solução detalhada (fonte em [latex/](latex/)) |
| [figuras/](figuras/) | Figuras geradas pelo script |
