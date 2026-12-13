# Modelagem e manufatura de braço robótico de 3 DOF com mecanismo de 4 barras implementado com polias
Este projeto consiste na modelagem mecanica e computacional de um braco articulado com 3 DOF (Graus de liberdade) utilizando uma variante do sistema de 4 barras, atraves de transmissao de polias.
## Requisitos do Robo
* comprimento de elos $a_i$ = 8 cm (distancia entre furos dos eixos, sendo passivel de ter geometria a mais).
* manter efetuador terminal paralelo ao chão, sempre na horizontal para posteriormente inserir canetaa.
* Acionamento dos atuadores do robô seguindo 3 fases, descritas posteriormente.
* 3 DOF (Graus de liberade) seguindo arquitetura RRR (rotativa-rotativa-rotativa).
## Fases
* Fase 1: implementar por software movimento sequencial dos servos.
* Fase 2: implementar por software movimento simultaneo dos servos.
* Fase 3: implementar por software movimento simultâneo proporcional dos servos (servos com variacao diferentes de angulo chegam na posicao final simultaneamente.
# Desenvolvimento
## Desenvolvimento do sistema de 4 barras virtual
Baseado na patente mencionada na aba de referencias, e possível imitar os efeitos do sistema de 4 barras (paralelogramo) utilizando polias, como o braço terá dois elos de articulação, e necessário a transmissão em serie
das polias entre os elos, para que ambos as juntas, ao se mexer, mantenham o efetuador terminal horizontal. A ideia principal se baseia na definição de uma polia fixa, esta polia serve de ângulo de referencia, e posteriormente,
será crucial durante a montagem do braço, o diferencial esta na polia dupla, concêntrica com o eixo da junta do cotovelo, esta polia pode girar livremente e possui dois canais para o barbante, e por fim, o  efetuador terminal 
integrado com uma polia que gira livremente também, sendo uma peca só. Com esse arranjo, a polia fixa consegue transmitir a referencia ate o efetuador terminal, e a polia dupla, quando o elo do cotovelo se mexe, age como um repetidor 
da referencia da polia fixa.
<p align="center">
  <img src="./imagens/esquematico_polias_maior.drawio.png" alt="Espressif" height="550">
</p>

1. **Base (Referência Fixa):** Uma polia fixa solidária à estrutura da base define a orientação de referência ($\theta_{\text{ref}} = 0$).
2. **Cotovelo (Polia Dupla Livre):** Montada livremente sobre o eixo do cotovelo, recebe a transmissão da base e serve de referência para o estágio seguinte.
3. **Punho / Efetuador Terminal:** Integrado solidariamente à polia distal, girando livremente em torno do eixo do punho.

Considerando os ângulos relativos das juntas do ombro ($\theta_1$), do cotovelo ($\theta_2$) e do punho ($\theta_3$), o primeiro estágio de correia faz com que a polia dupla compense a rotação do ombro, mantendo-se alinhada à base ($\theta_{\text{polia,cotovelo}} = -\theta_1$). 

Como a polia dupla atua como uma base virtual fixa para o antebraço, o segundo estágio de correia compensa a rotação acumulada dos dois elos anteriores:

$$\theta_3 = -(\theta_1 + \theta_2)$$

Dessa forma, a orientação absoluta do efetuador terminal em relação ao solo permanece constante durante toda a movimentação do braço:

$$\theta_{\text{efetuador}} = \theta_1 + \theta_2 + \theta_3 = 0$$
## Firmware (C/C++ Arduino IDE)
Na pasta firmware pode se encontrar todos os arquivos `.ino` desenvolvidos para as três fases.
Todos os códigos utilizam loops e delays para implementação de velocidade ajustável dos servos, mudando apenas na arquitetura geral do movimento dos servos, dado que o sequencial, cria funções para cada servo e a executa sequencialmente, o simultaneo
atualiza as 3 variáveis de ângulo dentro de um loop, efetivamente mexendo ao mesmo tempo. Já para a fase 3, tem se um tratamento especifico nas velocidades dos servos:
Para garantir que os três atuadores atinjam suas posições finais simultaneamente — independentemente da amplitude do deslocamento angular individual —, o sistema implementa uma **interpolação sincronizada parametrizada no tempo**.

#### 1. Deslocamento Angular e Tempo de Execução

Dadas as posições iniciais ($`\theta_{i,\text{ini}}`$) e finais ($`\theta_{i,\text{fim}}`$) para cada junta $`i \in \{1, 2, 3\}`$, calcula-se o deslocamento angular total de cada eixo:

$$\Delta\theta_i = \theta_{i,\text{fim}} - \theta_{i,\text{ini}}$$

Para respeitar o limite dinâmico dos atuadores, o tempo total de execução da trajetória ($`T`$) é ditado pela junta que necessita percorrer a maior excursão angular absoluta ($`\Delta\theta_{\max}`$), dada uma velocidade angular máxima de referência ($`\omega_{\max}`$):

$$\Delta\theta_{\max} = \max\left(|\Delta\theta_1|,\ |\Delta\theta_2|,\ |\Delta\theta_3|\right)$$

$$T = \frac{\Delta\theta_{\max}}{\omega_{\max}}$$

#### 2. Parametrização Temporal Normalizada

Em vez de calcular velocidades independentes por canal PWM, o tempo decorrido $`t \in [0, T]`$ é normalizado em uma variável de progresso adimensional $`s(t) \in [0, 1]`$:

$$s(t) = \frac{t}{T}$$

Para evitar descontinuidades de aceleração na partida e na parada (reduzindo vibrações mecânicas nas correias e polias), aplica-se um polinômio cúbico de suavização (*smoothstep*) sobre o parâmetro temporal:

$$\sigma(t) = 3s(t)^2 - 2s(t)^3$$

Este perfil garante condições de contorno com velocidade nula nas extremidades ($`\dot{\sigma}(0) = \dot{\sigma}(T) = 0`$), mantendo $`\sigma(0) = 0`$ e $`\sigma(T) = 1`$.

#### 3. Lei de Movimento Proporcional

A posição angular instantânea $`\theta_i(t)`$ de cada servo ao longo do movimento é obtida pela combinação linear entre a posição inicial e o deslocamento total ponderado pelo mesmo fator de progresso $`\sigma(t)`$:

$$\theta_i(t) = \theta_{i,\text{ini}} + \sigma(t) \cdot \Delta\theta_i$$

Como o fator escalar $`\sigma(t)`$ é compartilhado entre todas as juntas a cada ciclo de controle, as velocidades angulares instantâneas mantêm uma razão fixa proporcional aos respectivos deslocamentos ($`\omega_i(t) \propto \Delta\theta_i`$), assegurando que todos os eixos iniciem e concluam o movimento no mesmo instante $`T`$.

