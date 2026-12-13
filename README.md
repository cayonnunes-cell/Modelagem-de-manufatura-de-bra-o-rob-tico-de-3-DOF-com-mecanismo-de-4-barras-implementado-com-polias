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
## Software
Na pasta firmware pode se encontrar todos os arquivos `.ino` desenvolvidos para as três fases.

