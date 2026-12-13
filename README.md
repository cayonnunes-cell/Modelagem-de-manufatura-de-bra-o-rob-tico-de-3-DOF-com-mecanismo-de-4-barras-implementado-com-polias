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
## Desenvolvimento
# Desenvolvimento do sistema de 4 barras virtual
Baseado na patente mencionada na aba de referencias, e possível imitar os efeitos do sistema de 4 barras (paralelogramo) utilizando polias, como o braço terá dois elos de articulação, e necessário a transmissão em serie
das polias entre os elos, para que ambos as juntas, ao se mexer, mantenham o efetuador terminal horizontal. A ideia principal se baseia na definição de uma polia fixa, esta polia serve de ângulo de referencia, e posteriormente,
será crucial durante a montagem do braço, o diferencial esta na polia dupla, concêntrica com o eixo da junta do cotovelo, esta polia pode girar livremente e possui dois canais para o barbante, e por fim, o  efetuador terminal 
integrado com uma polia que gira livremente também, sendo uma peca só. Com esse arranjo, a polia fixa consegue transmitir a referencia ate o efetuador terminal, e a polia dupla, quando o elo do cotovelo se mexe, age como um repetidor 
da referencia da polia fixa.
<p align="center">
  <img src="./imagens/esquematico_polias_maior.drawio.png" alt="Espressif" height="550">
</p>

O sistema mecânico então se trata de um sistema de 4 barras virtual em cascata, a polia na base, como e fixa, todo ângulo rotacionado pelo elo do ombro, a polia fixa não gira, porem a polia dupla gira em torno da polia fixa, fazendo com que a rotação $`\theta_0`$ seja 
compensada negativamente na polia dupla, já que consegue girar livremente: $$\theta_1=-\theta_0$$, o mesmo se aplica quando o cotovelo rotaciona $\theta_1$, a polia dupla agora serve de polia fixa para o elo 2, dado que não ira girar por estar presa devido a polia fixa
então: $\theta_2=-\theta_1$


