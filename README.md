# Navegação Autônoma de Robô Móvel com ROS 2 e CoppeliaSim

Projeto acadêmico de robótica que implementa a navegação de um robô
móvel diferencial em um ambiente simulado no **CoppeliaSim**, utilizando
**ROS 2 Jazzy**, **Nav2** e **RViz2**.

O sistema permite enviar objetivos de navegação pelo RViz2, planejar
rotas em um mapa 2D, controlar o deslocamento do robô e registrar dados
das missões para análise.

## Objetivos do projeto

-   Integrar um robô diferencial simulado ao ROS 2.
-   Construir um mapa 2D do ambiente a partir da cena do CoppeliaSim.
-   Planejar caminhos entre a posição atual e um objetivo.
-   Realizar o acompanhamento da trajetória com um controlador local.
-   Utilizar sensores de proximidade para auxiliar na identificação de
    obstáculos.
-   Registrar informações das missões de navegação para avaliação dos
    resultados.

## Tecnologias utilizadas

-   **CoppeliaSim Edu 4.10** --- simulação do robô e do ambiente.
-   **ROS 2 Jazzy** --- comunicação e integração dos componentes.
-   **Nav2** --- sistema de navegação.
-   **RViz2** --- visualização do mapa, da pose e do planejamento; envio
    de objetivos.
-   **Python** --- implementação da ponte de comunicação, publicação do
    mapa e registro das missões.
-   **ZeroMQ Remote API** --- comunicação entre o ROS 2 e o CoppeliaSim.

## Arquitetura geral

O sistema é organizado em módulos:

1.  **CoppeliaSim:** executa a simulação do robô diferencial e do
    ambiente.
2.  **Ponte ROS 2 (`robo_bridge.py`):** comunica-se com a simulação,
    envia comandos aos motores e publica odometria e leituras dos
    sensores.
3.  **Geração do mapa (`gerar_mapa.py`):** extrai informações
    geométricas do cenário e gera os arquivos do mapa.
4.  **Publicação do mapa (`publicar_mapa.py`):** carrega o mapa e
    publica a mensagem `OccupancyGrid` no tópico `/map`.
5.  **Nav2:** executa o planejamento global, o suavizamento do caminho e
    o controle local.
6.  **RViz2:** permite visualizar a navegação e enviar objetivos usando
    a ferramenta **2D Goal Pose**.
7.  **Registro de trajetórias (`registrador_trajetorias.py`):** registra
    informações associadas às missões para posterior análise.

### Planejamento e controle

A configuração do Nav2 utiliza:

-   **NavFn com A\* habilitado:** planejamento global do caminho no
    mapa.
-   **DWB (Dynamic Window Based) Controller:** controlador local que
    avalia amostras de velocidade para acompanhar o caminho.
-   **SimpleSmoother:** suavizamento do caminho planejado.
-   **Costmaps:** representação de obstáculos e áreas de custo para o
    planejamento e o controle.
-   **Velocity Smoother:** suavização das velocidades de comando.
-   **Collision Monitor:** monitoramento de proximidade para auxiliar na
    prevenção de colisões.

> Observação: o controlador utilizado é o DWB disponibilizado pelo Nav2.
> Embora esteja relacionado à família de métodos de janela dinâmica, não
> deve ser descrito como uma implementação necessariamente idêntica ao
> DWA clássico.

## Robô e sensores

O robô utiliza acionamento diferencial, com um motor para cada roda.

Parâmetros principais configurados na ponte:

  Parâmetro                                   Valor
  ------------------------------------ ------------
  Raio das rodas                           0,0375 m
  Distância entre as rodas                  0,235 m
  Velocidade linear máxima da ponte        0,12 m/s
  Velocidade angular máxima da ponte     0,25 rad/s

A ponte publica odometria no tópico `/odom` e leituras de cinco sensores
ultrassônicos:

-   `/sensors/meio`
-   `/sensors/direito`
-   `/sensors/diag_direito`
-   `/sensors/esquerdo`
-   `/sensors/diag_esquerdo`

As leituras são utilizadas pelas camadas de sensores dos costmaps e pelo
monitoramento de colisão, conforme a configuração do Nav2.

## Mapa

O mapa é gerado a partir da geometria do cenário do CoppeliaSim e
armazenado em dois arquivos:

-   `mapa.pgm`: imagem com a representação das células livres e
    ocupadas.
-   `mapa.yaml`: metadados do mapa, incluindo resolução, origem e
    limiares de ocupação.

Configuração utilizada:

  Parâmetro                                 Valor
  ------------------- ---------------------------
  Resolução                         0,05 m/célula
  Dimensões                     100 × 100 células
  Área representada       aproximadamente 5 × 5 m
  Origem                `[-1.9000, -3.3000, 0.0]`

## Estrutura do repositório

Os principais arquivos do projeto são:

  -------------------------------------------------------------------------
  Arquivo                               Função
  ------------------------------------- -----------------------------------
  `BASE_FUNCIONAL_INVISIVEL.ttt`        Cena do CoppeliaSim utilizada na
                                        simulação.

  `gerar_mapa.py`                       Extrai o mapa a partir do cenário
                                        simulado.

  `mapa.pgm`                            Imagem do mapa.

  `mapa.yaml`                           Configuração e metadados do mapa.

  `publicar_mapa.py`                    Publica o mapa no ROS 2.

  `robo_bridge.py`                      Faz a integração entre o ROS 2 e o
                                        CoppeliaSim.

  `nav2_params.yaml`                    Parâmetros dos servidores e
                                        componentes do Nav2.

  `navigate_to_pose_smooth.xml`         Árvore de comportamento para
                                        navegação até um objetivo, com
                                        suavizamento do caminho.

  `navigate_through_poses_smooth.xml`   Árvore de comportamento para
                                        navegação por múltiplas poses.

  `launch.py`                           Inicia a ponte, a publicação do
                                        mapa e os componentes de navegação.

  `registrador_trajetorias.py`          Registra dados das missões de
                                        navegação.

  `controller_dwa.py`                   Arquivo de controlador mantido no
                                        repositório; a configuração de
                                        navegação descrita neste README
                                        utiliza o controlador DWB do Nav2.
  -------------------------------------------------------------------------

A estrutura pode variar conforme a versão do projeto. Consulte os
arquivos presentes no repositório para confirmar os módulos disponíveis.

## Requisitos

-   Linux com ROS 2 Jazzy instalado.
-   CoppeliaSim Edu 4.10 ou versão compatível com a cena.
-   Python 3.
-   Pacotes ROS 2 do Nav2 e dependências utilizadas pelos scripts.
-   Biblioteca cliente da ZeroMQ Remote API do CoppeliaSim.
-   RViz2.

O projeto foi desenvolvido em ambiente Linux Mint 22.3, com ROS 2 Jazzy
e um ambiente virtual Python (`.venv`).

## Preparação do ambiente

Clone o repositório e entre na pasta do projeto:

``` bash
git clone <URL_DO_REPOSITORIO>
cd <PASTA_DO_REPOSITORIO>
```

Carregue o ambiente ROS 2:

``` bash
source /opt/ros/jazzy/setup.bash
```

Se o projeto utilizar o ambiente virtual Python, ative-o:

``` bash
source .venv/bin/activate
```

Instale nesse ambiente as dependências Python necessárias ao projeto,
conforme os módulos importados pelos scripts e a configuração do seu
ambiente.

## Como executar

A sequência geral de execução é:

1.  Abra o CoppeliaSim.
2.  Carregue a cena `BASE_FUNCIONAL_INVISIVEL.ttt`.
3.  Inicie a simulação, caso ela não seja iniciada automaticamente pela
    ponte.
4.  Em um terminal, entre na pasta do projeto e carregue o ROS 2 e o
    ambiente Python.
5.  Execute o arquivo de inicialização:

``` bash
python3 launch.py
```

O `launch.py` foi desenvolvido para iniciar a ponte com o simulador, a
publicação do mapa e os componentes de navegação do Nav2. Ele também
inicia o módulo de registro de trajetórias, conforme a configuração do
projeto.

> Caso a inicialização seja feita por um script auxiliar ou por outro
> comando na versão disponível no repositório, utilize esse
> procedimento. Mantenha apenas uma instância da ponte e uma instância
> da simulação durante cada execução.

## Enviando objetivos pelo RViz2

Com os nós ativos:

1.  Abra o RViz2, caso ele não tenha sido iniciado automaticamente.
2.  Verifique se o mapa está visível.
3.  Confira se a pose do robô está sendo atualizada.
4.  Selecione a ferramenta **2D Goal Pose**.
5.  Clique no ponto de destino no mapa e arraste para indicar a
    orientação final desejada.
6.  Acompanhe o planejamento e o deslocamento do robô.

O objetivo é processado pelo Nav2, que calcula o caminho global e
utiliza o controlador local para comandar o movimento do robô simulado.

## Registro e avaliação das missões

O registrador de trajetórias foi incluído para armazenar informações que
permitam avaliar o comportamento da navegação.

Entre os dados considerados pelo projeto estão:

-   Identificação da missão e estado de conclusão.
-   Instante de recebimento do objetivo e instante de chegada.
-   Tempo de execução.
-   Posição inicial e posição de destino.
-   Distância em linha reta até o destino.
-   Distância efetivamente percorrida.
-   Velocidade média.

Os registros são destinados à análise experimental e à elaboração do
relatório acadêmico. A distância planejada pode ser atualizada durante a
navegação quando o Nav2 recalcula o caminho; por isso, deve-se
distinguir o planejamento global inicial dos planejamentos recalculados
ao longo da missão.

## Observações e limitações

-   O projeto foi desenvolvido para fins acadêmicos e avaliação em
    ambiente simulado.
-   O desempenho depende da execução simultânea do CoppeliaSim, da ponte
    ROS 2 e dos componentes do Nav2.
-   A consistência dos dados de odometria, sensores e transformações TF
    é importante para o funcionamento dos costmaps e do controlador.
-   A configuração de velocidades, sensores, dimensões do robô e mapa
    está associada à cena utilizada. Alterações no modelo ou no ambiente
    podem exigir ajustes nos parâmetros.
-   Os resultados obtidos na simulação não representam, por si só,
    validação para operação em um robô físico.

## Referência

O desenvolvimento foi inspirado no tema de planejamento de caminhos para
robôs móveis e no trabalho:

Guo et al., *Path planning of greenhouse electric crawler tractor based
on the improved A* and DWA algorithms\*.

A implementação deste repositório utiliza componentes do ROS 2 Nav2 ---
incluindo NavFn/A\*, DWB e SimpleSmoother --- e não deve ser considerada
uma reprodução integral do método descrito no artigo.

## Licença

Defina aqui a licença de distribuição do repositório, caso o projeto
venha a ser publicado ou compartilhado publicamente.
