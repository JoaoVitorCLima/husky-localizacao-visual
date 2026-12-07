# Localização visual do Husky com duas câmeras

Projeto da disciplina Visão Robótica da UFBA, desenvolvido por **Antonio M. M. Neto** e **João Vitor C. Lima**. O experimento foi montado no Gazebo, em um modelo do Laboratório de Robótica da UFBA, com duas câmeras fixas voltadas para a área de circulação do Husky.

## Demonstração

[Assistir à demonstração no Gazebo (WebM)](doc/videos/demonstracao-husky.webm)

## Como funciona

1. Cada câmera publica sua imagem no ROS. O OpenCV converte a imagem para HSV e separa a esfera azul montada na haste do robô.
2. O nó de detecção encontra o maior contorno da máscara e calcula seu centro em pixels.
3. Uma homografia por câmera converte esse centro em coordenadas `(X, Y)` no referencial `world`. A calibração usa pares de pontos da imagem e posições de referência da esfera com o robô parado.
4. O estimador sincroniza as detecções com a posição de referência do Gazebo e publica a posição 2D e o erro euclidiano, em metros, para cada câmera.

A homografia é calibrada para o plano em que o centro da esfera se desloca. A configuração atual usa seis pontos de calibração e produz uma estimativa independente por câmera.

## Executar a simulação

Os comandos abaixo pressupõem Ubuntu 20.04, ROS Noetic, Gazebo Classic 11 e um workspace Catkin. O pacote usa também Python 3, OpenCV, NumPy, PyYAML e os pacotes ROS do Husky.

Dentro do diretório `src` do workspace, clone o repositório como `lar_gazebo`.

```bash
git clone https://github.com/JoaoVitorCLima/husky-localizacao-visual.git lar_gazebo
cd ..
rosdep install --from-paths src/lar_gazebo --ignore-src -r -y
catkin build
source devel/setup.bash
```

No terminal da simulação, carregue os acessórios e selecione o URDF que inclui a esfera.

```bash
source "$(rospack find lar_gazebo)/husky_accessories.sh"
export HUSKY_URDF_EXTRAS="$(rospack find lar_gazebo)/husky_urdf_extras/husky_marker.urdf"
roslaunch lar_gazebo lar_husky.launch paused:=false
```

Em outro terminal, com o mesmo workspace carregado, inicie a segmentação, a detecção e a publicação da posição de referência.

```bash
roslaunch lar_gazebo iniciar_projeto.launch
```

Em um terceiro terminal, inicie a estimativa com as matrizes de `config/homografia.yaml`.

```bash
rosrun lar_gazebo estima_posicao_homografia.py
```

### Recalibrar as câmeras

Execute `rosrun lar_gazebo calibra_homografia.py` com a simulação e os nós de visão ativos. Distribua o Husky por pelo menos quatro posições que não estejam na mesma linha e em que a esfera seja visível nas duas câmeras. Pare o robô em cada posição e pressione Enter para coletar a amostra. Digite `q` para gravar as matrizes e reinicie o estimador para carregá-las.

### Tópicos ROS

| Tópico | Conteúdo |
| --- | --- |
| `/camera1/image_raw`, `/camera2/image_raw` | Imagens das câmeras |
| `/camera1/imagem_binaria`, `/camera2/imagem_binaria` | Máscaras do marcador |
| `/camera1/centro_esfera_pixel`, `/camera2/centro_esfera_pixel` | Centro do marcador em pixels |
| `/posicao_esfera` | Posição de referência da esfera em `world` |
| `/camera1/posicao_estimada`, `/camera2/posicao_estimada` | Estimativas no plano `XY` |
| `/camera1/erro_posicao`, `/camera2/erro_posicao` | Distância entre a estimativa e a referência, em metros |

## Créditos

O ambiente de simulação e a integração com o Husky são derivados do [LaR Gazebo](https://github.com/lar-deeufba/lar_gazebo). A licença do pacote base está em [LICENSE](LICENSE).
