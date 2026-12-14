# Ray Casting - Computação Gráfica

Ray caster feito do zero em C++, sem bibliotecas gráficas externas, desenvolvido em seis partes.
Cada parte é um programa independente em `src/`.

![Resultado](image.png)

## Programas

| Parte | Arquivo | O que faz |
|-------|---------|-----------|
| 1 | `src/esferas.cpp` | Primeira imagem: câmera, esferas e imagem 500x500 |
| 2 | `src/iluminacao.cpp` | Iluminação (ambiente + pontual, modelo Phong) e sombras |
| 3 | `src/objetos.cpp` | Cilindro, cone e malha de triângulos |
| 4 | `src/transformacoes.cpp` | Transformações (matrizes 4x4), quatérnios e texturas |
| 5 | `src/farol.cpp` | **Programa completo**: interface gráfica (janela do Windows) com pick; contém todo o ray caster |
| 6 | `src/projecoes.cpp` | Luzes spot e direcional, projeções ortográfica e oblíqua, zoom e pontos de fuga (gera 8 imagens) |

O **farol** é o programa completo. Os demais são as partes intermediárias.

## Compilar (CMake)

Requer CMake 3.10+ e um compilador C++ (MinGW/g++ no Windows).

```bash
cmake -B build -G "MinGW Makefiles"
cmake --build build
```

Isso compila todos os programas e copia `areia.bmp`, `listras.bmp`, `estrela.obj`, `WoodenBoat.obj`, `beach_ball.obj`, `beach_ball.bmp`, `Rock_1.OBJ` e `Rock_1.bmp` (de `assets/`) para a pasta dos executáveis.
Para compilar só um programa: `cmake --build build --target farol`.

## Rodar

```bash
cd build
.\farol.exe         # interface gráfica (programa completo)
.\projecoes.exe     # gera as 8 imagens .bmp na pasta atual
```

Os programas de console (`esferas`, `iluminacao`, `objetos`, `transformacoes` e `projecoes`) salvam os `.bmp` na pasta onde são executados, por isso rode-os de dentro de `build/`.

## Compilar sem CMake

Os programas procuram as texturas e os modelos na pasta atual, em `assets/` e em `../assets/`, então basta rodar da raiz do projeto ou de dentro de `build/`. Por exemplo:

```bash
g++ -O2 -std=gnu++11 src/farol.cpp -o farol.exe -mwindows -lgdi32 -lcomctl32 -lcomdlg32
```

Não esqueça o `-O2`: sem otimização o ray caster fica umas 5 vezes mais lento (a janela demora a abrir e a câmera trava). Pelo CMake isso já é garantido, porque o `CMakeLists.txt` força `-O2` mesmo em build Debug.

## Desempenho

- **BVH da cena:** os objetos ficam numa árvore de caixas, então cada raio (inclusive os de sombra) só testa os objetos que estão no caminho dele, e para de descer quando a caixa já está mais longe que o melhor acerto. Se um objeto muda de lugar, é preciso chamar `scene.updateBoxes()` de novo (o `farol` já faz isso ao mover ou carregar um `.obj`).
- **BVH das malhas:** cada `.obj` tem a sua própria árvore de triângulos (veja abaixo).
- **Interface (farol):** o render usa várias threads; enquanto o slider da câmera é arrastado sai só uma prévia em blocos 2x2 com a posição mais recente, e a imagem completa vem ao soltar. Ao abrir, a janela mostra a prévia primeiro e a imagem completa logo depois.

## Modelos .obj (farol e projecoes)

A função `loadOBJ(malha, "arquivo.obj", tamanho)` lê um modelo no formato Wavefront `.obj` para dentro de uma `Mesh`:

- lê os vértices (`v`) e as faces (`f`), aceitando triângulos, quadrados e polígonos, nos formatos `a`, `a/t`, `a/t/n` e `a//n`, inclusive índices negativos;
- lê também `vt` (coordenadas de textura) e `vn` (normais dos vértices): com `vn` o sombreamento fica suave; sem `vn`, a normal é a de cada face (facetado). A textura em si vem do `Material` da malha (`mat.tex`); `usemtl`, `mtllib` etc. são ignorados;
- centraliza o modelo, apoia sua base em y = 0 e o escala para que o maior lado meça `tamanho` (use `0` para manter as coordenadas do arquivo). Depois ele é posicionado com `apply(...)`, como as outras malhas;
- monta uma BVH (hierarquia de caixas), então modelos com dezenas de milhares de triângulos renderizam rápido.

O barco da cena também vem de um `.obj` (`WoodenBoat.obj`, com 1.880 triângulos), a bola de praia de `beach_ball.obj`, com a textura `beach_ball.bmp`, e a pedra de `Rock_1.OBJ`, com a textura `Rock_1.bmp`.

Exemplo (é assim que a estrela-do-mar entra na cena):

```cpp
Mesh* estrela = scene.add(new Mesh("estrela_do_mar", coral));
loadOBJ(*estrela, findAsset("estrela.obj").c_str(), 0.35);
estrela->apply(rotationY(20));
estrela->apply(translation({8.6, 0.5, 6.4}));
```

Na interface (`farol`), o botão **Carregar .obj...** abre qualquer `.obj`, coloca o modelo no meio da cena e o deixa selecionado para ser movido com os botões X-/X+/Y-/Y+/Z-/Z+.

## Imagens geradas (projecoes)

Em `imagens/`: perspectiva, zoom out, zoom in, um/dois/três pontos de fuga, ortográfica e oblíqua.

## Estrutura

```
.
├── src/             código-fonte dos programas
├── assets/          texturas (areia.bmp, listras.bmp, beach_ball.bmp, Rock_1.bmp) e modelos estrela.obj, WoodenBoat.obj, beach_ball.obj e Rock_1.OBJ
├── imagens/         imagens geradas por projecoes
├── CMakeLists.txt
├── image.png
└── README.md
```
