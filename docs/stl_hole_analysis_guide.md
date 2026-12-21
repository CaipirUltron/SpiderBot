# Guia de Uso: Detecção Automática de Furos em Arquivos `.stl`

Este guia explica como rodar o script [`scripts/analyze_stl_holes.py`](../scripts/analyze_stl_holes.py) no terminal para inspecionar os arquivos `.stl` do chassi, medir o diâmetro e a profundidade exatos de cada furo de parafuso e gerar as imagens ortográficas anotadas (que ficam fora do Git via `.gitignore`).

---

## 1. Pré-requisitos

Python 3 com as bibliotecas científicas padrão:

```bash
pip install numpy scipy matplotlib
```

*(No Ubuntu/Debian, também é possível instalar via `sudo apt install python3-numpy python3-scipy python3-matplotlib`.)*

---

## 2. Como rodar no terminal

A partir da raiz do repositório:

### Analisar todas as peças do chassi **SG90**
```bash
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
```

### Analisar todas as peças do chassi **MG90**
```bash
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/mg90 cad/mg90/files/*.stl
```

### Analisar uma ou mais peças específicas
```bash
python3 scripts/analyze_stl_holes.py cad/sg90/files/tibia_l.stl cad/sg90/files/tibia_r.stl
```

---

## 3. Opções de linha de comando

| Flag | Padrão | Descrição |
| :--- | :--- | :--- |
| `--plot-dir <pasta>` | `scripts/plots` | Diretório onde serão salvos os gráficos ortográficos `.png` (`XY`, `XZ`, `YZ`) com cada furo numerado e anotado. |
| `--max-diam <mm>` | `12.0` | Diâmetro máximo (em mm) de furos cilíndricos reportados. Reduza (ex.: `--max-diam 4.5`) se quiser ocultar os encaixes maiores de eixo/pivô dos servos (Ø 6,0 mm e Ø 7,5 mm). |

Exemplo filtrando apenas furos de parafusos (ignorando pivôs/eixos):

```bash
python3 scripts/analyze_stl_holes.py --max-diam 4.5 --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
```

---

## 4. Como interpretar a saída

Para cada arquivo `.stl`, o script imprime no terminal:
* **Triângulos e Bounding Box (`X × Y × Z` mm)** da peça.
* **Eixos candidatos analisados** (o algoritmo descobre automaticamente os eixos principais pelas normais das faces planas e PCA, então funciona mesmo em peças exportadas fora dos eixos `X/Y/Z`).
* **Lista de furos detectados:**
  * `Ø`: diâmetro nominal no CAD (mm) e diâmetro inscrito do polígono.
  * `Prof`: profundidade/espessura da parede atravessada pelo furo (mm).
  * `Eixo` e `Centro`: orientação e posição 3D do furo.
  * `Circ` e `RMS`: métricas de qualidade do ajuste circular (valores próximos de `1.0` e `< 0.01 mm` indicam furos cilíndricos limpos).
  * `Sugestão`: mapeamento inicial do diâmetro CAD para parafusos métricos considerando o encolhimento típico de impressão 3D em PLA (~0,15–0,30 mm).

As imagens geradas em `scripts/plots/<chassi>/*_holes.png` mostram as três vistas ortográficas com cada furo destacado em vermelho para conferência visual rápida.

---

## 5. Resultado já consolidado

O relatório completo gerado por este script para os dois chassis (SG90 e MG90) está salvo em [`docs/fasteners_bom_and_stl_analysis.md`](./fasteners_bom_and_stl_analysis.md).
