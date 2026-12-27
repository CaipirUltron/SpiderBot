# Guia de Compilação dos Diagramas LaTeX (CMake)

Os diagramas técnicos em LaTeX (`*.tex` na raiz do repositório) são compilados via [`CMakeLists.txt`](../CMakeLists.txt): os artefatos intermediários (`.aux`, `.log`, etc.) ficam isolados em `build/` e os **PDFs finais são gerados na raiz do projeto** (todos ignorados pelo `.gitignore`).

---

## 1. Pré-requisitos

No Ubuntu / Debian:

```bash
sudo apt update
sudo apt install cmake make texlive-latex-base texlive-latex-recommended texlive-pictures texlive-fonts-recommended
```

---

## 2. Como compilar os PDFs

A partir da raiz do repositório:

```bash
cmake -B build && cmake --build build
```

*(Alternativa clássica com `make`:)*

```bash
mkdir -p build
cd build
cmake ..
make
```

Os PDFs finais serão gerados na **raiz do repositório**:
* `./electrical_connection_diagrams.pdf`
* `./kinematic_diagrams_body_4_legs_and_single_leg.pdf`

*(Os arquivos auxiliares `.aux`, `.log`, etc. permanecem dentro de `build/`.)*

---

## 3. Como limpar artefatos de compilação

### Limpeza padrão (`clean`)
Remove os PDFs e arquivos auxiliares (`.aux`, `.log`, `.out`, `.synctex.gz`, `.fls`, `.fdb_latexmk`, etc.) dos documentos cadastrados, **tanto em `build/` quanto na raiz do projeto**:

```bash
cmake --build build --target clean
# ou:
make -C build clean
```

### Limpeza completa (`clean-all`)
Além dos arquivos conhecidos, remove **qualquer** arquivo lixo de LaTeX/TeXstudio solto na raiz do repositório (útil se alguém abriu um `.tex` no TeXstudio e compilou direto na raiz):

```bash
cmake --build build --target clean-all
# ou:
make -C build clean-all
```

### Remover toda a pasta `build/`
```bash
rm -rf build
```

---

## 4. Como adicionar um novo `.tex` ao build

Basta incluir o nome do arquivo na lista `TEX_FILES` em [`CMakeLists.txt`](../CMakeLists.txt):

```cmake
set(TEX_FILES
    electrical_connection_diagrams.tex
    kinematic_diagrams_body_4_legs_and_single_leg.tex
    novo_documento.tex
)
```

Depois rode `cmake -B build && cmake --build build` novamente.
