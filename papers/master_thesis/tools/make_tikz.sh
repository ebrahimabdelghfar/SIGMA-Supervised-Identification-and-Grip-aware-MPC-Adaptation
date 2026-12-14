#!/bin/bash
# Renders each Figures/tikz/<name>.tex into Figures/<name>.pdf as a standalone page.
# Standalone builds keep the diagrams independent of the thesis preamble, whose
# unit macros send some TikZ nodes into an endless loop.
set -e
cd "$(dirname "$0")/.."
TMP=$(mktemp -d)
for src in Figures/tikz/*.tex; do
  name=$(basename "$src" .tex)
  cat > "$TMP/$name.tex" <<EOF
\documentclass[tikz,border=2pt]{standalone}
\usepackage{amsmath,amssymb}
\usetikzlibrary{positioning,arrows.meta,fit,backgrounds,calc}
\newcommand{\phip}{\Phi_{p}}
\newcommand{\bridge}{\textsc{Carla\_ASU\_Bridge}}
\newcommand{\SI}[2]{#1\,\text{#2}}\newcommand{\si}[1]{\text{#1}}\newcommand{\num}[1]{#1}
\newcommand{\meter}{m}\newcommand{\second}{s}\newcommand{\per}{/}\newcommand{\radian}{rad}
\newcommand{\hertz}{Hz}\newcommand{\milli}{m}\newcommand{\kilo}{k}\newcommand{\newton}{N}
\begin{document}
\input{$PWD/$src}
\end{document}
EOF
  (cd "$TMP" && pdflatex -interaction=nonstopmode -halt-on-error "$name.tex" > "$name.out" 2>&1) \
    || { echo "FAILED: $name (see $TMP/$name.log)"; exit 1; }
  cp "$TMP/$name.pdf" "Figures/$name.pdf"
  echo "Figures/$name.pdf"
done
rm -rf "$TMP"
