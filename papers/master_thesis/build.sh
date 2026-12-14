#!/bin/bash
# Builds the thesis into build/main.pdf. "Missing Packages" is searched after the
# system tree, so only packages absent from the installation (algorithm2e) come from it.
set -e
cd "$(dirname "$0")"
mkdir -p build
export TEXINPUTS=".::./Missing Packages//"
export BIBINPUTS=".:"
run() { pdflatex -interaction=nonstopmode -halt-on-error -output-directory=build main.tex > build/pdflatex.log; }
run
bibtex build/main > build/bibtex.log || true
run
run
grep -E '^(Overfull|LaTeX Warning: (Reference|Citation))' build/main.log | sort | uniq -c | sort -rn | head -20 || true
pdfinfo build/main.pdf | grep Pages
