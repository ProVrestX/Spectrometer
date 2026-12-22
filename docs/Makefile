TEX := xelatex
DOC := spectrometer_board_doc
FLAGS := -interaction=nonstopmode -halt-on-error

.PHONY: all pdf $(DOC).pdf clean distclean

all: pdf

pdf: $(DOC).pdf

$(DOC).pdf: $(DOC).tex
	$(TEX) $(FLAGS) $(DOC).tex
	$(TEX) $(FLAGS) $(DOC).tex

clean:
	rm -f $(DOC).aux $(DOC).log $(DOC).out $(DOC).toc

distclean: clean
	rm -f $(DOC).pdf
