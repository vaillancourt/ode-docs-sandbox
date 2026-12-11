# Sources of the ODE Manual

- `manual/`: the manual's pages, in Markdown. Doxygen builds them together with the API reference
  (`ode/doc/Doxyfile.in`), so the API names they mention link to the reference. Each page is a chapter, and
  `manual/index.md` lists the chapters in order. The headings carry their numbers in the text, by chapter, section and
  subsection, for example `## 7.3 Attaching joints to bodies {#joints_attach}`. When you add, remove or move a
  heading, renumber the ones after it. Links use the `{#...}` names, so they don't change.
- `images/`: the figures, as SVG files. They are committed, so building the documentation doesn't render them.
- `figures/figures.cpp`: the drawstuff program that renders every figure except `friction_cone.svg`, which is
  written by hand. Each figure is built from real ODE bodies and joints, and the anchors, axes and contact points it
  shows are read back from ODE. To render the figures again, configure CMake with `-DODE_WITH_DEMOS=ON
  -DODE_DOC_FIGURES=ON`, then build and run `doc_figures`: it opens a window, writes the SVG files into `images/` and
  exits.
- `epub/manual_epub.py`: writes the manual as an EPUB book with [pandoc](https://pandoc.org), to read it on an
  e-reader or a tablet. Run it with Python 3, giving the file to write: `python3 docs/epub/manual_epub.py
  ode-manual.epub`. Or configure CMake with `-DODE_DOC_EPUB=ON` and build `doc_epub`, which writes `ode-manual.epub`
  in the build directory. The book holds the manual's chapters, figures and formulas, but not the API reference. It
  was tested with pandoc 3.14.
