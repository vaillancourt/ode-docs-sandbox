#!/usr/bin/env python3
"""Build the ODE manual (docs/manual) as an EPUB 3 book with pandoc.

The manual's pages are Markdown written for Doxygen. Apart from a few Doxygen
commands they are plain Markdown, so this script rewrites those commands into
the Markdown that pandoc reads, joins the pages in the order of the manual's
index page, and runs pandoc on the result:

- [TOC] markers and the \\subpage list are dropped: the book has its own
  table of contents.
- [text](@ref anchor) becomes a link inside the book. An anchor that isn't in
  the manual, such as the API reference, leaves the text without a link.
- \\f$ ... \\f$ and \\f[ ... \\f] become $...$ and $$...$$, which pandoc turns
  into MathML, its default for EPUB 3.
- \\image html file "caption" becomes a figure taken from docs/images.
- \\note and \\warning paragraphs become quoted paragraphs.
- API names written as name() are set in code font. In the HTML manual
  Doxygen links them to the reference, which the book doesn't include.

Usage: manual_epub.py [--pandoc PATH] [--version VERSION] [--markdown FILE] OUTPUT.epub
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

DOCS = Path(__file__).resolve().parent.parent
MANUAL = DOCS / "manual"
IMAGES = DOCS / "images"

LICENSES = "BSD-3-Clause OR LGPL-2.1-or-later"

# Pages the manual links to that aren't part of it: the main page of the API
# reference.
OUTSIDE = {"index"}

INTRO_TITLE = """# About this manual {#manual}

> This book holds the manual only. The API reference isn't part of it, so the
> API names the manual mentions are shown as code rather than as links.
"""

FENCE = re.compile(r"^\s*(```|~~~)")
HEADING_ID = re.compile(r"^#+ .*\{#([A-Za-z0-9_]+)\}\s*$")
SUBPAGE = re.compile(r"^\s*-\s*\\subpage\s+([A-Za-z0-9_]+)\s*$")
IMAGE = re.compile(r'^(\s*)\\image\s+html\s+(\S+)\s+"([^"]*)"\s*$')
ADMONITION = re.compile(r"^\\(note|warning)\s+(.*)$")
REF = re.compile(r"\[([^\]]*)\]\(@ref ([A-Za-z0-9_]+)\)")
INLINE_MATH = re.compile(r"\\f\$\s*(.*?)\s*\\f\$")
API_CALL = re.compile(r"(?<![\w`])(d[A-Z]\w*\(\))")


class Converter:
    def __init__(self, ids):
        self.ids = ids
        self.unresolved = set()

    def ref(self, m):
        text, anchor = m.group(1), m.group(2)
        if anchor in self.ids:
            return "[%s](#%s)" % (text, anchor)
        if anchor not in OUTSIDE:
            self.unresolved.add(anchor)
        return text

    def text(self, segment):
        """Converts a piece of a line that isn't inline code."""
        segment = REF.sub(self.ref, segment)
        segment = INLINE_MATH.sub(lambda m: "$%s$" % m.group(1), segment)
        segment = re.sub(r"\\f\[\s*", "$$", segment)
        segment = re.sub(r"\s*\\f\]", "$$", segment)
        return API_CALL.sub(r"`\1`", segment)

    def line(self, line):
        # Odd items are inline code spans, which stay as they are.
        parts = re.split(r"(`[^`]*`)", line)
        return "".join(p if i % 2 else self.text(p) for i, p in enumerate(parts))

    def page(self, text):
        lines = text.splitlines()
        out = []
        in_code = False
        i = 0
        while i < len(lines):
            line = lines[i]
            i += 1
            if FENCE.match(line):
                in_code = not in_code
                out.append(line)
                continue
            if in_code:
                out.append(line)
                continue
            if line.strip() == "[TOC]" or SUBPAGE.match(line):
                continue
            m = IMAGE.match(line)
            if m:
                out.append("%s![%s](%s)" % (m.group(1), self.line(m.group(3)), m.group(2)))
                continue
            m = ADMONITION.match(line)
            if m:
                paragraph = [m.group(2)]
                while i < len(lines) and lines[i].strip():
                    paragraph.append(lines[i])
                    i += 1
                label = "Note" if m.group(1) == "note" else "Warning"
                out.append("> **%s:** %s" % (label, self.line(paragraph[0])))
                out.extend("> " + self.line(p) for p in paragraph[1:])
                continue
            out.append(self.line(line))
        return "\n".join(out) + "\n"


def read(path):
    return path.read_text(encoding="utf-8")


def chapters():
    """The manual's pages in the order of the index page's \\subpage list."""
    pages = {}
    for path in MANUAL.glob("*.md"):
        m = HEADING_ID.match(read(path).splitlines()[0])
        if m:
            pages[m.group(1)] = path
    index = MANUAL / "index.md"
    order = [m.group(1) for m in map(SUBPAGE.match, read(index).splitlines()) if m]
    missing = [label for label in order if label not in pages]
    if missing:
        sys.exit("no page for: " + ", ".join(missing))
    return index, [pages[label] for label in order]


def main():
    parser = argparse.ArgumentParser(description="Build the ODE manual as an EPUB 3 book.")
    parser.add_argument("output", help="the .epub file to write")
    parser.add_argument("--pandoc", default="pandoc", help="the pandoc program (default: pandoc)")
    parser.add_argument("--version", help="the ODE version, shown under the title")
    parser.add_argument("--markdown", help="also write the Markdown given to pandoc to this file")
    args = parser.parse_args()

    index, pages = chapters()
    ids = set()
    for path in [index] + pages:
        for line in read(path).splitlines():
            m = HEADING_ID.match(line)
            if m:
                ids.add(m.group(1))

    converter = Converter(ids)
    # The index page opens the book, under a title that doesn't repeat the
    # book's.
    intro = re.sub(r"^# .*\{#manual\}\s*", lambda m: INTRO_TITLE + "\n", read(index), count=1)
    book = [converter.page(intro)] + [converter.page(read(path)) for path in pages]
    if converter.unresolved:
        print("warning: no such anchor in the manual, left without a link: " +
              ", ".join(sorted(converter.unresolved)), file=sys.stderr)
    if args.markdown:
        Path(args.markdown).write_text("\n".join(book), encoding="utf-8")

    # The first sentence of the index page's copyright notice.
    notice = re.search(r"^Copyright .*?\.(?= [A-Z])", read(index), re.MULTILINE)
    rights = (notice.group(0) + " " if notice else "") + \
        "Distributed under the same licenses as ODE: " + LICENSES + "."
    command = [
        args.pandoc,
        # implicit_figures turns an image alone in a paragraph into a figure
        # with its caption.
        "--from=commonmark_x+implicit_figures",
        "--to=epub3",
        "--toc",
        "--toc-depth=2",
        "--resource-path=" + str(IMAGES),
        "--metadata=title:ODE Manual",
        "--metadata=subtitle:Open Dynamics Engine" + (" " + args.version if args.version else ""),
        "--metadata=creator:Open Dynamics Engine contributors",
        "--metadata=rights:" + rights,
        "--metadata=lang:en-US",
        "--output=" + args.output,
    ]
    result = subprocess.run(command, input="\n".join(book).encode("utf-8"))
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
