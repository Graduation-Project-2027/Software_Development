"""Turn one of this repository's Markdown guides into a LaTeX document, then a PDF.

Handles what our guides use: headings, paragraphs, bullet and numbered lists, tables, fenced code,
inline code, links (to sections, files and the web), "quotes". Mermaid blocks are replaced by
hand-drawn TikZ figures, given in order with --figure (one per Mermaid block).

    python docs/tools/md_to_latex.py STM32_CANbus_Embedded/RTOS_GUIDE.md \
        --figure STM32_CANbus_Embedded/rtos_figures/task_states.tex ... --subtitle "..." --pdf

Needs a LaTeX install with latexmk (MiKTeX or TeX Live) for --pdf.
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

SPECIAL = {"\\": r"\textbackslash{}", "&": r"\&", "%": r"\%", "$": r"\$", "#": r"\#", "_": r"\_",
           "{": r"\{", "}": r"\}", "~": r"\textasciitilde{}", "^": r"\textasciicircum{}"}


def esc(s):
    return "".join(SPECIAL.get(c, c) for c in s)


def slug(title):
    s = title.strip().lower()
    s = re.sub(r"[^a-z0-9 _-]", "", s)
    return s.replace(" ", "-")


def code_inline(s):
    out = esc(s)
    # let long identifiers and paths break at _ / . ::
    for a in (r"\_", "/", "."):
        out = out.replace(a, a + r"\allowbreak{}")
    return r"\texttt{" + out + "}"


def prose(s):
    s = esc(s)
    s = re.sub(r'"([^"]+)"', r"``\1''", s)
    s = re.sub(r"(?<![\w*])\*\*([^*]+)\*\*", r"\\textbf{\1}", s)
    s = re.sub(r"(?<![\w*])\*([^*\s][^*]*)\*(?!\w)", r"\\emph{\1}", s)
    s = s.replace("...", r"\ldots{}")
    return s


def inline(text):
    """Inline code, links and prose."""
    out = []
    pos = 0
    pattern = re.compile(r"`([^`]+)`|\[([^\]]+)\]\(([^)]+)\)")
    for m in pattern.finditer(text):
        out.append(prose(text[pos:m.start()]))
        if m.group(1) is not None:
            out.append(code_inline(m.group(1)))
        else:
            label, url = m.group(2), m.group(3)
            label_tex = inline(label)
            if url.startswith("#"):
                out.append(r"\hyperref[sec:" + url[1:] + "]{" + label_tex + "}")
            elif re.match(r"https?://", url):
                out.append(r"\href{" + url.replace("%", r"\%").replace("#", r"\#") + "}{" + label_tex + "}")
            else:
                path = url.split("#")[0]
                if label.strip("`") == path:
                    out.append(code_inline(path))
                else:
                    out.append(label_tex + " (" + code_inline(path) + ")")
        pos = m.end()
    out.append(prose(text[pos:]))
    return "".join(out)


def table(rows):
    cells = [[c.strip() for c in r.strip().strip("|").split("|")] for r in rows]
    head, body = cells[0], [r for r in cells[2:]]
    n = len(head)
    def col(i):
        return [r[i] if i < len(r) else "" for r in [head] + body]
    # weight: the longest word must fit; long text columns get more, capped so one column can't take all
    weights = []
    for i in range(n):
        texts = col(i)
        word = max((len(w) for t in texts for w in t.replace("`", "").split()), default=4)
        full = max(len(t) for t in texts)
        weights.append(max(word * 1.6 + 3, min(full, 55)))
    total = sum(weights)
    widths = [w / total for w in weights]
    spec = "".join(r">{\raggedright\arraybackslash}p{\dimexpr " + f"{w:.3f}" + r"\linewidth-2\tabcolsep\relax}" for w in widths)
    lines = [r"\begin{small}", r"\begin{longtable}{" + spec + "}", r"\toprule",
             " & ".join(r"\textbf{" + inline(h) + "}" for h in head) + r" \\", r"\midrule", r"\endhead"]
    for r in body:
        r = (r + [""] * n)[:n]
        lines.append(" & ".join(inline(c) for c in r) + r" \\")
    lines += [r"\bottomrule", r"\end{longtable}", r"\end{small}"]
    return "\n".join(lines)


LANG = {"cpp": "C++", "c": "C", "bash": "bash", "sh": "bash", "ini": "", "": ""}


def convert(md, figures):
    lines = md.splitlines()
    title = None
    out = []
    i = 0
    fig = 0
    skip_section = False
    while i < len(lines):
        line = lines[i]
        if line.startswith("```"):
            lang = line[3:].strip()
            j = i + 1
            while j < len(lines) and not lines[j].startswith("```"):
                j += 1
            body = "\n".join(lines[i + 1:j])
            i = j + 1
            if skip_section:
                continue
            if lang == "mermaid":
                if fig < len(figures):
                    out.append(r"\begin{figure}[tbp]\centering" + "\n" + r"\input{" + figures[fig] + "}\n" + r"\end{figure}")
                fig += 1
                continue
            opt = f"[language={LANG.get(lang, '')}]" if LANG.get(lang) else ""
            out.append(r"\begin{lstlisting}" + opt + "\n" + body + "\n" + r"\end{lstlisting}")
            continue
        m = re.match(r"^(#{1,4}) (.*)$", line)
        if m:
            level, text = len(m.group(1)), m.group(2).strip()
            i += 1
            if level == 1:
                title = text
                continue
            skip_section = level == 2 and text.lower() == "contents"
            if skip_section:
                continue
            cmd = {2: "section", 3: "subsection", 4: "subsubsection"}[level]
            out.append(f"\\{cmd}{{{inline(text)}}}\\label{{sec:{slug(text)}}}")
            continue
        if skip_section or not line.strip():
            i += 1
            if not skip_section:
                out.append("")
            continue
        if line.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                rows.append(lines[i])
                i += 1
            out.append(table(rows))
            continue
        lm = re.match(r"^(\s*)([-*]|\d+\.) (.*)$", line)
        if lm:
            ordered = lm.group(2)[0].isdigit()
            env = "enumerate" if ordered else "itemize"
            items = []
            while i < len(lines):
                lm = re.match(r"^(\s*)([-*]|\d+\.) (.*)$", lines[i])
                if lm and (lm.group(2)[0].isdigit()) == ordered:
                    items.append(lm.group(3))
                    i += 1
                elif items and lines[i].startswith("  ") and lines[i].strip():
                    items[-1] += " " + lines[i].strip()
                    i += 1
                else:
                    break
            out.append(f"\\begin{{{env}}}")
            out += [r"\item " + inline(t) for t in items]
            out.append(f"\\end{{{env}}}")
            continue
        para = []
        while i < len(lines) and lines[i].strip() and not re.match(r"^(#|```|\||\s*([-*]|\d+\.) )", lines[i]):
            para.append(lines[i].strip())
            i += 1
        out.append(inline(" ".join(para)))
    return title or "Document", "\n".join(out)


PREAMBLE = r"""\documentclass[11pt,a4paper]{article}
\usepackage[T1]{fontenc}
\usepackage[utf8]{inputenc}
\usepackage{libertine}
\usepackage[scaled=0.9]{inconsolata}
\usepackage[margin=2.3cm]{geometry}
\usepackage{microtype}
\usepackage{parskip}
\usepackage{xcolor}
\usepackage{booktabs,longtable,array}
\usepackage{enumitem}
\usepackage{listings}
\usepackage{tikz}
\usetikzlibrary{positioning,arrows.meta,fit,calc,backgrounds}
\usepackage{fancyhdr}
\usepackage{titlesec}
\usepackage[hidelinks]{hyperref}

\definecolor{ink}{HTML}{1A2744}
\definecolor{accent}{HTML}{1B4F9C}
\definecolor{soft}{HTML}{4A6285}
\definecolor{codebg}{HTML}{F2F5F9}
\definecolor{rule}{HTML}{B7C3D4}

\hypersetup{colorlinks=true,linkcolor=accent,urlcolor=accent}
\titleformat{\section}{\Large\bfseries\color{ink}}{\thesection}{0.8em}{}
\titleformat{\subsection}{\large\bfseries\color{ink}}{\thesubsection}{0.8em}{}
\setlist{itemsep=2pt,topsep=4pt}
\setlength{\LTpre}{6pt}\setlength{\LTpost}{6pt}
\renewcommand{\arraystretch}{1.25}

\lstset{basicstyle=\ttfamily\small,backgroundcolor=\color{codebg},frame=single,rulecolor=\color{rule},
  framesep=6pt,xleftmargin=6pt,xrightmargin=6pt,breaklines=true,columns=fullflexible,keepspaces=true,
  showstringspaces=false,keywordstyle=\color{accent}\bfseries,commentstyle=\color{soft}\itshape,
  stringstyle=\color{ink},aboveskip=8pt,belowskip=8pt}

\pagestyle{fancy}
\fancyhf{}
\fancyhead[L]{\small\color{soft}TITLE}
\fancyhead[R]{\small\color{soft}LEVERAGE AMR}
\fancyfoot[C]{\small\thepage}
\renewcommand{\headrulewidth}{0.4pt}
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("markdown")
    ap.add_argument("--figure", action="append", default=[], help="TikZ file for each Mermaid block, in order")
    ap.add_argument("--subtitle", default="")
    ap.add_argument("--pdf", action="store_true")
    a = ap.parse_args()
    src = Path(a.markdown)
    title, body = convert(src.read_text(encoding="utf-8"), [Path(f).resolve().relative_to(src.parent.resolve()).as_posix()
                                                             for f in a.figure])
    doc = (PREAMBLE.replace("TITLE", esc(title)) + "\n\\begin{document}\n"
           "\\begin{titlepage}\\centering\\vspace*{5cm}\n"
           "{\\Huge\\bfseries\\color{ink} " + inline(title) + "\\par}\\vspace{1em}\n"
           "{\\Large\\color{soft} " + esc(a.subtitle) + "\\par}\\vfill\n"
           "{\\large LEVERAGE AMR, E-JUST graduation project 2027\\par}\\vspace{0.5em}\n"
           "{\\small Generated from \\texttt{" + esc(src.name) + "}\\par}\n"
           "\\end{titlepage}\n\\tableofcontents\\newpage\n" + body + "\n\\end{document}\n")
    tex = src.with_suffix(".tex")
    tex.write_text(doc, encoding="utf-8")
    print(f"wrote {tex}")
    if a.pdf:
        r = subprocess.run(["latexmk", "-pdf", "-interaction=nonstopmode", "-halt-on-error", tex.name],
                           cwd=tex.parent, capture_output=True, text=True)
        if r.returncode:
            print(r.stdout[-4000:])
            sys.exit(r.returncode)
        subprocess.run(["latexmk", "-c", tex.name], cwd=tex.parent, capture_output=True)
        print(f"wrote {tex.with_suffix('.pdf')}")


if __name__ == "__main__":
    main()
