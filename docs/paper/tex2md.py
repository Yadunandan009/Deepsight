"""Convert main.tex into "Revised manuscript (LaTeX version).md", a readable copy of the paper.

Section, figure, table and citation numbers are computed the way LaTeX
computes them (order in the source; references in order of first citation),
so they match the compiled PDF. Figures link to eval/figures/*.png and show on
GitHub. The same text was pasted into the manuscript Doc on claude.ai.

Edit main.tex, never the .md, then re-run:
    python3 docs/paper/tex2md.py
"""
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "main.tex")
BIB = os.path.join(HERE, "refs.bib")
OUT = os.path.join(HERE, "Revised manuscript (LaTeX version).md")
FIGS = "../../eval/figures/"      # relative to OUT

tex = open(SRC).read()
body = tex[tex.index("\\begin{document}"):tex.index("\\end{document}")]
# strip comments (a % not preceded by a backslash), line by line
body = "\n".join(re.sub(r"(?<!\\)%.*$", "", l) for l in body.splitlines())

ROMAN = ["I", "II", "III", "IV", "V", "VI", "VII", "VIII", "IX", "X", "XI", "XII"]

# ---- numbering: sections, subsections, figures, tables, citations ----------
labels = {}
sec = 0; sub = 0; fig = 0; tab = 0; in_app = False
cites = []
for m in re.finditer(r"\\(section|subsection|label|cite|begin)\{([^}]*)\}|\\(appendices)", body):
    kind, arg = (m.group(1), m.group(2)) if m.group(1) else ("appendices", "")
    if kind == "appendices":
        in_app = True; sec = 0
    elif kind == "section":
        sec += 1; sub = 0; cur = chr(64 + sec) if in_app else ROMAN[sec - 1]
        last = ("sec", cur)
    elif kind == "subsection":
        sub += 1; last = ("sec", "%s-%s" % (cur, chr(64 + sub)))
    elif kind == "begin" and arg.startswith("figure"):
        fig += 1; last = ("fig", str(fig))
    elif kind == "begin" and arg.startswith("table"):
        tab += 1; last = ("tab", ROMAN[tab - 1])
    elif kind == "label":
        labels[arg] = last[1]
    elif kind == "cite":
        for k in arg.split(","):
            k = k.strip()
            if k and k not in cites:
                cites.append(k)
CITE = {k: i + 1 for i, k in enumerate(cites)}

# ---- inline LaTeX -> markdown ------------------------------------------------
MATH = [(r"\alpha", "α"), (r"\psi_0", "ψ0"), (r"\psi'", "ψ'"), (r"\psi", "ψ"), (r"^\circ", "°"),
        (r"\times", "×"), (r"\,", ""), (r"\mathbf", ""), (r"\Delta", "Δ"), ("{", ""), ("}", "")]


def math_inline(s):
    s = s.replace("^{a}", "ᵃ").replace("^2", "²")
    for a, b in MATH:
        s = s.replace(a, b)
    return s.strip()


def cite_repl(m):
    nums = sorted(CITE[k.strip()] for k in m.group(1).split(","))
    return ", ".join("[%d]" % n for n in nums)


def inline(s):
    s = re.sub(r"\\IEEEPARstart\{(.)\}\{([^}]*)\}", lambda m: m.group(1) + m.group(2).lower(), s)
    s = re.sub(r"~?\\cite\{([^}]*)\}", lambda m: " " + cite_repl(m), s)
    s = re.sub(r"\\ref\{([^}]*)\}", lambda m: labels[m.group(1)], s)
    s = re.sub(r"\$([^$]*)\$", lambda m: math_inline(m.group(1)), s)
    s = re.sub(r"\\(?:emph|textit)\{([^}]*)\}", r"*\1*", s)
    s = re.sub(r"\\textbf\{([^}]*)\}", r"**\1**", s)
    s = re.sub(r"\\footnotesize\s*", "", s)
    s = s.replace("\\,\\%", "\u202f%").replace("\\%", "%").replace("\\&", "&").replace("\\_", "_")
    s = s.replace("``", "\u201c").replace("''", "\u201d").replace("---", "\u2014").replace("--", "\u2013")
    s = s.replace("~", "\u00a0").replace("\\ ", " ")
    s = re.sub(r"[ \t]*\n[ \t]*", " ", s)
    s = re.sub(r" {2,}", " ", s)
    s = s.replace("( ", "(").replace(" ,", ",").replace("\u00a0 [", " [")
    return s.strip()

# ---- blocks ------------------------------------------------------------------


def table_md(env):
    cap = inline(re.search(r"\\caption\{(.*?)\}\s*\n", env, re.S).group(1))
    num = labels[re.search(r"\\label\{([^}]*)\}", env).group(1)]
    tb = env[env.index("\\begin{tabular}"):env.index("\\end{tabular}")]
    tb = tb[tb.index("\n"):]
    notes = re.findall(r"\\multicolumn\{\d+\}\{(?:[^{}]|\{[^{}]*\})*\}\{(.*?)\}\s*$", tb, re.S | re.M)
    tb = re.sub(r"\\multicolumn\{\d+\}\{(?:[^{}]|\{[^{}]*\})*\}\{.*?\}\s*$", "", tb, flags=re.S | re.M)
    rows = []
    for r in re.split(r"\\\\", tb):
        r = re.sub(r"\\(toprule|midrule|bottomrule)", "", r).strip()
        if not r:
            continue
        rows.append([inline(c) for c in r.split("&")])
    w = max(len(r) for r in rows)
    out = ["**Table %s.** %s" % (num, cap), ""]
    out.append("| " + " | ".join(rows[0]) + " |")
    out.append("|" + " --- |" * w)
    for r in rows[1:]:
        out.append("| " + " | ".join(r + [""] * (w - len(r))) + " |")
    for n in notes:
        out += ["", inline(n)]
    return "\n".join(out)


def figure_md(env):
    cap = inline(re.search(r"\\caption\{(.*)\}\s*\\label", env, re.S).group(1))
    num = labels[re.search(r"\\label\{([^}]*)\}", env).group(1)]
    imgs = re.findall(r"\\includegraphics(?:\[[^]]*\])?\{([^}]*)\}", env)
    pics = "\n\n".join("![Fig. %s](%s%s.png)" % (num, FIGS, f) for f in imgs)
    return pics + "\n\n**Fig. %s.** %s" % (num, cap)


def list_md(env, ordered):
    items = re.split(r"\\item\s*", env)[1:]
    return "\n".join(("%d. " % (i + 1) if ordered else "- ") + inline(it) for i, it in enumerate(items))


def convert(chunk):
    """Body text of one (sub)section -> markdown paragraphs."""
    out = []
    pos = 0
    pat = re.compile(r"\\begin\{(figure\*?|table\*?|itemize|enumerate)\}(\[[^]]*\])?(.*?)\\end\{\1\}"
                     r"|\\\[(.*?)\\\]", re.S)
    for m in pat.finditer(chunk):
        text = chunk[pos:m.start()]
        pos = m.end()
        # a display equation sits inside a paragraph: split the paragraph there
        for para in re.split(r"\n\s*\n", text):
            if para.strip():
                out.append(inline(para))
        if m.group(4) is not None:
            eq = re.sub(r"\s+", " ", m.group(4)).strip()
            out.append("```latex\n" + eq + "\n```")
            continue
        env, inner = m.group(1), m.group(3)
        if env.startswith("figure"):
            out.append(figure_md(m.group(0)))
        elif env.startswith("table"):
            out.append(table_md(m.group(0)))
        else:
            out.append(list_md(inner, env == "enumerate"))
    for para in re.split(r"\n\s*\n", chunk[pos:]):
        if para.strip():
            out.append(inline(para))
    return "\n\n".join(o for o in out if o)


# ---- split into sections -----------------------------------------------------
files = []
abstract = re.search(r"\\begin\{abstract\}(.*?)\\end\{abstract\}", body, re.S).group(1)
terms = re.search(r"\\begin\{IEEEkeywords\}(.*?)\\end\{IEEEkeywords\}", body, re.S).group(1)
files.append(("00_abstract", "## Abstract\n\n" + inline(abstract) + "\n\n*Index terms:* " + inline(terms)))

main = body[body.index("\\section{Introduction}"):]
main = main.replace("\\bibliographystyle{IEEEtran}", "").replace("\\bibliography{refs}", "")
parts = re.split(r"(\\section\{[^}]*\}|\\appendices)", main)
secno = 0; app = False; head = None
for p in parts:
    if p == "\\appendices":
        app = True; secno = 0; continue
    m = re.match(r"\\section\{([^}]*)\}", p)
    if m:
        secno += 1
        head = ("Appendix %s. " % chr(64 + secno) if app else "%s. " % ROMAN[secno - 1]) + m.group(1)
        continue
    if head is None:
        continue
    subs = re.split(r"\\subsection\{([^}]*)\}", p)
    md = ["## " + head, "", convert(re.sub(r"^\s*\\label\{[^}]*\}", "", subs[0]))]
    for i in range(1, len(subs), 2):
        md += ["", "### %s. %s" % (chr(64 + (i + 1) // 2), subs[i]), "",
               convert(re.sub(r"^\s*\\label\{[^}]*\}", "", subs[i + 1]))]
    if not p.strip():
        continue
    files.append(("%02d_%s" % (len(files), re.sub(r"\W+", "_", head)[:30]), "\n".join(md).strip()))

# ---- references from refs.bib, in citation order ------------------------------
bib = open(BIB).read()
entries = {}
for m in re.finditer(r"@(\w+)\{([^,]+),(.*?)\n\}", bib, re.S):
    f = dict((k.strip(), re.sub(r"\s+", " ", v).strip())
             for k, v in re.findall(r"(\w+)\s*=\s*\{((?:[^{}]|\{[^{}]*\})*)\}", m.group(3)))
    for k, v in re.findall(r"(\w+)\s*=\s*([a-z]+)\s*,", m.group(3)):
        f.setdefault(k.strip(), v.capitalize() + ".")
    entries[m.group(2).strip()] = (m.group(1).lower(), f)


def clean(v):
    v = v.replace("{", "").replace("}", "").replace("--", "\u2013")
    v = v.replace("\\'\\i", "\u00ed")
    v = re.sub(r"\\'\s*(\w)", lambda m: {"a": "á", "e": "é", "o": "ó", "i": "í", "c": "ć", "s": "ś"}.get(m.group(1), m.group(1)), v)
    v = re.sub(r'\\"\s*(\w)', lambda m: {"u": "ü", "o": "ö", "a": "ä"}.get(m.group(1), m.group(1)), v)
    v = v.replace("\\&", "&").replace("\\_", "_").replace("~", " ")
    v = v.replace("``", "\u2018").replace("''", "\u2019")
    return v


def authors(a):
    names = [clean(n.strip()) for n in a.split(" and ")]
    out = []
    for n in names:
        if "," in n:
            last, first = [x.strip() for x in n.split(",", 1)]
            out.append(("%s %s" % (first, last)).strip())
        else:
            out.append(n)
    if len(out) <= 2:
        return " and ".join(out)
    return ", ".join(out[:-1]) + ", and " + out[-1]


refs = []
for k in cites:
    typ, f = entries[k]
    g = lambda x: clean(f[x]) if x in f else None
    s = authors(f["author"]) + ", \u201c" + g("title") + ",\u201d "
    if typ == "article":
        s += "*%s*" % g("journal")
        if g("volume"): s += ", vol. %s" % g("volume")
        if g("number"): s += ", no. %s" % g("number")
        if g("pages"): s += (", pp. %s" if "\u2013" in g("pages") else ", p. %s") % g("pages")
        s += ", %s" % g("year")
    elif typ in ("inproceedings",):
        s += "in *%s*" % g("booktitle")
        if g("series"): s += ", ser. %s" % g("series")
        if g("publisher"): s += ". %s" % g("publisher")
        s += ", %s" % g("year")
        if g("pages"): s += ", pp. %s" % g("pages")
    elif typ in ("incollection", "inbook"):
        s += "in *%s*" % g("booktitle")
        if g("series"): s += ", %s" % g("series")
        if g("publisher"): s += ". %s" % g("publisher")
        s += ", %s" % g("year")
        if g("pages"): s += ", pp. %s" % g("pages")
    elif typ == "techreport":
        s += "%s, Tech. Rep., %s %s" % (g("institution"), g("month") or "", g("year"))
    else:
        if g("howpublished"): s += g("howpublished") + ", "
        s += g("year")
    if g("note"): s += ", " + g("note")[0].lower() + g("note")[1:]
    if g("url"): s += ". [Online]. Available: " + g("url")
    refs.append(re.sub(r"\s+", " ", s).replace(" ,", ",") + ".")
files.append(("99_references", "## References\n\n" + "\n".join("%d. %s" % (i + 1, r) for i, r in enumerate(refs))))

title = inline(re.search(r"\\title\{(.*?)\}\s*\n\s*\n", body, re.S).group(1))
authors = inline(re.search(r"\\author\{(.*?)\\thanks", body, re.S).group(1))
head = ["# " + title, "", authors, "",
        "*Generated from `main.tex` by `tex2md.py`. Edit `main.tex`, not this file.*"]
open(OUT, "w").write("\n\n".join(["\n".join(head)] + [md for _, md in files]) + "\n")
print("wrote", os.path.relpath(OUT), "|", len(files), "sections |", len(cites), "references")
