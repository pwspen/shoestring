"""Serve the bill of materials as a page.

The same Markdown `uv run main cad` writes to build/bom.md and
build/fasteners.md, built from the arm model on first request and rendered
here with a small converter for the subset those reports use: headings,
paragraphs, bullet lists, tables, bold, code spans and links.
"""

import functools
import html
import re

INLINE = (
    (re.compile(r"\*\*(.+?)\*\*"), r"<strong>\1</strong>"),
    (re.compile(r"`([^`]+)`"), r"<code>\1</code>"),
    (re.compile(r"\[([^\]]+)\]\(([^)]+)\)"), r'<a href="\2">\1</a>'),
)
LINKS = {"fasteners.md": "#fasteners"}  # the reports' file links, on this page

STYLE = """
*{box-sizing:border-box}
body{margin:0 auto;padding:42px 4vw;max-width:1120px;background:#f4f6f8;color:#152d41;font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums}
small{font-size:12px;font-weight:650;color:#506579;letter-spacing:.06em;text-transform:uppercase}
h1{font-size:clamp(28px,5vw,44px);letter-spacing:-.045em;margin:2px 0 20px}
h2{font-size:22px;letter-spacing:-.03em;margin:40px 0 12px}
section+section{margin-top:64px;padding-top:32px;border-top:1px solid #dae2eb}
p,li{color:#2d4357;max-width:90ch}
table{border-collapse:collapse;width:100%;background:white;border:1px solid #dae2eb;border-radius:12px;overflow:hidden;font-size:14px}
th,td{padding:9px 14px;text-align:left;vertical-align:top;border-top:1px solid #e7ecf2}
th{background:#142f44;color:white;border:0;font-weight:600}
td[align=right],th[align=right]{text-align:right}
code{font:13px/1.4 ui-monospace,monospace;background:#e9eef3;padding:1px 5px;border-radius:4px}
strong{color:#0f2234}
@media(max-width:720px){body{padding:20px 10px;font-size:13px}th,td{padding:7px 8px}table{font-size:12px}}
"""


def inline(text: str) -> str:
    out = html.escape(text, quote=False)
    for pattern, replacement in INLINE:
        out = pattern.sub(replacement, out)
    for target, here in LINKS.items():
        out = out.replace(f'href="{target}"', f'href="{here}"')
    return out


def _cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip("|").split("|")]


def _table(lines: list[str]) -> str:
    head, *rows = lines
    aligns = []
    if rows and set(rows[0].replace("|", "").strip()) <= set("-: "):
        aligns = [
            ' align="right"' if c.endswith(":") and not c.startswith(":") else ""
            for c in _cells(rows[0])
        ]
        rows = rows[1:]
    cells = _cells(head)
    aligns += [""] * (len(cells) - len(aligns))
    out = ["<table><thead><tr>"]
    out += [f"<th{a}>{inline(c)}</th>" for c, a in zip(cells, aligns, strict=False)]
    out.append("</tr></thead><tbody>")
    for row in rows:
        out.append("<tr>")
        out += [
            f"<td{a}>{inline(c)}</td>"
            for c, a in zip(_cells(row), aligns, strict=False)
        ]
        out.append("</tr>")
    out.append("</tbody></table>")
    return "".join(out)


def to_html(markdown: str) -> str:
    """The reports' Markdown subset as HTML fragments, one block per element."""
    blocks: list[str] = []
    table: list[str] = []
    items: list[str] = []
    paragraph: list[str] = []

    def flush() -> None:
        nonlocal table, items, paragraph
        if table:
            blocks.append(_table(table))
        if items:
            blocks.append("<ul>" + "".join(f"<li>{i}</li>" for i in items) + "</ul>")
        if paragraph:
            blocks.append(f"<p>{' '.join(paragraph)}</p>")
        table, items, paragraph = [], [], []

    for line in markdown.splitlines():
        text = line.strip()
        if not text:
            flush()
        elif text.startswith("|"):
            if items or paragraph:
                flush()
            table.append(text)
        elif text.startswith("#"):
            flush()
            level = len(text) - len(text.lstrip("#"))
            blocks.append(f"<h{level}>{inline(text[level:].strip())}</h{level}>")
        elif text.startswith("- "):
            if table or paragraph:
                flush()
            items.append(inline(text[2:]))
        else:
            if table or items:
                flush()
            paragraph.append(inline(text))
    flush()
    return "\n".join(blocks)


@functools.cache
def render() -> bytes:
    # Only load the arm model when someone opens the page.
    from robot.arm import cad, fasteners, spec

    arm = spec.load()
    return (
        "<!doctype html><html lang=en><meta charset=utf-8>"
        '<meta name=viewport content="width=device-width, initial-scale=1">'
        "<title>Bill of materials</title>"
        f"<style>{STYLE}</style><body>"
        '<a href="/" style="color:inherit;margin-right:16px">← Home</a>'
        "<small>Arm hardware &nbsp; / &nbsp; what to cut and buy</small>"
        f"<section>{to_html(cad.bom(arm))}</section>"
        f'<section id="fasteners">{to_html(fasteners.report(arm))}</section>'
        "</body></html>"
    ).encode()
