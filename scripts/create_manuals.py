#!/usr/bin/env python3
"""
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  create_manuals.py - updates table of contents and figure numbers of the user manuals (doc/UserManual/*.md)
                      and creates the PDF files.

  usage: python3 scripts/create_manuals.py [filter]      e.g. "Fabi" or "Anleitung", default: all manuals

  A comment <!-- same page --> in front of a chapter avoids the page break in the PDF.

  needs: python package "markdown-it-py", Chromium / Chrome (131 or newer) and "pdfinfo" (package poppler-utils)
"""
import html
import posixpath
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import unquote

from markdown_it import MarkdownIt

FOLDER = Path(__file__).resolve().parent.parent / 'doc' / 'UserManual'
BROWSERS = ['chromium', 'chromium-browser', 'google-chrome', 'google-chrome-stable', 'chrome']
REPOSITORY = 'https://github.com/asterics/FabiWare/blob/master/'     # for links to other files of the repository
TOC = re.compile(r'(<!-- toc -->\n).*?(<!-- /toc -->)', re.S)
HINTS = {'Note': 'note', 'Hinweis': 'note', 'Tip': 'tip', 'Tipp': 'tip', 'Attention': 'attention', 'Achtung': 'attention'}

CSS = '''
@page { size: A4; margin: 20mm 20mm 20mm 20mm;
  @top-right { content: "%(title)s"; font: 8.5pt %(font)s; color: #666; }
  @bottom-center { content: counter(page); font: 9pt %(font)s; color: #444; } }
@page :first { @top-right { content: none; } @bottom-center { content: none; } }
* { box-sizing: border-box; }
body { font: 10.5pt/1.45 %(font)s; color: #222; margin: 0; }
h1, h2, h3, h4 { line-height: 1.2; break-after: avoid; }
h2 { font-size: 19pt; color: %(dark)s; border-bottom: 2.5pt solid %(accent)s; padding-bottom: 1.5mm; margin: 0 0 5mm; break-before: page; }
h2.flow { break-before: auto; margin-top: 13mm; }
h3 { font-size: 13.5pt; color: %(dark)s; margin: 7mm 0 2.5mm; }
p, ul, ol { margin: 0 0 2.8mm; orphans: 3; widows: 3; }
ul, ol { padding-left: 6mm; } li { margin-bottom: 1.2mm; break-inside: avoid; }
a { color: %(link)s; text-decoration: none; }
code { font: 9pt "Ubuntu Mono", "DejaVu Sans Mono", monospace; background: #f1f1f1; border-radius: 2px; padding: 0 1mm; white-space: nowrap; }
p[align=center] { text-align: center; break-inside: avoid; margin: 4mm 0 5mm; }
p[align=center] img { max-height: 105mm; max-width: 100%%; object-fit: contain; vertical-align: middle; }
p[align=center] img[src$=".png"] { border: .4pt solid #bbb; border-radius: 1mm; }
p[align=center] em { display: block; margin-top: 1.5mm; font-size: 9pt; color: #555; }
p.lead, h2 + p, h3 + p:has(+ p[align=center]) { break-after: avoid; }
table { border-collapse: collapse; width: 100%%; margin: 2mm 0 5mm; font-size: 9.5pt; line-height: 1.35; }
th { background: %(dark)s; color: #fff; text-align: left; font-weight: 600; }
th, td { border: .4pt solid #ccc; padding: 1.3mm 2mm; vertical-align: top; }
tbody tr:nth-child(even) { background: #f7f7f7; } tr { break-inside: avoid; } table.short { break-inside: avoid; }
td:first-child { min-width: 38mm; }
blockquote { margin: 4mm 0; padding: 2.5mm 4mm; border-left: 1.2mm solid; border-radius: 1mm; break-inside: avoid; }
blockquote p { margin: 0; }
.note { background: #eef4fa; border-color: #3b7dbd; } .tip { background: #eef7ee; border-color: #3f9142; } .attention { background: #fdf0ea; border-color: #c8401b; }
.title { height: 255mm; display: flex; flex-direction: column; justify-content: center; align-items: center; text-align: center; }
.title h1 { font-size: 28pt; color: %(dark)s; margin: 14mm 0 2mm; }
.title p { width: 100%%; font-size: 12pt; line-height: 1.7; } .title p img { max-height: 110mm; border-radius: 2mm; }
.toc h2 { margin-bottom: 4mm; }
.toc ul { list-style: none; padding: 0; margin: 0; } .toc li { margin: 0; }
.toc > ul { columns: 2; column-gap: 10mm; }
.toc > ul > li { margin: 0 0 2.2mm; break-inside: avoid; font-weight: 600; } .toc ul ul { padding-left: 4mm; font-weight: 400; font-size: 9.5pt; line-height: 1.45; }
.toc a { display: flex; color: #222; } .toc a::after { content: attr(data-page); order: 3; }
.toc a i { flex: 1; border-bottom: .8pt dotted #999; margin: 0 1.5mm 1.2mm; }
'''


def slug(text, used):
    """creates the anchor of a heading in the same way as GitHub"""
    anchor = re.sub(r'[^\w\- ]', '', text.strip().lower()).replace(' ', '-')
    count = used.get(anchor, 0)
    used[anchor] = count + 1
    return f'{anchor}-{count}' if count else anchor


def headings(text):
    """returns level, title and anchor of all headings"""
    used, result = {}, []
    for marks, title in re.findall(r'^(#{1,4}) (.+)$', re.sub(r'```.*?```', '', text, flags=re.S), re.M):
        result.append((len(marks), title.strip(), slug(title, used)))
    return result


def update_markdown(path):
    """updates table of contents and figure numbers"""
    old = text = path.read_text(encoding='utf-8')
    number = iter(range(1, 1000))
    text = re.sub(r'<em>(Figure|Abbildung) \d+:', lambda m: f'<em>{m[1]} {next(number)}:', text)
    contents = text[:text.index('<!-- toc -->')].rsplit('\n## ', 1)[1].split('\n')[0]
    toc = ''.join(f'{"  " * (level - 2)}- [{title}](#{anchor})\n' for level, title, anchor in headings(text)
                  if level in (2, 3) and title != contents)
    text = TOC.sub(lambda m: m[1] + '\n' + toc + '\n' + m[2], text)
    if text != old:
        path.write_text(text, encoding='utf-8')
    return text


def check(path, text):
    """returns wrong links and missing images"""
    anchors = {anchor for _, _, anchor in headings(text)}
    errors = [f'{path.name}: no heading for link #{link}' for link in re.findall(r'\]\(#([^)]+)\)', text) if link not in anchors]
    errors += [f'{path.name}: missing file {link}' for link in re.findall(r'\]\((\.\./[^)]+)\)', text) if not (path.parent / link).exists()]
    return errors + [f'{path.name}: missing image {src}' for src in re.findall(r'<img src="([^"]+)"', text) if not (path.parent / src).exists()]


def create_html(text, pages):
    """creates the HTML document, "pages" contains the page number of each heading"""
    all_headings = headings(text)
    ids = {anchor: f'h{i}' for i, (_, _, anchor) in enumerate(all_headings)}   # plain names, so that pdfinfo can list them
    body = MarkdownIt('commonmark', {'html': True}).enable('table').render(text)
    index = iter(ids.values())
    body = re.sub(r'<h([1-4])>', lambda m: f'<h{m[1]} id="{next(index)}">', body)
    body = re.sub(r'href="#([^"]+)"', lambda m: f'href="#{ids.get(unquote(m[1]), "")}"', body)
    body = re.sub(r'href="(\.\./[^"]+)"', lambda m: f'href="{REPOSITORY}{posixpath.normpath("doc/UserManual/" + m[1])}"', body)
    for word, css in HINTS.items():
        body = body.replace(f'<blockquote>\n<p><strong>{word}:', f'<blockquote class="{css}">\n<p><strong>{word}:')
    body = re.sub(r'<p>(?=(?:(?!</p>).)*:(?:</strong>)?</p>)', '<p class="lead">', body, flags=re.S)   # keep together with the following list

    body = re.sub(r'<table>.*?</table>', lambda m: m[0].replace('<table>', '<table class="short">') if m[0].count('<tr>') <= 11 else m[0], body, flags=re.S)
    body = re.sub(r'<!-- same page -->\s*<h2', '<h2 class="flow"', body)     # by default, a chapter starts on a new page

    title, rest = re.split(r'(?=<h2)', body, maxsplit=1)
    toc, rest = rest.split('<!-- /toc -->', 1)
    toc = re.sub(r'<a href="#(h\d+)">(.*?)</a>', lambda m: f'<a href="#{m[1]}" data-page="{pages.get(m[1], "")}">{m[2]}<i></i></a>', toc)
    name = html.unescape(re.sub('<.*?>', '', re.search(r'<h1.*?>(.*?)</h1>', title)[1]))
    flipmouse = 'FLipMouse' in name
    css = CSS % {'title': name, 'font': '"Ubuntu", "Liberation Sans", Arial, sans-serif', 'link': '#1f5f99',
                 'accent': '#C8662B' if flipmouse else '#2AA9E0', 'dark': '#7A3812' if flipmouse else '#12506E'}
    language = 'de' if '## Inhalt' in text else 'en'
    return (f'<!DOCTYPE html><html lang="{language}"><head><meta charset="utf-8"><title>{html.escape(name)}</title><style>{css}</style></head>'
            f'<body><section class="title">{title}</section><section class="toc">{toc}</section>{rest}</body></html>')


def create_pdf(path, browser):
    text = update_markdown(path)
    errors = check(path, text)
    if errors:
        return errors
    # a browser which is installed as snap can only access its own folder
    snap = Path.home() / 'snap' / 'chromium' / 'common'
    base = snap if '/snap/' in str(Path(browser).resolve()) + browser and snap.exists() else None
    with tempfile.TemporaryDirectory(prefix='manual_', dir=base) as tmp:
        work = Path(tmp)
        for src in set(re.findall(r'<img src="([^"]+)"', text)):
            (work / src).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(path.parent / src, work / src)
        pages = {}
        for _ in range(4):     # until the page numbers in the table of contents are correct
            (work / 'manual.html').write_text(create_html(text, pages), encoding='utf-8')
            subprocess.run([browser, '--headless', '--disable-gpu', '--no-first-run', f'--user-data-dir={work}/profile', '--no-pdf-header-footer',
                            '--generate-pdf-document-outline', f'--print-to-pdf={work}/manual.pdf', f'file://{work}/manual.html'],
                           check=True, capture_output=True, timeout=120)
            output = subprocess.run(['pdfinfo', '-dests', f'{work}/manual.pdf'], check=True, capture_output=True, text=True).stdout
            found = {name: page for page, name in re.findall(r'^\s*(\d+) .*"(h\d+)"', output, re.M)}
            if found == pages:
                break
            pages = found
        else:
            return [f'{path.name}: page numbers do not get stable']
        if not pages:
            return [f'{path.name}: no page numbers found']
        shutil.copyfile(work / 'manual.pdf', path.with_suffix('.pdf'))
    return []


def main():
    browser = next((found for found in map(shutil.which, BROWSERS) if found), None)
    if not browser or not shutil.which('pdfinfo'):
        sys.exit('Chromium / Chrome and pdfinfo are needed')
    wanted = sys.argv[1] if len(sys.argv) > 1 else ''
    manuals = [path for path in sorted(FOLDER.glob('*.md')) if '<!-- toc -->' in path.read_text(encoding='utf-8') and wanted in path.name]
    with ThreadPoolExecutor(4) as pool:
        errors = sum(pool.map(lambda path: create_pdf(path, browser), manuals), [])
    for path in manuals:
        print(f'{path.stem}.pdf: {path.with_suffix(".pdf").stat().st_size // 1024} KB' if path.with_suffix('.pdf').exists() else f'{path.stem}: no PDF')
    if errors:
        sys.exit('\n'.join(errors))


if __name__ == '__main__':
    main()
