"""
Build docs/REPORT.pdf from docs/REPORT.md.

    pip install -r requirements.txt      # markdown + playwright
    python3 docs/build_report.py

Uses the Google Chrome already installed on the machine (no browser download).
If Chrome is not installed, open docs/REPORT.html in any browser and use
File > Print > Save as PDF instead.
"""

import os

import markdown

HERE = os.path.dirname(os.path.abspath(__file__))

CSS = """
@page { size: Letter; margin: 0.7in 0.75in; }
body { font: 10.5pt/1.42 "Times New Roman", Georgia, serif; color: #111; }
h1 { font-size: 17pt; margin: 0 0 2pt; }
h1 + p { text-align: left; }
h2 { font-size: 12.5pt; margin: 13pt 0 4pt; border-bottom: 1px solid #bbb; padding-bottom: 2pt; }
p { margin: 4pt 0; text-align: justify; }
ul, ol { margin: 3pt 0; padding-left: 20pt; }
li { margin: 1.5pt 0; }
table { border-collapse: collapse; margin: 6pt auto; font-size: 9.2pt; }
th, td { border-bottom: 1px solid #ccc; padding: 2.5pt 7pt; text-align: left; }
th { border-bottom: 1.5px solid #333; }
img { display: block; margin: 6pt auto; }
code, pre { font-family: Menlo, Consolas, monospace; font-size: 8.6pt; }
pre { background: #f4f4f4; padding: 6pt 8pt; border-radius: 4px; }
"""


def main():
    with open(os.path.join(HERE, "REPORT.md")) as f:
        body = markdown.markdown(f.read(), extensions=["tables", "attr_list", "fenced_code"])
    html = f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>Final Report</title>" \
           f"<style>{CSS}</style></head><body>{body}</body></html>"
    html_path = os.path.join(HERE, "REPORT.html")
    with open(html_path, "w") as f:
        f.write(html)
    print("wrote", html_path)

    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        browser = p.chromium.launch(channel="chrome")
        page = browser.new_page()
        page.goto("file://" + html_path)
        page.wait_for_load_state("networkidle")
        pdf_path = os.path.join(HERE, "REPORT.pdf")
        page.pdf(path=pdf_path, format="Letter", print_background=True,
                 margin={"top": "0.7in", "bottom": "0.7in", "left": "0.75in", "right": "0.75in"})
        browser.close()
    print("wrote", pdf_path)


if __name__ == "__main__":
    main()
