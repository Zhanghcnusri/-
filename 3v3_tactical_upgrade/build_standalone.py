"""Build a self-contained comparison page for offline sharing.

The generated HTML contains all CSS, JavaScript, and both replay datasets.
No source files are needed to open it after transfer.
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "comparison.html"
DATA = ROOT / "comparison_data.js"
OUTPUT = ROOT / "3v3_JES_MARL_offline.html"


def main():
    html = SOURCE.read_text(encoding="utf-8")
    data = DATA.read_text(encoding="utf-8")
    if html.count('<script src="comparison_data.js"></script>') != 1:
        raise ValueError("Expected exactly one replay data reference")
    if "</script" in data.lower():
        raise ValueError("Replay data contains a script closing tag")
    html = html.replace(
        '<script src="comparison_data.js"></script>',
        '<script>\n' + data + '\n</script>',
    )
    html = html.replace(
        '<a href="README_zh.md" style="color:var(--mint)">Code, run instructions & limits</a>',
        'Self-contained replay · Save or share this HTML file',
    )
    if re.search(r'<(?:script|link|img|video|audio|iframe)\b[^>]*(?:src|href)\s*=|\b(?:fetch|import)\s*\(|url\s*\(', html, re.I):
        raise ValueError("Generated page still references an external asset")
    OUTPUT.write_text(html, encoding="utf-8")
    print(f"Created {OUTPUT} ({OUTPUT.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
