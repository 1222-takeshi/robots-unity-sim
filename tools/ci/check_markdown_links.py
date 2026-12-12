#!/usr/bin/env python3
"""Check that relative links in the repository's Markdown files resolve to existing files.

External (http/https/mailto) links and pure #anchor links are ignored.
Usage: python3 tools/ci/check_markdown_links.py [repo_root]
"""
import re
import sys
from pathlib import Path

LINK = re.compile(r'(?<!\!)\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
SKIP_DIRS = {'.git', 'Library', 'node_modules'}


def check_links(root, documents):
    bad = []
    count = 0
    for md in documents:
        in_fence = False
        for lineno, line in enumerate(md.read_text(encoding='utf-8').splitlines(), 1):
            if line.lstrip().startswith('```'):
                in_fence = not in_fence
            if in_fence:
                continue
            for target in LINK.findall(line):
                if re.match(r'^(https?:|mailto:|#)', target):
                    continue
                path = target.split('#', 1)[0]
                if not path:
                    continue
                count += 1
                if not (md.parent / path).exists():
                    bad.append(f'{md.relative_to(root)}:{lineno}: broken link -> {target}')
    return count, bad


def main(argv):
    root = Path(argv[1] if len(argv) > 1 else '.').resolve()
    documents = (md for md in sorted(root.rglob('*.md'))
                 if not SKIP_DIRS & set(md.relative_to(root).parts))
    count, bad = check_links(root, documents)
    for b in bad:
        print(b)
    print(f'checked {count} relative links, {len(bad)} broken')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
