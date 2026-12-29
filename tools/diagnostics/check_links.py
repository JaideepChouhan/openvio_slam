"""Check tracked, relative Markdown links and heading fragments offline."""
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote, urlsplit


def anchors(path):
    result = set()
    for line in path.read_text().splitlines():
        if re.match(r'^#{1,6} ', line):
            heading = line.lstrip('# ').lower()
            result.add(re.sub(r'[^\w -]', '', heading).replace(' ', '-'))
    return result


def main():
    files = set(subprocess.check_output(['git', 'ls-files', '-z']).decode().split('\0')) - {''}
    dirs = {str(d) for f in files for d in Path(f).parents}
    checked = broken = 0
    for f in sorted(files):
        if not f.endswith('.md'):
            continue
        for number, line in enumerate(Path(f).read_text().splitlines(), 1):
            for dest in re.findall(r'\]\(([^()\s]+)\)', line):
                link = urlsplit(dest)
                if link.scheme or link.netloc:
                    continue
                checked += 1
                path = os.path.normpath(Path(f).parent / unquote(link.path)) if link.path else f
                if path not in files | dirs or (
                        link.fragment and path.endswith('.md') and
                        unquote(link.fragment) not in anchors(Path(path))):
                    broken += 1
                    print(f'{f}:{number} {dest}')
    print(f'{checked} relative Markdown links checked, {broken} broken')
    raise SystemExit(bool(broken))


if __name__ == '__main__':
    main()
