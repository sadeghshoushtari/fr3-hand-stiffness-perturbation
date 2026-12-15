"""Registers blocks of this repository in MOSAIC's BlockFactory.cs (run/session.sh, local edit of this PC's MOSAIC).
A block counts as registered when "<Block>.ConfigureInput(" is in the file; missing ones are added after MOSAIC's own
CrossCorrelation entry.   python3 register_blocks.py <BlockFactory.cs> <Block> [<Block> ...]"""
import re
import sys

path, names = sys.argv[1], sys.argv[2:]
text = open(path).read()
todo = [n for n in names if not re.search(r"\b%s\.ConfigureInput\(" % n, text)]
if not todo:
    sys.exit(0)
anchor = list(re.finditer(r"CrossCorrelation\.ConfigureInput\(sp,\s*m\)\),[ \t]*\n", text))
if len(anchor) != 1:
    print(f"CrossCorrelation entry found {len(anchor)} times in {path}; lines with 'crosscorrelation' or 'Elastography':")
    for i, line in enumerate(text.splitlines(), 1):
        if "crosscorrelation" in line.lower() or "Elastography" in line:
            print(f"  {i}: {line.strip()}")
    sys.exit(1)
add = "".join(f'            "{n.lower()}"\n                => (typeof(Models.Elastography.{n}),\n'
              f'                    () => Models.Elastography.{n}.ConfigureInput(sp, m)),\n' for n in todo)
end = anchor[0].end()
open(path, "w").write(text[:end] + add + text[end:])
print("registered: " + " ".join(todo))
