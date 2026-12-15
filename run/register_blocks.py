"""Registers blocks of this repository in MOSAIC's BlockFactory.cs, next to the VibratorSwitch entry (run/session.sh,
local edit of this PC's MOSAIC).   python3 register_blocks.py <BlockFactory.cs> <Block> [<Block> ...]"""
import sys

path, names = sys.argv[1], sys.argv[2:]
text = open(path).read()
anchor = "() => Models.Elastography.VibratorSwitch.ConfigureInput(sp, m)),\n"
if text.count(anchor) != 1:
    sys.exit("VibratorSwitch entry not found once in " + path)
add = "".join(f'            "{n.lower()}"\n                => (typeof(Models.Elastography.{n}),\n'
              f'                    () => Models.Elastography.{n}.ConfigureInput(sp, m)),\n'
              for n in names if f'"{n.lower()}"' not in text)
open(path, "w").write(text.replace(anchor, anchor + add))
