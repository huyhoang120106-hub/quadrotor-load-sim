"""600 s records of the source files of the segments in the given lists, as n18_long_wind.py for one list.

    python rerun/n32_long_wind.py names|list|pick <segments> <source> <destination> s36.txt [s40.txt ...]
"""
import pathlib
import sys

import numpy as np
from scipy.io import loadmat

mode, seg, src, dst = sys.argv[1], *map(pathlib.Path, sys.argv[2:5])
names = [n for f in sys.argv[5:] for n in (pathlib.Path(__file__).parent / f).read_text().split()]
assert len(names) == len(set(names)) > 0
dst.mkdir(parents=True, exist_ok=True)


def head(p):
    d = loadmat(p, variable_names=["real_file", "real_height_m", "real_offset_s", "w_true", "t"])
    return str(d["real_file"][0]).strip(), int(d["real_height_m"][0, 0]), float(d["real_offset_s"][0, 0]), d["w_true"]


files = {head(seg / n)[0] for n in names}
if mode == "names":
    (dst / "names.txt").write_text("\n".join(sorted(files)) + "\n")
elif mode == "list":
    for f in sorted(files):
        (dst / f).hardlink_to(src / f)
    print(len(files), "source files")
else:
    long = {}
    for p in sorted(src.glob("*.mat")):
        f, z, off, w = head(p)
        long[f, z] = (p, off, w)
    n_ok = 0
    for n in names:
        f, z, off, w = head(seg / n)
        if (f, z) not in long:
            print("no 600 s record:", n, f, z)
            continue
        p, o, wl = long[f, z]
        i = int(round((off - o) * 20))
        a, b = np.linalg.norm(w, axis=1), np.linalg.norm(wl[i:i + len(w)], axis=1)
        d = float(np.abs(a - b).max())
        assert len(a) == len(b) and d < 1e-3, (n, d)
        (dst / n).write_bytes(p.read_bytes())
        n_ok += 1
    print(n_ok, "of", len(names), "records of 600 s,", len(wl), "samples")
