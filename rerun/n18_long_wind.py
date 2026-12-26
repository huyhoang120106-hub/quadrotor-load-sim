"""Ten-minute records for the long flights of n18_forty.

    python rerun/n18_long_wind.py names seg m5/dev m5/names    write the names of the source files of the 40 segments
    python rerun/n18_long_wind.py list seg m5/dev m5/pick      link these files
    python rerun/n18_long_wind.py pick seg long seg600         give the 600 s exports the names of the 200 s segments

'pick' matches source file and height, and checks that the speed of the 200 s segment is found again at its offset in the
600 s record (the two differ only by the rotation into the mean wind).
"""
import pathlib
import sys

import numpy as np
from scipy.io import loadmat

mode, seg, src, dst = sys.argv[1], *map(pathlib.Path, sys.argv[2:5])
names = (pathlib.Path(__file__).parent / "s40.txt").read_text().split()
assert len(names) == 40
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
    print(n_ok, "of 40 records of 600 s,", len(wl), "samples")
