import argparse
import csv
from collections import defaultdict

import numpy as np

BIN_M = 5.0
FIRST_M = 10.0
LAST_M = 75.0
BASE = "960"


def binned(rows: list[tuple[float, bool]]) -> dict[float, tuple[int, float]]:
    gaps, hits = np.array([g for g, _ in rows]), np.array([h for _, h in rows], float)
    out = {}
    for lo in np.arange(FIRST_M, LAST_M, BIN_M):
        in_bin = (gaps >= lo) & (gaps < lo + BIN_M)
        if in_bin.any():
            out[lo] = (int(in_bin.sum()), float(hits[in_bin].mean()))
    return out


def covered_m(bins: dict[float, tuple[int, float]], need: float = 0.9) -> float:
    edge = FIRST_M
    for lo in sorted(bins):
        if bins[lo][1] < need:
            break
        edge = lo + BIN_M
    return edge


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="benchmarks/camera_compare.csv")
    args = parser.parse_args()
    seen = {k: defaultdict(list) for k in ("hits", "fused_2pt", "fused_1pt")}
    empty = defaultdict(list)
    with open(args.csv) as f:
        for r in csv.DictReader(f):
            if r["gap_m"] == "":
                empty[r["weather"], r["camera"]].append(int(r["hits"]) > 0)
                continue
            target = "child" if r["scene"].startswith("PED") else "car"
            for k, groups in seen.items():
                groups[target, r["weather"], r["camera"]].append((float(r["gap_m"]), int(r[k]) > 0))
    cameras = list(dict.fromkeys(c for _, _, c in seen["hits"]))
    weathers = sorted({w for _, w, _ in seen["hits"]})

    for k, groups in seen.items():
        print(f"\ncovered range in m, {k}\n{'':18s}" + "".join(f"{c:>10s}" for c in cameras))
        for target in ("child", "car"):
            for w in weathers:
                print(f"{target:6s}{w:12s}" + "".join(f"{covered_m(binned(groups[target, w, c])):10.0f}" for c in cameras))
    for target in ("child", "car"):
        for w in weathers:
            print(f"\nrecall per 5 m, {target} {w}, box / fused 2 points / fused 1 point")
            bins = {c: [binned(seen[k][target, w, c]) for k in seen] for c in cameras}
            for lo in bins[BASE][0]:
                cells = "".join(f"   {b[0][lo][1]:.2f} {b[1][lo][1]:.2f} {b[2][lo][1]:.2f}" for b in bins.values())
                print(f"{lo:3.0f}-{lo + BIN_M:3.0f} n={bins[BASE][0][lo][0]:3d}{cells}")
    print("\nempty road, percent of frames with a detection")
    for w in sorted({w for w, _ in empty}):
        print(f"{w:12s}" + "".join(f"{100 * np.mean(empty[w, c]):8.1f}" for c in cameras) + f"   n={len(empty[w, BASE])}")

    print("\nrule 1")
    for c in cameras:
        worse = [f"{t} {w}" for t in ("child", "car") for w in weathers
                 if covered_m(binned(seen["hits"][t, w, BASE])) - covered_m(binned(seen["hits"][t, w, c])) >= 5.0]
        noisy = [w for w in {w for w, _ in empty} if np.mean(empty[w, c]) - np.mean(empty[w, BASE]) > 0.005]
        print(f"{c:10s} {'out' if worse or noisy else 'stays'}  shorter: {worse}  noisier: {noisy}")


if __name__ == "__main__":
    main()
