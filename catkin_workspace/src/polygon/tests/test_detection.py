#!/usr/bin/env python3
"""Сравнивает report_<seed>.csv с ground_truth_<seed>.csv и считает погрешности."""

import argparse
import csv
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Соответствие названий форм между generate_world.py и форматом отчёта B2
SHAPE_MAP = {
    "cube": "square",
    "cylinder": "circle",
    "triangle": "triangle",
    "square": "square",
    "circle": "circle",
}


def load_ground_truth(path: Path):
    """Загружает грузы и контейнеры из ground_truth_<seed>.csv."""
    cargos, qrs = [], []
    with path.open("r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            obj_type = row["type"].strip()
            x, y = float(row["x"]), float(row["y"])
            if obj_type == "cargo":
                shape = SHAPE_MAP.get(row["shape_or_code"].strip(), row["shape_or_code"].strip())
                label = f"{row['color'].strip()}_{shape}"
                cargos.append({"name": row["name"], "label": label, "x": x, "y": y})
            elif obj_type == "container":
                qrs.append({"name": row["name"], "label": row["shape_or_code"].strip(), "x": x, "y": y})
    return cargos, qrs


def load_report(path: Path):
    """Загружает распознанные грузы, QR-коды и посадку из report_<seed>.csv."""
    cargos, qrs, landings = [], [], []
    with path.open("r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            obj_type = row["type"].strip()
            item = {"label": row["label"].strip(), "x": float(row["x"]), "y": float(row["y"])}
            if obj_type == "cargo":
                cargos.append(item)
            elif obj_type == "qr":
                qrs.append(item)
            elif obj_type == "platform_landing":
                landings.append(item)
    return cargos, qrs, landings


def match_objects(gt_list, rep_list):
    """Сопоставляет объекты с одинаковым label по минимальному евклидову расстоянию."""
    candidates = []
    for gi, g in enumerate(gt_list):
        for ri, r in enumerate(rep_list):
            if g["label"] == r["label"]:
                dist = math.hypot(r["x"] - g["x"], r["y"] - g["y"])
                candidates.append((dist, gi, ri))
    candidates.sort(key=lambda item: item[0])

    used_gt, used_rep, matched = set(), set(), []
    for dist, gi, ri in candidates:
        if gi in used_gt or ri in used_rep:
            continue
        used_gt.add(gi)
        used_rep.add(ri)
        matched.append((gt_list[gi], rep_list[ri], dist))

    missed = [g for gi, g in enumerate(gt_list) if gi not in used_gt]
    false_positives = [r for ri, r in enumerate(rep_list) if ri not in used_rep]
    return matched, missed, false_positives


def evaluate_category(title, gt_list, rep_list, max_pts, fp_pts, fp_penalty):
    """Печатает таблицу погрешностей для категории и возвращает набранные баллы."""
    matched, missed, false_positives = match_objects(gt_list, rep_list)

    print(f"\n=== {title} (GT: {len(gt_list)}, Report: {len(rep_list)}) ===")
    print(f"{'Label':<18} {'GT (x, y)':<18} {'Rep (x, y)':<18} {'Err (m)':>8}  Status")
    print("-" * 74)

    score_sum = 0.0
    errors = []
    for g, r, dist in matched:
        errors.append(dist)
        if dist <= 0.15:
            status = "OK (<=0.15)"
            score_sum += 1.0
        elif dist <= 0.30:
            status = "HALF (<=0.30)"
            score_sum += 0.5
        else:
            status = "FAIL (>0.30)"
        print(
            f"{g['label']:<18} ({g['x']:5.2f}, {g['y']:5.2f})   "
            f"({r['x']:5.2f}, {r['y']:5.2f})   {dist:8.3f}  {status}"
        )

    for g in missed:
        print(f"{g['label']:<18} ({g['x']:5.2f}, {g['y']:5.2f})   {'---':<18} {'---':>8}  MISSED")

    for r in false_positives:
        print(f"{r['label']:<18} {'---':<18} ({r['x']:5.2f}, {r['y']:5.2f})   {'---':>8}  FALSE/DUP")

    if errors:
        mean_err = sum(errors) / len(errors)
        max_err = max(errors)
        rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
        print(f"Погрешность: mean={mean_err:.3f} м, max={max_err:.3f} м, RMSE={rmse:.3f} м")
    else:
        print("Совпадений не найдено.")

    pts_detect = max_pts * (score_sum / len(gt_list)) if gt_list else 0.0
    pts_fp = max(0.0, fp_pts - fp_penalty * len(false_positives))
    print(f"Баллы B2: точность {pts_detect:.2f}/{max_pts:.1f}, без ложных {pts_fp:.2f}/{fp_pts:.1f}")
    return pts_detect + pts_fp, len(missed) == 0 and len(false_positives) == 0 and all(e <= 0.15 for e in errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Seed мира")
    parser.add_argument("--gt", type=Path, default=None, help="Путь к ground_truth_<seed>.csv")
    parser.add_argument("--report", type=Path, default=None, help="Путь к report_<seed>.csv")
    args = parser.parse_args()

    gt_path = args.gt or (ROOT / "ground_truth" / f"ground_truth_{args.seed}.csv")
    rep_path = args.report or (ROOT / "reports" / f"report_{args.seed}.csv")

    if not gt_path.exists():
        sys.exit(f"Файл не найден: {gt_path}")
    if not rep_path.exists():
        sys.exit(f"Файл не найден: {rep_path}")

    gt_cargos, gt_qrs = load_ground_truth(gt_path)
    rep_cargos, rep_qrs, landings = load_report(rep_path)

    cargo_pts, cargo_ok = evaluate_category("CARGO", gt_cargos, rep_cargos, max_pts=5.0, fp_pts=2.0, fp_penalty=0.5)
    qr_pts, qr_ok = evaluate_category("QR CONTAINERS", gt_qrs, rep_qrs, max_pts=3.0, fp_pts=1.0, fp_penalty=1.0)

    print("\n=== PLATFORM LANDING ===")
    if landings:
        for l in landings:
            print(f"{l['label']}: x={l['x']:.2f}, y={l['y']:.2f}")
    else:
        print("Запись platform_landing отсутствует!")

    print(f"\nИТОГО за грузы и контейнеры: {cargo_pts + qr_pts:.2f} / 11.00")
    sys.exit(0 if (cargo_ok and qr_ok and bool(landings)) else 1)


if __name__ == "__main__":
    main()