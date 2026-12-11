from pathlib import Path
from collections import Counter
import argparse
import csv
import json
import re
import chess
from chess_parser import parse
from chess_rules import resolve_move

SQUARE = re.compile(r"(?<![a-z])([a-h])\s*([1-8])(?![0-9])", re.I)
CASES = Path(__file__).with_name("evaluation") / "command_cases.json"

def coordinate_baseline(text, _board):
    squares = ["".join(parts).lower() for parts in SQUARE.findall(text)]
    if len(squares) != 2:
        return None
    return {"from": squares[0], "to": squares[1]}

def project_parser(text, board):
    decoded = parse(text, board)
    return decoded["cmd"] if decoded["ok"] else None

def outcome(parser, case, positions):
    board = chess.Board(positions[case["position"]])
    command = parser(case["text"], board)
    if command is None:
        return "reject"
    if "castle" in command and command["castle"] is None:
        return "ask:castle_direction"
    result = resolve_move(board, command)
    if result["status"] == "ok":
        return "move:" + result["move"].uci()
    if result["status"] == "ask":
        return "ask:" + ",".join(sorted(result["candidates"]))
    return "reject"

def main():
    cli = argparse.ArgumentParser(description="Paired command parser evaluation. No camera, robot, or LLM.")
    cli.add_argument("--csv", type=Path, help="Optional per-case CSV output")
    args = cli.parse_args()
    data = json.loads(CASES.read_text(encoding="utf-8"))
    totals = Counter()
    right = {name: Counter() for name in ("baseline", "project")}
    unsafe = Counter()
    rows = []
    for case in data["cases"]:
        group, expected = case["group"], case["expected"]
        totals[group] += 1
        record = dict(case)
        for name, parser in (("baseline", coordinate_baseline), ("project", project_parser)):
            actual = outcome(parser, case, data["positions"])
            record[name] = actual
            right[name][group] += int(actual == expected)
            unsafe[name] += int(expected == "reject" and actual.startswith("move:"))
        rows.append(record)
    for group, n in totals.items():
        print(f"{group}: baseline {right['baseline'][group]}/{n}, project {right['project'][group]}/{n}")
    print(f"TOTAL: baseline {sum(right['baseline'].values())}/{len(rows)}, project {sum(right['project'].values())}/{len(rows)}")
    print(f"Unexpected accepted rejects: baseline {unsafe['baseline']}, project {unsafe['project']}")
    for row in rows:
        if row["expected"] != row["project"]:
            print("Project mismatch:", row)
    if args.csv:
        with args.csv.open("w", encoding="utf-8-sig", newline="") as dst:
            writer = csv.DictWriter(dst, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

if __name__ == "__main__":
    main()


