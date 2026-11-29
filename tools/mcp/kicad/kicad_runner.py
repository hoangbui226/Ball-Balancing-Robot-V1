"""Runs inside KiCad's bundled Python (has the pcbnew module).

Usage: python.exe kicad_runner.py <board.kicad_pcb> <save 0|1> <code.py> <result.json>

Loads the board, executes the code with `pcbnew`, `board` and `result` in scope,
optionally saves the board, and writes {"ok", "result", "error", "saved"} to result.json.
"""

import json
import sys
import traceback

import pcbnew


def main():
    board_path, save_flag, code_path, out_path = sys.argv[1:5]
    out = {"ok": False}
    try:
        board = pcbnew.LoadBoard(board_path)
        with open(code_path, encoding="utf-8") as f:
            code = f.read()
        ns = {"pcbnew": pcbnew, "board": board, "result": None}
        exec(compile(code, "<kicad_code>", "exec"), ns)
        out["ok"] = True
        out["result"] = ns.get("result")
        if save_flag == "1":
            pcbnew.SaveBoard(board_path, board)
            out["saved"] = True
    except Exception:
        out["error"] = traceback.format_exc()
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(out, f, default=str)


if __name__ == "__main__":
    main()
