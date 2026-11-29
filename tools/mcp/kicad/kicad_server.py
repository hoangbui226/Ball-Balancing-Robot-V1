"""MCP server for KiCad 9 with full read/write access to the PCB and CLI tools.

- ERC/DRC/netlist/export via kicad-cli.
- PCB reads and edits via KiCad's bundled Python (pcbnew), run through kicad_runner.py.
- Saving a board is refused while KiCad is open (it would overwrite or be overwritten).
- Every save first copies the board to %LOCALAPPDATA%\\kicad-mcp-backups.

Requires: pip install "mcp<2"
"""

import csv
import datetime
import io
import json
import os
import shutil
import subprocess
import tempfile

from mcp.server.fastmcp import FastMCP

KICAD_BIN = r"C:\Program Files\KiCad\9.0\bin"
KICAD_CLI = os.path.join(KICAD_BIN, "kicad-cli.exe")
KICAD_PY = os.path.join(KICAD_BIN, "python.exe")
RUNNER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kicad_runner.py")
BACKUP_DIR = os.path.join(os.environ.get("LOCALAPPDATA", tempfile.gettempdir()), "kicad-mcp-backups")
KICAD_PROCESSES = {"kicad.exe", "pcbnew.exe", "eeschema.exe"}

mcp = FastMCP("kicad")


def _kicad_running():
    out = subprocess.run(["tasklist", "/NH", "/FO", "CSV"], capture_output=True, text=True).stdout
    names = {row[0].lower() for row in csv.reader(io.StringIO(out)) if row}
    return bool(names & KICAD_PROCESSES)


def _cli(args, timeout=600):
    p = subprocess.run([KICAD_CLI] + args, capture_output=True, text=True, timeout=timeout)
    return {"returncode": p.returncode, "output": (p.stdout + p.stderr).strip()}


def _json_report(args):
    """Run a kicad-cli command that writes a JSON report and return the parsed file."""
    fd, path = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    try:
        r = _cli(args + ["--format", "json", "--output", path])
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        r["report"] = data
        return r
    finally:
        os.remove(path)


def _violations(report):
    items = list(report.get("violations", []))
    for sheet in report.get("sheets", []):
        items.extend(sheet.get("violations", []))
    return items


@mcp.tool()
def kicad_cli(args: list[str]) -> dict:
    """Run any kicad-cli command, e.g. ['pcb', 'export', 'gerber', '--output', 'dir', 'board.kicad_pcb'].
    Use this for any export or check not covered by the other tools."""
    return _cli(args)


@mcp.tool()
def kicad_erc(schematic: str) -> dict:
    """Run electrical rules check on a .kicad_sch file. Returns the violation list."""
    r = _json_report(["sch", "erc", schematic])
    items = _violations(r.pop("report", {}))
    return {"returncode": r["returncode"], "count": len(items), "violations": items}


@mcp.tool()
def kicad_drc(board: str) -> dict:
    """Run design rules check on a .kicad_pcb file. Returns violations and unconnected items."""
    r = _json_report(["pcb", "drc", board])
    report = r.pop("report", {})
    items = _violations(report)
    unconnected = report.get("unconnected_items", [])
    return {
        "returncode": r["returncode"],
        "violation_count": len(items),
        "violations": items,
        "unconnected_count": len(unconnected),
    }


@mcp.tool()
def kicad_netlist(schematic: str) -> dict:
    """Export the netlist of a schematic (KiCad XML format) and return its text."""
    fd, path = tempfile.mkstemp(suffix=".xml")
    os.close(fd)
    try:
        r = _cli(["sch", "export", "netlist", "--output", path, schematic])
        with open(path, encoding="utf-8") as f:
            r["netlist"] = f.read()
        return r
    finally:
        os.remove(path)


@mcp.tool()
def kicad_board_run(board: str, code: str, save: bool = False) -> dict:
    """Run Python against a .kicad_pcb using KiCad's pcbnew API.
    Names in scope: pcbnew, board (the loaded BOARD), result (set this to return a value).
    Set save=True to write changes back to the file. Saving is refused while KiCad is open;
    close KiCad first. A backup is made before every save."""
    if save and _kicad_running():
        return {"ok": False, "error": "KiCad is open. Close KiCad before saving changes to the board."}
    if not os.path.exists(board):
        return {"ok": False, "error": "Board file not found: %s" % board}

    fd, code_path = tempfile.mkstemp(suffix=".py")
    os.write(fd, code.encode("utf-8"))
    os.close(fd)
    fd, out_path = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    try:
        if save:
            os.makedirs(BACKUP_DIR, exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
            backup = os.path.join(BACKUP_DIR, "%s.%s.bak" % (os.path.basename(board), stamp))
            shutil.copy2(board, backup)
        p = subprocess.run(
            [KICAD_PY, RUNNER, board, "1" if save else "0", code_path, out_path],
            capture_output=True, text=True, timeout=600,
        )
        if not os.path.exists(out_path) or os.path.getsize(out_path) == 0:
            return {"ok": False, "error": "Runner produced no result. stderr: " + p.stderr[-2000:]}
        with open(out_path, encoding="utf-8") as f:
            out = json.load(f)
        if save and out.get("saved"):
            out["backup"] = backup
        return out
    finally:
        os.remove(code_path)
        os.remove(out_path)


@mcp.tool()
def kicad_board_summary(board: str) -> dict:
    """Summarise a .kicad_pcb: footprints (ref, value, position), net count, track and via counts."""
    code = (
        "fps = []\n"
        "for fp in board.GetFootprints():\n"
        "    pos = fp.GetPosition()\n"
        "    fps.append({'ref': fp.GetReference(), 'value': fp.GetValue(), "
        "'footprint': str(fp.GetFPID().GetLibItemName()), "
        "'x_mm': pcbnew.ToMM(pos.x), 'y_mm': pcbnew.ToMM(pos.y), 'layer': board.GetLayerName(fp.GetLayer())})\n"
        "result = {'footprints': fps, 'nets': board.GetNetCount(), "
        "'tracks': len([t for t in board.GetTracks() if t.Type() == pcbnew.PCB_TRACE_T]), "
        "'vias': len([t for t in board.GetTracks() if t.Type() == pcbnew.PCB_VIA_T])}\n"
    )
    return kicad_board_run(board, code, save=False)


if __name__ == "__main__":
    mcp.run()
