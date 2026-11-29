"""Fusion 360 add-in: local bridge for the MCP server (fusion_server.py).

Listens on 127.0.0.1 only. Each request is one JSON line:
    {"token": "...", "op": "<name>", "args": {...}}
and gets one JSON line back: {"ok": true, "result": ...} or {"ok": false, "error": "..."}.

Fusion API calls must run on Fusion's main thread, so requests are handed over
through a custom event and executed in its handler.
"""

import adsk.core
import adsk.fusion
import json
import os
import queue
import secrets
import socket
import threading
import traceback

HOST = "127.0.0.1"
PORT = 47831
EVENT_ID = "FusionMCPBridgeRun"
CONFIG_DIR = os.path.join(os.environ.get("APPDATA", os.path.expanduser("~")), "FusionMCPBridge")
TOKEN_PATH = os.path.join(CONFIG_DIR, "token.txt")

_app = None
_token = None
_event = None
_handler = None
_thread = None
_stop = threading.Event()
_jobs = queue.Queue()


def _load_token():
    os.makedirs(CONFIG_DIR, exist_ok=True)
    if not os.path.exists(TOKEN_PATH):
        with open(TOKEN_PATH, "w") as f:
            f.write(secrets.token_hex(32))
    with open(TOKEN_PATH) as f:
        return f.read().strip()


def _design():
    product = _app.activeProduct
    if not isinstance(product, adsk.fusion.Design):
        raise RuntimeError("Active document is not a Fusion design")
    return product


# ---------------- operations (run on Fusion's main thread) ----------------

def op_ping(args):
    doc = _app.activeDocument
    return {"fusion_version": _app.version, "document": doc.name if doc else None}


def op_list_bodies(args):
    out = []
    for comp in _design().allComponents:
        for body in comp.bRepBodies:
            entry = {"component": comp.name, "body": body.name, "isSolid": body.isSolid}
            try:
                entry["volume_cm3"] = round(body.volume, 6)
            except Exception:
                pass
            out.append(entry)
    return out


def op_list_parameters(args):
    return [
        {"name": p.name, "expression": p.expression, "value": p.value, "unit": p.unit}
        for p in _design().userParameters
    ]


def op_set_parameter(args):
    name = args["name"]
    param = _design().userParameters.itemByName(name)
    if param is None:
        raise ValueError("No user parameter named %r" % name)
    param.expression = str(args["expression"])
    return {"name": name, "expression": param.expression, "value": param.value}


def op_export(args):
    """args: format ('step' | 'stl' | 'f3d'), path (absolute file path)."""
    design = _design()
    mgr = design.exportManager
    fmt = args["format"].lower()
    path = args["path"]
    root = design.rootComponent
    if fmt == "step":
        opts = mgr.createSTEPExportOptions(path, root)
    elif fmt == "stl":
        opts = mgr.createSTLExportOptions(root, path)
    elif fmt == "f3d":
        opts = mgr.createFusionArchiveExportOptions(path, root)
    else:
        raise ValueError("Unsupported format: %s" % fmt)
    ok = mgr.execute(opts)
    return {"ok": bool(ok), "path": path}


def op_save_document(args):
    doc = _app.activeDocument
    doc.save(args.get("comment", "Saved by MCP bridge"))
    return {"saved": doc.name}


def op_run_script(args):
    """Run Python code inside Fusion. Set `result` in the code to return a value."""
    namespace = {
        "adsk": adsk,
        "app": _app,
        "ui": _app.userInterface,
        "design": _design(),
        "result": None,
    }
    exec(args["code"], namespace)
    return str(namespace.get("result"))


OPS = {
    "ping": op_ping,
    "list_bodies": op_list_bodies,
    "list_parameters": op_list_parameters,
    "set_parameter": op_set_parameter,
    "export": op_export,
    "save_document": op_save_document,
    "run_script": op_run_script,
}


# ---------------- main-thread dispatch ----------------

class _RunHandler(adsk.core.CustomEventHandler):
    def notify(self, event_args):
        while True:
            try:
                op, args, box, done = _jobs.get_nowait()
            except queue.Empty:
                break
            try:
                fn = OPS.get(op)
                if fn is None:
                    raise ValueError("Unknown op: %s" % op)
                box["ok"] = True
                box["result"] = fn(args)
            except Exception as e:
                box["ok"] = False
                box["error"] = str(e)
                box["trace"] = traceback.format_exc()
            finally:
                done.set()


# ---------------- socket server (background thread) ----------------

def _handle(conn):
    try:
        conn.settimeout(30)
        data = b""
        while not data.endswith(b"\n"):
            chunk = conn.recv(65536)
            if not chunk:
                break
            data += chunk
            if len(data) > 10_000_000:
                break
        req = json.loads(data.decode("utf-8") or "{}")
        if not secrets.compare_digest(str(req.get("token", "")), _token):
            reply = {"ok": False, "error": "unauthorized"}
        else:
            box = {}
            done = threading.Event()
            _jobs.put((req.get("op"), req.get("args") or {}, box, done))
            _app.fireCustomEvent(EVENT_ID, "")
            if done.wait(120):
                reply = box
            else:
                reply = {"ok": False, "error": "timed out waiting for Fusion main thread"}
    except Exception as e:
        reply = {"ok": False, "error": str(e)}
    try:
        conn.sendall((json.dumps(reply, default=str) + "\n").encode("utf-8"))
    finally:
        conn.close()


def _serve():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((HOST, PORT))
    srv.listen(5)
    srv.settimeout(1.0)
    while not _stop.is_set():
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        threading.Thread(target=_handle, args=(conn,), daemon=True).start()
    srv.close()


# ---------------- add-in lifecycle ----------------

def run(context):
    global _app, _token, _event, _handler, _thread
    try:
        _app = adsk.core.Application.get()
        _token = _load_token()
        _stop.clear()
        _event = _app.registerCustomEvent(EVENT_ID)
        _handler = _RunHandler()
        _event.add(_handler)
        _thread = threading.Thread(target=_serve, daemon=True)
        _thread.start()
        _app.log("FusionMCPBridge listening on %s:%d" % (HOST, PORT))
    except Exception:
        ui = _app.userInterface if _app else None
        if ui:
            ui.messageBox("FusionMCPBridge failed to start:\n" + traceback.format_exc())


def stop(context):
    _stop.set()
    try:
        if _event and _handler:
            _event.remove(_handler)
        if _app:
            _app.unregisterCustomEvent(EVENT_ID)
    except Exception:
        pass
