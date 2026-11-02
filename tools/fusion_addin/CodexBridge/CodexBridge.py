# -*- coding: utf-8 -*-
"""
CodexBridge - a local-only Fusion 360 add-in.

Listens on 127.0.0.1:8765 and executes Python code in Fusion's main thread.
Protocol: one JSON object per line.
  {"cmd":"ping"}
  {"cmd":"exec","code":"...python source...","timeout":30}
  {"cmd":"exec_file","path":"/abs/path/to/script.py","timeout":120}

The executed code gets these globals:
  adsk, app, ui, design, root, print
  Set `result` to any JSON-serializable value to return it.

Security: binds to loopback only. Do not expose this port to the network.
"""

import os


def _bootstrap_log(message):
    try:
        with open("/tmp/codex_fusion_bridge_bootstrap.log", "a", encoding="utf-8") as f:
            f.write(message.rstrip() + "\n")
    except Exception:
        pass


_bootstrap_log("CodexBridge: module import start")

import contextlib
import io
import json
import socketserver
import threading
import traceback
import uuid

try:
    import adsk.core
    import adsk.fusion
    _bootstrap_log("CodexBridge: adsk import OK")
except Exception:
    _bootstrap_log("CodexBridge: adsk import FAILED\n" + traceback.format_exc())
    raise

EVENT_ID = "CodexBridge_Execute_v1"
PORT = int(os.environ.get("CODEX_FUSION_PORT", "8765"))
LOG_PATH = "/tmp/codex_fusion_bridge.log"

_APP = None
_UI = None
_EVENT = None
_HANDLER = None
_SERVER = None
_SERVER_THREAD = None
_LOCK = threading.Lock()
_REQUESTS = {}
_EVENTS = {}
_RESPONSES = {}


def _log(message):
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as f:
            f.write(str(message).rstrip() + "\n")
    except Exception:
        pass


def _safe_json(value):
    try:
        json.dumps(value)
        return value
    except Exception:
        return repr(value)


def _build_env():
    design = None
    root = None
    try:
        product = _APP.activeProduct if _APP else None
        if product and product.objectType == adsk.fusion.Design.classType():
            design = product
            root = design.rootComponent
    except Exception:
        pass
    return {
        "__name__": "__main__",
        "adsk": adsk,
        "app": _APP,
        "ui": _UI,
        "design": design,
        "root": root,
        "print": print,
    }


def _execute(req):
    try:
        code = req.get("code", "")
        path = req.get("path")
        if path:
            with open(path, "r", encoding="utf-8") as f:
                code = f.read()
        if not code:
            return {"ok": False, "error": "empty code"}

        env = _build_env()
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            exec(compile(code, path or "<codex>", "exec"), env)
        text = out.getvalue()
        if len(text) > 200000:
            text = text[-200000:]
        return {
            "ok": True,
            "stdout": text,
            "result": _safe_json(env.get("result")),
        }
    except Exception:
        return {"ok": False, "error": traceback.format_exc()}


class _ExecHandler(adsk.core.CustomEventHandler):
    def notify(self, args):
        req_id = args.additionalInfo
        with _LOCK:
            req = _REQUESTS.pop(req_id, None)
        if req is None:
            return
        resp = _execute(req)
        with _LOCK:
            _RESPONSES[req_id] = resp
            ev = _EVENTS.pop(req_id, None)
        if ev:
            ev.set()


class _TCPHandler(socketserver.StreamRequestHandler):
    def handle(self):
        line = self.rfile.readline(16 * 1024 * 1024)
        if not line:
            return
        try:
            req = json.loads(line.decode("utf-8"))
        except Exception as exc:
            self._reply({"ok": False, "error": "bad json: %s" % exc})
            return

        cmd = req.get("cmd", "exec")
        if cmd == "ping":
            self._reply({
                "ok": True,
                "app": _APP.version if _APP else None,
                "document": _document_name(),
                "pid": os.getpid(),
            })
            return

        if cmd not in ("exec", "exec_file"):
            self._reply({"ok": False, "error": "unknown cmd: %s" % cmd})
            return

        req_id = str(uuid.uuid4())
        timeout = float(req.get("timeout", 30))
        ev = threading.Event()
        with _LOCK:
            _REQUESTS[req_id] = req
            _EVENTS[req_id] = ev

        try:
            _APP.fireCustomEvent(EVENT_ID, req_id)
        except Exception:
            with _LOCK:
                _REQUESTS.pop(req_id, None)
                _EVENTS.pop(req_id, None)
            self._reply({"ok": False, "error": traceback.format_exc()})
            return

        if not ev.wait(timeout):
            with _LOCK:
                _REQUESTS.pop(req_id, None)
                _EVENTS.pop(req_id, None)
                _RESPONSES.pop(req_id, None)
            self._reply({"ok": False, "error": "timeout waiting for Fusion main thread"})
            return

        with _LOCK:
            resp = _RESPONSES.pop(req_id, None)
        self._reply(resp or {"ok": False, "error": "no response"})

    def _reply(self, obj):
        try:
            self.wfile.write((json.dumps(obj, ensure_ascii=False) + "\n").encode("utf-8"))
        except Exception:
            pass


def _document_name():
    try:
        doc = _APP.activeDocument
        return doc.name if doc else None
    except Exception:
        return None


class _TCPServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def run(context):
    global _APP, _UI, _EVENT, _HANDLER, _SERVER, _SERVER_THREAD
    _bootstrap_log("CodexBridge: run() called")
    _APP = adsk.core.Application.get()
    _UI = _APP.userInterface
    _log("starting CodexBridge on 127.0.0.1:%d" % PORT)

    try:
        _EVENT = _APP.registerCustomEvent(EVENT_ID)
        _HANDLER = _ExecHandler()
        _EVENT.add(_HANDLER)
        _bootstrap_log("CodexBridge: custom event registered")
    except Exception:
        _bootstrap_log("CodexBridge: custom event setup FAILED\n" + traceback.format_exc())
        _log("custom event setup failed:\n" + traceback.format_exc())
        raise

    try:
        _SERVER = _TCPServer(("127.0.0.1", PORT), _TCPHandler)
        _SERVER_THREAD = threading.Thread(target=_SERVER.serve_forever, daemon=True)
        _SERVER_THREAD.start()
        _bootstrap_log("CodexBridge: TCP server started")
        _log("listening on 127.0.0.1:%d" % PORT)
    except Exception:
        _bootstrap_log("CodexBridge: TCP server FAILED\n" + traceback.format_exc())
        _log("TCP server failed:\n" + traceback.format_exc())
        raise


def stop(context):
    global _SERVER, _SERVER_THREAD, _EVENT, _HANDLER
    _log("stopping CodexBridge")
    try:
        if _SERVER:
            _SERVER.shutdown()
            _SERVER.server_close()
    except Exception:
        _log(traceback.format_exc())
    _SERVER = None
    _SERVER_THREAD = None
    try:
        if _EVENT and _HANDLER:
            _EVENT.remove(_HANDLER)
        if _APP:
            _APP.unregisterCustomEvent(EVENT_ID)
    except Exception:
        _log(traceback.format_exc())
    _EVENT = None
    _HANDLER = None
