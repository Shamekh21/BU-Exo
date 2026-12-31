"""
BU-Exo link: connects the control page (Digital twin > CoppeliaSim) to CoppeliaSim on this laptop.
Started by OPEN_WITH_WEBSITE.bat. Needs: pip install aiohttp coppeliasim-zmqremoteapi-client
The page talks to ws://localhost:8050/ws : {"cmd":"cop_start","speed":"full|slow|natural"}, {"cmd":"cop_fault"}, {"cmd":"cop_stop"}
"""
import os, sys, json, glob, asyncio, threading, socket, subprocess, time
from aiohttp import web

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("BUEXO_PORT", "8050"))
sys.path.insert(0, os.path.dirname(HERE))             # coppelia_machine.py is one folder up

clients = set()
loop = None
state = {"cop_stop": None, "cop_fault": {}, "cop_run": None}


def broadcast(msg):
    """thread-safe send to every browser"""
    data = json.dumps(msg)
    async def _send():
        for ws in list(clients):
            try: await ws.send_str(data)
            except Exception: clients.discard(ws)
    if loop: asyncio.run_coroutine_threadsafe(_send(), loop)


def log(msg):
    print(f"[CoppeliaSim] {msg}", flush=True); broadcast({"type": "log", "src": "cop", "msg": msg})


def cop_ready():
    try: socket.create_connection(("127.0.0.1", 23000), 1.5).close(); return True
    except OSError: return False


def cop_open():
    """find CoppeliaSim on this laptop, open it and wait until it answers"""
    for base in (os.environ.get("ProgramFiles", r"C:\Program Files"), os.environ.get("ProgramFiles(x86)", ""), os.environ.get("LOCALAPPDATA", "")):
        for exe in sorted(glob.glob(os.path.join(base, "Coppelia*", "**", "coppeliaSim.exe"), recursive=True)) if base else []:
            log("Opening CoppeliaSim. This takes up to a minute."); subprocess.Popen([exe], cwd=os.path.dirname(exe))
            for _ in range(75):
                if cop_ready(): time.sleep(2); return True
                time.sleep(1)
            log("CoppeliaSim opened but did not answer. Close any welcome window in it."); return False
    return False


def cop_thread(speed="full"):
    try:
        if not cop_ready() and not cop_open():
            log("Open CoppeliaSim yourself (any empty scene), then press Start again."); return
        log("Connecting to CoppeliaSim.")
        import coppelia_machine as cm
        stop = threading.Event(); state["cop_stop"] = stop; state["cop_fault"] = {}
        cm.run(0, on_frame=lambda f: broadcast({"type": "cop", **f}), log=log, stop=stop, fault=state["cop_fault"], speed=speed)
    except ModuleNotFoundError as e:
        log(f"missing package: {e.name}. Close this window and run OPEN_WITH_WEBSITE.bat again")
    except Exception as e:
        log(f"CoppeliaSim error: {e.__class__.__name__}: {e}. Is CoppeliaSim open?")


async def ws_handler(request):
    ws = web.WebSocketResponse(heartbeat=20); await ws.prepare(request); clients.add(ws)
    async for msg in ws:
        try: m = json.loads(msg.data)
        except Exception: continue
        c = m.get("cmd")
        if c == "cop_start":
            if state["cop_stop"]: state["cop_stop"].set()
            while state["cop_run"] and state["cop_run"].is_alive(): await asyncio.sleep(0.1)      # never two machines at once
            state["cop_run"] = threading.Thread(target=cop_thread, args=(m.get("speed", "full"),), daemon=True); state["cop_run"].start()
        elif c == "cop_stop":
            if state["cop_stop"]: state["cop_stop"].set(); log("stopping")
        elif c == "cop_fault":
            state["cop_fault"]["freeze"] = True
    clients.discard(ws)
    return ws


async def index(request): return web.Response(text="The BU-Exo CoppeliaSim link is running. Use the control page in 4_Website.")


async def main():
    global loop
    loop = asyncio.get_running_loop()
    app = web.Application(); app.add_routes([web.get("/", index), web.get("/ws", ws_handler)])
    runner = web.AppRunner(app); await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", PORT).start()          # only this laptop
    print("\n  The CoppeliaSim link is running. Keep this window open.\n  On the page: Digital twin > CoppeliaSim > Start.\n", flush=True)
    await asyncio.Event().wait()


if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: pass
