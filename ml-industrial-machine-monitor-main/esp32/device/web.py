# Tiny async HTTP server for the dashboard.
#   GET  /                    dashboard page (www/index.html)
#   GET  /api/data?since=N    latest values, ML output, chart samples after seq N
#   GET  /api/history         same as /api/data?since=0 (full 30 s history)
#   POST /api/halt            send $CMD,HALT
#   POST /api/resume          send $CMD,RESUME
#   POST /api/autostop?on=1   auto-stop on (on=0 off)
#   POST /api/mode?m=manual|auto   manual sliders or random automate mode
#   POST /api/move?a=b,s,e,wp,wr,c joint targets in degrees (manual mode)
import gc
import json

import config
from compat import asyncio, log, ticks_ms, ticks_diff
from state import STATE, STATE_NAMES


# A client that vanishes mid-request (phone leaves the Wi-Fi) would otherwise
# keep its socket open forever. The ESP32 has only ~10 sockets, so a few of
# those made the server unreachable. Every read/write now times out.
IO_TIMEOUT_S = 3


async def _drain(writer):
    await asyncio.wait_for(writer.drain(), IO_TIMEOUT_S)


def _query(qs):
    out = {}
    for part in qs.split("&"):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v
    return out


def _r(x, n=3):
    return None if x is None else round(x, n)


def build_data(app, since):
    st = STATE
    s = st.sample
    ml = st.ml
    now = ticks_ms()
    age = None if st.last_rx is None else ticks_diff(now, st.last_rx)
    data = {
        "seq": st.seq,
        "link": st.link_ok(),
        "age_ms": age,
        "bad_lines": app.link.bad,
        "sim": config.SIMULATE,
        "sample": None,
        "state": None,
        "ml": None,
        "autostop": st.autostop,
        "mode": st.mode,
        "cmd": st.cmd,
        "slider_ranges": config.SLIDER_RANGES,
        "home": config.HOME_POSE,
        "fixed_limit": config.FIXED_LIMIT_A,
        "model": app.detector.model_name(),
        "trained": app.detector.model is not None,
        "recent": st.history.since(since, 150 if since == 0 else 60),
        "events": [[ticks_diff(now, t) // 1000, txt] for t, txt in st.events],
    }
    if s is not None:
        data["sample"] = {
            "amps": _r(s["amps"]), "vib": _r(s["vib"]), "temp": s["temp"],
            "humid": s["humid"], "angles": s["angles"], "estop": s["estop"],
        }
        data["state"] = STATE_NAMES.get(s["estop"], "?")
    if ml is not None:
        data["ml"] = {
            "status": ml["status"], "score": _r(ml["score"], 2),
            "expected": _r(ml["expected"]), "residual": _r(ml["residual"]),
            "baseline": ml["baseline"],
        }
    return data


async def _send(writer, status, ctype, body):
    """Send a reply in 1 KB pieces. The JSON is never copied as a whole (the
    old code made two more full copies), so a fragmented heap after hours of
    running cannot make a big allocation fail. HTTP/1.0 + Connection: close:
    the browser reads until the socket closes, so no Content-Length needed."""
    writer.write((("HTTP/1.0 %s\r\nContent-Type: %s\r\n"
                   "Cache-Control: no-store\r\nConnection: close\r\n\r\n")
                  % (status, ctype)).encode())
    await _drain(writer)
    for i in range(0, len(body), 1024):
        piece = body[i:i + 1024]
        writer.write(piece.encode() if isinstance(piece, str) else piece)
        await _drain(writer)


async def _send_file(writer, path, ctype):
    try:
        f = open(path, "rb")
    except OSError:
        await _send(writer, "404 Not Found", "text/plain", "missing " + path)
        return
    writer.write((("HTTP/1.0 200 OK\r\nContent-Type: %s\r\n"
                   "Connection: close\r\n\r\n") % ctype).encode())
    try:
        while True:
            chunk = f.read(1024)
            if not chunk:
                break
            writer.write(chunk)
            await _drain(writer)
    finally:
        f.close()


def make_handler(app):
    async def handle(reader, writer):
        gc.collect()
        try:
            req = await asyncio.wait_for(reader.readline(), IO_TIMEOUT_S)
            if not req:
                return
            try:
                method, target, _ = req.decode().split(" ", 2)
            except ValueError:
                return
            while True:                       # skip headers
                h = await asyncio.wait_for(reader.readline(), IO_TIMEOUT_S)
                if not h or h in (b"\r\n", b"\n"):
                    break
            if "?" in target:
                path, qs = target.split("?", 1)
            else:
                path, qs = target, ""
            q = _query(qs)

            if path in ("/", "/index.html"):
                await _send_file(writer, "www/index.html", "text/html")
            elif path == "/api/data":
                try:
                    since = int(q.get("since", "0"))
                except ValueError:
                    since = 0
                await _send(writer, "200 OK", "application/json",
                            json.dumps(build_data(app, since)))
            elif path == "/api/history":
                await _send(writer, "200 OK", "application/json",
                            json.dumps(build_data(app, 0)))
            elif method != "POST" and path.startswith("/api/"):
                await _send(writer, "405 Method Not Allowed", "text/plain", "use POST")
            elif path == "/api/halt":
                app.link.send_halt()
                STATE.event("STOP pressed on dashboard")
                await _send(writer, "200 OK", "application/json", '{"ok":true}')
            elif path == "/api/resume":
                app.link.send_resume()
                STATE.autostop_fired = False
                STATE.event("RESUME pressed on dashboard")
                await _send(writer, "200 OK", "application/json", '{"ok":true}')
            elif path == "/api/mode":
                m = q.get("m", "manual")
                if m not in ("manual", "auto"):
                    m = "manual"
                if m != STATE.mode:
                    STATE.mode = m
                    STATE.event("Mode: " + ("AUTOMATE (random moves)" if m == "auto" else "MANUAL"))
                await _send(writer, "200 OK", "application/json",
                            json.dumps({"mode": STATE.mode}))
            elif path == "/api/move":
                try:
                    a = [float(v) for v in q.get("a", "").split(",")]
                except ValueError:
                    a = []
                if len(a) != 6:
                    await _send(writer, "400 Bad Request", "text/plain", "need a=6 angles")
                elif STATE.mode != "manual":
                    await _send(writer, "409 Conflict", "text/plain", "switch to manual first")
                else:
                    app.move(a)
                    await _send(writer, "200 OK", "application/json", '{"ok":true}')
            elif path == "/api/autostop":
                STATE.autostop = q.get("on", "0") == "1"
                STATE.event("Auto-stop " + ("ON" if STATE.autostop else "OFF"))
                await _send(writer, "200 OK", "application/json",
                            json.dumps({"autostop": STATE.autostop}))
            elif path == "/crash.log":
                await _send_file(writer, "crash.log", "text/plain")
            elif path.startswith("/api/") or path == "/favicon.ico":
                await _send(writer, "404 Not Found", "text/plain", "not found")
            else:
                # Phone "is there internet?" checks (/generate_204,
                # /hotspot-detect.html, ...) and any other page: send the
                # phone to the dashboard. This makes it pop up by itself.
                writer.write(b"HTTP/1.0 302 Found\r\nLocation: http://192.168.4.1/\r\n"
                             b"Content-Length: 0\r\nConnection: close\r\n\r\n")
                await _drain(writer)
        except asyncio.TimeoutError:
            pass                              # dead client: just close it
        except Exception as e:
            log("http error:", e)
        finally:
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass
            gc.collect()
    return handle


async def serve(app):
    server = await asyncio.start_server(make_handler(app), "0.0.0.0", config.HTTP_PORT)
    log("HTTP server on port", config.HTTP_PORT)
    return server


async def dns_server(ip):
    """Tiny captive-portal DNS: every name resolves to the ESP32, so phones
    open the dashboard by themselves and keep the no-internet Wi-Fi."""
    import socket
    ipb = bytes(int(x) for x in ip.split("."))
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", 53))
    s.setblocking(False)
    log("DNS captive portal on port 53")
    try:
        while True:
            try:
                data, addr = s.recvfrom(512)
            except OSError:
                await asyncio.sleep(0.05)
                continue
            if len(data) < 17:
                continue
            i = 12
            while i < len(data) and data[i] != 0:
                i += data[i] + 1
            if i + 5 > len(data):
                continue
            q = data[12:i + 5]
            is_a = data[i + 1:i + 5] == b"\x00\x01\x00\x01"
            resp = (data[:2] + b"\x81\x80" + data[4:6]
                    + (b"\x00\x01" if is_a else b"\x00\x00") + b"\x00\x00\x00\x00" + q)
            if is_a:
                resp += b"\xc0\x0c\x00\x01\x00\x01\x00\x00\x00\x3c\x00\x04" + ipb
            try:
                s.sendto(resp, addr)
            except OSError:
                pass
    finally:
        s.close()
