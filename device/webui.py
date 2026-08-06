# webui.py -- on-board web interface for the OpenMV AE3 wrist camera
#
# A small HTTP server running on the camera itself. Open http://<camera-ip>/
# from anything on the same Wi-Fi -- a laptop, or a phone while you are
# physically aiming the wrist.
#
#   GET  /                 the page
#   GET  /stream.mjpg      MJPEG video (browser-native, no JavaScript involved)
#   GET  /snapshot.jpg     one JPEG frame
#   GET  /api/status       JSON: depth array, IMU, stats, tags, config
#   POST /api/control      JSON, same semantics as the TCP control channel
#
# Deliberately independent of the ROS stream: the page works with no recorder
# connected, and attaching or detaching a recorder does not disturb it. The
# preview JPEG is produced by video_task in streamer.py and only while a browser
# is actually watching.
#
# There is no authentication. Anyone who can reach the camera's IP can change
# stream settings. Set WEBUI_ALLOW_CONTROL = False in config.py to make the page
# read-only on a shared network.

import asyncio
import gc
import json
import time

import streamer

BOUNDARY = "omvframe"


def log(*args):
    print("[web]", *args)


# ---------------------------------------------------------------------------
# The page. Kept in one string so there is no filesystem read per request and
# no second file to keep in sync on /flash.
# ---------------------------------------------------------------------------
PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AE3 __CAM__ camera</title>
<style>
:root{color-scheme:dark;--page:#0d0d0d;--surf:#1a1a19;--ink:#fff;--ink2:#c3c2b7;
--muted:#898781;--grid:#2c2c2a;--axis:#383835;--bd:rgba(255,255,255,.1);
--s1:#3987e5;--s2:#d95926;--s3:#199e70;--warn:#fab219;--good:#0ca30c;
--f:system-ui,-apple-system,"Segoe UI",sans-serif}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);
font-family:var(--f);font-size:14px;padding:14px}
h1{font-size:17px;margin:0 0 3px}h2{font-size:11px;color:var(--ink2);margin:0 0 9px;
text-transform:uppercase;letter-spacing:.07em;font-weight:600}
.sub{color:var(--muted);font-size:12px;margin-bottom:12px}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(96px,1fr));gap:8px;
margin-bottom:12px}
.t{background:var(--surf);border:1px solid var(--bd);border-radius:9px;padding:8px 10px}
.t .k{font-size:10px;color:var(--muted);text-transform:uppercase;letter-spacing:.06em}
.t .v{font-size:19px;font-weight:600;letter-spacing:-.02em}
.t .u{font-size:11px;color:var(--muted);font-weight:400}
.ctl{display:flex;flex-wrap:wrap;gap:7px 13px;align-items:center;background:var(--surf);
border:1px solid var(--bd);border-radius:9px;padding:10px 12px;margin-bottom:12px}
.ctl label{display:inline-flex;align-items:center;gap:5px;font-size:13px;
color:var(--ink2);cursor:pointer;min-height:24px}
.ctl input[type=checkbox]{width:15px;height:15px;accent-color:var(--s1)}
.ctl select,.ctl input[type=number]{background:var(--page);color:var(--ink);
border:1px solid var(--axis);border-radius:5px;padding:3px 6px;font:inherit;font-size:13px}
.ctl .g{display:inline-flex;align-items:center;gap:5px}
.ctl .g>span{font-size:12px;color:var(--muted)}
.ctl .sep{width:1px;height:20px;background:var(--axis)}
button{background:var(--page);color:var(--ink2);border:1px solid var(--axis);
border-radius:5px;padding:5px 11px;font:inherit;font-size:13px;cursor:pointer;min-height:26px}
button:hover{border-color:var(--s1);color:var(--ink)}
.wrap{display:grid;gap:12px;grid-template-columns:2fr 1fr}
@media(max-width:820px){.wrap{grid-template-columns:1fr}}
.card{background:var(--surf);border:1px solid var(--bd);border-radius:11px;padding:12px}
#vid{width:100%;height:auto;display:block;border-radius:7px;background:#000;
border:1px solid var(--axis)}
#dg{display:grid;grid-template-columns:repeat(8,1fr);gap:2px;aspect-ratio:1;width:100%}
#dg div{display:flex;align-items:center;justify-content:center;border-radius:3px;
font-size:10px;font-variant-numeric:tabular-nums}
.ramp{display:flex;align-items:center;gap:8px;margin-top:10px}
.ramp .b{height:8px;flex:1;border-radius:99px;
background:linear-gradient(90deg,#0d366b,#256abf,#3987e5,#86b6ef,#cde2fb)}
.ramp span{font-size:10px;color:var(--muted);font-variant-numeric:tabular-nums}
table{width:100%;border-collapse:collapse;font-size:12px}
td,th{padding:3px 6px;border-bottom:1px solid var(--grid);text-align:right;
font-variant-numeric:tabular-nums}
th{color:var(--muted);font-weight:500;font-size:10px;text-transform:uppercase;
letter-spacing:.06em}
td:first-child,th:first-child{text-align:left;font-variant-numeric:normal}
tbody tr:last-child td{border-bottom:none}
.note{font-size:11.5px;color:var(--muted);margin:9px 0 0}
#msg{font-size:12px;color:var(--muted);min-height:16px;margin-top:8px}
</style></head><body>

<h1>OpenMV AE3 &mdash; __CAM__ wrist camera</h1>
<div class="sub">__ROBOT__ &middot; on-board interface &middot;
<span id="rec">-</span></div>

<div class="tiles">
<div class="t"><div class="k">Capture</div><div class="v"><span id="fps">-</span>
<span class="u">fps</span></div></div>
<div class="t"><div class="k">Link</div><div class="v"><span id="mbit">-</span>
<span class="u">Mbit/s</span></div></div>
<div class="t"><div class="k">Late</div><div class="v" id="late">-</div></div>
<div class="t"><div class="k">Depth min</div><div class="v"><span id="dmin">-</span>
<span class="u">mm</span></div></div>
<div class="t"><div class="k">Mic</div><div class="v"><span id="rms">-</span>
<span class="u">dBFS</span></div></div>
<div class="t"><div class="k">Tags</div><div class="v" id="ntags">-</div></div>
<div class="t"><div class="k">Free RAM</div><div class="v"><span id="mem">-</span>
<span class="u">KB</span></div></div>
<div class="t"><div class="k">Uptime</div><div class="v" id="up">-</div></div>
</div>

<div class="ctl" id="ctl">
<label><input type="checkbox" id="c_image"> Image</label>
<label><input type="checkbox" id="c_overlay"> Overlay</label>
<label><input type="checkbox" id="c_depth"> Depth</label>
<label><input type="checkbox" id="c_imu"> IMU</label>
<label><input type="checkbox" id="c_audio"> Mic</label>
<label><input type="checkbox" id="c_tags"> AprilTags</label>
<span class="sep"></span>
<span class="g"><span>Encoding</span><select id="c_enc">
<option value="raw">raw</option><option value="jpeg">jpeg</option></select></span>
<span class="g"><span>JPEG q</span><input type="number" id="c_q" min="10" max="95"
step="5" style="width:58px"></span>
<span class="g"><span>Family</span><select id="c_fam">
<option>TAG36H11</option><option>TAG25H9</option><option>TAG16H5</option>
<option>TAGSTANDARD41H12</option><option>TAGSTANDARD52H13</option>
<option>TAG36H10</option><option>TAGCIRCLE21H7</option></select></span>
<span class="g"><span>Alpha</span><input type="number" id="c_alpha" min="0" max="255"
step="16" style="width:58px"></span>
<button id="apply">Apply</button>
<button id="reload">Reload preview</button>
</div>

<div class="wrap">
<section class="card">
<h2>Live preview</h2>
<img id="vid" alt="camera preview">
<p class="note">MJPEG at __PVW__&times;__PVH__, up to __PVFPS__ fps, quality
__PVQ__. This is a downscaled JPEG for aiming and focus &mdash; the full-resolution
stream goes to the recorder untouched. The depth grid and tag quads shown here
are drawn on-camera. Encoding only happens while this page is open.</p>
</section>

<section class="card">
<h2>ToF depth &mdash; 8&times;8, mm</h2>
<div id="dg"></div>
<div class="ramp"><span id="rn">0</span><span class="b"></span><span id="rf">4000</span></div>
<p class="note">Near reads dark, far recedes. Every cell shows its millimetre
value, so nothing here depends on colour alone. &ndash; means no return.</p>

<h2 style="margin-top:16px">IMU &mdash; LSM6DSM</h2>
<table><thead><tr><th>Axis</th><th>Accel</th><th>Gyro</th></tr></thead>
<tbody id="imu">
<tr><td>X</td><td>-</td><td>-</td></tr>
<tr><td>Y</td><td>-</td><td>-</td></tr>
<tr><td>Z</td><td>-</td><td>-</td></tr>
</tbody></table>
<p class="note" id="imuunit">m/s&sup2; and rad/s</p>
<div id="msg"></div>
</section>
</div>

<script>
var RAMP=["#0d366b","#104281","#184f95","#1c5cab","#256abf","#2a78d6","#3987e5",
"#5598e7","#6da7ec","#86b6ef","#9ec5f4","#b7d3f6","#cde2fb"];
var SMIN=0,SMAX=4000,CANCTL=__CANCTL__;
var g=document.getElementById("dg"),cells=[];
for(var i=0;i<64;i++){var d=document.createElement("div");g.appendChild(d);cells.push(d);}
function col(mm){if(!(mm>0))return"#1a1a19";
var t=Math.min(1,Math.max(0,(mm-SMIN)/Math.max(1,SMAX-SMIN)));
return RAMP[Math.round(t*(RAMP.length-1))];}
function id(x){return document.getElementById(x);}

function startStream(){
  // Cache-bust so a reconnect does not resume the old multipart response.
  id("vid").src="/stream.mjpg?"+Date.now();
}
startStream();
id("reload").onclick=startStream;

var first=true;
function poll(){
  fetch("/api/status",{cache:"no-store"}).then(function(r){return r.json();})
  .then(function(s){
    id("fps").textContent=(s.fps||0).toFixed(1);
    id("fps").style.color=(s.target_fps&&s.fps<s.target_fps*0.6)?"var(--warn)":"";
    id("mbit").textContent=(s.mbit_s||0).toFixed(2);
    id("late").textContent=s.frames_late;
    id("mem").textContent=Math.round((s.mem_free||0)/1024);
    id("up").textContent=s.uptime_s+"s";
    id("ntags").textContent=s.tags?s.tags.length:0;
    id("rec").innerHTML=s.recorder
      ?'<span style="color:var(--good)">recorder connected</span>'
      :'<span style="color:var(--muted)">no recorder connected</span>';
    id("rms").textContent=s.audio_rms>0
      ?(20*Math.log10(s.audio_rms/32768)).toFixed(1):"-";
    if(s.scale_mm){SMIN=s.scale_mm[0];SMAX=s.scale_mm[1];
      id("rn").textContent=SMIN;id("rf").textContent=SMAX;}
    if(s.depth){
      id("dmin").textContent=s.depth_min>0?Math.round(s.depth_min):"-";
      for(var i=0;i<cells.length&&i<s.depth.length;i++){
        var mm=s.depth[i];cells[i].style.background=col(mm);
        cells[i].textContent=mm>0?Math.round(mm):"-";
        cells[i].style.color=!(mm>0)?"var(--muted)"
          :(mm<SMAX*0.45?"#fff":"#0b0b0b");
      }
    }
    if(s.imu){var r=id("imu").rows;
      for(var k=0;k<3;k++){r[k].cells[1].textContent=s.imu[k].toFixed(3);
        r[k].cells[2].textContent=s.imu[k+3].toFixed(3);}
      id("imuunit").textContent=s.imu_units;}
    if(first&&s.config){first=false;applyCfg(s.config);}
  }).catch(function(){}).then(function(){setTimeout(poll,250);});
}
function applyCfg(c){
  var m={SEND_IMAGE:"c_image",SEND_OVERLAY:"c_overlay",SEND_DEPTH:"c_depth",
    SEND_IMU:"c_imu",SEND_AUDIO:"c_audio",SEND_TAGS:"c_tags"};
  for(var k in m){if(k in c)id(m[k]).checked=!!c[k];}
  if(c.IMAGE_ENCODING)id("c_enc").value=c.IMAGE_ENCODING;
  if(c.JPEG_QUALITY)id("c_q").value=c.JPEG_QUALITY;
  if(c.OVERLAY_ALPHA!=null)id("c_alpha").value=c.OVERLAY_ALPHA;
  if(c.APRILTAG_FAMILIES&&c.APRILTAG_FAMILIES.length)
    id("c_fam").value=c.APRILTAG_FAMILIES[0];
}
if(!CANCTL){
  var inputs=document.querySelectorAll("#ctl input,#ctl select,#apply");
  for(var i=0;i<inputs.length;i++)inputs[i].disabled=true;
  id("msg").textContent="Controls are disabled (WEBUI_ALLOW_CONTROL is False).";
}
id("apply").onclick=function(){
  var body={cmd:"set",
    send_image:id("c_image").checked,send_overlay:id("c_overlay").checked,
    send_depth:id("c_depth").checked,send_imu:id("c_imu").checked,
    send_audio:id("c_audio").checked,send_tags:id("c_tags").checked,
    image_encoding:id("c_enc").value,jpeg_quality:Number(id("c_q").value),
    overlay_alpha:Number(id("c_alpha").value),
    apriltag_families:[id("c_fam").value]};
  fetch("/api/control",{method:"POST",body:JSON.stringify(body)})
    .then(function(r){return r.json();})
    .then(function(r){id("msg").textContent=r.ok?"Applied.":
      ("Rejected: "+JSON.stringify(r.rejected||r.error));})
    .catch(function(e){id("msg").textContent="Failed: "+e;});
};
poll();
</script></body></html>"""


def render_page(cfg):
    return (PAGE
            .replace("__CAM__", cfg.CAMERA_ID)
            .replace("__ROBOT__", cfg.ROBOT_ID)
            .replace("__PVW__", str(cfg.WEBUI_WIDTH))
            .replace("__PVH__", str(cfg.WEBUI_HEIGHT))
            .replace("__PVFPS__", str(cfg.WEBUI_MAX_FPS))
            .replace("__PVQ__", str(cfg.WEBUI_QUALITY))
            .replace("__CANCTL__",
                     "true" if cfg.WEBUI_ALLOW_CONTROL else "false")
            .encode())


# ---------------------------------------------------------------------------
# Responses
# ---------------------------------------------------------------------------
async def send_headers(writer, status, ctype, length=None, extra=()):
    lines = ["HTTP/1.1 %s" % status,
             "Content-Type: %s" % ctype,
             "Cache-Control: no-store, no-cache",
             "Connection: close"]
    if length is not None:
        lines.append("Content-Length: %d" % length)
    lines.extend(extra)
    writer.write(("\r\n".join(lines) + "\r\n\r\n").encode())
    await writer.drain()


async def send_body(writer, status, ctype, body):
    await send_headers(writer, status, ctype, len(body))
    writer.write(body)
    await writer.drain()


async def send_json(writer, obj, status="200 OK"):
    await send_body(writer, status, "application/json", json.dumps(obj).encode())


# ---------------------------------------------------------------------------
# Handlers
# ---------------------------------------------------------------------------
def status_payload(st):
    cfg = st.cfg
    link = st.link
    return {
        "camera_id": cfg.CAMERA_ID,
        "robot_id": cfg.ROBOT_ID,
        "recorder": link is not None and not link.closed,
        "fps": st.fps,
        "target_fps": cfg.FRAMERATE,
        "mbit_s": st.mbit_s,
        "frames_total": st.frames,
        "frames_late": st.frames_late,
        "mem_free": gc.mem_free(),
        "uptime_s": st.uptime_s(),
        "webui_clients": st.webui_clients,
        "image": {"width": st.img_w, "height": st.img_h,
                  "encoding": st.get("IMAGE_ENCODING")},
        "depth": list(st.depth) if st.depth else None,
        "depth_min": st.depth_min,
        "depth_max": st.depth_max,
        "depth_rows": st.depth_rows,
        "depth_cols": st.depth_cols,
        "scale_mm": list(st.get("TOF_SCALE_MM")),
        "imu": list(st.imu),
        "imu_units": "m/s^2, rad/s" if cfg.IMU_SI_UNITS else "mg, mdps",
        "audio_rms": st.audio_rms,
        "audio_dropped": st.audio_dropped,
        "tags": st.tags,
        "config": st.opt,
    }


async def handle_mjpeg(st, reader, writer):
    """multipart/x-mixed-replace: the browser renders this natively, so the
    video path needs no JavaScript and no WebSocket."""
    cfg = st.cfg
    if st.pv_buf is None:
        await send_body(writer, "503 Service Unavailable", "text/plain",
                        b"preview buffer was not allocated (out of memory)")
        return
    if st.webui_clients >= cfg.WEBUI_MAX_CLIENTS:
        await send_body(writer, "503 Service Unavailable", "text/plain",
                        b"too many preview clients")
        return

    # Watch for the peer hanging up. Without this we would only notice on the
    # next failed write, which can take a couple of frames -- long enough for
    # a browser reloading a few times to exhaust WEBUI_MAX_CLIENTS.
    gone = []

    async def watch_eof():
        try:
            while True:
                if not await reader.read(1):
                    gone.append(True)
                    return
        except (OSError, AttributeError, MemoryError):
            gone.append(True)

    st.webui_clients += 1
    log("preview client attached (%d total)" % st.webui_clients)
    watcher = asyncio.create_task(watch_eof())
    try:
        await send_headers(
            writer, "200 OK",
            "multipart/x-mixed-replace; boundary=%s" % BOUNDARY)
        last_seq = -1
        idle_deadline = time.ticks_add(time.ticks_ms(), 15000)
        while not gone:
            jpg = st.preview
            if jpg is None or st.preview_seq == last_seq:
                if time.ticks_diff(time.ticks_ms(), idle_deadline) > 0:
                    log("no preview frames for 15 s, closing")
                    return
                await asyncio.sleep_ms(10)
                continue
            last_seq = st.preview_seq
            idle_deadline = time.ticks_add(time.ticks_ms(), 15000)
            writer.write(("--%s\r\nContent-Type: image/jpeg\r\n"
                          "Content-Length: %d\r\n\r\n"
                          % (BOUNDARY, len(jpg))).encode())
            writer.write(jpg)
            writer.write(b"\r\n")
            await writer.drain()
    except (OSError, AttributeError) as e:
        log("preview client gone:", e)
    finally:
        watcher.cancel()
        st.webui_clients -= 1
        log("preview client detached (%d left)" % st.webui_clients)


async def handle_snapshot(st, writer):
    # Borrow a preview slot so video_task starts encoding, then wait for one
    # frame. Without this a snapshot would return whatever is stale, or nothing.
    if st.pv_buf is None:
        await send_body(writer, "503 Service Unavailable", "text/plain",
                        b"preview buffer was not allocated")
        return
    st.webui_clients += 1
    try:
        want = st.preview_seq
        deadline = time.ticks_add(time.ticks_ms(), 3000)
        while st.preview is None or st.preview_seq == want:
            if time.ticks_diff(time.ticks_ms(), deadline) > 0:
                break
            await asyncio.sleep_ms(10)
        jpg = st.preview
    finally:
        st.webui_clients -= 1
    if jpg is None:
        await send_body(writer, "503 Service Unavailable", "text/plain",
                        b"no frame available")
        return
    await send_body(writer, "200 OK", "image/jpeg", bytes(jpg))


async def handle_control(st, writer, body):
    if not st.cfg.WEBUI_ALLOW_CONTROL:
        await send_json(writer, {"ok": False,
                                 "error": "WEBUI_ALLOW_CONTROL is False"},
                        status="403 Forbidden")
        return
    try:
        req = json.loads(body)
    except ValueError:
        await send_json(writer, {"ok": False, "error": "bad json"},
                        status="400 Bad Request")
        return
    await send_json(writer, streamer.apply_control(st, req))


# ---------------------------------------------------------------------------
# Request loop
# ---------------------------------------------------------------------------
async def handle(st, reader, writer):
    try:
        line = await reader.readline()
        if not line:
            return
        try:
            parts = line.decode().split()
            method, target = parts[0], parts[1]
        except (ValueError, IndexError, UnicodeError):
            await send_body(writer, "400 Bad Request", "text/plain", b"bad request")
            return

        length = 0
        while True:
            header = await reader.readline()
            if not header or header in (b"\r\n", b"\n"):
                break
            low = header.lower()
            if low.startswith(b"content-length:"):
                try:
                    length = int(header.split(b":", 1)[1].strip())
                except ValueError:
                    length = 0

        path = target.split("?", 1)[0]

        if method == "GET" and path in ("/", "/index.html"):
            await send_body(writer, "200 OK", "text/html; charset=utf-8",
                            render_page(st.cfg))
        elif method == "GET" and path == "/stream.mjpg":
            await handle_mjpeg(st, reader, writer)
        elif method == "GET" and path == "/snapshot.jpg":
            await handle_snapshot(st, writer)
        elif method == "GET" and path == "/api/status":
            await send_json(writer, status_payload(st))
        elif method == "POST" and path == "/api/control":
            # Cap the body: this runs on a device with 13.5 MB of RAM.
            body = await reader.read(min(length, 4096)) if length else b"{}"
            await handle_control(st, writer, body)
        elif path == "/favicon.ico":
            await send_body(writer, "404 Not Found", "text/plain", b"")
        else:
            await send_body(writer, "404 Not Found", "text/plain", b"not found")
    except (OSError, MemoryError) as e:
        log("request failed:", e)
    finally:
        try:
            await writer.aclose()
        except (AttributeError, OSError):
            try:
                writer.close()
            except OSError:
                pass


async def serve(st):
    cfg = st.cfg

    async def cb(reader, writer):
        await handle(st, reader, writer)

    server = await asyncio.start_server(cb, "0.0.0.0", cfg.WEBUI_PORT)
    log("serving on 0.0.0.0:%d" % cfg.WEBUI_PORT)
    # asyncio.start_server on MicroPython returns a Server whose wait_closed()
    # keeps this task alive; fall back to sleeping if it is unavailable.
    try:
        await server.wait_closed()
    except AttributeError:
        while True:
            await asyncio.sleep_ms(1000)
