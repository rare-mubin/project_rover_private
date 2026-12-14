#!/usr/bin/env python3
"""wifi_setup: join the rover to a Wi-Fi network from a phone.

The Jetson's Wi-Fi card (one radio) cannot be a hotspot and a Wi-Fi client at the same time, so:

  * Connected to a known Wi-Fi  -> the setup page runs on that network:
                                   http://orion.local  (or the Jetson's IP)
  * No Wi-Fi for 45 s           -> the rover starts its own hotspot (name/password in
                                   /etc/rover-wifi.conf). Join it with the phone and open
                                   http://10.42.0.1  (most phones open it by themselves).
  * On the page: pick a network, type its password, Connect. The hotspot turns off and the
    rover joins that network. If that fails, the hotspot comes back within a minute.
  * Fallback hotspot with no phone on it for 5 min: the rover tries its known networks
    again (e.g. after the router was off), then goes back to hotspot if none works.
  * "Start hotspot" on the page: hotspot until you pick a network or press "Leave hotspot"
    (handy for the demo: the rover's own network, monitor at http://10.42.0.1:8080).

Runs as root from the service wifi-setup (tools/install_wifi_setup.sh). Uses NetworkManager
(nmcli) and Python's standard library only. Changes from a phone on the normal Wi-Fi need the
hotspot password as a PIN; phones on the hotspot already typed it.

Test without touching the Wi-Fi:  python3 tools/wifi_setup.py --sim --port 8095
"""
import argparse
import html
import json
import os
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOTSPOT_CON = "Rover-Hotspot"
HOTSPOT_IP = "10.42.0.1"
OFFLINE_S = 45          # no Wi-Fi this long -> hotspot
BOOT_GRACE_S = 60       # after start, give NetworkManager time to join a known network
IDLE_RETRY_S = 300      # fallback hotspot with no phone this long -> try known networks
RETRY_WAIT_S = 40       # how long to wait for a known network during a retry


def log(msg):
    print(time.strftime("%H:%M:%S ") + msg, flush=True)


def split_terse(line):
    """Split one 'nmcli -t' line: fields are ':'-separated, '\\:' is a literal colon."""
    out, cur, esc = [], "", False
    for ch in line:
        if esc:
            cur += ch
            esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            out.append(cur)
            cur = ""
        else:
            cur += ch
    out.append(cur)
    return out


# ------------------------------------------------------------------ NetworkManager backend
class Nmcli:
    def __init__(self, iface, ssid, password):
        self.iface = iface or self.find_iface()
        self.hs_ssid, self.hs_pw = ssid, password

    def run(self, *args, timeout=60):
        r = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()

    def find_iface(self):
        _, out = self.run("-t", "-f", "DEVICE,TYPE", "device")
        for line in out.splitlines():
            f = split_terse(line)
            if len(f) >= 2 and f[1] == "wifi":
                return f[0]
        raise SystemExit("no Wi-Fi device found")

    def state(self):
        """-> (state, connection name, ip)"""
        _, out = self.run("-t", "-f", "GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS", "device", "show", self.iface)
        st, con, ip = "", "", ""
        for line in out.splitlines():
            k, _, v = line.partition(":")
            if k == "GENERAL.STATE":
                st = v
            elif k == "GENERAL.CONNECTION":
                con = v
            elif k.startswith("IP4.ADDRESS") and not ip:
                ip = v.split("/")[0]
        return ("connected" if st.startswith("100") else "connecting" if st[:2] in ("40", "50", "60", "70", "80", "90")
                else "disconnected"), con, ip

    def scan(self, rescan=True):
        _, out = self.run("-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device", "wifi", "list",
                          "ifname", self.iface, "--rescan", "yes" if rescan else "no", timeout=30)
        nets = {}
        for line in out.splitlines():
            f = split_terse(line)
            if len(f) < 4 or not f[1] or f[1] == self.hs_ssid:
                continue
            sig = int(f[2]) if f[2].isdigit() else 0
            if f[1] not in nets or sig > nets[f[1]]["signal"]:
                nets[f[1]] = {"ssid": f[1], "signal": sig, "secure": f[3] not in ("", "--"),
                              "in_use": f[0] == "*"}
        return sorted(nets.values(), key=lambda n: -n["signal"])

    def saved(self):
        _, out = self.run("-t", "-f", "NAME,UUID,TYPE", "connection", "show")
        res = []
        for line in out.splitlines():
            f = split_terse(line)
            if len(f) >= 3 and f[2] == "802-11-wireless" and f[0] != HOTSPOT_CON:
                _, ssid = self.run("-g", "802-11-wireless.ssid", "connection", "show", f[1])
                res.append({"name": f[0], "uuid": f[1], "ssid": ssid or f[0]})
        return res

    def stations(self):
        r = subprocess.run(["iw", "dev", self.iface, "station", "dump"], capture_output=True, text=True)
        return r.stdout.count("Station ")

    def hotspot_up(self):
        if self.run("connection", "show", HOTSPOT_CON)[0] != 0:
            self.run("connection", "add", "type", "wifi", "ifname", self.iface, "con-name", HOTSPOT_CON,
                     "autoconnect", "no", "ssid", self.hs_ssid)
        code, out = self.run("connection", "modify", HOTSPOT_CON,
                             "802-11-wireless.ssid", self.hs_ssid, "802-11-wireless.mode", "ap",
                             "802-11-wireless.band", "bg", "802-11-wireless.channel", "6",
                             "ipv4.method", "shared", "ipv4.addresses", f"{HOTSPOT_IP}/24",
                             "ipv6.method", "ignore", "wifi-sec.key-mgmt", "wpa-psk",
                             "wifi-sec.proto", "rsn", "wifi-sec.pairwise", "ccmp", "wifi-sec.group", "ccmp",
                             "wifi-sec.psk", self.hs_pw, "connection.autoconnect", "no")
        if code != 0:
            return False, out
        return self.run("--wait", "30", "connection", "up", HOTSPOT_CON)[0] == 0, ""

    def hotspot_down(self):
        self.run("connection", "down", HOTSPOT_CON)

    def connect_known(self, wait):
        """Let NetworkManager pick the best saved network."""
        return self.run("--wait", str(wait), "device", "connect", self.iface, timeout=wait + 15)[0] == 0

    def connect(self, ssid, password, hidden):
        known = [s for s in self.saved() if s["ssid"] == ssid]
        if known and not password:
            code, out = self.run("--wait", "40", "connection", "up", known[0]["uuid"], timeout=60)
            return code == 0, out
        before = {s["uuid"] for s in self.saved()}
        old = [s["uuid"] for s in known]     # replaced by the new profile if the new password works
        args = ["--wait", "40", "device", "wifi", "connect", ssid]
        if password:
            args += ["password", password]
        args += ["ifname", self.iface]
        if hidden:
            args += ["hidden", "yes"]
        code, out = self.run(*args, timeout=60)
        if code != 0:                      # do not keep a profile with a wrong password
            for s in self.saved():
                if s["uuid"] not in before:
                    self.run("connection", "delete", s["uuid"])
        else:
            for uuid in old:
                self.run("connection", "delete", uuid)
        return code == 0, out

    def up(self, name):
        return self.run("--wait", "40", "connection", "up", name, timeout=60)[0] == 0

    def forget(self, uuid):
        return self.run("connection", "delete", uuid)[0] == 0


class FakeNm:
    """--sim: pretends to be NetworkManager; the real Wi-Fi is never touched."""
    def __init__(self, iface, ssid, password):
        self.iface, self.hs_ssid, self.hs_pw = "wlan-sim", ssid, password
        self.con, self.hs = "Home", False
        self.known = {"Home": "secret123"}
        self.air = [("Home", 82, True), ("Lab-5G", 64, True), ("Guest", 40, False)]

    def state(self):
        if self.hs:
            return "connected", HOTSPOT_CON, HOTSPOT_IP
        return ("connected", self.con, "192.168.1.50") if self.con else ("disconnected", "", "")

    def scan(self, rescan=True):
        return [{"ssid": s, "signal": g, "secure": sec, "in_use": s == self.con} for s, g, sec in self.air]

    def saved(self):
        return [{"name": k, "uuid": "uuid-" + k, "ssid": k} for k in self.known]

    def stations(self):
        return 1 if self.hs else 0

    def hotspot_up(self):
        self.hs, self.con = True, ""
        return True, ""

    def hotspot_down(self):
        self.hs = False

    def connect_known(self, wait):
        time.sleep(1)
        if "Home" in self.known and os.path.exists("/tmp/wifi_sim_home_on"):
            self.con = "Home"
            return True
        return False

    def connect(self, ssid, password, hidden):
        time.sleep(2)
        ok = (ssid in self.known and not password) or password == "secret123" or (ssid == "Guest" and not password)
        if ok:
            self.known[ssid] = password
            self.con = ssid
            return True, ""
        return False, "Secrets were required, but not provided (wrong password?)"

    def up(self, name):
        self.con = name
        return True

    def forget(self, uuid):
        return self.known.pop(uuid.replace("uuid-", ""), None) is not None


# ------------------------------------------------------------------ the logic
class Manager:
    def __init__(self, nm):
        self.nm = nm
        self.lock = threading.Lock()
        self.busy = ""                       # what is being done now ("" = idle)
        self.manual_hotspot = False
        self.last = {"ok": None, "msg": ""}  # result of the last connect, shown on the page
        self.networks, self.scan_t = [], 0.0
        self.started = time.time()
        self.offline_since = None
        self.idle_since = None
        self.status = {"mode": "starting", "network": "", "ip": ""}
        self.saved_cache, self.saved_t = [], 0.0

    def refresh_scan(self):
        try:
            nets = self.nm.scan(rescan=True)
            if nets:
                self.networks, self.scan_t = nets, time.time()
            return len(nets)
        except Exception as e:             # noqa: BLE001
            log(f"scan failed: {e}")
            return 0

    def rescan(self):
        """'Refresh' on the page: scan again now."""
        def job():
            if self.refresh_scan() == 0:
                self.last = {"ok": False, "msg": "no networks found" + (
                    ": the Wi-Fi card may not scan while the hotspot is on; the list is the last one"
                    if self.status["mode"] == "hotspot" else "")}
        return self.run_job("scanning for networks", job)

    def start_hotspot(self, manual, why):
        self.refresh_scan()                  # the list for the page; scanning may not work in AP mode
        ok, err = self.nm.hotspot_up()
        self.manual_hotspot = manual
        self.idle_since = None
        log(f"hotspot {self.nm.hs_ssid} {'on' if ok else 'FAILED: ' + err} ({why})")
        return ok

    def tick(self):
        """Every 5 s: start the fallback hotspot or retry known networks."""
        if self.busy:
            return
        st, con, _ = self.update_status()
        hs = con == HOTSPOT_CON
        now = time.time()
        if hs:
            if self.manual_hotspot:
                return
            if self.nm.stations() > 0:
                self.idle_since = None
            elif self.idle_since is None:
                self.idle_since = now
            elif now - self.idle_since > IDLE_RETRY_S:
                with self.lock:
                    self.busy = "trying known networks"
                try:
                    log("no phone on the hotspot: trying known networks")
                    self.nm.hotspot_down()
                    if not self.nm.connect_known(RETRY_WAIT_S):
                        self.start_hotspot(False, "no known network")
                finally:
                    self.busy = ""
            return
        if st == "connected":
            self.offline_since = None
            if now - self.scan_t > 60:
                self.refresh_scan()
            return
        if self.offline_since is None:
            self.offline_since = now
        if now - self.offline_since > OFFLINE_S and now - self.started > BOOT_GRACE_S:
            with self.lock:
                self.busy = "starting hotspot"
            try:
                self.start_hotspot(False, f"no Wi-Fi for {OFFLINE_S} s")
            finally:
                self.busy = ""
                self.offline_since = None

    def update_status(self):
        st, con, ip = self.nm.state()
        hs = con == HOTSPOT_CON
        self.status = {"mode": "hotspot" if hs else ("client" if st == "connected" else st),
                       "network": "" if hs else con, "ip": ip}
        return st, con, ip

    def loop(self):
        while True:
            try:
                self.tick()
            except Exception as e:         # noqa: BLE001 - keep running whatever happens
                log(f"error: {e}")
                self.busy = ""
            time.sleep(5)

    def run_job(self, name, fn):
        with self.lock:
            if self.busy:
                return False, f"busy: {self.busy}"
            self.busy = name

        def work():
            try:
                fn()
            except Exception as e:         # noqa: BLE001
                self.last = {"ok": False, "msg": f"error: {e}"}
                log(f"{name} failed: {e}")
            finally:
                self.saved_t = 0
                self.busy = ""
                self.update_status()
        threading.Thread(target=work, daemon=True).start()
        return True, name

    def connect(self, ssid, password, hidden):
        def job():
            st, con, _ = self.nm.state()
            was_hotspot, previous = con == HOTSPOT_CON, (con if st == "connected" else "")
            log(f"connecting to {ssid!r}")
            if was_hotspot:
                self.nm.hotspot_down()
                time.sleep(2)
            ok, err = self.nm.connect(ssid, password, hidden)
            if ok:
                self.manual_hotspot = False
                _, _, ip = self.nm.state()
                self.last = {"ok": True, "msg": f"connected to {ssid}, IP {ip}"}
                log(self.last["msg"])
                return
            reason = "wrong password?" if re.search(r"[Ss]ecrets|802-1X|password", err) else err[-160:]
            self.last = {"ok": False, "msg": f"could not join {ssid}: {reason}"}
            log(self.last["msg"])
            log(f"NetworkManager said: {err[-300:]}")
            if previous and previous != HOTSPOT_CON and self.nm.up(previous):
                return
            self.start_hotspot(was_hotspot and self.manual_hotspot, "connect failed")
        return self.run_job(f"connecting to {ssid}", job)

    def hotspot(self, on):
        if on:
            return self.run_job("starting hotspot", lambda: self.start_hotspot(True, "asked on the page"))

        def leave():
            self.manual_hotspot = False
            self.nm.hotspot_down()
            if not self.nm.connect_known(RETRY_WAIT_S):
                self.last = {"ok": False, "msg": "no known network in reach: hotspot again"}
                self.start_hotspot(False, "no known network")
        return self.run_job("leaving hotspot", leave)

    def saved(self):
        if time.time() - self.saved_t > 10 and not self.busy:
            self.saved_cache, self.saved_t = self.nm.saved(), time.time()
        return self.saved_cache

    def state(self):
        return {**self.status, "busy": self.busy, "manual": self.manual_hotspot, "last": self.last,
                "networks": self.networks, "scan_age": round(time.time() - self.scan_t) if self.scan_t else None,
                "saved": self.saved(), "hotspot": {"ssid": self.nm.hs_ssid, "ip": HOTSPOT_IP},
                "host": os.uname().nodename}


# ------------------------------------------------------------------ web page
PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Rover Wi-Fi</title>
<style>
 body { font:16px system-ui, sans-serif; margin:0; background:#f3f5f8; color:#1d2430; }
 header { background:#1f3b73; color:#fff; padding:16px; } header h1 { margin:0; font-size:20px; }
 main { padding:12px; max-width:520px; margin:auto; }
 .card { background:#fff; border-radius:12px; padding:14px; margin-bottom:12px; box-shadow:0 1px 3px #0002; }
 .card h2 { font-size:15px; margin:0 0 10px; color:#556; text-transform:uppercase; letter-spacing:.04em; }
 .row { display:flex; justify-content:space-between; padding:4px 0; }
 .net { display:flex; align-items:center; gap:10px; padding:12px 4px; border-top:1px solid #eee; cursor:pointer; }
 .net:first-of-type { border-top:0; } .net .name { flex:1; font-weight:500; }
 .bars { font-family:monospace; color:#2a7; } .lock { color:#888; }
 .now { color:#2a7; font-size:13px; }
 input { font:inherit; width:100%; box-sizing:border-box; padding:12px; border:1px solid #ccd; border-radius:8px; margin:6px 0; }
 button { font:inherit; padding:12px 14px; border:0; border-radius:8px; background:#2a5bd7; color:#fff; width:100%; margin-top:6px; }
 button.alt { background:#e6eaf2; color:#1d2430; } button.small { width:auto; padding:6px 10px; margin:0; }
 button:disabled { opacity:.5; }
 .msg { padding:10px; border-radius:8px; margin-bottom:12px; } .ok { background:#e5f4e4; } .bad { background:#fbebeb; }
 .busy { background:#fff4d6; } .hint { font-size:13px; color:#667; }
 #form { display:none; }
</style></head><body>
<header><h1>Rover Wi-Fi setup</h1></header>
<main>
 <div id="busy" class="msg busy" style="display:none"></div>
 <div id="last" class="msg" style="display:none"></div>
 <div class="card" id="pinCard" style="display:none"><h2>Rover PIN</h2>
  <p class="hint">Needed for Connect, Forget and Hotspot when you are not on the rover's hotspot.
   It is the rover's own hotspot password (on the Jetson: <code>sudo grep PASSWORD /etc/rover-wifi.conf</code>),
   not a Wi-Fi network's password. It is remembered in this browser once accepted.</p>
  <input id="pin" type="password" placeholder="Rover PIN" autocomplete="off">
 </div>
 <div class="card"><h2>Now</h2>
  <div class="row"><span>Mode</span><b id="mode">…</b></div>
  <div class="row"><span>Network</span><span id="net">–</span></div>
  <div class="row"><span>Address</span><span id="ip">–</span></div>
  <div id="links" class="hint"></div>
 </div>
 <div class="card" id="form"><h2 id="formTitle">Connect</h2>
  <input id="ssid" placeholder="Network name" autocomplete="off">
  <input id="pw" type="password" placeholder="Password (empty for open or saved networks)" autocomplete="off">
  <label class="hint"><input type="checkbox" id="showpw" style="width:auto"> show password</label>
  <button id="go">Connect</button>
  <button class="alt" id="cancel">Cancel</button>
  <p class="hint" id="formHint"></p>
 </div>
 <div class="card"><div class="row" style="align-items:center;padding:0 0 10px"><h2 style="margin:0">Networks in reach</h2>
  <button class="alt small" id="refresh">&#x21bb; Refresh</button></div>
  <div id="nets"></div>
  <button class="alt" id="other">Other / hidden network…</button>
  <p class="hint" id="scanAge"></p>
 </div>
 <div class="card"><h2>Saved networks</h2><div id="saved"></div></div>
 <div class="card"><h2>Hotspot</h2>
  <p class="hint" id="hsText"></p>
  <button class="alt" id="hsBtn">Start hotspot</button>
 </div>
</main>
<script>
let S = null, onHotspot = location.hostname === "10.42.0.1";
const $ = id => document.getElementById(id);
const esc = s => String(s).replace(/[&<>"]/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
const bars = s => "▂▄▆█".slice(0, Math.max(1, Math.ceil(s / 25)));
function showPin() {               // the PIN card, at the top, focused
  $("pinCard").style.display = "block"; window.scrollTo(0, 0); $("pin").focus();
}
if (!onHotspot && !localStorage.pin) $("pinCard").style.display = "block";
async function post(path, body) {
  if (!onHotspot) body.pin = $("pin").value || localStorage.pin || "";
  try {
    const r = await fetch(path, {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body)});
    const j = await r.json();
    if (!j.ok) {
      if (/PIN/.test(j.msg)) {            // wrong PIN: forget it and ask again
        delete localStorage.pin; $("pin").value = ""; showPin();
      }
      alert(j.msg);
    } else if (body.pin && path !== "/scan") {
      localStorage.pin = body.pin; $("pinCard").style.display = "none";   // accepted: hide it
    }   // only a checked PIN
    return j.ok;
  } catch (e) { return true; }      // the phone lost the rover: expected when the Wi-Fi changes
}
function openForm(ssid, secure) {
  $("form").style.display = "block"; $("ssid").value = ssid || ""; $("pw").value = "";
  $("ssid").readOnly = !!ssid; $("pw").style.display = secure === false ? "none" : "block";
  $("formTitle").textContent = ssid ? "Connect to " + ssid : "Other network";
  $("formHint").textContent = S && S.mode === "hotspot"
    ? `The hotspot turns off now and your phone disconnects. Then join "${ssid || "that network"}" with the phone and open http://${S.host}.local. If it fails, the hotspot "${S.hotspot.ssid}" is back within a minute.`
    : `The rover leaves "${S ? S.network : ""}". If the new network fails, it goes back.`;
  window.scrollTo(0, 0); (ssid ? $("pw") : $("ssid")).focus();
}
$("refresh").onclick = () => post("/scan", {});
$("cancel").onclick = () => $("form").style.display = "none";
$("other").onclick = () => openForm("", true);
$("showpw").onchange = e => $("pw").type = e.target.checked ? "text" : "password";
$("go").onclick = async () => {
  const ssid = $("ssid").value.trim(); if (!ssid) return;
  if (await post("/connect", {ssid, password:$("pw").value, hidden:!$("ssid").readOnly})) $("form").style.display = "none";
};
$("hsBtn").onclick = () => {
  const on = !(S && S.mode === "hotspot");
  if (on && !confirm(`Start the hotspot? The rover leaves "${S.network}" and this page disconnects. Then join "${S.hotspot.ssid}" and open http://10.42.0.1`)) return;
  post("/hotspot", {on});
};
function render() {
  const modeText = {hotspot:"Hotspot", client:"Connected", disconnected:"No Wi-Fi", connecting:"Connecting…", starting:"Starting…"};
  $("mode").textContent = modeText[S.mode] || S.mode;
  $("net").textContent = S.mode === "hotspot" ? S.hotspot.ssid + " (own hotspot)" : (S.network || "–");
  $("ip").textContent = S.ip || "–";
  const host = S.mode === "hotspot" ? "10.42.0.1" : S.ip;
  $("links").innerHTML = host ? `Rover monitor: <a href="http://${host}:8080">http://${host}:8080</a>` +
    (S.mode === "client" ? ` · also <a href="http://${S.host}.local:8080">${S.host}.local:8080</a>` : "") : "";
  $("busy").style.display = S.busy ? "block" : "none"; $("busy").textContent = "Working: " + S.busy + "…";
  const L = S.last; $("last").style.display = L.msg ? "block" : "none";
  $("last").textContent = L.msg; $("last").className = "msg " + (L.ok ? "ok" : "bad");
  $("nets").innerHTML = S.networks.length ? "" : '<p class="hint">No list yet.</p>';
  for (const n of S.networks) {
    const d = document.createElement("div"); d.className = "net";
    d.innerHTML = `<span class="bars">${bars(n.signal)}</span><span class="name">${esc(n.ssid)}</span>` +
      (n.in_use ? '<span class="now">connected</span>' : "") + (n.secure ? '<span class="lock">🔒</span>' : "");
    const saved = S.saved.some(s => s.ssid === n.ssid);
    d.onclick = () => openForm(n.ssid, n.secure && !saved ? true : n.secure ? undefined : false);
    $("nets").append(d);
  }
  $("scanAge").textContent = S.scan_age === null ? "" : `List from ${S.scan_age} s ago` +
    (S.mode === "hotspot" ? " (taken before the hotspot started)." : ".");
  $("saved").innerHTML = S.saved.length ? "" : '<p class="hint">None.</p>';
  for (const s of S.saved) {
    const d = document.createElement("div"); d.className = "row";
    d.innerHTML = `<span>${esc(s.name)}</span>`;
    const b = document.createElement("button"); b.className = "alt small"; b.textContent = "Forget";
    b.onclick = () => confirm(`Forget "${s.name}"? The rover will not join it again by itself.`) && post("/forget", {uuid:s.uuid});
    d.append(b); $("saved").append(d);
  }
  $("hsText").textContent = S.mode === "hotspot"
    ? `The rover's own network "${S.hotspot.ssid}" is on${S.manual ? " (stays on until you leave it)" : " (it tries known networks again after 5 min without a phone)"}.`
    : `Starts the rover's own network "${S.hotspot.ssid}" (no internet). It also starts by itself when no known Wi-Fi is in reach.`;
  $("hsBtn").textContent = S.mode === "hotspot" ? "Leave hotspot (join a known network)" : "Start hotspot";
  $("refresh").textContent = S.busy.startsWith("scanning") ? "Scanning\u2026" : "\u21bb Refresh";
  document.querySelectorAll("button").forEach(b => { if (b.id !== "cancel") b.disabled = !!S.busy; });
}
async function poll() {
  try { S = await (await fetch("/state.json", {cache:"no-store"})).json(); render(); } catch (e) {}
  setTimeout(poll, 2000);
}
poll();
</script></body></html>"""


def make_handler(mgr, pin, port):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, code, ctype, body, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def from_hotspot(self):
            return self.client_address[0].startswith("10.42.0.")

        def do_GET(self):
            path = self.path.split("?")[0]
            host = (self.headers.get("Host") or "").split(":")[0]
            if path == "/state.json":
                self.send(200, "application/json", json.dumps(mgr.state()).encode())
            elif path in ("/", "/index.html") and (host == HOTSPOT_IP or not self.from_hotspot()):
                self.send(200, "text/html; charset=utf-8", PAGE.encode())
            elif not self.from_hotspot():
                self.send(404, "text/plain", b"not found")
            else:   # a phone on the hotspot checking for internet: send it to the setup page
                url = f"http://{HOTSPOT_IP}" + ("" if port == 80 else f":{port}") + "/"
                self.send(302, "text/html", f'<a href="{html.escape(url)}">Rover Wi-Fi setup</a>'.encode(),
                          {"Location": url})

        def do_POST(self):
            try:
                n = min(int(self.headers.get("Content-Length", 0)), 2000)
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            path = self.path.split("?")[0]
            if path == "/scan":                  # only reads: no PIN needed
                return self.reply(*mgr.rescan())
            given = str(body.get("pin", ""))
            if not self.from_hotspot() and given != pin:
                why = "no PIN given" if not given else "PIN does not match"
                log(f"refused {path} from {self.client_address[0]}: {why}")
                return self.reply(False, f"{why}. The PIN is the rover's own hotspot password "
                                  "(HOTSPOT_PASSWORD in /etc/rover-wifi.conf), not the Wi-Fi password.")
            if path == "/connect":
                ssid = str(body.get("ssid", "")).strip()
                pw = str(body.get("password", ""))
                log(f"connect request for {ssid!r} from {self.client_address[0]}")
                if not 1 <= len(ssid.encode()) <= 32:
                    return self.reply(False, "network name must be 1..32 bytes")
                if pw and not 8 <= len(pw) <= 63:
                    return self.reply(False, "a Wi-Fi password has 8..63 characters")
                return self.reply(*mgr.connect(ssid, pw, bool(body.get("hidden"))))
            if path == "/hotspot":
                return self.reply(*mgr.hotspot(bool(body.get("on"))))
            if path == "/forget":
                mgr.saved_t = 0
                return self.reply(mgr.nm.forget(str(body.get("uuid", ""))), "forgotten")
            self.reply(False, "unknown command")

        def reply(self, ok, msg):
            self.send(200 if ok else 409, "application/json", json.dumps({"ok": ok, "msg": msg}).encode())
    return H


def read_conf(path):
    conf = {}
    if os.path.exists(path):
        for line in open(path):
            k, sep, v = line.strip().partition("=")
            if sep and not k.startswith("#"):
                conf[k.strip()] = v.strip().strip('"')
    return conf


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", default="/etc/rover-wifi.conf")
    ap.add_argument("--port", type=int)
    ap.add_argument("--sim", action="store_true", help="fake NetworkManager: the real Wi-Fi is not touched")
    a = ap.parse_args()
    conf = read_conf(a.config)
    ssid = conf.get("HOTSPOT_SSID", "Rover-" + os.uname().nodename)
    pw = conf.get("HOTSPOT_PASSWORD", "")
    if not 8 <= len(pw) <= 63:
        if not a.sim:
            raise SystemExit(f"set HOTSPOT_PASSWORD (8..63 characters) in {a.config}")
        pw = "simpass123"
    port = a.port or int(conf.get("PORT", 80))
    nm = (FakeNm if a.sim else Nmcli)(conf.get("IFACE", ""), ssid, pw)
    mgr = Manager(nm)
    threading.Thread(target=mgr.loop, daemon=True).start()
    log(f"wifi_setup on port {port}, Wi-Fi {nm.iface}, hotspot {ssid!r}{' (SIMULATION)' if a.sim else ''}")
    ThreadingHTTPServer(("", port), make_handler(mgr, pw, port)).serve_forever()


if __name__ == "__main__":
    main()
