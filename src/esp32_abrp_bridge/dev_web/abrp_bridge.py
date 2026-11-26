"""
VW ID.7 Bridge - firmware_candidate/abrp_bridge.py
Optimized for ESP32-C3 SuperMini MicroPython 1.29
Memory target: <93KB MP heap after radio, <65KB compilation overhead
"""

# ============================================================
# Constants (use const for compile-time substitution)
# ============================================================
try:
    from micropython import const
except ImportError:
    def const(x): return x

AP_SSID = "dlink_id"
AP_PASS = "CHANGE_ME"
AP_CHANNEL = const(6)
AP_MAX_CLIENTS = const(4)  # ноутбук + телефон + VNCI + запас
WEB_PORT = const(80)
WEB_KEY = ""
VNCI_IP = ""
AUTO_READ_VIN = True
SIM_ON = False          # начальное значение; в рантайме переключается через /sim?on=1|0 (не сохраняется)
LEARN = True
LOG_REQUESTS = False
LOG_POLL = False
MAX_STATS = const(48)
RESP_LEN = const(12)
VIN_FILE = "vin.txt"
ELM_VERSION = "ELM327 v1.5"

TESTER = const(0x0E80)
DOIP_PORT = const(13400)
ROUTE_ACT_TYPE = const(0x00)

# Cache TTL per target (seconds)
CACHE_TTL_BECM = const(2)
CACHE_TTL_ECM1 = const(5)
CACHE_TTL_GW = const(5)
CACHE_TTL_AC = const(10)
CACHE_TTL_CHG = const(10)
CACHE_TTL_TCU = const(30)
CACHE_STALE_MAX = const(90)

POLL_INTERVAL_MS = const(200)
POLL_STAGGER_MS = const(200)
POLL_IO_TIMEOUT = 0.25
CONNECT_TIMEOUT = 1.0
ACK_WAIT_MS = 1000       # ожидание ответа ECU после подтверждения доставки (0x8002)
PENDING_WAIT_MS = 2000   # ожидание после NRC 0x78 (response pending)
VNCI_MAX_FAILURES = 5   # подряд неудачных реальных подключений до повторного поиска VNCI
WDT_TIMEOUT_MS = 20000

# Pre-compiled struct formats
_PACK_HH = ">HH"
_PACK_HB4S = ">HB4s"
_PACK_BBHI = ">BBHI"
_UNPACK_H = ">H"
_UNPACK_I = ">I"
_UNPACK_h = ">h"
_UNPACK_BBHI = ">BBHI"

# BLE UUIDs
_SVC_UUID = const(0xFFF0)
_NOTIFY_UUID = const(0xFFF1)
_WRITE_UUID = const(0xFFF2)

# IRQ constants
_IRQ_CONNECT = const(1)
_IRQ_DISCONNECT = const(2)
_IRQ_GATTS_WRITE = const(3)
_IRQ_MTU = const(21)

# ============================================================
# Imports
# ============================================================
import gc
import time
import math
import struct
import socket
import network
import bluetooth
from machine import Pin

# ============================================================
# Logging (minimal, pre-allocated)
# ============================================================
_LOG_BUF = [""] * 25
_last_err = ""
_LOG_IDX = 0

def log(*a):
    global _LOG_IDX
    s = "%d %s" % (time.ticks_ms() // 1000, " ".join(str(x) for x in a))
    print(s)
    _LOG_BUF[_LOG_IDX] = s[:110]
    _LOG_IDX = (_LOG_IDX + 1) % 25

def _log_lines():
    for ln in _LOG_BUF[_LOG_IDX:] + _LOG_BUF[:_LOG_IDX]:
        if ln:
            yield ln + "\n"

def get_log():
    return "\n".join(_LOG_BUF[_LOG_IDX:] + _LOG_BUF[:_LOG_IDX])

_wdt = None

def feed():
    if _wdt is not None:
        try: _wdt.feed()
        except Exception: pass

def idf_mem():
    try:
        import esp32
        info = esp32.idf_heap_info(esp32.HEAP_DATA)
        return sum(h[1] for h in info), max(h[2] for h in info)
    except Exception:
        return (0, 0)

# ============================================================
# BLE ELM327 FFF0/FFF1/FFF2
# ============================================================
_name = b"OBDII"
_adv = b"\x02\x01\x06" + bytes((len(_name) + 1, 0x09)) + _name
_resp = b"\x03\x03\xF0\xFF"

ble = None
ble_ok = False
ble_err = ""
tx_h = rx_h = None
conn_h = None
mtu = 23

def ble_up():
    global ble, ble_ok, ble_err, tx_h, rx_h
    try:
        gc.collect()
        if ble is None:
            ble = bluetooth.BLE()
        ble.active(True)
        ble.config(gap_name="OBDII")
        svc = (bluetooth.UUID(_SVC_UUID), (
            (bluetooth.UUID(_NOTIFY_UUID), bluetooth.FLAG_READ | bluetooth.FLAG_NOTIFY),
            (bluetooth.UUID(_WRITE_UUID), bluetooth.FLAG_WRITE | bluetooth.FLAG_WRITE_NO_RESPONSE),
        ))
        ((tx_h, rx_h),) = ble.gatts_register_services((svc,))
        # Increase RX buffer to handle queued commands without loss
        try:
            ble.gatts_set_buffer(rx_h, 256, True)
        except:
            pass
        ble_ok, ble_err = True, ""
        log("BLE up")
    except OSError as e:
        ble_ok, ble_err = False, str(e)
        log("BLE fail:", e, "IDF:", idf_mem())
        try: ble.active(False)
        except: pass
        gc.collect()
    return ble_ok

def adv():
    if ble_ok:
        ble.gap_advertise(100000, adv_data=_adv, resp_data=_resp)

def send_elm(text):
    if not ble_ok or conn_h is None:
        return
    data = text.encode()
    if LOG_REQUESTS:
        log("TX:", data)
    sz = mtu - 3
    try:
        if len(data) <= sz:
            ble.gatts_notify(conn_h, tx_h, data)
        else:
            for i in range(0, len(data), sz):
                ble.gatts_notify(conn_h, tx_h, data[i:i+sz])
                time.sleep_ms(10)
    except OSError as e:
        log("TX err:", e)

# ============================================================
# ELM327 State
# ============================================================
echo = False
hdr_on = False
spc = True
sh = "7DF"
cra = None

def rst_state():
    global echo, hdr_on, spc, sh, cra
    echo = hdr_on = False
    spc = True
    sh = "7DF"
    cra = None

def get_rid():
    if cra:
        return cra
    if sh == "710":
        return "77A"
    if sh == "746":
        return "7B0"
    # 29-bit: known request IDs map to response IDs
    if sh == "17FC007B":
        return "17FE007B"
    if sh == "17FC0076":
        return "17FE0076"
    # 29-bit generic: 8 hex digits (e.g., 17FE007B for battery response)
    if len(sh) == 8:
        return sh
    # 11-bit 7E* format: response = request + 8 (low nibble)
    if len(sh) == 3 and sh.startswith("7E"):
        try:
            return "7E%X" % ((int(sh[2], 16) + 8) & 0xF)
        except ValueError:
            pass
    return "7E8"

def _hdr(r):
    return r[0:2] + " " + r[2:4] + " " + r[4:6] + " " + r[6:8] if spc and len(r) == 8 else r

def _hexs(b):
    return (" " if spc else "").join("%02X" % x for x in b)

def _fmt_lines(rid_str, data, hdr_flag, spc_flag):
    """Format UDS response as ELM327 lines. Returns list of strings."""
    sep = " " if spc_flag else ""
    n = len(data)
    if n <= 7:
        if hdr_flag:
            return [_hdr(rid_str) + sep + "%02X" % n + sep + _hexs(data)]
        return [_hexs(data)]
    # Multi-frame
    out = []
    if hdr_flag:
        out.append(_hdr(rid_str) + sep + "1%X" % (n >> 8) + sep + "%02X" % (n & 0xFF) + sep + _hexs(data[:6]))
    else:
        out.append("%03X" % n)
        out.append("0: " + _hexs(data[:6]))
    i, k = 6, 1
    while i < n:
        chunk = data[i:i+7]
        if hdr_flag:
            out.append(_hdr(rid_str) + sep + "%02X" % (0x20 + (k & 0xF)) + sep + _hexs(chunk))
        else:
            out.append("%X: " % (k & 0xF) + _hexs(chunk))
        i += 7
        k += 1
    return out

def enc_obd(payload):
    """payload should be complete 0x41 + PID+value pairs"""
    return _fmt_lines("7E8", b"\x41" + payload, hdr_on, spc)

def _abrp_payload(did, data):
    """Normalize real ECU payload to the byte layout observed from ABRP."""
    lengths = {
        0x028C: 1, 0x1E3B: 2, 0x1E3D: 4, 0x7448: 1, 0x2A0B: 1,
        0xF40D: 1, 0x1E32: 16, 0x210E: 2, 0x295A: 3, 0x0364: 2,
        0x2AB2: 4, 0x2AB8: 8, 0x2609: 1, 0x2613: 2,
    }
    size = lengths.get(did)
    return data[:size] if size is not None else data

def enc_uds(did, data, tgt, transform=True):
    # Use get_rid() which respects ATCRA/ATSH context (including 29-bit)
    rid_s = get_rid()
    data = _abrp_payload(did, data)
    if transform and did == 0x028C:
        # Convert ODX raw to ABRP raw for SOC (truncate, not round)
        abrp_byte = dec_028C_abrp(data)
        if abrp_byte is not None:
            data = bytes([abrp_byte])
    return _fmt_lines(rid_s, b"\x62" + bytes([did >> 8, did & 0xFF]) + data, hdr_on, spc)

def enc_vin(vin):
    rid_s = "7E8"
    v = vin.encode()
    d1 = b"\x49\x02\x01" + v
    d2 = b"\x62\xF1\x90" + v
    return {"0902": _fmt_lines(rid_s, d1, hdr_on, spc), "22F190": _fmt_lines(rid_s, d2, hdr_on, spc)}

# ============================================================
# DID Decoders (only for actually polled DIDs)
# ============================================================
def dec_028C_abrp(d):
    """Convert ODX raw (0-255 * 0.4%) to ABRP raw ((phys%+7.16)*2.5/1.12) - TRUNCATE"""
    if len(d) >= 1:
        phys = d[0] * 0.4
        abrp_raw = int((phys + 7.16) * 2.5 / 1.12)
        return abrp_raw & 0xFF
    return None
def dec_1E3B(d): return struct.unpack(_UNPACK_H, d[:2])[0] * 0.25 if len(d) >= 2 else None
def dec_1E3D(d): return struct.unpack(_UNPACK_I, d[:4])[0] * 0.01 - 1500.0 if len(d) >= 4 else None
def dec_7448(d): return d[0] if len(d) >= 1 else 0
def dec_2A0B(d): return d[0] * 0.5 - 40.0 if len(d) >= 1 else None
def dec_F40D(d): return d[0] if len(d) >= 1 else 0
def dec_1E32(d):
    if len(d) >= 16:
        r = struct.unpack(">iiii", d[:16])
        return (r[0]*0.0018204444, r[1]*0.0018204444, r[2]*0.0001165084, r[3]*0.0001165084)
    return None
def dec_210E(d): return struct.unpack(_UNPACK_H, d[:2])[0] if len(d) >= 2 else 0
def dec_295A(d): return (d[0]<<16)|(d[1]<<8)|d[2] if len(d) >= 3 else 0
def dec_0364(d): return struct.unpack(_UNPACK_h, d[:2])[0] * 0.1 if len(d) >= 2 else 0.0
def dec_2AB2(d): return struct.unpack(_UNPACK_H, d[:2])[0] * 0.05 if len(d) >= 2 else 0.0
def dec_2AB8(d): return struct.unpack(_UNPACK_H, d[2:4])[0] * 0.025 if len(d) >= 4 else 0.0
def dec_2609(d): return d[0] * 0.5 - 50.0 if len(d) >= 1 else None
def dec_2613(d): return struct.unpack(_UNPACK_H, d[:2])[0] * 0.2 - 40.0 if len(d) >= 2 else None

# Decoder dispatch table (only for actually polled DIDs)
_DECODERS = (
    (0x028C, dec_028C_abrp), (0x1E3B, dec_1E3B), (0x1E3D, dec_1E3D),
    (0x7448, dec_7448), (0x2A0B, dec_2A0B), (0xF40D, dec_F40D),
    (0x1E32, dec_1E32), (0x210E, dec_210E), (0x295A, dec_295A),
    (0x0364, dec_0364), (0x2AB2, dec_2AB2), (0x2AB8, dec_2AB8),
    (0x2609, dec_2609), (0x2613, dec_2613),
)

# ============================================================
# DID Cache (fixed-size arrays, no dict overhead)
# ============================================================
class DIDCache:
    __slots__ = ("keys", "data", "ts", "valid", "size")
    def __init__(self, cap=32):
        self.keys = [(0,0)] * cap
        self.data = [b""] * cap
        self.ts = [0] * cap
        self.valid = [False] * cap
        self.size = 0
    
    def _find(self, target, did):
        for i in range(self.size):
            if self.keys[i][0] == target and self.keys[i][1] == did:
                return i
        return -1
    
    def get(self, target, did, max_age):
        idx = self._find(target, did)
        if idx < 0 or not self.valid[idx]:
            return None
        age = time.ticks_diff(time.ticks_ms(), self.ts[idx]) // 1000
        if age > max_age:
            return None
        return self.data[idx]
    
    def set(self, target, did, val):
        idx = self._find(target, did)
        if idx < 0:
            if self.size < len(self.keys):
                idx = self.size
                self.size += 1
            else:
                idx = 0  # overwrite oldest (simple ring)
        self.keys[idx] = (target, did)
        self.data[idx] = val
        self.ts[idx] = time.ticks_ms()
        self.valid[idx] = True
    
    def invalidate(self, target, did):
        idx = self._find(target, did)
        if idx >= 0:
            self.valid[idx] = False

did_cache = DIDCache(16)

# ============================================================
# DoIP Client (non-blocking, single socket, reconnect)
# ============================================================
def _is_timeout(e):
    try:
        return e.args[0] in (116, 110, 11)  # ESP32 newlib: ETIMEDOUT=116, EAGAIN=11
    except Exception:
        return False

class DoIPClient:
    __slots__ = ("ip", "sock", "buf", "connected", "route_ok", "last_try", "desync", "fails")
    def __init__(self, ip):
        self.ip = ip
        self.sock = None
        self.buf = bytearray(512)  # Reduced from 4096 - max UDS response ~256 bytes
        self.connected = False
        self.route_ok = False
        self.last_try = 0
        self.desync = False  # поток мог сместиться (таймаут в середине кадра)
        self.fails = 0       # подряд неудачных реальных попыток подключения
    
    def _close(self):
        if self.sock:
            try: self.sock.close()
            except: pass
            self.sock = None
        self.connected = False
        self.route_ok = False
        self.desync = False
    
    def ensure(self, timeout=CONNECT_TIMEOUT):
        if self.connected and self.route_ok:
            return True
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_try) < 5000:
            return False
        self.last_try = now
        self._close()
        try:
            s = socket.socket()
            s.settimeout(timeout)
            s.connect((self.ip, DOIP_PORT))
            s.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x0005, 7) + 
                   struct.pack(_PACK_HB4S, TESTER, ROUTE_ACT_TYPE, b"\0\0\0\0"))
            t, p = self._rx(s, timeout)
            if t == 0x0006 and len(p) >= 5 and p[4] in (0x10, 0x11):
                self.sock = s
                self.connected = True
                self.route_ok = True
                self.fails = 0
                log("DoIP ok:", self.ip)
                return True
            log("DoIP route refused: type=0x%04X code=%d" % (t, p[4] if len(p) >= 5 else -1))
            s.close()
        except OSError as e:
            log("DoIP conn err:", e)
        self._close()
        self.fails += 1
        return False
    
    def _rx_exact(self, s, n, to, started=False):
        s.settimeout(to)
        mv = memoryview(self.buf)
        pos = 0
        while pos < n:
            try:
                c = s.readinto(mv[pos:n], n - pos) if hasattr(s, "readinto") else s.recv_into(mv[pos:n], n - pos)
            except OSError:
                if pos or started:
                    self.desync = True  # кадр прочитан частично
                raise
            if not c:
                raise OSError("closed")
            pos += c
        return self.buf[:n]
    
    def _rx(self, s, to):
        h = self._rx_exact(s, 8, to)
        _, _, ptype, ln = struct.unpack(_UNPACK_BBHI, h)
        if ln > len(self.buf):
            self.desync = True
            raise OSError("frame too big")
        if ln:
            p = self._rx_exact(s, ln, max(to, 0.5), True)
        else:
            p = b""
        return ptype, p
    
    def read_did(self, target, did, timeout=2.0):
        if not self.ensure(timeout):
            return ("disc", None)
        uds = bytes([0x22, did >> 8, did & 0xFF])
        try:
            self.sock.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x8001, 4+len(uds)) +
                           struct.pack(_PACK_HH, TESTER, target) + uds)
        except OSError as e:
            if _is_timeout(e):
                return ("to", None)
            log("DoIP send err:", e)
            self._close()
            return ("disc", None)
        
        self.desync = False
        pend = False
        end = time.ticks_add(time.ticks_ms(), int(timeout*1000))
        while time.ticks_diff(end, time.ticks_ms()) > 0:
            left = time.ticks_diff(end, time.ticks_ms()) / 1000.0
            try:
                t, p = self._rx(self.sock, left)
            except OSError as e:
                # Чистый таймаут (ничего не прочитано) - сокет живой, закрывать не нужно.
                # Частично прочитанный кадр или обрыв - закрываем, иначе поток сместится.
                if _is_timeout(e) and not self.desync:
                    return ("pending" if pend else "to", None)
                self._close()
                return ("to", None)
            if t == 0x0007:
                try: self.sock.send(struct.pack(_PACK_BBHI, 0x02, 0xFD, 0x0008, 2) + struct.pack(_UNPACK_H, TESTER))
                except: self._close(); return ("disc", None)
                continue
            if t == 0x8003:
                return ("nack", p[4] if len(p) >= 5 else -1)
            if t == 0x8002:
                # доставка подтверждена: блок опрошен, даём ему до ACK_WAIT_MS на ответ
                end = time.ticks_add(time.ticks_ms(), ACK_WAIT_MS)
                continue
            if t == 0x8001 and len(p) >= 4:
                sa = struct.unpack(_UNPACK_H, p[:2])[0]
                d = p[4:]
                if sa != target: continue
                if d[:1] == b"\x7f" and len(d) >= 3 and d[2] == 0x78:
                    pend = True  # ECU занят, ждём финальный ответ
                    end = time.ticks_add(time.ticks_ms(), PENDING_WAIT_MS)
                    continue
                if d[:3] == b"\x62" + uds[1:3]:
                    return ("ok", d[3:])
                if d[:2] == b"\x7f\x22":
                    return ("nrc", d[2] if len(d) > 2 else -1)
        return ("pending" if pend else "to", None)
    
    def close(self): self._close()

doip = None
vnci_ip = None

# ============================================================
# VIN Handling
# ============================================================
VIN = None
vin_src = ""
read_err = ""
want_read = False

def _vin_ok(v):
    return len(v) == 17 and all(c in "ABCDEFGHJKLMNPRSTUVWXYZ0123456789" for c in v)

def set_vin(v, src):
    global VIN, vin_src
    VIN, vin_src = v, src
    try:
        with open(VIN_FILE, "w") as f: f.write(v)
    except OSError as e:
        log("VIN save err:", e)
    log("VIN:", v, "(", src, ")")

def clr_vin():
    global VIN, vin_src
    VIN, vin_src = None, ""
    try: import os; os.remove(VIN_FILE)
    except: pass
    log("VIN clr")

def load_vin():
    global VIN, vin_src
    try:
        with open(VIN_FILE) as f:
            v = f.read().strip().upper()
        if _vin_ok(v):
            VIN, vin_src = v, "stored"
    except OSError:
        pass

def read_vin_vnci():
    global doip
    ip = vnci_ip or find_vnci()
    if not ip: return None, "no VNCI"
    if doip is None or doip.ip != ip:
        doip = DoIPClient(ip)
    handle_queued(); feed()
    st, d = doip.read_did(0x1010, 0xF190, 3.0)
    handle_queued(); feed()
    if st == "ok" and len(d) >= 17:
        v = bytes(d[:17]).decode("ascii", "ignore").strip().upper()
        if _vin_ok(v): return v, ""
    return None, "VIN fail: " + str(st)

def do_read():
    global read_err, want_read
    want_read = False
    log("Read VIN...")
    handle_queued()
    v, e = read_vin_vnci()
    handle_queued()
    if v: read_err = ""; set_vin(v, "VNCI")
    else: read_err = e; log("VIN err:", e)

def _probe(ip, port, to=0.4):
    """0 = порт открыт, иначе errno. connect_ex в MicroPython не гарантирован - используем connect."""
    s = socket.socket()
    try:
        s.settimeout(to)
        s.connect((ip, port))
        return 0
    except OSError as e:
        return e.args[0] if e.args else -1
    finally:
        try: s.close()
        except Exception: pass

def find_vnci():
    global vnci_ip
    if VNCI_IP:
        vnci_ip = VNCI_IP; return vnci_ip
    try:
        ap = network.WLAN(network.AP_IF)
        if not ap.status("stations"): return None
        me = ap.ifconfig()[0]
        base = me.rsplit(".", 1)[0]
        for i in range(2, 12):
            ip = base + "." + str(i)
            if ip != me:
                port = 13400 if _probe(ip, 13400) == 0 else (80 if _probe(ip, 80) == 0 else 0)
                if port:
                    vnci_ip = ip
                    log("VNCI found:", ip, "port", port)
                    if port != 13400:
                        log("WARN: DoIP 13400 closed on", ip)
                    return ip
            handle_queued()  # Keep BLE responsive during scan
            feed()
    except Exception as e:
        log("find_vnci err:", e)
    return None

# ============================================================
# Command Processing (BLE IRQ queues, main loop processes)
# ============================================================
_RX_QUEUE = [None] * 32
_RX_Q_CAP = 32
_RX_Q_HEAD = 0
_RX_Q_TAIL = 0
_RX_Q_SIZE = 0
_RX_Q_DROP = 0
_CMD_COUNT = 0
_STATS = {}
_STATS_DROP = 0
_STAT_SEQ = 0

def _stat_add(cmd, lines, ctx):
    global _STATS_DROP, _STAT_SEQ
    k = cmd if cmd.startswith("AT") else ctx + " " + cmd
    v = _STATS.get(k)
    now = time.ticks_ms()
    if v is None:
        if len(_STATS) >= MAX_STATS:
            _STATS_DROP += 1; return
        _STAT_SEQ += 1
        _STATS[k] = [1, now, now, "|".join(lines)[:RESP_LEN], _STAT_SEQ]
        return
    v[0] += 1; v[2] = now
    if v[0] <= 3 or v[0] % 10 == 0:
        v[3] = "|".join(lines)[:RESP_LEN]

# Рантайм-переключатели (не сохраняются, после перезагрузки возвращаются к значениям по умолчанию)
sim_on = SIM_ON     # имитация данных автомобиля: DoIP/VNCI не опрашивается
vnci_on = True      # опрос VNCI по DoIP (в режиме sim отключается автоматически)
_SIM_VIN = "WVWZZZED0SE000001"   # фиктивный VIN для sim, в файл не пишется

def _cur_vin():
    return VIN or (_SIM_VIN if sim_on else None)

def vnci_active():
    return vnci_on and not sim_on

# SIM data (only used if sim_on)
_SIM = {
    "soc": 77.0, "volt": 390.0, "cur": -5.0, "temp": 25.0,
    "mode": 0.0, "spd": 0.0, "odo": 12345.0, "pwr": 0.5, "out": 10.0,
}

def apply_sim_query(values):
    aliases = {"speed": "spd"}
    for key, value in values.items():
        target = aliases.get(key, key)
        if target in _SIM:
            try:
                _SIM[target] = float(value)
            except (TypeError, ValueError):
                pass

def _sim_did(did):
    m = _SIM
    if did == 0x028C:
        raw = int(m["soc"] / 0.4)  # ODX: 0.4 % на бит; дальше enc_uds переводит в формат ABRP
        return bytes((max(0, min(255, raw)),))
    if did == 0x1E3B:
        raw = int(m["volt"] * 4)
        return raw.to_bytes(2, "big")
    if did == 0x1E3D:
        raw = int(m["cur"] * 100 + 150000)
        return raw.to_bytes(4, "big")
    if did == 0x2A0B:
        return bytes((int((m["temp"] + 40) * 2) & 0xFF,))
    if did == 0x7448:
        return bytes((int(m["mode"]) & 0xFF,))
    if did == 0xF40D:
        return bytes((int(m["spd"]) & 0xFF,))
    if did == 0x1E32:
        return (b"\x00" * 5 + int(1000 * 8583.07).to_bytes(4, "big")
                + int(1500 * 8583.07).to_bytes(4, "big") + b"\x00\x00\x00")
    if did == 0x210E:
        return b"\x00\x08"
    if did == 0x295A:
        return int(m["odo"]).to_bytes(3, "big")
    if did == 0x0364:
        raw = int(m["pwr"] * 10) & 0xFFFF
        return raw.to_bytes(2, "big")
    if did == 0x2AB2:
        return b"\x05\xD0\x04\x00"
    if did == 0x2AB8:
        raw = int(m["soc"] / 100 * 74.4 / 0.025) & 0xFFFF
        return b"\x00\x00" + raw.to_bytes(2, "big") + b"\x00\x00\x00\x00"
    if did == 0x2609:
        return bytes((int((m["out"] + 50) * 2) & 0xFF,))
    if did == 0x2613:
        return b"\x48\x30"
    return None

def _pid_val(pid):
    if not sim_on: return None
    t = time.ticks_ms() / 1000
    spd = 50 + 40 * math.sin(t / 15)
    rpm = 900 + spd * 35
    ld = 20 + spd * 0.5
    th = 10 + spd * 0.4
    mp = 30 + spd * 0.5
    rt = int(t)
    if pid == 0x00: return b"\x98\x3A\x80\x02"
    if pid == 0x01: return b"\x00\x07\x65\x00"
    if pid == 0x03: return bytes((130,))  # coolant temp
    if pid == 0x04: return bytes((int(ld * 255 / 100),))
    if pid == 0x05: return bytes((130,))
    if pid == 0x0A: return bytes((int(th * 255 / 100),))  # throttle position
    if pid == 0x0B: return bytes((int(mp),))
    if pid == 0x0C:
        v = int(rpm * 4); return bytes((v >> 8, v & 0xFF))
    if pid == 0x0D: return bytes((int(spd),))
    if pid == 0x0F: return bytes((70,))
    if pid == 0x11: return bytes((int(th * 255 / 100),))
    if pid == 0x1F: return bytes(((rt >> 8) & 0xFF, rt & 0xFF))
    if pid == 0x20: return b"\x00\x00\x00\x00"
    return None

def _did_target(did):
    if did in (0x028C, 0x1E3B, 0x1E3D, 0x7448, 0x2A0B, 0xF40D, 0x1E32): return 0x307B
    if did in (0x0364, 0x210E, 0x295A): return 0x3076
    if did in (0x2AB2, 0x2AB8): return 0x1010
    if did in (0x2609, 0x2613): return 0x1046
    return None

def _cache_ttl(tgt):
    if tgt == 0x307B: return CACHE_TTL_BECM
    if tgt == 0x3076: return CACHE_TTL_ECM1
    if tgt == 0x1010: return CACHE_TTL_GW
    if tgt == 0x1046: return CACHE_TTL_AC
    if tgt == 0x1044: return CACHE_TTL_CHG
    if tgt == 0x1067: return CACHE_TTL_TCU
    return 10

def process_cmd(cmd):
    global echo, hdr_on, spc, sh, cra
    c = cmd.replace(" ", "").upper()
    if c == "STI": return ["STN1170 v3.2.0"]
    if c == "VTI": return ["12.4V"]
    if c.startswith("AT"):
        a = c[2:]
        if a == "Z": rst_state(); return [ELM_VERSION]
        if a == "I": return [ELM_VERSION]
        if a == "@1": return ["OBDII to RS232 Interpreter"]
        if a == "RV": return ["12.4V"]
        if a == "DPN": return ["A6"]
        if a == "DP": return ["AUTO, ISO 15765-4 (CAN 11/500)"]
        if a in ("E0", "E1"): echo = a == "E1"
        elif a in ("H0", "H1"): hdr_on = a == "H1"
        elif a in ("S0", "S1"): spc = a == "S1"
        elif a.startswith("SH"): sh = a[2:]
        elif a.startswith("CRA"): cra = a[3:]
        elif a == "AR": cra = None
        return ["OK"]
    try: mode = int(c[0:2], 16)
    except ValueError: return ["?"]
    if mode == 0x01 and len(c) >= 4:
        p = c[2:]; 
        if len(p) % 2: p = p[:-1]
        out = b""; f = 0
        for i in range(0, len(p), 2):
            try: pid = int(p[i:i+2], 16)
            except: return ["?"]
            v = _pid_val(pid)
            if v is not None:
                out += bytes((pid,)) + v; f += 1
        if not f: return ["NO DATA"]
        return enc_obd(out)
    if mode == 0x03: return _fmt_lines(get_rid(), b"\x43\x00", hdr_on, spc)
    if mode == 0x04: return _fmt_lines(get_rid(), b"\x44", hdr_on, spc)
    if mode == 0x07: return _fmt_lines(get_rid(), b"\x47\x00", hdr_on, spc)
    if mode == 0x09 and len(c) >= 4:
        if c[2:4] == "00": return _fmt_lines(get_rid(), b"\x49\x00\x40\x00\x00\x00", hdr_on, spc)
        if c[2:4] == "02" and _cur_vin(): return enc_vin(_cur_vin())["0902"]
        return ["NO DATA"]
    if mode == 0x10 and len(c) >= 4:
        try:
            sub = int(c[2:4], 16)
        except ValueError:
            return ["?"]
        return _fmt_lines(get_rid(), bytes([0x50, sub, 0x00, 0x32, 0x01, 0xF4]), hdr_on, spc)
    if mode == 0x3E: return _fmt_lines(get_rid(), b"\x7E\x00", hdr_on, spc)
    if c.startswith("22F190") and _cur_vin(): return enc_vin(_cur_vin())["22F190"]
    if mode == 0x22 and len(c) >= 6:
        try: did = int(c[2:6], 16)
        except: return ["?"]
        tgt = _did_target(did)
        if tgt is None:
            if LEARN and did != 0xF190:
                return enc_uds(did, b"\x00\x00\x00\x00", 0, transform=False)
            return ["NO DATA"]
        if sim_on:
            simulated = _sim_did(did)
            if simulated is not None:
                return enc_uds(did, simulated, tgt)  # sim отдаёт ODX-сырьё, SOC проходит тот же перевод, что и реальные данные
        max_age = _cache_ttl(tgt)
        data = did_cache.get(tgt, did, max_age)
        if data is None:
            data = did_cache.get(tgt, did, CACHE_STALE_MAX)
        if data is not None:
            return enc_uds(did, data, tgt)
        return ["NO DATA"]
    return ["NO DATA"]

def enqueue_cmd(command):
    global _RX_Q_HEAD, _RX_Q_TAIL, _RX_Q_SIZE, _RX_Q_DROP
    _RX_QUEUE[_RX_Q_TAIL] = command
    _RX_Q_TAIL = (_RX_Q_TAIL + 1) % _RX_Q_CAP
    if _RX_Q_SIZE < _RX_Q_CAP:
        _RX_Q_SIZE += 1
    else:
        _RX_Q_HEAD = (_RX_Q_HEAD + 1) % _RX_Q_CAP
        _RX_Q_DROP += 1

def handle_queued():
    global _CMD_COUNT, _RX_Q_HEAD, _RX_Q_SIZE
    while _RX_Q_SIZE > 0:
        cmd = _RX_QUEUE[_RX_Q_HEAD]
        _RX_Q_HEAD = (_RX_Q_HEAD + 1) % _RX_Q_CAP
        _RX_Q_SIZE -= 1
        _CMD_COUNT += 1
        if LOG_REQUESTS: log("RX:", cmd)
        c = cmd.replace(" ", "").upper()
        is_atz = c == "ATZ"
        pre = "\r\r" if is_atz else ((cmd + "\r") if echo else "")
        ctx = sh + (">" + cra if cra else "")
        lines = process_cmd(cmd)
        _stat_add(c, lines, ctx)
        send_elm(pre + "\r".join(lines) + "\r\r>")

# BLE IRQ - ONLY queues command, NO DoIP!
def ble_irq(evt, data):
    global conn_h, mtu
    if evt == _IRQ_CONNECT:
        conn_h, _, _ = data; mtu = 23; log("BLE conn")
    elif evt == _IRQ_DISCONNECT:
        conn_h = None; log("BLE disc"); adv()
    elif evt == _IRQ_MTU:
        mtu = data[1]; log("MTU:", mtu)
    elif evt == _IRQ_GATTS_WRITE:
        _, vh = data
        if vh == rx_h:
            raw = ble.gatts_read(rx_h).decode("utf-8", "ignore")
            for p in raw.replace("\n", "\r").split("\r"):
                p = p.strip()
                if p:
                    enqueue_cmd(p)

# ============================================================
# Web Server (minimal, no JSON in hot path)
# ============================================================
_srv = None
_ap = None

# Stats page helpers
def _stats_keys(by_count):
    if by_count:
        return sorted(_STATS, key=lambda k: -_STATS[k][0])
    return sorted(_STATS, key=lambda k: _STATS[k][4])

def _stats_page(by_count=False):
    """Генератор кусков HTML: страница не собирается целиком в памяти."""
    yield ('<!DOCTYPE html><html><head><meta charset="utf-8">'
           '<meta name="viewport" content="width=device-width,initial-scale=1">'
           '<meta http-equiv="refresh" content="3"><title>Stats</title>'
           '<style>body{font-family:sans-serif;margin:12px}td,th{padding:2px 8px;text-align:left;font-size:13px}</style></head><body>')
    yield _addkey('<p><a href="/">home</a> | <a href="/statsn">by count</a> | <a href="/stats">by time</a> | <a href="/stats.txt">text</a> | <a href="/statsreset">reset</a> | %d entries, %d dropped</p>' % (len(_STATS), _STATS_DROP))
    yield '<table><tr><th>#</th><th>cmd (ctx)</th><th>cnt</th><th>period_ms</th><th>last_resp</th></tr>'
    for k in _stats_keys(by_count):
        v = _STATS[k]
        n = v[0]
        per = time.ticks_diff(v[2], v[1]) // (n - 1) if n > 1 else 0
        yield "<tr><td>%d</td><td>%s</td><td>%d</td><td>%d</td><td>%s</td></tr>" % (v[4], _esc(k), n, per, _esc(v[3]))
    yield "</table></body></html>"

def _stats_text():
    yield "entries: %d, dropped: %d\n#\tcmd\tcnt\tperiod_ms\tlast_resp\n" % (len(_STATS), _STATS_DROP)
    for k in _stats_keys(False):
        v = _STATS[k]
        n = v[0]
        per = time.ticks_diff(v[2], v[1]) // (n - 1) if n > 1 else 0
        yield "%d\t%s\t%d\t%d\t%s\n" % (v[4], k, n, per, v[3])

def _esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")

def _url(path, q=""):
    if WEB_KEY:
        q = (q + "&" if q else "") + "key=" + WEB_KEY
    return path + ("?" + q if q else "")

def _addkey(html):
    if not WEB_KEY:
        return html
    for p in ("/", "/statsn", "/stats", "/stats.txt", "/statsreset", "/read", "/clearvin", "/status", "/log", "/scan"):
        html = html.replace('href="%s"' % p, 'href="%s?key=%s"' % (p, WEB_KEY))
    return html

def _stations():
    try: return [":".join("%02x" % b for b in s[0]) for s in _ap.status("stations")]
    except: return []

_RST_NAMES = {1: "power-on", 2: "hard", 3: "WDT", 4: "deepsleep", 5: "soft"}

def _reset_cause():
    try:
        import machine
        c = machine.reset_cause()
        return _RST_NAMES.get(c, str(c))
    except Exception:
        return "?"

_RESET_WHY = _reset_cause()

def _maxblk():
    """Самый большой выделяемый блок (степень двойки): показывает фрагментацию кучи."""
    n = 8192
    while n >= 256:
        try:
            bytearray(n)
            return n
        except MemoryError:
            n //= 2
    return 0

def _note_err(where, e):
    global _last_err
    _last_err = "%s: %s %s" % (where, type(e).__name__, e)
    log(where, "err:", type(e).__name__, e)

def _page():
    """Генератор кусков HTML (главная страница)."""
    st = _stations()
    rows = (
        ("AP", "%s %s" % (AP_SSID, _ap.ifconfig()[0])),
        ("Clients", "%d: %s" % (len(st), ", ".join(st) if st else "none")),
        ("VNCI", vnci_ip or "?"),
        ("VIN", "%s (%s)" % (VIN, vin_src) if VIN else ("sim: " + _SIM_VIN if sim_on else "unset")),
        ("Err", read_err or "-"),
        ("BLE", "conn MTU%d" % mtu if conn_h else ("wait" if ble_ok else "off:" + ble_err)),
        ("ELM", "e=%s h=%s s=%s SH=%s CR=%s" % (echo, hdr_on, spc, sh, cra or "")),
        ("SIM", "ON (VNCI не опрашивается)" if sim_on else "OFF"),
        ("VNCI poll", "ON" if vnci_on else "OFF"),
        ("Cmds", _CMD_COUNT),
        ("Queue", "%d/%d dropped=%d" % (_RX_Q_SIZE, _RX_Q_CAP, _RX_Q_DROP)),
        ("Cache", "%d" % did_cache.size),
        ("Up", "%d s" % (time.ticks_ms() // 1000)),
        ("Reset", _RESET_WHY),
        ("MP", "%d" % gc.mem_free()),
        ("MaxBlk", "%d" % _maxblk()),
        ("IDF", "%d/%d" % idf_mem()),
        ("LastErr", _last_err or "-"),
    )
    yield ('<!DOCTYPE html><html><head><meta charset="utf-8">'
           '<meta name="viewport" content="width=device-width,initial-scale=1">'
           '<meta http-equiv="refresh" content="%d"><title>ID.7 Bridge</title>'
           '<style>body{font-family:sans-serif;margin:16px}td{padding:3px 8px}pre{background:#eee;padding:8px;font-size:12px}</style></head><body>'
           '<h2>VW ID.7 Bridge</h2><table>' % (30 if sim_on else 10))
    for k, v in rows:
        yield "<tr><td><b>%s</b></td><td>%s</td></tr>" % (_esc(k), _esc(v))
    yield _addkey('</table><p><a href="/read">Read VIN</a> | <a href="/clearvin">Clr VIN</a> | <a href="/status">JSON</a> | <a href="/log">Log</a> | <a href="/scan">Scan</a> | <a href="/crash">Crash</a></p>')
    yield ('<p>SIM: <a href="%s">ON</a> | <a href="%s">OFF</a> &nbsp; VNCI poll: <a href="%s">ON</a> | <a href="%s">OFF</a></p>' %
           (_url("/sim", "on=1"), _url("/sim", "on=0"), _url("/vnci", "on=1"), _url("/vnci", "on=0")))
    keyf = '<input type="hidden" name="key" value="%s">' % _esc(WEB_KEY) if WEB_KEY else ""
    if sim_on:
        yield '<form action="/sim" method="get">'
        for k in ("soc", "volt", "cur", "spd", "temp", "mode", "odo", "pwr", "out"):
            yield '%s <input name="%s" value="%s" size="6"> ' % (k, k, _SIM[k])
        yield keyf + '<input type="submit" value="Apply"></form>'
    yield ('<form action="/setvin" method="get">VIN: <input name="vin" maxlength="17" size="20" style="text-transform:uppercase">'
           + keyf + ' <input type="submit" value="Set"></form><h3>Log</h3><pre>')
    for ln in _log_lines():
        yield _esc(ln)
    yield "</pre></body></html>"

def _send(cl, ct, gen):
    """Потоковая отправка: заголовок без Content-Length, затем куски (HTTP/1.0, закрытие соединения)."""
    cl.settimeout(5)
    cl.sendall(("HTTP/1.0 200 OK\r\nContent-Type: %s; charset=utf-8\r\nConnection: close\r\n\r\n" % ct).encode())
    for chunk in gen:
        if chunk:
            cl.sendall(chunk.encode() if isinstance(chunk, str) else chunk)

def _http(cl, code, ct, body):
    if isinstance(body, str): body = body.encode()
    names = {200: "OK", 302: "Found", 403: "Forbidden", 404: "Not Found", 503: "Unavailable"}
    cl.sendall(("HTTP/1.0 %d %s\r\nContent-Type: %s; charset=utf-8\r\nContent-Length: %d\r\nConnection: close\r\n\r\n" %
                (code, names.get(code, "OK"), ct, len(body))).encode() + body)

def _redir(cl, url):
    cl.sendall(("HTTP/1.0 302 Found\r\nLocation: %s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n" % url).encode())

def web_poll():
    global want_read, doip, sim_on, vnci_on
    if _srv is None: return
    try:
        cl, _ = _srv.accept()
    except OSError: return
    try:
        cl.settimeout(0.5)          # только на чтение запроса
        try:
            raw = cl.recv(1024)
        except OSError as e:
            if _is_timeout(e): return   # пустое соединение браузера, закрывается в finally
            raise
        if not raw: return
        cl.settimeout(5)            # на отправку ответа
        req = raw.decode("utf-8", "ignore")
        line = req.split("\r\n", 1)[0]
        parts = line.split(" ")
        path = parts[1] if len(parts) > 1 else "/"
        route, _, qs = path.partition("?")
        q = {}
        for kv in qs.split("&"):
            if kv:
                k, _, v = kv.partition("="); q[k] = v
        if WEB_KEY and q.get("key") != WEB_KEY:
            _http(cl, 403, "text/plain", "forbidden")
        elif route == "/":
            _send(cl, "text/html", _page())
        elif route == "/vin":
            _http(cl, 200 if VIN else 503, "text/plain", VIN or (read_err or "no VIN"))
        elif route == "/status":
            # Manual JSON to avoid json.dumps overhead
            j = ('{"vin":"%s","src":"%s","vnci":"%s","ble":%s,"conn":%s,"mtu":%d,"cmds":%d,"queue":%d,"queue_drop":%d,"cache":%d,"up":%d,"mp":%d}' %
                 (VIN or "", vin_src, vnci_ip or "", "true" if ble_ok else "false",
                  "true" if conn_h else "false", mtu, _CMD_COUNT, _RX_Q_SIZE, _RX_Q_DROP,
                  did_cache.size, time.ticks_ms()//1000, gc.mem_free()))
            _http(cl, 200, "application/json", j)
        elif route == "/log":
            _send(cl, "text/plain", _log_lines())
        elif route == "/scan":
            # Диагностика: какие IP в сети AP отвечают на 13400 (DoIP) и 80. 0 = открыт
            me = _ap.ifconfig()[0]
            base = me.rsplit(".", 1)[0]
            out = ["AP " + me, "clients: " + ", ".join(_stations())]
            for i in range(2, 8):
                ip = base + "." + str(i)
                out.append("%s  13400:%s  80:%s" % (ip, _probe(ip, 13400, 0.3), _probe(ip, 80, 0.3)))
                feed()
            _http(cl, 200, "text/plain", "\n".join(out))
        elif route == "/crash":
            try:
                with open("crash.txt") as f:
                    _http(cl, 200, "text/plain", f.read())
            except OSError:
                _http(cl, 200, "text/plain", "no crash.txt")
        elif route == "/read":
            want_read = True; _redir(cl, _url("/"))
        elif route == "/clearvin":
            clr_vin(); _redir(cl, _url("/"))
        elif route == "/setvin":
            v = q.get("vin", "").strip().upper()
            if _vin_ok(v): set_vin(v, "manual")
            else: log("bad VIN:", v)
            _redir(cl, _url("/"))
        elif route == "/sim":
            if "on" in q:
                sim_on = q["on"] == "1"
                log("SIM", "ON" if sim_on else "OFF")
                if sim_on and doip: doip.close()
            if sim_on:
                apply_sim_query(q)
            _redir(cl, _url("/"))
        elif route == "/vnci":
            vnci_on = q.get("on", "1") == "1"
            log("VNCI poll", "ON" if vnci_on else "OFF")
            if not vnci_on:
                _en_close()
                if doip: doip.close()
            _redir(cl, _url("/"))
        elif route == "/stats":
            _send(cl, "text/html", _stats_page(False))
        elif route == "/statsn":
            _send(cl, "text/html", _stats_page(True))
        elif route == "/stats.txt":
            _send(cl, "text/plain", _stats_text())
        elif route == "/statsreset":
            global _STATS, _STATS_DROP, _STAT_SEQ
            _STATS = {}; _STATS_DROP = 0; _STAT_SEQ = 0
            _redir(cl, _url("/stats"))
        elif route == "/did":
            # Debug: read raw DID from VNCI
            t = q.get("t", "")
            d = q.get("d", "")
            if t and d:
                try:
                    target = int(t, 16)
                    did = int(d, 16)
                    ip = vnci_ip or find_vnci()
                    if ip and (doip is None or doip.ip != ip):
                        doip = DoIPClient(ip)
                    if ip and doip:
                        st, data = doip.read_did(target, did, 2.0)
                        if isinstance(data, (bytes, bytearray)):
                            import binascii
                            data = binascii.hexlify(data).decode()
                        _http(cl, 200, "text/plain", "%s %s" % (st, data if data is not None else ""))
                    else:
                        _http(cl, 503, "text/plain", "no VNCI")
                except Exception as e:
                    _http(cl, 400, "text/plain", str(e))
            else:
                _http(cl, 400, "text/plain", "usage: /did?t=307B&d=2A0B")
        else:
            _http(cl, 404, "text/plain", "404")
    except Exception as e:
        _note_err("web", e)
    finally:
        cl.close()

def start_web():
    global _srv, _ap
    _ap = network.WLAN(network.AP_IF)
    _srv = socket.socket()
    _srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    _srv.bind(("0.0.0.0", WEB_PORT))
    _srv.listen(3)
    _srv.setblocking(False)
    log("Web: http://%s:%d/" % (_ap.ifconfig()[0], WEB_PORT))

# ============================================================
# Background Poller (staggered, non-blocking)
# ============================================================
# Only DIDs observed from ABRP are polled. Intervals are milliseconds.
_POLL_LIST = (
    (0x307B, 0x028C, 1000), (0x307B, 0x1E3B, 1000),
    (0x307B, 0x1E3D, 1000), (0x307B, 0x7448, 2000),
    (0x307B, 0xF40D, 2000), (0x307B, 0x2A0B, 5000),
    (0x307B, 0x1E32, 30000),
    (0x3076, 0x0364, 2000), (0x3076, 0x210E, 2000),
    (0x3076, 0x295A, 30000),
    (0x1010, 0x2AB2, 10000), (0x1010, 0x2AB8, 2000),
    (0x1046, 0x2609, 10000), (0x1046, 0x2613, 10000),
)

# Backoff state for unverified DIDs (NRC/timeout -> double interval up to max)
_POLL_BACKOFF = {}  # (target, did) -> backoff duration in ms
_POLL_MAX_BACKOFF = 60000  # 60s max backoff
_UNVERIFIED_DIDS = {0xF40D, 0x2A0B, 0x0364, 0x295A, 0x210E, 0x1E32, 0x2613}

_poll_idx = 0
_last_poll = 0
_last_vnci = 0
_last_auto = 0
_last_gc = 0
_POLL_LAST = {}

# --- Включение DoIP на VNCI (порт 13400 закрыт, пока DoIP не включён через веб-интерфейс) ---
_DOIP_ENABLE_PATH = "/cgi-bin/formular.fcgi?FORM_ID=AVMOD&REQ_TYPE=N&FORM_TRIGGER=submit&DOIPset=1"
_en_st = 0        # 0 = ждём/проверяем порт, 1 = запрос отправлен, ждём открытия 13400
_en_t = 0
_en_chk = 0
_en_tries = 0
_en_sock = None

def _en_close():
    global _en_sock
    if _en_sock is not None:
        try: _en_sock.close()
        except Exception: pass
        _en_sock = None

def vnci_doip_step(ip):
    """Вызывается, пока DoIP-сессии нет. True = DoIP ещё не готов, опрос DID пропускаем."""
    global _en_st, _en_t, _en_chk, _en_tries, _en_sock
    now = time.ticks_ms()
    if time.ticks_diff(now, _en_chk) < (2000 if _en_st == 1 else 5000):
        return _en_st == 1
    _en_chk = now
    if _probe(ip, DOIP_PORT, 0.3) == 0:
        if _en_st == 1:
            log("DoIP enabled on VNCI")
        _en_close(); _en_st = 0; _en_tries = 0
        return False
    if _en_st == 0:
        if _en_tries >= 3:
            if time.ticks_diff(now, _en_t) < 60000:
                return True  # пауза между сериями попыток
            _en_tries = 0
        _en_tries += 1
        _en_t = now
        _en_close()
        s = None
        try:
            s = socket.socket()
            s.settimeout(0.6)
            s.connect((ip, 80))
            s.send(("GET %s HTTP/1.0\r\nHost: %s\r\nConnection: close\r\n\r\n" % (_DOIP_ENABLE_PATH, ip)).encode())
            s.setblocking(False)
            _en_sock = s
            _en_st = 1
            log("VNCI: enable DoIP, try", _en_tries)
        except OSError as e:
            log("VNCI enable err:", e)
            if s is not None:
                try: s.close()
                except Exception: pass
        return True
    # _en_st == 1: ответ VNCI не обязателен, ждём открытия порта до 25 с
    if _en_sock is not None:
        try:
            d = _en_sock.recv(32)
            log("VNCI http:", bytes(d[:12]) if d else "closed")
            _en_close()
        except OSError:
            pass  # данных ещё нет
    if time.ticks_diff(now, _en_t) > 25000:
        _en_close(); _en_st = 0
    return True

def poll_step():
    global _poll_idx, _last_poll, _last_vnci, doip, vnci_ip
    now = time.ticks_ms()
    if time.ticks_diff(now, _last_poll) < POLL_STAGGER_MS:
        return
    _last_poll = now
    
    if vnci_ip is None and time.ticks_diff(now, _last_vnci) > 10000:
        _last_vnci = now
        find_vnci()
        if vnci_ip and (doip is None or doip.ip != vnci_ip):
            doip = DoIPClient(vnci_ip)
    
    if doip is None: return
    if not doip.connected and vnci_doip_step(doip.ip):
        return
    
    # Find next DID that's due for polling (respecting interval and backoff)
    for _ in range(len(_POLL_LIST)):
        target, did, interval = _POLL_LIST[_poll_idx]
        _poll_idx = (_poll_idx + 1) % len(_POLL_LIST)
        
        # Check backoff
        backoff = _POLL_BACKOFF.get((target, did), 0)
        if backoff > 0:
            due = time.ticks_add(_POLL_LAST.get((target, did), 0), backoff)
            if time.ticks_diff(now, due) < 0:
                continue  # still in backoff (длительность хранится до первого успеха)
        
        # Check interval
        last_polled = _POLL_LAST.get((target, did), 0)
        if time.ticks_diff(now, last_polled) < interval:
            continue
        _POLL_LAST[(target, did)] = now
        
        max_age = _cache_ttl(target)
        if did_cache.get(target, did, max_age) is not None:
            return
        
        st, data = doip.read_did(target, did, POLL_IO_TIMEOUT)
        if st == "ok":
            did_cache.set(target, did, data)
            if LOG_POLL:
                log("Poll 0x%04X 0x%04X: %dB" % (target, did, len(data)))
            # Сброс backoff только при успехе
            if (target, did) in _POLL_BACKOFF:
                del _POLL_BACKOFF[(target, did)]
        elif st in ("disc", "to", "nack", "nrc", "pending"):
            # "disc" = нет соединения с VNCI: причина уже в логе (DoIP conn err), не засоряем кольцо
            # и не включаем backoff, иначе после подключения DID будут ждать до 60 с
            if st != "disc":
                log("Poll 0x%04X 0x%04X: %s" % (target, did, st))
            if st != "disc" and did in _UNVERIFIED_DIDS:
                prev = _POLL_BACKOFF.get((target, did), 0) or interval
                new_backoff = min(_POLL_MAX_BACKOFF, prev * 2)
                _POLL_BACKOFF[(target, did)] = new_backoff
                log("Backoff 0x%04X 0x%04X: %dms" % (target, did, new_backoff))
            # Повторный поиск VNCI только после нескольких РЕАЛЬНЫХ неудачных подключений
            if doip.fails >= VNCI_MAX_FAILURES:
                log("VNCI unreachable (%d), rescan" % doip.fails)
                doip.close()
                vnci_ip = None
                doip = None
        return  # Only one network operation per call

# ============================================================
# Main
# ============================================================
def loop_once():
    web_poll()
    handle_queued()
    if vnci_active():
        poll_step()
    handle_queued()

def main():
    global _ap, _last_auto, _last_gc, _wdt, want_read
    led = Pin(8, Pin.OUT)
    load_vin()
    ble_up()
    if not _ap:
        _ap = network.WLAN(network.AP_IF)
    if not _ap.active():
        # AP уже поднят из main.py - повторно не перенастраиваем (иначе клиентов может выбросить)
        _ap.active(True)
        _ap.config(essid=AP_SSID, password=AP_PASS, authmode=network.AUTH_WPA2_PSK,
                   channel=AP_CHANNEL, max_clients=AP_MAX_CLIENTS)
    start_web()
    adv()
    log("Ready BLE:%s VIN:%s SIM:%s MP:%d IDF:%s" % ("OK" if ble_ok else "OFF", VIN or "none", "ON" if sim_on else "OFF", gc.mem_free(), idf_mem()))

    # Watchdog: перезагрузка, если цикл завис дольше WDT_TIMEOUT_MS
    try:
        from machine import WDT
        _wdt = WDT(timeout=WDT_TIMEOUT_MS)
    except Exception:
        _wdt = None

    _last_blink = time.ticks_ms()
    if ble_ok: ble.irq(ble_irq)

    while True:
        try:
            loop_once()
        except (StopIteration, KeyboardInterrupt):
            raise
        except Exception as e:
            _note_err("loop", e)
        feed()

        now = time.ticks_ms()
        if time.ticks_diff(now, _last_blink) >= 1000:
            led.value(not led.value()); _last_blink = now
        if want_read:
            want_read = False
            if vnci_active(): do_read()
            _last_auto = now
        elif AUTO_READ_VIN and vnci_active() and VIN is None and conn_h is None and time.ticks_diff(now, _last_auto) > 20000:
            _last_auto = now; do_read()
        if time.ticks_diff(now, _last_gc) >= 5000:
            gc.collect(); _last_gc = now
        time.sleep_ms(20)

if __name__ == "__main__":
    main()