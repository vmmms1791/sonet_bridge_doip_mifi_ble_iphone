"""
scan_doip_targets.py -- какие блоки (логические адреса DoIP) отвечают через VNCI 6154A.

Зачем: ABRP/Car Scanner обращаются к блокам по CAN-адресам (0x76, 0x7B, 746>7B0...), а через
DoIP нужны логические адреса. Скрипт перебирает адреса и показывает, кто отвечает и что это
за блок (номер детали, название системы и т. д.). По результату свяжем запросы приложения
с реальными блоками.

Дополнительно (по умолчанию): у каждого ответившего блока читаются 14 DID, которые запрашивал
ABRP (по вашему stats.txt). По тому, какой блок отвечает положительно на какую группу DID,
видно, какому блоку соответствует 0x7B, 0x76, "746>7B0" и шлюз "710>77A". Отключается --no-abrp.

ТОЛЬКО ЧТЕНИЕ: используется UDS 0x22 (чтение идентификаторов F1xx). Ничего не записывается,
сессии и режимы блоков не меняются.

Установка: ничего (только стандартная библиотека Python 3).
Запуск:    python scan_doip_targets.py                    (IP VNCI ищется сам в сети 192.168.4.x)
           python scan_doip_targets.py 192.168.4.2        (если IP известен: он есть на странице моста)
Параметры: --range 0x1000-0x10FF,0x0001-0x00FF   диапазоны логических адресов (по умолчанию 0x1000-0x10FF)
           --targets 0x1067,0x1012               только эти адреса (быстрая проверка)
           --timeout 1.0                         ожидание ответа на один адрес, секунд
           --silent-timeout 5.0                  повтор молчащих адресов с большим таймаутом (0 = выкл.)
           --out doip_targets                    имя выходных файлов (.csv и .txt)
           --no-abrp                             не читать DID из запросов ABRP
           --extended                            для молчащих адресов сначала войти в сессию 10 03 (как VCTool)
           --activation 0x00                     тип активации маршрута DoIP (можно попробовать 0x01, 0xE0)

Перед запуском:
  - VNCI подключён к автомобилю, зажигание включено, VNCI подключён к сети dlink (мост);
  - закройте VCTool, отключите VPN;
  - НЕ нажимайте на странице моста "Прочитать VIN у VNCI", пока идёт сканирование: VNCI,
    скорее всего, держит одно DoIP-соединение.

ВНИМАНИЕ: пока идёт сканирование, сети автомобиля остаются активными и разряжают
12-вольтовую батарею. Подключите зарядное устройство или ограничьте диапазон.
"""
import argparse
import csv
import socket
import struct
import sys
import time
import urllib.request

TESTER_ADDR = 0x0E80
ACTIVATION_TYPE = 0x00      # тип активации маршрута DoIP (параметр --activation)
DOIP_PORT = 13400
# идентификаторы, которые читаем у ответивших блоков (стандартные F1xx)
IDS = [
    (0xF187, "номер детали"), (0xF189, "версия ПО"), (0xF18C, "серийный номер"),
    (0xF190, "VIN"), (0xF191, "номер железа"), (0xF197, "название системы"),
    (0xF19E, "имя ODX"), (0xF1A3, "версия железа"),
]
# DID, которые запрашивал ABRP (из таблицы запросов моста), по группам адресации
ABRP_GROUPS = [
    ("29 бит, блок 0x7B  (FC007B>17FE007B)", [0x1E3D, 0x1E3B, 0x028C, 0x7448, 0x2A0B, 0xF40D, 0x1E32]),
    ("29 бит, блок 0x76  (FC0076>17FE0076)", [0x210E, 0x295A, 0x0364]),
    ("11 бит, 710>77A    (шлюз)", [0x2AB2, 0x2AB8]),
    ("11 бит, 746>7B0", [0x2613, 0x2609]),
]
ACTIVATION_TEXT = {0x00: "неизвестный адрес тестера", 0x01: "все сокеты заняты",
                   0x02: "адрес тестера не совпадает с занятым сокетом", 0x03: "адрес тестера уже активен",
                   0x04: "нет аутентификации", 0x05: "нет подтверждения", 0x06: "тип активации не поддерживается"}
NACK_TEXT = {0x02: "неверный адрес источника", 0x03: "неизвестный адрес назначения",
             0x04: "диагностическое сообщение слишком большое", 0x05: "нет памяти",
             0x06: "цель недоступна", 0x07: "неизвестная сеть", 0x08: "ошибка транспортного протокола"}


# ---------- сеть ----------
def port_open(ip, port, timeout=2.0):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def find_vnci(subnet="192.168.4"):
    print("Ищу VNCI в сети %s.x (порт 80)..." % subnet)
    for i in range(2, 30):
        ip = "%s.%d" % (subnet, i)
        if port_open(ip, 80, 0.4):
            print("  найден:", ip)
            return ip
    return None


def enable_doip(ip):
    url = ("http://%s/cgi-bin/formular.fcgi?FORM_ID=AVMOD&REQ_TYPE=N"
           "&FORM_TRIGGER=submit&DOIPset=1" % ip)
    print("Включаю DoIP:", url)
    with urllib.request.urlopen(url, timeout=20) as r:
        print("  ответ VNCI:", r.status)


def ensure_doip(ip):
    if port_open(ip, DOIP_PORT):
        return True
    for n in range(1, 4):
        print("Попытка %d из 3: включаю DoIP" % n)
        try:
            enable_doip(ip)
        except Exception as e:
            print("  HTTP-переключение не удалось:", e)
        t = time.time()
        while time.time() - t < 25:
            if port_open(ip, DOIP_PORT):
                print("Порт 13400 открыт")
                return True
            time.sleep(2)
    return False


# ---------- DoIP ----------
def pkt(ptype, payload):
    return struct.pack(">BBHI", 0x02, 0xFD, ptype, len(payload)) + payload


def rx_exact(s, n):
    b = b""
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            raise ConnectionError("соединение закрыто")
        b += c
    return b


def rx(s):
    _, _, ptype, ln = struct.unpack(">BBHI", rx_exact(s, 8))
    return ptype, (rx_exact(s, ln) if ln else b"")


class Doip:
    def __init__(self, ip):
        self.ip = ip
        self.s = None

    def connect(self):
        self.close()
        self.s = socket.create_connection((self.ip, DOIP_PORT), timeout=5)
        self.s.sendall(pkt(0x0005, struct.pack(">HB4s", TESTER_ADDR, ACTIVATION_TYPE, b"\0" * 4)))
        t, p = rx(self.s)
        if t != 0x0006 or len(p) < 5 or p[4] not in (0x10, 0x11):
            code = p[4] if len(p) >= 5 else -1
            raise RuntimeError("активация маршрута (тип 0x%02X) отклонена: код 0x%02X (%s)"
                               % (ACTIVATION_TYPE, code & 0xFF, ACTIVATION_TEXT.get(code, "?")))

    def close(self):
        if self.s:
            try:
                self.s.close()
            except OSError:
                pass
            self.s = None

    def request(self, target, uds, timeout):
        """Возвращает ("ok", данные) | ("nack", код) | ("timeout", None)."""
        s = self.s
        s.sendall(pkt(0x8001, struct.pack(">HH", TESTER_ADDR, target) + uds))
        end = time.time() + timeout
        acked = False
        while True:
            left = end - time.time()
            if left <= 0:
                return ("timeout", None)
            s.settimeout(left)
            try:
                t, p = rx(s)
            except socket.timeout:
                return ("timeout", None)
            if t == 0x8003:                       # диагностический NACK
                return ("nack", p[4] if len(p) >= 5 else -1)
            if t == 0x8002:                       # подтверждение доставки
                acked = True
                end = max(end, time.time() + timeout)
                continue
            if t == 0x0007:                       # проверка активности
                s.sendall(pkt(0x0008, struct.pack(">H", TESTER_ADDR)))
                continue
            if t == 0x8001 and len(p) >= 4:
                sa = struct.unpack(">H", p[:2])[0]
                data = p[4:]
                if data[:1] == b"\x7f" and len(data) >= 3 and data[2] == 0x78:
                    end = time.time() + 5          # блок просит подождать
                    continue
                # ответ должен быть от этого блока и именно на эту службу (и DID для 0x22),
                # иначе это запоздалый ответ на предыдущий запрос -- пропускаем
                sid = uds[0]
                ok_pos = data[:1] == bytes([sid + 0x40]) and (sid != 0x22 or data[1:3] == uds[1:3])
                ok_neg = data[:2] == bytes([0x7F, sid])
                if sa != target or not (ok_pos or ok_neg):
                    continue
                return ("ok", (sa, data))


def ascii_or_hex(b):
    txt = bytes(b).decode("ascii", "ignore").strip("\x00 \r\n")
    if txt and all(32 <= ord(c) < 127 for c in txt):
        return txt
    return b.hex()


def read_ids(doip, target, timeout):
    out = []
    for did, name in IDS:
        st, val = doip.request(target, bytes([0x22, did >> 8, did & 0xFF]), timeout)
        if st == "ok":
            _, data = val
            if data[:3] == bytes([0x62, did >> 8, did & 0xFF]):
                out.append((did, name, ascii_or_hex(data[3:])))
            elif data[:1] == b"\x7f":
                pass                                # блок не поддерживает этот идентификатор
    return out


# ---------- разбор параметров ----------
def parse_ranges(text):
    res = []
    for part in text.split(","):
        a, b = part.split("-")
        res.append((int(a, 0), int(b, 0)))
    return res


def main():
    ap = argparse.ArgumentParser(description="Какие логические адреса DoIP отвечают через VNCI")
    ap.add_argument("ip", nargs="?", help="IP VNCI (по умолчанию ищется в сети 192.168.4.x)")
    ap.add_argument("--range", default="0x1000-0x10FF", help="диапазоны адресов, через запятую")
    ap.add_argument("--targets", default="", help="только эти адреса, через запятую")
    ap.add_argument("--timeout", type=float, default=1.0)
    ap.add_argument("--silent-timeout", type=float, default=5.0,
                    help="повторить молчащие адреса с этим таймаутом (0 = не повторять)")
    ap.add_argument("--out", default="doip_targets")
    ap.add_argument("--no-abrp", action="store_true")
    ap.add_argument("--extended", action="store_true",
                    help="для молчащих адресов сначала войти в расширенную сессию 10 03 (как VCTool)")
    ap.add_argument("--activation", default="0x00",
                    help="тип активации маршрута DoIP (0x00 по умолчанию; можно попробовать 0x01, 0xE0)")
    a = ap.parse_args()

    ip = a.ip or find_vnci()
    if not ip:
        print("VNCI не найден. Подключитесь к сети dlink и укажите IP (он есть на странице моста).")
        sys.exit(1)
    print("VNCI:", ip)
    if not ensure_doip(ip):
        print("Порт 13400 не открылся. Проверьте подключение VNCI к автомобилю.")
        sys.exit(1)

    if a.targets:
        targets = [int(x, 0) for x in a.targets.split(",")]
    else:
        targets = [t for lo, hi in parse_ranges(a.range) for t in range(lo, hi + 1)]
    print("Адресов для проверки: %d (таймаут %.1f с)" % (len(targets), a.timeout))

    global ACTIVATION_TYPE
    ACTIVATION_TYPE = int(a.activation, 0)
    doip = Doip(ip)
    doip.connect()
    found, silent, t0 = [], [], time.time()

    def ask(target, uds, timeout):
        try:
            return doip.request(target, uds, timeout)
        except (OSError, ConnectionError):
            print("  соединение потеряно, переподключаюсь...")
            time.sleep(1)
            doip.connect()
            return doip.request(target, uds, timeout)

    def report(target, sa, data):
        kind = "положительный" if data[:1] == b"\x62" else "отрицательный (блок есть)"
        print("0x%04X: ответ %s, от 0x%04X: %s" % (target, kind, sa, data.hex()))
        info = read_ids(doip, target, max(a.timeout, 2.0))
        for did, name, text in info:
            print("        %04X %-18s %s" % (did, name, text))
        found.append((target, sa, kind, info))

    for i, target in enumerate(targets, 1):
        st, val = ask(target, b"\x22\xF1\x87", a.timeout)
        if st == "ok":
            report(target, val[0], val[1])
        elif st == "timeout":
            silent.append(target)
            print("0x%04X: нет ответа" % target)
        # NACK (неизвестный адрес) -- молча пропускаем, их большинство
        if i % 50 == 0:
            print("  ... проверено %d из %d (%.0f с)" % (i, len(targets), time.time() - t0))

    if silent and a.silent_timeout > 0:
        print("\nПовторяю %d молчащих адресов с таймаутом %.0f с (блок мог спать или отвечать медленно)..."
              % (len(silent), a.silent_timeout))
        still = []
        for target in silent:
            if a.extended:
                st0, val0 = ask(target, b"\x10\x03", a.silent_timeout)
                if st0 == "ok":
                    print("0x%04X: сессия 10 03 -> %s" % (target, val0[1].hex()))
                else:
                    print("0x%04X: на 10 03 нет ответа" % target)
            st, val = ask(target, b"\x22\xF1\x87", a.silent_timeout)
            if st == "ok":
                report(target, val[0], val[1])
            else:
                still.append(target)
                print("0x%04X: по-прежнему нет ответа" % target)
        silent = still
    abrp_rows = []
    if not a.no_abrp and found:
        print("\nЧитаю DID из запросов ABRP у ответивших блоков (только чтение)...")
        for target, _, _, _ in found:
            for title, dids in ABRP_GROUPS:
                for did in dids:
                    st, val = ask(target, bytes([0x22, did >> 8, did & 0xFF]), max(a.timeout, 2.0))
                    if st == "ok":
                        _, data = val
                        if data[:3] == bytes([0x62, did >> 8, did & 0xFF]):
                            abrp_rows.append((target, title, did, "положительный", data[3:].hex()))
                        elif data[:1] == b"\x7f" and len(data) >= 3:
                            abrp_rows.append((target, title, did, "отказ NRC 0x%02X" % data[2], ""))
                        else:
                            abrp_rows.append((target, title, did, "прочее", data.hex()))
                    else:
                        abrp_rows.append((target, title, did, "нет ответа" if st == "timeout" else "NACK", ""))
    doip.close()

    # ---------- итог ----------
    print("\n===== Отвечают блоки: %d =====" % len(found))
    with open(a.out + ".txt", "w", encoding="utf-8") as ft, \
            open(a.out + ".csv", "w", encoding="utf-8-sig", newline="") as fc:
        w = csv.writer(fc, delimiter=";")
        w.writerow(["адрес DoIP", "ответил как", "результат", "идентификатор", "название", "значение"])
        for target, sa, kind, info in found:
            head = "0x%04X (ответил 0x%04X, %s)" % (target, sa, kind)
            print(head)
            ft.write(head + "\n")
            if not info:
                w.writerow(["0x%04X" % target, "0x%04X" % sa, kind, "", "", ""])
            for did, name, text in info:
                line = "    %04X %-18s %s" % (did, name, text)
                print(line)
                ft.write(line + "\n")
                w.writerow(["0x%04X" % target, "0x%04X" % sa, kind, "%04X" % did, name, text])
        if silent:
            note = "Без ответа (молчат, не NACK): " + ", ".join("0x%04X" % t for t in silent)
            print(note)
            ft.write(note + "\n")
    if abrp_rows:
        print("\n===== DID из запросов ABRP: какие блоки отвечают положительно =====")
        with open(a.out + "_abrp.csv", "w", encoding="utf-8-sig", newline="") as fa, \
                open(a.out + ".txt", "a", encoding="utf-8") as ft:
            w = csv.writer(fa, delimiter=";")
            w.writerow(["адрес DoIP", "группа ABRP", "DID", "результат", "данные"])
            for r in abrp_rows:
                w.writerow(["0x%04X" % r[0], r[1], "%04X" % r[2], r[3], r[4]])
            ft.write("\n===== DID из запросов ABRP =====\n")
            for title, dids in ABRP_GROUPS:
                lines = []
                for target, _, _, _ in found:
                    pos = [r for r in abrp_rows if r[0] == target and r[1] == title and r[3] == "положительный"]
                    if pos:
                        lines.append("    0x%04X: %d из %d положительных: %s" % (
                            target, len(pos), len(dids),
                            ", ".join("%04X=%s" % (r[2], r[4]) for r in pos)))
                head = title + (" -- отвечают:" if lines else " -- ни один блок не ответил положительно")
                print(head)
                ft.write(head + "\n")
                for ln in lines:
                    print(ln)
                    ft.write(ln + "\n")
        print("Матрица: %s_abrp.csv" % a.out)
    print("Сохранено: %s.txt и %s.csv" % (a.out, a.out))


if __name__ == "__main__":
    main()
