"""
main.py - запуск боевой прошивки: радио первым, затем abrp_prod
"""
import gc
import time

# --- Сон: когда VNCI нет (машина выключена) ---------------------------------
SLEEP_ENABLED = True         # False = никогда не спать
SLEEP_MS = 45000             # длительность глубокого сна
WAKE_WINDOW_MS = 20000       # после пробуждения ждём VNCI это время (он должен найти сеть ESP32 и подключиться), иначе снова спим
IDLE_SLEEP_AFTER_MS = 300000 # после включения или потери VNCI ждём 5 мин, потом спим

# --- Адрес VNCI: "" = искать автоматически в сети ESP32, иначе фиксированный (например, "192.168.4.2") ---
VNCI_IP = ""

# --- Сеть ESP32: ESP32 раздаёт Wi-Fi, VNCI подключается к ней (режим WLAN Infrastructure) ---
AP_SSID = "dlink_id"
AP_PASS = "CHANGE_ME"        # тот же пароль, что на VNCI/телефоне (минимум 8 символов)
AP_CHANNEL = 6
AP_MAX_CLIENTS = 4            # телефон + VNCI + ноутбук + запас (больше = меньше свободной памяти)
AP_TXPOWER = None            # если Wi-Fi нестабилен на SuperMini, попробуйте 8.5
AUTO_RESET = True            # при аварии перезагрузиться; на время отладки поставьте False


def mem(tag):
    gc.collect()
    try:
        import esp32
        info = esp32.idf_heap_info(esp32.HEAP_DATA)
        print(tag, "| IDF free:", sum(h[1] for h in info), "| max:", max(h[2] for h in info), "| MP:", gc.mem_free())
    except Exception:
        print(tag, "| MP:", gc.mem_free())


import bluetooth
import network

mem("start")
try:
    ble = bluetooth.BLE()
    ble.active(True)
    print("BT on")
except OSError as e:
    print("BT fail:", e)

try:
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=AP_SSID, password=AP_PASS, authmode=network.AUTH_WPA2_PSK,
              channel=AP_CHANNEL, max_clients=AP_MAX_CLIENTS)
    if AP_TXPOWER is not None:
        try:
            ap.config(txpower=AP_TXPOWER)
            print("tx:", AP_TXPOWER)
        except Exception:
            pass
    print("AP:", AP_SSID, ap.ifconfig()[0])
except OSError as e:
    print("AP fail:", e)

mem("radio ready")

try:
    import abrp_prod
    abrp_prod.VNCI_IP = VNCI_IP
    abrp_prod.SLEEP_ENABLED = SLEEP_ENABLED
    abrp_prod.SLEEP_MS = SLEEP_MS
    abrp_prod.WAKE_WINDOW_MS = WAKE_WINDOW_MS
    abrp_prod.IDLE_SLEEP_AFTER_MS = IDLE_SLEEP_AFTER_MS
    abrp_prod.main()
except KeyboardInterrupt:
    raise
except Exception as e:
    print("FATAL:", e)
    try:
        import sys
        sys.print_exception(e)
        with open("crash.txt", "w") as f:   # читать по USB после аварии
            sys.print_exception(e, f)
    except Exception:
        pass
    if AUTO_RESET:
        time.sleep(5)
        import machine
        machine.reset()
