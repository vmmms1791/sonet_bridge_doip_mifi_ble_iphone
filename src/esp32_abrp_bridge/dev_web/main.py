"""
firmware_candidate/main.py - Launcher: radio FIRST, then load abrp_bridge
"""
import gc
import time

AP_SSID = "dlink_id"
AP_PASS = "CHANGE_ME"        # тот же пароль, что на VNCI/телефоне (минимум 8 символов)
AP_CHANNEL = 6
AP_MAX_CLIENTS = 4           # ноутбук + телефон + VNCI + запас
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
    import abrp_bridge
    abrp_bridge.main()
except KeyboardInterrupt:
    raise
except Exception as e:
    print("FATAL:", e)
    try:
        import sys
        sys.print_exception(e)
        with open("crash.txt", "w") as f:   # доступно на странице /crash после перезагрузки
            sys.print_exception(e, f)
    except Exception:
        pass
    if AUTO_RESET:
        time.sleep(5)
        import machine
        machine.reset()
