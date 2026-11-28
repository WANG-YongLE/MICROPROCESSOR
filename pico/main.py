# main.py - Raspberry Pi Pico W (MicroPython): Wi-Fi display bridge for the PIC18F4520 Tetris
#
# The PIC runs the whole game. The Pico W only listens to the PIC's UART TX and forwards
# every byte, unchanged, to the phones / laptops connected to its Wi-Fi hotspot.
#
#   PIC RC6/TX (25) -- 2.2k --+-- Pico GP1 / UART0 RX (pin 2)
#                             |
#                            3.3k
#                             |
#   PIC GND -----------------+-- Pico GND (pin 3)      5 V -> 3.0 V, GP pins are NOT 5 V tolerant
#
# Browser side: join Wi-Fi SSID below, open http://192.168.4.1
#   GET /        -> tetris_vs_monitor.html (stored on the Pico next to this file)
#   GET /events  -> Server-Sent Events, one "data: <base64>" message per UART chunk.
#                   The page decodes it and feeds the same frame parser it uses for Web Serial,
#                   so checksum checking and resync still happen in the browser.

import asyncio
import binascii
import os
import time

import network
from machine import UART, Pin

SSID = 'TETRIS-PIC'
PASSWORD = 'tetris2026'          # WPA2 needs at least 8 characters
PAGE = 'tetris_vs_monitor.html'
PORT = 80

uart = UART(0, baudrate=115200, bits=8, parity=None, stop=1, rx=Pin(1), tx=Pin(0), rxbuf=4096)
led = Pin('LED', Pin.OUT)
clients = []                     # StreamWriters of open /events connections
stats = {'bytes': 0}


def start_ap():
    ap = network.WLAN(network.AP_IF)
    ap.config(essid=SSID, password=PASSWORD)
    ap.active(True)
    while not ap.active():
        time.sleep_ms(100)
    ip = ap.ifconfig()[0]
    print('Wi-Fi', SSID, '/', PASSWORD, ' ->  http://%s/' % ip)
    return ip


async def uart_task():
    """Read whatever the PIC sent and push it to every browser."""
    blink = 0
    while True:
        n = uart.any()
        if not n:
            await asyncio.sleep(0.01)
            continue
        data = uart.read(min(n, 1024))
        if not data:
            continue
        stats['bytes'] += len(data)
        blink += 1
        led.value((blink >> 3) & 1)        # LED flickers while frames arrive
        msg = b'data: ' + binascii.b2a_base64(data) + b'\n'   # b2a_base64 ends with "\n"
        for w in list(clients):
            try:
                w.write(msg)
                await w.drain()
            except Exception:
                if w in clients:
                    clients.remove(w)


async def send_page(writer):
    try:
        size = os.stat(PAGE)[6]
    except OSError:
        writer.write(b'HTTP/1.1 500 Error\r\nContent-Type: text/plain\r\n\r\n'
                     b'Upload tetris_vs_monitor.html to the Pico first.\r\n')
        return
    writer.write(('HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n'
                  'Content-Length: %d\r\nConnection: close\r\n\r\n' % size).encode())
    with open(PAGE, 'rb') as f:
        while True:
            chunk = f.read(1024)
            if not chunk:
                break
            writer.write(chunk)
            await writer.drain()


async def handle(reader, writer):
    events = False
    try:
        req = (await reader.readline()).split()
        path = req[1] if len(req) > 1 else b'/'
        while True:                        # skip the request headers
            h = await reader.readline()
            if not h or h == b'\r\n':
                break
        if path.startswith(b'/events'):
            events = True
            writer.write(b'HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n'
                         b'Cache-Control: no-cache\r\nConnection: keep-alive\r\n\r\nretry: 1000\n\n')
            await writer.drain()
            clients.append(writer)
            print('viewer connected, total', len(clients))
            while writer in clients:       # uart_task removes it when the phone goes away
                await asyncio.sleep(1)
            return
        if path in (b'/', b'/index.html', b'/' + PAGE.encode()):
            await send_page(writer)
        else:
            writer.write(b'HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n')
        await writer.drain()
    except Exception as e:
        print('http error', e)
    finally:
        if writer in clients:
            clients.remove(writer)
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass
        if events:
            print('viewer left, total', len(clients))


async def main():
    start_ap()
    await asyncio.start_server(handle, '0.0.0.0', PORT)
    print('web server on port', PORT)
    await uart_task()


if __name__ == '__main__':
    asyncio.run(main())
