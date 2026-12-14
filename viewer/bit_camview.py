#!/usr/bin/env python3
"""Live window for the ESP32-CAM video received by the CircuitMess Bit.

    python3 tools/bit_camview.py [--port /dev/ttyACM0] [--scale 4] [--record out.mjpeg]

The Bit (camera RX mode) forwards each complete JPEG over USB. A Bit in
another mode is switched to camera RX automatically.

Keys:  L  flash LED on/off      Left/Right  channel      M  search channel
       S  save snapshot (PNG)   R  start/stop recording   F  fullscreen    Q/Esc quit
"""
import argparse
import io
import struct
import sys
import time
import zlib

import pygame
import serial

def _s3_open(port, baudrate=115200, timeout=None):
    """Open an ESP32-S3 USB-Serial/JTAG port WITHOUT resetting the chip.
    RTS=1 with DTR=0 resets the S3; pyserial's default open passes through that
    state. Lines here go (1,1) -> (1,0) -> (0,0)."""
    s = serial.Serial(baudrate=baudrate, timeout=timeout)
    s.port = port
    s.dtr = True
    s.rts = False
    s.open()
    s.dtr = False
    return s

SYNC = b"BJPG"


def open_port(name, wait=30):
    deadline = time.time() + wait
    while True:
        try:
            s = _s3_open(name, 115200, timeout=0.02)
            s.dtr = False
            s.rts = False
            return s
        except (serial.SerialException, OSError):
            if time.time() > deadline:
                raise SystemExit(f"{name}: Bit not found")
            time.sleep(0.3)


def identify(s):
    for _ in range(3):
        s.reset_input_buffer()
        s.write(b"I\n")
        seen = b""
        t0 = time.time()
        while time.time() - t0 < 1.0:
            seen += s.read(4096)
            i = seen.find(b"MODE ")
            if i >= 0 and b"\n" in seen[i:]:
                return seen[i + 5:seen.index(b"\n", i)].decode(errors="replace").strip()
    return None


def connect(name):
    s = open_port(name)
    for _ in range(3):
        mode = identify(s)
        if mode == "camrx":
            s.write(b"V")
            return s
        print(f"Bit is in {mode or 'unknown'} mode, switching to camera RX...", file=sys.stderr)
        s.write(b"C")
        s.close()
        time.sleep(3)
        s = open_port(name)
    raise SystemExit("could not switch the Bit to camera RX mode")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--scale", type=int, default=4, help="window size = image size x scale")
    ap.add_argument("--record", help="append every frame to this .mjpeg file")
    a = ap.parse_args()

    ser = connect(a.port)
    pygame.init()
    pygame.display.set_caption("BiT camera")
    screen = pygame.display.set_mode((160 * a.scale, 120 * a.scale + 28), pygame.RESIZABLE)
    font = pygame.font.SysFont("monospace", 16, bold=True)
    clock = pygame.time.Clock()

    buf = bytearray()
    img = None
    rssi = led = ch = loss = 0
    frames = 0
    fps = 0.0
    t_fps = time.time()
    last_frame_t = 0.0
    rec = open(a.record, "ab") if a.record else None
    bad = 0

    def send(cmd):
        try:
            ser.write(cmd)
        except (serial.SerialException, OSError):
            pass

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                k = ev.key
                if k in (pygame.K_q, pygame.K_ESCAPE):
                    running = False
                elif k == pygame.K_l:
                    send(b"a")
                elif k == pygame.K_LEFT:
                    send(b"l")
                elif k == pygame.K_RIGHT:
                    send(b"r")
                elif k == pygame.K_m:
                    send(b"m")
                elif k == pygame.K_f:
                    pygame.display.toggle_fullscreen()
                elif k == pygame.K_s and img is not None:
                    name = time.strftime("bitcam-%Y%m%d-%H%M%S.png")
                    pygame.image.save(img, name)
                    print("saved", name, file=sys.stderr)
                elif k == pygame.K_r:
                    if rec:
                        rec.close()
                        rec = None
                        print("recording stopped", file=sys.stderr)
                    else:
                        name = time.strftime("bitcam-%Y%m%d-%H%M%S.mjpeg")
                        rec = open(name, "ab")
                        print("recording to", name, file=sys.stderr)

        try:
            buf += ser.read(65536)
        except (serial.SerialException, OSError):
            print("Bit disconnected, reconnecting...", file=sys.stderr)
            ser.close()
            ser = connect(a.port)
            continue

        while True:
            i = buf.find(SYNC)
            if i < 0:
                del buf[:-3]
                break
            if i:
                del buf[:i]
            if len(buf) < 12:
                break
            n = struct.unpack_from("<I", buf, 4)[0]
            if n == 0 or n > 65536:
                del buf[:4]
                continue
            if len(buf) < 12 + n + 4:
                break
            rssi, led, ch, loss = struct.unpack_from("<bBBB", buf, 8)
            jpeg = bytes(buf[12:12 + n])
            crc = struct.unpack_from("<I", buf, 12 + n)[0]
            del buf[:12 + n + 4]
            if zlib.crc32(jpeg) != crc:
                bad += 1
                continue
            try:
                img = pygame.image.load(io.BytesIO(jpeg), "f.jpg").convert()
            except pygame.error:
                bad += 1
                continue
            if rec:
                rec.write(jpeg)
            frames += 1
            last_frame_t = time.time()

        now = time.time()
        if now - t_fps >= 1.0:
            fps = frames / (now - t_fps)
            frames = 0
            t_fps = now

        w, h = screen.get_size()
        screen.fill((0, 0, 0))
        if img is not None:
            iw, ih = img.get_size()
            sc = min(w / iw, (h - 28) / ih)
            view = pygame.transform.smoothscale(img, (int(iw * sc), int(ih * sc)))
            screen.blit(view, ((w - view.get_width()) // 2, (h - 28 - view.get_height()) // 2))
        live = now - last_frame_t < 1.0
        text = (f"ch{ch}  {fps:4.1f} fps  loss {loss}%  {rssi} dBm  {'LED ON' if led else 'led off'}"
                f"{'  REC' if rec else ''}" if live else "waiting for frames... (M: search)")
        screen.blit(font.render(text, True, (120, 255, 120) if live else (255, 200, 0)), (8, h - 24))
        pygame.display.flip()
        clock.tick(120)

    send(b"v")
    if rec:
        rec.close()
    pygame.quit()


if __name__ == "__main__":
    main()
