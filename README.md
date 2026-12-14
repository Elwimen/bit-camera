# Bit camera

Live video from an **ESP32-CAM** (AI-Thinker, OV2640) to the **CircuitMess Bit**, with no router or access point: the camera broadcasts JPEG frames as raw 802.11 data frames and the Bit receives them in promiscuous mode.

```
OV2640 -> JPEG 160x120 -> chunks (1400 B, "BCAM" header) -> esp_wifi_80211_tx, ch 13, 24 Mb/s
   -> Bit: promiscuous RX -> reassemble -> ROM TJpgDec -> 128x128 LCD  (-> USB -> PC viewer)
Bit A button -> "BCMD" frames (6 Mb/s, sent 5x, LED state not toggle) -> ESP32-CAM flash LED
```

Measured: ~45–50 fps decoded on the Bit, 0–6 % frame loss, about -55..-65 dBm at desk range.

## Parts

| Path | What |
|---|---|
| `esp32-cam-tx/` | ESP32-CAM transmitter (PlatformIO, Arduino). Serial 115200: `c<1-13>` channel, `q<5-63>` JPEG quality, `r<0-2>` size QQVGA/HQVGA/QVGA. |
| [`bit-spectrum/…/bit_camrx.c`](https://github.com/Elwimen/bit-spectrum/blob/bit-ui/main/targets/esp32s3/bit_camrx.c) | Bit receiver: **camera RX** mode of the bit-spectrum firmware (settings → Mode → `<Camera>` → A, or byte `C` over USB). A = flash LED, Menu tap = search channels, Left/Right = channel, B = status line, Menu hold = back. |
| `viewer/bit_camview.py` | PC window (pygame): the Bit forwards each JPEG over USB. Keys: L LED, ←/→ channel, M search, S snapshot, R record MJPEG, F fullscreen, Q quit. |

## Flashing the ESP32-CAM

From the browser: **[ESP32 web flasher](https://elwimen.github.io/esp-web-flasher/)** → *Bit camera transmitter* (hold IO0, tap RST, connect with "already in bootloader"). Or locally:


The common CH340 adapters cannot auto-reset it: hold **IO0**, tap **RST**, release, then

```sh
cd esp32-cam-tx && pio run -t upload      # upload_flags = --before=no_reset
```

and tap **RST** to run. Feed it 5 V; open its serial port with DTR/RTS released.

The 2.4 GHz broadcasts must stay within your local short-range-device rules (EU: 2400–2483.5 MHz, 100 mW EIRP for wideband data).

## License

MIT, see [LICENSE](LICENSE). The Bit-side receiver is part of [Elwimen/bit-spectrum](https://github.com/Elwimen/bit-spectrum) (GPL-3.0, a fork of ESP-SDR). Not affiliated with CircuitMess or Espressif.
