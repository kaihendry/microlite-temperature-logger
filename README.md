# microlite: Linux CLI for the Fourier/Fourtec MicroLite USB temperature logger

Download readings to CSV from a [Fourier Systems / Fourtec MicroLite](https://www.fouriersystems.com/products/usb_logger/data_logger.php) (MicroLite I, CP2102 USB serial) and configure, start and stop it, without Windows or MicroLab Lite.

Tested with firmware 2.02. Not affiliated with Fourier Systems / Fourtec / Dickson. MicroLite II (USB HID) uses a different protocol and is not supported.

`microlite.py` is a single file with no dependencies. Run it directly with `uv`, or with any
Python 3.10 or newer.

```bash
./microlite.py --wait status                 # plug the logger in when asked
./microlite.py --wait download -o temps.csv --raw temps.bin
./microlite.py decode temps.bin -o temps.csv --drop-outliers 10   # offline re-decode
./microlite.py stop
./microlite.py setup --interval 600 --comment "Fridge" --start now --yes   # erases memory
./microlite.py run
```

`--start` accepts `now` (sends Run), `button` (logging starts when you press the logger's
button), or an ISO time such as `2026-12-07T08:00`. `-v` hex-dumps the serial traffic.

**The logger only answers for a short time after it is plugged in.** If you get
"logger did not answer", unplug it, run the command with `--wait`, and plug it back in.

## Permissions (one-off)

`/dev/ttyUSB0` belongs to the `uucp` group. Choose one:

```bash
sudo usermod -aG uucp $USER          # then log out and back in
# or: a udev rule that also gives it a stable name, /dev/microlite
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", TAG+="uaccess", SYMLINK+="microlite"' \
  | sudo tee /etc/udev/rules.d/60-microlite.rules && sudo udevadm control --reload
```

The udev rule matches every CP210x adapter, not just the logger.

## Protocol (MicroLite I, "ML1")

This was reverse-engineered from `MicroLabAPI.dll` (DataSuite) and MicroLab Lite 3.65, and
checked against USB captures of the vendor software running in Windows.

* **Link:** CP2102, 38400 8N1, DTR on, RTS off.
* **Commands:** `EB 92 <op> <sum8>`.
  * `F0` status
  * `55` download
  * `AA` run
  * `44` stop
  * `72` / `73` display °C / °F
  * `70` test mode
* **Wake:** if `F0` gets no answer, switch to 600 baud and send `EB 92 56 D3`. The reply is
  `E5 04 7C FF`. Then go back to 38400 baud.
* **Status reply (67 bytes):** `E5 A5 5A`, then these fields:

  | Bytes | Field |
  |---|---|
  | 1 | length (`40`) |
  | 1 | reply type |
  | 1 | firmware (`hi.lo`) |
  | 2 | sample count (BE) |
  | 6 | clock Y M D h m s (month bit 4 = UTC flag) |
  | 1 | flags (bit 1 °F, bit 3 cyclic, bit 4 timer, bit 5 push-to-run, bit 6 test) |
  | 2 | interval in seconds (BE) |
  | 2+2 | high and low alarm |
  | 32 | comment |
  | 4 | serial number |
  | 2 | NTC offset |
  | 1 | battery % |
  | 1 | capacity in K samples |
  | 1 | spike/average |
  | 4 | reserved |
  | 1 | sum8 of all previous bytes |

* **Download reply:** a status block (type `01`), then `ceil(count/80)` packets of
  245 bytes each:

  | Bytes | Field |
  |---|---|
  | 4 | `E5 04 6B <seq>` |
  | 240 | data |
  | 1 | sum8 |

  The data area is a run of 12-byte records:
  * a 4-byte packed time (`YYYYYYMM MMDDDDDH HHHHmmmm mmSSSSSS`, year counted from 2000)
  * four 16-bit big-endian ADC samples, taken at `t`, `t+i`, `t+2i` and `t+3i`.
* **ADC to °C:** piecewise-linear over a 126-point NTC table covering -40…+85 °C. Firmware
  2.01 and later uses one table, 2.00 another. Both tables are embedded in the script.
* **Setup (60 bytes):**

  | Bytes | Field |
  |---|---|
  | 3 | `EB 92 0F` |
  | 6 | time Y M D h m s (no UTC flag: bit 4 of the month overflows into the year in data records) |
  | 1 | flags (bit 2 always set) |
  | 2 | interval (BE) |
  | 2+2 | alarms (`int`, `hundredths \| 0x80` if negative) |
  | 32 | comment (NUL-padded) |
  | 6 | timer-start time |
  | 1 | spike/average |
  | 4 | zero |
  | 1 | sum8 |

  Setup starts a new session, which erases the stored readings.

The vendor software rejects a whole download if any record timestamp goes backwards
("Download was aborted because of corrupted data"). This CLI keeps everything up to that
point and warns about the rest.

## Status

Verified on a real logger: status, download, decode, setup (`--start now`), run and stop.
Not yet verified: `--start button` and timed start.

## Licence

MIT
