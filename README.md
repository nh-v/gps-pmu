# gps-pmu

Single-phase phasor measurement unit using a Teensy 4.1 and an Adafruit Ultimate GPS. Measures frequency, ROCOF, magnitude and phase angle of a wall outlet, with every sample timestamped to GPS time.

Currently a working breadboard prototype. Next is validating against a signal generator and doing a PCB for the analog front end.

## How it works

The Teensy samples A0 at 7680 Hz (128 samples per 60 Hz cycle) and stamps each sample with the 600 MHz cycle counter. The GPS PPS pulse triggers an interrupt that records the cycle counter at the start of each UTC second, and the GPRMC sentence gives which second it was.

On the laptop, sample time within a second is

```
t = (sample_cyc - pps_cyc) / (next_pps_cyc - pps_cyc)
```

Using the measured cycles per second instead of assuming 600 MHz cancels out the Teensy crystal error, so timing is locked to GPS.

Each second gets split into 60 cycles and each cycle gets a one-cycle DFT referenced to the top of the second. Off-nominal frequency makes the phasor angle rotate, so frequency comes from the slope of the angle over the second. Results print every second, get logged to `pmu_log.csv`, and frequency is plotted live.

Magnitude is currently peak value in raw ADC counts (not calibrated yet).

## Serial format

```
S,<cyc>,<adc>   sample
P,<cyc>         PPS edge
D,<count>       samples dropped since last PPS
T,$GPRMC,...    GPS time
```

## Wiring

| Teensy 4.1 | |
|---|---|
| A0 | analog front end output (0-3.3 V) |
| 2 | GPS PPS |
| 0 (RX1) | GPS TX |
| 1 (TX1) | GPS RX |

Don't connect mains to the Teensy directly. The front end isolates and scales it.

## Running

Firmware: Arduino IDE + Teensyduino, board Teensy 4.1, upload `firmware/pmu_firmware/pmu_firmware.ino`.

Host: set `PORT` in `host/pmu_reader.py`, close the serial monitor, then

```
pip install -r host/requirements.txt
python host/pmu_reader.py
```
