# FOC CAN Console (GUI)

Desktop control & telemetry front end for the STM32H755 BLDC board over CAN.
PyQt5 + matplotlib GUI, python-can backend.

## Protocol
`foc_can.py` mirrors `src/common/settings.h` — keep the two in lockstep.

| Dir | ID | Payload |
|-----|-----|---------|
| PC→MCU | `0x100` | b0 opcode: 0 disable, 1 enable, 2 clear-fault, 3 speed-off, 4 cal, 5 hcal, 6 arm-off, 7 enc-zero, 8 enc-absolute |
| PC→MCU | `0x101` | int16 LE, Iq in **mA** |
| PC→MCU | `0x102` | int16 LE, speed in **RPM** |
| PC→MCU | `0x103` | arm target: int32 LE centideg, then int16 LE speed cap in **motor RPM** (0 = firmware default) |
| MCU→PC | `0x200` | flags, hall\|dir, speed_rpm, iq_ref_mA, iq_mA (100 Hz) |
| MCU→PC | `0x201` | Ia_mA, Ib_mA, Ic_mA, theta_e_centideg |
| MCU→PC | `0x202` | cal result (one-shot): type, ok, off_a/b/c |
| MCU→PC | `0x203` | TMAG5273 encoder: angle_centideg u16, speed_0.1dps i16, turns i16, status (b0 ok, b2:1 variant), magnitude |
| MCU→PC | `0x204` | arm PID: status u8, bits (b0 active, b1 enc_ok, b2 reached), target 0.1°, pos 0.1°, out **motor RPM** |

Status flags in `0x200` byte 0: b0 enabled, b1 speed-mode, b2 block-mode, b3 fault,
b4 arm-position mode.

## Target angle mode
Set an **Angle** and a speed **cap** in the Control tab and press **Go**. The board runs
an outer PID on the TMAG encoder position whose speed demand is clamped to the cap, and
releases the drive once it has settled inside `ARM_POS_TOL_DEG` — after which the arm
free-wheels. The encoder plot overlays the target as a dashed red line.

### Angles are arm degrees, speeds are motor RPM
The angle is what the encoder reads. The cap is **raw motor shaft RPM**, which is not
the same currency, and deliberately so: the motor drives a 1:297 planetary and then a
second, larger stage whose ratio is not in any datasheet here. Until somebody measures
it there is no honest way to ask for arm °/s, so the cap is given in the one speed the
firmware actually knows.

As a feel for the scale, 8000 RPM (the default cap, and about all a 24 V bus will give)
comes out somewhere near 0.5 arm °/s, so a 5° move takes ten-odd seconds.

To measure the total, on the CLI:

```
enc zero      # start from a known place
arat          # mark
spd 3000      # run at a known motor speed...
              # ...wait until the arm has moved a few degrees
arat 3000     # close out: prints the total reduction and the second stage
dis
```

Put the answer in `ARM_TOTAL_RATIO` (`src/common/settings.h`) and `apos` will print the
arm-side equivalent of every speed next to the RPM. The PID gains are in motor RPM per
arm degree, so they do not change when the ratio is filled in — but they were guessed
against an assumed total, so expect to trim `apk` on the bench.

**Zero the encoder first.** Every position — the target, the travel limit, the plot — is
measured from the board's zero mark, and the raw TMAG angle at power-on is wherever the
magnet happens to sit. Press **Zero here** (or `enc zero` on the CLI) at the position you
want to call 0; without it the arm is almost certainly outside
`ARM_POS_MIN_DEG..MAX_DEG` already and every target comes back as `limit-error` in the
arm readout. **Absolute** (`enc abs`) drops the mark again. Neither is accepted while the
position loop is running — moving the origin under it would step its error by the whole
offset.

## Install
```bash
python3 -m pip install -r requirements.txt   # python-can (PyQt5/matplotlib already present)
```

## Run
```bash
python3 foc_can_gui.py                        # defaults: slcan /dev/ttyACM1 @ 500000
python3 foc_can_gui.py --demo                 # synthetic telemetry, no hardware
python3 foc_can_gui.py --backend socketcan --channel can0
```

### CANable in slcan mode without slcand (default — `/dev/ttyACM1`)
python-can's `slcan` backend can open the serial device directly — no `slcand`/`ip link`,
no can-utils. Ensure port access (`sudo usermod -aG dialout $USER`, re-login), then pick
backend **slcan**, channel **/dev/ttyACM1**, bitrate **500000**.

### Native SocketCAN (`can0`)
Bring the interface up once, then select **socketcan** in the GUI:
```bash
sudo ip link set can0 up type can bitrate 500000
```
Pick backend **socketcan**, channel **can0**, bitrate **500000**. If the CANable is in
slcan mode it first needs `slcand` to create `can0`:
```bash
sudo slcand -o -s6 -t hw /dev/ttyACM1 can0 && sudo ip link set can0 up   # -s6 = 500 kbps
```

## Using it
**Control tab**
- **DISABLE (E-STOP)** / **ENABLE** / **Clear fault** — motor on/off + fault reset.
- **Iq** spinbox + *Set Iq* — torque (current) command in A.
- **Spd** spinbox + *Set spd* / *Spd off* — closed-loop speed in RPM (engages speed mode).

**Calibration tab**
- **Calibrate ADC offsets (cal)** and **Calibrate Hall angles (hcal)** — trigger the same
  routines as the CLI `cal`/`hcal`. FOC must be disabled and the rotor free; hcal drives
  open-loop for ~5 s (telemetry pauses). Result (ok + ADC offsets) shows in the tab; the
  full report prints on the USART3 CLI.

Live plots: measured vs commanded speed, Iq ref vs measured, phase currents Ia/Ib/Ic,
and the TMAG5273 external encoder telemetry (angle + speed; OK/variant/turns/magnitude
in the telemetry panel). TMAG telemetry is never used as a motor speed reference.
The link auto-reconnects if the adapter drops. Cross-check readings against the USART3
CLI (`status`, `idq`, `hall`).
