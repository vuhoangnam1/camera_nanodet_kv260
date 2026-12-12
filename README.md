# Camera Surveillance and Alert System on Kria KV260 (NanoDet-Plus on PL)

## Overview

A real-time surveillance system built on the Kria KV260 Vision AI Starter Kit with a Logitech USB webcam.
The data flow is PS → PL → PS:

- **PS** (ARM Cortex-A53, Ubuntu 22.04 + PYNQ, Python): captures 640×480 frames, prepares the network input in DDR, decodes the detections (boxes + NMS) and draws the on-screen text.
- **PL**, IP `nanodet`: NanoDet-Plus INT8 accelerator. It runs the 131 layers of the network from descriptors stored in DDR (pointwise, depthwise / max-pool and element-wise engines, AXI4 master through S_AXI_HP0_FPD).
- **PL**, IP `alarm_core`: background subtraction on a 160×120 grayscale thumbnail, object naming from the NanoDet detections, alarm decision, two push buttons and one LED on Pmod J2.

The screen shows `SYSTEM MONITOR`, `THR: XX%` and `WARNING: <OBJECT>` when the changed area exceeds the threshold.

Detected classes, in alarm priority order: `human` > `watch` > `balo` > `mug` > `mask`. An object outside these classes is shown as `UNIDENTIFIED`.

## Repository structure

| Folder | Content |
|---|---|
| `rtl/nanodet` | NanoDet-Plus accelerator IP (`nnd_top`, `nnd_seq`, `nnd_pw`, `nnd_dw`, `nnd_ew`, `nnd_axi_rd`, `nnd_axi_wr`, ...) packaged with `component.xml` |
| `rtl/alarm_core` | Alarm IP (`alarm_core_top`, `alarm_engine`, `alarm_button`, `alarm_ram`) packaged with `component.xml` |
| `tb` | Testbenches: `tb_nnd.sv` (with `axi_mem_model.sv`), `tb_alarm_core.sv`, `tb_alarm_scenarios.sv` |
| `sim_vectors` | DDR memory images and expected results for `tb_nnd` (`unit`, `net128`) |
| `constraints` | `kv260_pmod.xdc` (buttons and LED on Pmod J2) |
| `vivado_project` | Vivado 2022.1 project (`camera_nanodet.xpr`) and block design `camera_bd` |
| `output` | Bitstream `camera_bd_wrapper.bit`, `camera_bd_wrapper.hwh`, timing and utilization reports |
| `models_train` | Trained model: files for the PL (`nanodet_desc.bin`, `nanodet_weights.bin`, `nanodet_meta.json`), training logs, reports and checkpoint |
| `python` | Program on the kit: `camera_detect_nanodet_pl.py`, `nanodet_hw.py` |

## Hardware

- Kria KV260 Vision AI Starter Kit
- Logitech USB webcam
- 2 push buttons and 1 LED on a breadboard, connected to Pmod J2
  - P1 (H12): `key_inc` - raise threshold by 10%
  - P3 (E10): `key_dec` - lower threshold by 10%
  - P5 (D10): `led_out` - LED through a 330 Ω resistor to GND
  - Hold both buttons for 1.5 s to relearn the background

## Run on the kit

Copy to `/home/ubuntu/Desktop`:

- `camera_bd_wrapper/camera_bd_wrapper.bit` and `camera_bd_wrapper.hwh` (from `output`)
- `models/nanodet_desc.bin`, `models/nanodet_weights.bin`, `models/nanodet_meta.json` (from `models_train/nanodet_kv260_results/models_pl`)
- `camera_detect_nanodet_pl.py` and `nanodet_hw.py` (from `python`)

Then in a terminal on the Ubuntu desktop:

```bash
sudo su
xmutil unloadapp
source /etc/profile.d/pynq_venv.sh
cd /home/ubuntu/Desktop
python3 camera_detect_nanodet_pl.py
```

Press `ESC` to exit.

## Vivado project

Open `vivado_project/camera_nanodet.xpr` with Vivado 2022.1 (part `xck26-sfvc784-2LV-c`).
The project uses `rtl/nanodet` and `rtl/alarm_core` as IP repositories and `constraints/kv260_pmod.xdc`.
Generated folders (`.runs`, `.sim`, `.gen`, `.cache`, `.ip_user_files`) are not tracked; Vivado regenerates them.

## Tools

Vivado 2022.1, Verilog / SystemVerilog, Ubuntu 22.04, PYNQ, Python 3, OpenCV, NumPy. The model (NanoDet-Plus-m, 640×480 input) is trained on Google Colab.
