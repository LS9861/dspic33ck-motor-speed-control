# archive/ina228 — the unused I2C driver

Kept for reference, **not compiled**.

## What it is

`ina228.c` / `ina228.h` — a polled I2C driver for the TI INA228 voltage/current sensor,
written for the dsPIC in MPLAB X.

## Why it is not used

The dsPIC's I2C path was blocked by the toolchain:

| Attempt | Result |
|---|---|
| `C Function Call` block | the blockset's mask init fails on any parameter change |
| MATLAB Function + `coder.ceval` | needs an S-function mex that R2018a will not build |
| fuse `ALTI2C1 = ON` (always emitted) | forces I2C1 onto RB8/RB9, not the pins that were wired |

The sensor therefore runs on an **ESP32-C3** which reads it and forwards the values to the
dsPIC over UART2 (`test/ina228_bridge/`). That path works and is what the project uses.

## If you ever want to re-enable it

1. Put `ina228.c` / `ina228.h` back in `matlab/simulink/`.
2. In the model: **Configuration Parameters → Custom Code → Additional source files** =
   `ina228.c`, or `set_param(mdl,'CustomSource','ina228.c')`.
3. Add the call from a block that can reach C — which is the problem this folder documents.

The blockset cannot tokenize a path with a subfolder, which is why the files cannot stay here
and remain compiled.
