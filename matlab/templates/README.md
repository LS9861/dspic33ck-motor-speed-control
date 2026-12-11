# MCHP Simulink template (MATLAB R2018a, dsPIC33CK)

Copy `mchp_tmf_template.slx`, rename it for your project, then:

1. Open the Microchip Master block and select your exact dsPIC33CK part
   (default: 33CK64MC105).
2. Add your peripherals (PWM, ADC, Digital IO, UART, ...) from the
   MPLAB Device Blocks library.
3. Put your project parameters in a `param.m` next to the model, or anywhere
   on the MATLAB path. The PreLoadFcn runs `param` automatically if it exists.
4. Build.

## Keep this target on R2018a

Adding or editing the Master block can silently switch the model to the
toolchain-compliant target, which fails on R2018a inside
`coder.make.Builder/getCustomToolchainOptionMacros` (`$(MDFP)` macro).
After changing the chip, verify the Code Generation settings:

```
SystemTargetFile          = MCHP_dsPIC_stf.tlc
TemplateMakefile          = MCHP_dsPIC.tmf
UseToolchainInfoCompliant = off
```

On MATLAB R2018b or newer the TC target can be used again.
