# Controllers

Experimental controller implementations live here, one folder per controller.

```
controllers/
├── pi/               baseline PI + feedforward (currently embedded in matlab/simulink/ctrl_12Vmotor_PI.slx (or ctrl_12Vmotor_MPC.slx))
├── mpc/              explicit MPC (planned, v2.x)
└── nn/               small neural-network controller (planned, v2.x)
```

## Rules for a new controller

To keep the comparison fair, every controller must:

1. consume the same inputs: `n_ref`, `n_shaft_f`, `err`, `en`, `man`;
2. produce a duty command in `0.0 … 0.9`;
3. run at the same sample time (`T_sample = 0.01 s`);
4. be selectable from the plotter without changing the protocol (mode/flags byte);
5. be documented with: structure, parameters, tuning method, and measured step response.

## Versioning

| Change | Version bump |
|---|---|
| new controller variant added | MINOR if it reuses the PI architecture, MAJOR if the structure changes |
| parameter tuning only | MINOR |
| protocol / pin change | MAJOR |
