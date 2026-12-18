\# Bare-Metal 256-Microstep Stepper Driver (C11 / RP2040)



A deterministic, zero-library sinusoidal microstepping engine written in pure C11 for bipolar stepper motors. Designed to eliminate mechanical resonance and ISR timing jitter without floating-point arithmetic.



\## Architecture Highlights

\- \*\*Quarter-Wave Symmetry LUT:\*\* Compresses a 256-step sinusoidal cycle into a 65-byte Flash-resident lookup table (`const uint8\_t`), cutting ROM usage by 75%.

\- \*\*O(1) Deterministic ISR Execution:\*\* Reconstructs orthogonal Coil A ($\\sin\\theta$) and Coil B ($\\cos\\theta$) PWM duty cycles and H-Bridge polarities using pure integer bit-shifts and bitmasks (`>> 6`, `\& 0x3F`).

\- \*\*Direct Silicon Register Access:\*\* Includes bare-metal memory-mapped register control (`src/hal\_rp2040.c`) targeting RP2040 `SIO`, `PWM`, and `TIMER` peripheral blocks.



\## Host Verification \& Build

Run the automated host-side unit test bench to verify 90-degree phase orthogonality and constant current vector magnitude ($\\sqrt{I\_A^2 + I\_B^2} \\approx 255$):



```bash

gcc -Wall -Wextra -O2 src/microstep\_driver.c tests/test\_sim.c -o test\_sim.exe -lm

test\_sim.exe

```



\### Verified Output

\- \*\*Phase Orthogonality:\*\* Exact at 0°, 90°, 180°, and 270°.

\- \*\*Max Torque Vector Ripple:\*\* `1 LSB` (`<= 0.78%` deviation across all 256 microsteps).



