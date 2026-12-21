# XDrive Mini V1.0 rehearsal

Embassy STM32F405RG peripherals, interrupt scheduling and USB
profiling with gate-off reset to the factory bootloader.
Keep EN_GATE and the six bridge pins low. Never assign the bridge pins
to TIM1 or enable its outputs in this target.
Keep all formatting and USB work outside the control interrupts.
