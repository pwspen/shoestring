# XDrive Mini V1.0 bench

Embassy STM32F405RG peripherals, control interrupts and paired USB.
Boot and reset with the bridge disabled. Only the ADC handler may enable
EN_GATE or complementary PWM. Keep fault shutdown independent of USB.
The test exercises PWM pins with EN_GATE low. Require verified driver
configuration and stationary offset calibration before powered PWM.
Keep all formatting and USB work outside the control interrupts.
