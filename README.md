# grip_strength_analyser
STM32 project on a NUCLEO

This was made as a project for the lecture Embedded Systems at ETH.

What you need to play around with it:

- 1x Hall-Element (I did it with SS49E, but every sensor should suffice
                   just play around with the idle and raw max values)
- 1x strong magnets to trigger the Hall-Element
- 1x rubber ring to train gripstrength, then mount the Hall sensor and the 
  Magnets into this ring and you have your mechanical grip strength analyser.
- STM 32 microcontroller (Nucleo)

connect the sensor with the desired supply voltage, GND and the analog in if the adc and have fun :)

You can find the drivers for the Hall-Element in the "Drivers" subdirectory.