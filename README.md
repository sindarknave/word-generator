# Booga Word Generator

A VCV Rack module inspired by the classic HP 8006A Word Generator test instrument. 

## Features

- 16/32-bit word generation modes
- Adjustable clock rate with CV control
- CV and Gate outputs for both words
- First bit and last bit triggers
- PRN (Pseudo-Random Number) mode with probability control
- Single-cycle trigger option
- Adjustable word length

## Timing

- CV holds the bit that played on the last step. A set bit also sends a 10 V gate for 1 ms or until the next step, whichever comes first. Invert acts immediately.
- Word Length sets the number of bits per row. Its CV adds 1.5 bits per volt, rounded to the nearest bit, with a final range of 1 to 16. In 32-bit mode, A and B trade places for the second half of the cycle. FIRST and LAST mark the whole cycle.
- Mode and length changes take effect on a step. If a shorter cycle puts the next step past the end, Auto wraps to the beginning and Single plays the new final bit and stops.
- With an external clock, the Single Cycle button or trigger plays the first bit immediately. A simultaneous clock edge counts once. With the internal clock, playback begins on the next rising edge.
- Reset clears active pulses and queues bit 1. The internal clock starts a new period. In Single mode, send a new start to play again.

## Building and testing

From the plugin directory, point `RACK_DIR` at the extracted Rack 2 SDK and run the build and headless tests.

```sh
make RACK_DIR=/path/to/Rack-SDK
make test RACK_DIR=/path/to/Rack-SDK
```

If you build Rack from source, the Makefile also detects this directory layout.

```
cd Rack/plugins
git clone https://github.com/sindarknave/word-generator.git
cd word-generator
make
```

## Panel artwork

Edit `res/WordGeneratorText.svg` and keep the control positions in `WordGeneratorWidget` aligned in millimeters.
To regenerate the outlined panel, install Inkscape and the bold weights of IBM Plex Sans and Space Grotesk, then run `./convert_svg.sh`.
Commit both SVGs. Rack loads `res/WordGenerator.svg` and doesn't need either font installed.

## License

This project is licensed under the MIT License - see the LICENSE file for details. 
