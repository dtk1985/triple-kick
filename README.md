# TRIPLE KICK

Kick drum firmware for the **HAGIWO 019/022/023 triple oscillator** board as
built by [Testbild-synth](https://github.com/Testbild-synth/HAGIWO_arduino_oscillator)
- the same 4 HP Arduino Nano board the original triple VCO firmware runs on.
Flash it and the module stops being a VCO: it becomes a bass drum synth, an
808-flavoured kick with a tunable body, a separate click, a VCA on the gain
input and a three-position drive switch.

## Hardware

* the triple oscillator board, v1.0 or v1.1 (Arduino Nano / ATmega328, FT232R
  or CH340 clone)
* [Mozzi](https://sensorium.github.io/Mozzi/) 2.0.4 or newer
* the standard panel: pitch pot, P1 pot, P2 pot, five jacks, the three-position
  switch, the RGB LED

## Pin map

| pin | function | original firmware |
| --- | --- | --- |
| A0 | pitch pot | FRQ pot |
| A7 | pitch CV, 1 V/oct | V/oct input |
| A1 | decay pot | P1 pot |
| A4 | decay CV | P1 CV jack |
| A3 | click pot | P2 pot |
| A5 | click CV | P2 CV jack |
| A6 | gain CV (VCA) | gain input |
| A2 | trigger in | mode CV jack |
| D4, D5 | drive switch | engine switch |
| D6, D7, D8 | RGB LED | LEDs |
| D9, D10 | audio out | audio out |

## Controls

| control | what it does |
| --- | --- |
| pitch pot | body frequency, 35-100 Hz, exponential, so the whole travel is useful. The attack sweeps down from 3.5x the body frequency. |
| pitch CV | 1 V/oct, sampled at every trigger, so the kick follows a sequence. |
| decay pot | 20-1200 ms, exponential. The pot means what it says: the envelope lasts about that long. |
| decay CV | adds up to 60 % of extra decay. |
| click pot | level of the click burst, 0-100 %. The click is *added* to the body, so turning it up never thins the body out. |
| click CV | adds to the click level, in the same units. |
| gain CV | VCA. The jack is normalled, so nothing patched means wide open. Patch a CV to duck or accent the kick. |
| trigger | any gate on the mode jack; a rising edge fires, with a 4 ms debounce so a bouncing edge cannot double-hit. |
| switch | drive: position 1 clean, middle soft knee, position 3 hard clipping. |
| LED | purple flash on a trigger, red when the gain input is close to wide open. On power-up it lights red, green and blue one after another, so you can check which channel is which on your board. |

## Build and flash

```
arduino-cli core install arduino:avr
arduino-cli lib install Mozzi

./flash.sh            # autodetects the port, tries both bootloaders
./flash.sh /dev/ttyUSB0
```

or by hand:

```
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old hagiwo_triple_kick
arduino-cli upload  -p /dev/ttyUSB0 --fqbn arduino:avr:nano:cpu=atmega328old hagiwo_triple_kick
```

The Nano clones on these boards usually carry the old bootloader. If the upload
stops with `not in sync: resp=0x00`, add `:cpu=atmega328old` to the FQBN
(`flash.sh` tries both for you). On a CH340 board it is the same story.

Size: 9376 bytes of flash (30 %), 931 bytes of RAM (45 %).

## How it differs from the original triple VCO firmware

* two oscillators - a sine body with a pitch sweep, plus a separate click
  oscillator, each with its own envelope
* the click is added to the body instead of crossfaded into it
* envelope and sweep times are real milliseconds (Mozzi's `ADSR` takes ms, and
  its `Line` takes a step count - the sweep derives its steps from `AUDIO_RATE`)
* the gain input works as a VCA, exactly like the original gain input
* the mode CV jack is repurposed as the trigger input

## Tweaking

Everything worth touching is a `#define` or `constexpr` at the top of
`hagiwo_triple_kick.ino`: pitch range and sweep ratio, decay range, envelope
fractions, click frequency and level, output headroom (`OUTPUT_SHIFT`, 2 is hot,
3 is 6 dB quieter), trigger debounce, LED flash length.

## Credits

* hardware: HAGIWO (original design), Testbild-synth (through-hole board and
  original firmware)
* audio: Mozzi
* MIT licensed, see LICENSE
