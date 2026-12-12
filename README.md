# TRIPLE KICK

Kick drum firmware for the **HAGIWO 019/022/023 triple oscillator** board as
built by [Testbild-synth](https://github.com/Testbild-synth/HAGIWO_arduino_oscillator)
- the same 4 HP Arduino Nano board the original triple VCO firmware runs on.
Flash it and the module stops being a VCO: it becomes a bass drum synth, an
808-flavoured kick with a tunable body, a separate click, an accent input and a
three-position drive switch.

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
| A3 | decay pot | P2 pot |
| A4 | decay CV | P1 CV jack |
| A1 | click pot | P1 pot |
| A5 | click CV | P2 CV jack |
| A6 | accent in | gain input |
| A2 | trigger in | mode CV jack |
| D4, D5 | drive switch | engine switch |
| D6, D7, D8 | RGB LED | LEDs |

The two pot BODIES are mounted swapped on this board, the two jacks are not:
decay is the A3 pot with the A4 jack, click the A1 pot with the A5 jack. The four
`..._PIN` defines at the top of the sketch are the only place to change that.
| D9, D10 | audio out | audio out |

## Controls

| control | what it does |
| --- | --- |
| pitch pot | body frequency, 35-100 Hz, exponential, so the whole travel is useful. The attack sweeps down from 3.5x the body frequency. |
| pitch CV | 1 V/oct, sampled at every trigger, so the kick follows a sequence. |
| decay pot | 20-1200 ms, exponential. The pot means what it says: the envelope lasts about that long. |
| decay CV | adds up to 60 % of extra decay. |
| click pot | level of the beater tick, 0-100 %. A 1200 Hz burst with a 6 ms envelope, *added* to the body so turning it up never thins the body out. Keep the frequency low and the burst short: at this audio rate a higher click is only a few samples per cycle and the PWM staircase turns it into a buzz. |
| click CV | adds to the click level, in the same units. |
| accent in | accents the hit. The jack is normalled to 5 V, so unpatched is a normal hit; a cable patched with no gate is a normal hit too; a gate that is high at that trigger accents it (+4.9 dB and a brighter click). The firmware only treats the input as patched once it has seen it low, otherwise the normalled 5 V would accent everything. |
| trigger | any gate on the mode jack; a rising edge fires, with a 4 ms debounce so a bouncing edge cannot double-hit. |
| switch | drive, in the original engine order: chord is nearly untouched (a soft knee that only rounds the peaks), additive drives 2x into that knee, FM 4x into a hard clip -- the harshest. |
| LED | a 180 ms orange flash on each trigger, dark otherwise. The LED on this board lights on a HIGH pin, so `LED_ACTIVE_LOW` is off; flip it for a board wired the other way. |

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

Size: 9170 bytes of flash (29 %), 931 bytes of RAM (45 %).

## How it differs from the original triple VCO firmware

* two oscillators - a sine body with a pitch sweep, plus a separate click
  oscillator, each with its own envelope
* the click is added to the body instead of crossfaded into it, with the mix
  scaled so a full click cannot clip the output
* envelope and sweep times are real milliseconds (Mozzi's `ADSR` takes ms, and
  its `Line` takes a step count - the sweep derives its steps from `AUDIO_RATE`)
* the gain input is an accent input: a cable resting low on it accents every
  hit, a gate on it accents the hit it fires with
* the mode CV jack is repurposed as the trigger input

## Tweaking

Everything worth touching is a `#define` or `constexpr` at the top of
`hagiwo_triple_kick.ino`: pitch range and sweep ratio, decay range, envelope
fractions, click frequency and level, the mix headroom (`BODY_MIX_NUM` and
`OUTPUT_SHIFT`), the accent threshold and boost, the drive amounts per switch
position, trigger debounce, LED flash length. The body and the click are mixed
so that a full click still fits the +/-8191 range -- overshooting that range is
what used to make the click crackle.

## Credits

* hardware: HAGIWO (original design), Testbild-synth (through-hole board and
  original firmware)
* audio: Mozzi
* MIT licensed, see LICENSE
