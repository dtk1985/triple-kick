# TRIPLE KICK

Kick drum firmware for the **HAGIWO 019/022/023 triple oscillator** board as
built by [Testbild-synth](https://github.com/Testbild-synth/HAGIWO_arduino_oscillator)
- the same 4 HP Arduino Nano board the original triple VCO firmware runs on.
Flash it and the module stops being a VCO: it becomes a bass drum synth, an
808-flavoured kick with a tunable body, a sweep-depth attack control, an accent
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
| A3 | decay pot | P1 pot |
| A4 | decay CV | P1 CV jack |
| A1 | sweep pot | P2 pot |
| A5 | sweep CV | P2 CV jack |
| A6 | accent in | gain input |
| A2 | trigger in | mode CV jack |
| D4, D5 | drive switch | mode switch |
| D6, D7, D8 | RGB LED (green, blue, red) | LEDs |
| D9, D10 | audio out | audio out |

This pin map was verified on a v1.0 board; the upstream design files are rev 1.1,
which assigns the two pot pins the other way round.

The two pot BODIES sit on each other's footprints on this board, the two jacks do
not: the P1 pot is on A3 while its jack is on A4, the P2 pot is on A1 with its jack
on A5. The four `..._PIN` defines at the top of the sketch are the only place to
change that.

## Controls

| control | what it does |
| --- | --- |
| pitch pot | body frequency, 35-100 Hz, exponential, so the whole travel is useful. |
| pitch CV | 1 V/oct, sampled at every trigger, so the kick follows a sequence. |
| decay pot | 90-1800 ms, exponential. The pot means what it says: the envelope lasts about that long. The bottom of the travel is still a kick rather than a tick. |
| decay CV | adds up to 60 % of extra decay. |
| sweep pot | how far above the body the attack starts, 1x (no sweep, a plain sine) to 4.5x (a hard snap). The start frequency is capped at 700 Hz: pushed into the kHz range the sine table only has a handful of samples per cycle and the reconstruction turns into the crackle this firmware used to have. |
| sweep CV | adds to the sweep depth, in the same units. |
| accent in | accents the hit. What is watched is the edge: a gate that goes high around the trigger accents that hit (+6 dB on the body, about +4 dB at the very peak, which is where the shaper's knee rounds it off; ramped in over ~2 ms so it does not click). The jack is normalled to 5 V, so an unpatched one never rises and accents nothing, a cable with no gate accents nothing, and nothing lingers after the cable is pulled. The gate may arrive slightly after the trigger: the analog reading trails the control cycle by a few milliseconds, so the boost lands just inside the attack. |
| trigger in | any gate on the mode jack; a rising edge fires, with a 4 ms debounce so a bouncing edge cannot double-hit. The edge is caught by a pin change interrupt and, as a safety net, by polling the pin at the control rate, so even a very short trigger lands. Note that this is edge triggered on purpose: a gate that never falls again is one hit, not one hit per step, so a sequencer that holds its outputs high for longer than the step spacing will look like it is skipping steps. |
| switch | drive, climbing along the positions: one end is nearly untouched (a soft knee that only rounds the peaks), the middle drives 2x into that knee, the other end is 4x into a hard clip -- the harshest. Which physical position is which depends on how the switch is mounted, so flip the three `drive_mode` lines in `read_switch()` if yours climbs the other way. |
| LED | a 180 ms flash (D8 red + D6 green) on each trigger, dark otherwise. The LED on this board lights on a HIGH pin, so `LED_ACTIVE_LOW` is off; flip it for a board wired the other way. |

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

Size: 8704 bytes of flash (28 %), 868 bytes of RAM (42 %).

## How it differs from the original triple VCO firmware

* one sine oscillator with a pitch sweep whose depth is a front panel control,
  so the attack transient comes from the sweep rather than from a second
  oscillator (an added high frequency click at this audio rate is a handful of
  samples per cycle, and it buzzed instead of sharpening the attack)
* envelope and sweep times are real milliseconds (Mozzi's `ADSR` takes ms, and
  its `Line` takes a step count - the sweep derives its steps from `AUDIO_RATE`)
* the gain input is an accent input: a cable resting low on it accents every
  hit, a gate on it accents the hit it fires with
* the mode CV jack is repurposed as the trigger input

## Tweaking

Everything worth touching is a `#define` or `constexpr` at the top of
`hagiwo_triple_kick.ino`: pitch range, the sweep depth range and its 700 Hz
ceiling, decay range, envelope fractions, the mix headroom (`BODY_MIX_NUM` and
`OUTPUT_SHIFT`, which also decide how loud the accent can get before the shaper
flattens it -- keep the shaper's knee above the body's peak or it will swallow the
accent), the accent edge threshold, window and boost, the drive amounts,
trigger debounce, LED flash length.

The pitch, decay and sweep CVs are read across two alternating control cycles and
sampled at the trigger, so a CV that changes on the very same clock edge as the
gate can lag by one control cycle (about 8 ms). A CV that has already settled when
the gate arrives, which is the usual case, is read exactly.

## Credits

* hardware: HAGIWO (original design), Testbild-synth (through-hole board and
  original firmware)
* audio: Mozzi
* MIT licensed, see LICENSE
