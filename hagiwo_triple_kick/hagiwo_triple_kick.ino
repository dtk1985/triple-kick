/*
  hagiwo-triple-kick
  ------------------
  Kick drum firmware for the Testbild-synth / HAGIWO "HAGIWO 019/022/023 Triple
  oscillator" 4 HP board -- the same hardware the original triple VCO firmware
  runs on. It turns that board into a bass drum synth: one sine oscillator with a
  pitch sweep, an accent input, a three-position drive switch and an RGB trigger
  LED. The attack transient comes from the sweep rather than from a separate
  click oscillator -- see the note on the sweep parameters.

  Pin map (follows the board and the original triple VCO firmware, NOT the
  outdated arduino_pins.txt in the old repository):

    A0  pitch pot      the original FRQ pot
    A7  pitch CV       the original V/oct input, sampled at each trigger
    A3  decay pot      the P1 pot (the two pot bodies are mounted swapped)
    A4  decay CV       the P1 CV jack
    A1  sweep pot      the P2 pot: pitch sweep depth
    A5  sweep CV       the P2 CV jack
    A6  accent in      the original gain input, now an accent input
    A2  trigger        the original mode CV jack, used as the trigger input
    D4  switch         drive switch, hard clip position (SW1 closed)
    D5  switch         drive switch, gentlest position (SW2 closed)
    D6  LED green
    D7  LED blue
    D8  LED red
    D9  audio out      Mozzi two-pin PWM, high bits
    D10 audio out      Mozzi two-pin PWM, low bits

  Timing notes (the traps that made earlier versions sound wrong):
   - Mozzi's ADSR takes its times in MILLISECONDS, and here its update() is
     called at the audio rate, so those values mean what they say.
   - Mozzi's Line does NOT take milliseconds: its third argument is a step
     count, and steps happen at whatever rate next() is called. The glide
     counts its steps from AUDIO_RATE, so a 25 ms sweep really is 25 ms.
   - The internal audio range on this target is +/-MOZZI_AUDIO_BIAS (+/-8191).
     Everything is mixed against that, and the final stage clips there.
   - mozziAnalogRead() is a queued read against a stack of NUM_ANALOG_INPUTS
     entries: queueing more channels per control cycle than the stack holds
     silently drops the last ones. read_inputs() therefore reads alternating
     groups of at most four channels.
   - The RGB LED is wired through a common anode on this board, so a channel
     lights when its pin is pulled LOW (LED_ACTIVE_LOW).
   - The drive switch keeps the original engine order -- FM / chord / additive,
     as read in the triple VCO firmware -- and maps those engines to drive
     amounts in the order he asked for: chord the gentlest, FM the harshest.
   - There is no click oscillator. A separate click burst at 1200-2200 Hz is
     only a few samples per cycle at this audio rate, and the staircase the PWM
     output rebuilds out of it is a buzz that swamps the kick instead of
     sharpening its attack. The sweep depth is the attack control instead: the
     same oscillator starting higher is both cleaner and more useful.
*/

#define MOZZI_AUDIO_MODE MOZZI_OUTPUT_2PIN_PWM
#define MOZZI_CONTROL_RATE 128

#include <Arduino.h>
#include <avr/interrupt.h>
#include <Mozzi.h>
#include <Oscil.h>
#include <ADSR.h>
#include <Line.h>
#include <tables/sin512_int8.h>

// ---------------------------------------------------------------- pin map --
#define PITCH_POT_PIN   A0
#define PITCH_CV_PIN    A7
// On this board the two pot bodies are mounted swapped but the two jacks are
// not: decay is the A3 pot with the A4 jack, the sweep pot is the A1 one with
// the A5 jack. Flip these four pins if a differently wired board shows up.
#define DECAY_POT_PIN   A3
#define DECAY_CV_PIN    A4
#define SWEEP_POT_PIN   A1
#define SWEEP_CV_PIN    A5
#define GAIN_CV_PIN     A6
#define TRIGGER_PIN     A2
#define SW_PIN_1         4
#define SW_PIN_2         5
#define LED_RED_PIN      8   // verified on the board: D8 red, D6 green, D7 blue
#define LED_GREEN_PIN    6
#define LED_BLUE_PIN     7

// ------------------------------------------------------------ parameters ---
// Pitch: the pot tunes the BODY frequency exponentially, the V/oct jack
// transposes it in octaves and the attack sweeps up from SWEEP_RATIO x body.
constexpr float BODY_FREQ_MIN   = 35.0f;   // Hz, pot fully left
constexpr float BODY_FREQ_MAX   = 100.0f;  // Hz, pot fully right
constexpr float SWEEP_RATIO_MIN = 1.0f;    // sweep pot fully left: no sweep, plain sine
constexpr float SWEEP_RATIO_MAX = 4.5f;    // sweep pot fully right: a hard snap
// Ceiling for the start frequency. A 512 cell sine table at 16384 Hz only gets
// about five samples per cycle by 3 kHz, and the staircase the PWM output rebuilds
// out of that is heard as crackle and grit -- exactly what a separate high
// frequency click burst used to do. Keep the sweep in the range a kick actually
// uses: a beater snap, not a high beep.
constexpr float SWEEP_START_MAX_HZ = 700.0f;
constexpr float PITCH_CV_OCTAVES = 5.0f;   // 1 V/oct across a 0-5 V jack

// Decay: exponential, so the pot is useful over its whole travel.
constexpr float DECAY_MIN_MS    = 90.0f;
constexpr float DECAY_MAX_MS    = 1800.0f;
constexpr float DECAY_CV_SPAN   = 0.6f;    // the jack can add up to 60 % more

// Attack sweep duration, tied to the decay so long kicks do not click.
constexpr uint16_t SWEEP_MIN_MS = 12;
constexpr uint16_t SWEEP_MAX_MS = 60;

// Body envelope, as fractions of the decay time (total = attack + decay).
constexpr uint16_t KICK_ATTACK_MS = 2;
constexpr float    ENV_D_FRACTION = 0.30f;
constexpr float    ENV_S_FRACTION = 0.35f;
constexpr float    ENV_R_FRACTION = 0.35f;
constexpr uint8_t  ENV_LEVEL_A    = 255;
constexpr uint8_t  ENV_LEVEL_D    = 128;
constexpr uint8_t  ENV_LEVEL_S    = 32;
constexpr uint8_t  ENV_LEVEL_R    = 0;

// Output. The body is mixed against the +/-8191 internal range and shifted by
// this, taking BODY_MIX_NUM/8 of full scale, so a normal hit does not clip and
// only an accented one reaches the shaper.
constexpr uint8_t  OUTPUT_SHIFT = 2;
constexpr uint8_t  BODY_MIX_NUM = 5;   // body share of full scale, out of 8:
                                        // leaves room for the accent to be louder

// Drive switch. Positions keep the engine order of the original triple VCO
// firmware (SW1 closed = FM, both open = chord, SW2 closed = additive); the
// drive amounts are mapped so chord is the gentlest and FM the harshest.
constexpr uint8_t  DRIVE_FM       = 0;   // harshest
constexpr uint8_t  DRIVE_CHORD    = 1;   // gentlest
constexpr uint8_t  DRIVE_ADDITIVE = 2;   // in between

// Accent input on A6, the original gain jack, normalled to 5 V. Nothing patched
// parks at full scale, so "the accent input is high at this trigger" alone cannot
// tell a patched gate from the normalled line: the input is only treated as
// patched once it has been seen low, and that is forgotten if it stays high.
// This accents the hits whose gate is actually high, instead of every hit while a
// cable is plugged in.
constexpr uint16_t ACCENT_RISE_COUNTS   = 200;      // a jump this big in one control cycle
                                                    // is a gate going high
constexpr uint32_t ACCENT_RISE_WINDOW_US = 20000;   // a rise within this of the trigger
                                                    // belongs to this hit
constexpr uint16_t ACCENT_Q8         = 512;      // 256 = no boost, 512 = about +6 dB, of
                                                 // which the shaper passes about +4 at the
                                                 // peak and the full boost at lower levels.
                                                 // The base level above is chosen so this
                                                 // boost is heard, not squashed by the shaper.

// The RGB LED on this board lights on a HIGH pin (common cathode). Idle is dark;
// the flash is long enough to read the colour.
constexpr bool LED_ACTIVE_LOW = false;

constexpr uint32_t TRIGGER_DEBOUNCE_US = 4000;  // ignore re-triggers inside this
constexpr uint32_t LED_FLASH_US        = 180000;

// ---------------------------------------------------------------- globals ---
ADSR<AUDIO_RATE, AUDIO_RATE> body_env;
Oscil<512, AUDIO_RATE> body_osc(SIN512_DATA);
Line<uint32_t> glide;                       // phase increment sweep

volatile bool trigger_event = false;
volatile bool last_trigger_state = false;
volatile uint32_t last_trigger_us = 0;
bool trigger_poll_state = false;

uint16_t pitch_pot = 0, decay_pot = 0, sweep_pot = 0;
uint16_t pitch_cv = 0, decay_cv = 0, sweep_cv = 0, gain_cv = 1023;

bool     accent_flag = false;                // this hit is accented
uint32_t accent_rise_us = 0;                 // when the accent input last jumped up
uint16_t accent_q8 = 256;                    // ramped level: 256 = normal, more = accented
uint8_t  drive_mode = DRIVE_CHORD;
uint32_t glide_steps = 0, glide_counter = 0;
float    sweep_depth = 3.5f;                 // set at each trigger
bool     led_active = false;
uint32_t led_end_us = 0;

// ------------------------------------------------------------------ led ----
// Only D6 has PWM on this board (Mozzi claims the timers behind 9, 10 and, in
// two-pin mode, 3 and 11), so the colours are switched, not dimmed: purple is
// red + blue lit together.
void setLed(bool r, bool g, bool b){
  const uint8_t on  = LED_ACTIVE_LOW ? LOW  : HIGH;
  const uint8_t off = LED_ACTIVE_LOW ? HIGH : LOW;
  digitalWrite(LED_RED_PIN,   r ? on : off);
  digitalWrite(LED_GREEN_PIN, g ? on : off);
  digitalWrite(LED_BLUE_PIN,  b ? on : off);
}

// ------------------------------------------------------------- helpers -----
inline float potNorm(uint16_t v){ return (float)v / 1023.0f; }

inline int16_t cleanClip(int32_t x){
  if (x >  8191) x =  8191;
  if (x < -8192) x = -8192;
  return (int16_t)x;
}

// Soft saturator: linear up to 7800, then a 1/8 slope, then a 1/64 slope. The
// linear part has to reach ABOVE the level a normal hit peaks at (the body takes
// BODY_MIX_NUM/8 of full scale, about 5060), otherwise the knee squashes every hit
// and eats the accent boost with it: with the knee at 7000 the accent landed 1.6 dB
// louder instead of 4. Keep this above the body's peak and above its accent.
inline int16_t softClip(int32_t x){
  int32_t s = (x < 0) ? -1 : 1;
  uint32_t a = (x < 0) ? (uint32_t)(-x) : (uint32_t)x;
  uint32_t y;
  if      (a <= 7800)  y = a;
  else if (a <= 14000) y = 7800 + ((a - 7800) >> 3);
  else                 y = 8575 + ((a - 14000) >> 6);
  if (y > 8191) y = 8191;
  return (int16_t)(s * (int32_t)y);
}

// Drive: extra gain first, then a clipper. The gentlest position is the soft
// knee with no extra gain, the harshest drives the signal hard into the clip.
inline int16_t hardDrive(int32_t x, uint8_t gain_shift){ return cleanClip(x << gain_shift); }

inline int16_t shape(int32_t x){
  if (drive_mode == DRIVE_FM)       return hardDrive(x, 2);   // x4 into the clip, harsh
  if (drive_mode == DRIVE_ADDITIVE) return softClip(x << 1);  // x2 into the soft knee
  return softClip(x);                                        // chord: nearly untouched
}

// -------------------------------------------------------------- read in ----
// At most four channels per control cycle: the Mozzi ADC stack holds
// NUM_ANALOG_INPUTS (8) entries and silently drops the overflow.
void read_inputs(){
  static uint8_t group = 0;
  group ^= 1;
  if (group == 0){
    pitch_pot = mozziAnalogRead(PITCH_POT_PIN);
    decay_pot = mozziAnalogRead(DECAY_POT_PIN);
    sweep_pot = mozziAnalogRead(SWEEP_POT_PIN);
  } else {
    pitch_cv  = mozziAnalogRead(PITCH_CV_PIN);
    decay_cv  = mozziAnalogRead(DECAY_CV_PIN);
    sweep_cv  = mozziAnalogRead(SWEEP_CV_PIN);
  }
  // The accent input is read EVERY cycle. Its gate goes high at the same instant
  // as the trigger, and the queued analog read hands back a value that is already
  // a control cycle old, so the only way to see that edge is to watch closely and
  // act on the jump: a gate that arrives with the trigger then accents the hit a
  // few milliseconds into it, which the level ramp in updateAudio smooths over.
  uint16_t previous = gain_cv;
  gain_cv = mozziAnalogRead(GAIN_CV_PIN);
  if (gain_cv > previous + ACCENT_RISE_COUNTS){
    accent_flag = true;
    accent_rise_us = mozziMicros();
  }
}

void read_switch(){
  bool sw1_open = digitalRead(SW_PIN_1);   // pull-ups: open = HIGH
  bool sw2_open = digitalRead(SW_PIN_2);
  if      (!sw1_open) drive_mode = DRIVE_FM;        // one end: hard clip
  else if (!sw2_open) drive_mode = DRIVE_CHORD;     // the other end: gentlest
  else                drive_mode = DRIVE_ADDITIVE;  // middle: in between
}

// ------------------------------------------------------------ the kick -----
void latch_and_start(float body_hz, float decay_ms, float sweep){
  sweep_depth = sweep;
  uint16_t d = (uint16_t)decay_ms;

  uint16_t t_d = (uint16_t)(d * ENV_D_FRACTION);
  uint16_t t_s = (uint16_t)(d * ENV_S_FRACTION);
  uint16_t t_r = (uint16_t)(d * ENV_R_FRACTION);
  if (t_d < 2) t_d = 2;
  if (t_s < 2) t_s = 2;
  if (t_r < 2) t_r = 2;

  body_env.setTimes(KICK_ATTACK_MS, t_d, t_s, t_r);
  body_env.setLevels(ENV_LEVEL_A, ENV_LEVEL_D, ENV_LEVEL_S, ENV_LEVEL_R);

  // pitch sweep: from body x sweep depth down to body, in real milliseconds
  float start_hz = body_hz * sweep_depth;
  if (start_hz > SWEEP_START_MAX_HZ) start_hz = SWEEP_START_MAX_HZ;
  uint16_t sweep_ms = (uint16_t)(decay_ms / 12.0f);
  if (sweep_ms < SWEEP_MIN_MS) sweep_ms = SWEEP_MIN_MS;
  if (sweep_ms > SWEEP_MAX_MS) sweep_ms = SWEEP_MAX_MS;

  uint32_t inc_start = body_osc.phaseIncFromFreq(start_hz);
  uint32_t inc_end   = body_osc.phaseIncFromFreq(body_hz);
  glide_steps = ((uint32_t)(AUDIO_RATE / 1000)) * sweep_ms;
  glide.set(inc_start, inc_end, glide_steps);
  glide_counter = glide_steps;

  body_env.noteOn();
}

void updateControl(){
  read_inputs();
  read_switch();

  // Second trigger path. The pin change interrupt catches the edge, but a very
  // short gate can already be over by the time the ISR reads the pin, and the
  // pulse is lost. Polling the level once per control cycle catches those; the
  // debounce in the ISR and here is shared, so one gate still means one hit.
  bool trig_now = digitalRead(TRIGGER_PIN);
  if (trig_now && !trigger_poll_state){
    uint32_t now = micros();          // same clock the ISR debounce uses
    if (now - last_trigger_us > TRIGGER_DEBOUNCE_US){
      trigger_event = true;
      last_trigger_us = now;
    }
  }
  trigger_poll_state = trig_now;

  if (led_active && mozziMicros() >= led_end_us){
    setLed(false, false, false);
    led_active = false;
  }

  if (trigger_event){
    trigger_event = false;

    // pitch: exponential body tuning, then the V/oct jack transposes it
    float n = potNorm(pitch_pot) + potNorm(pitch_cv) * (PITCH_CV_OCTAVES / 5.0f);
    float body_hz = BODY_FREQ_MIN * powf(BODY_FREQ_MAX / BODY_FREQ_MIN, n);
    if (body_hz < 20.0f)   body_hz = 20.0f;
    if (body_hz > 400.0f)  body_hz = 400.0f;

    // decay: exponential, and the CV adds up to DECAY_CV_SPAN of extra travel
    float d = potNorm(decay_pot) + potNorm(decay_cv) * DECAY_CV_SPAN;
    if (d > 1.6f) d = 1.6f;
    float decay_ms = DECAY_MIN_MS * powf(DECAY_MAX_MS / DECAY_MIN_MS, d);

    // sweep depth: how far above the body the attack starts, the CV adding to
    // the pot in the same 0..1 units
    float s = potNorm(sweep_pot) + potNorm(sweep_cv);
    if (s > 1.0f) s = 1.0f;
    float sweep = SWEEP_RATIO_MIN + s * (SWEEP_RATIO_MAX - SWEEP_RATIO_MIN);

    // Accent: a rise long before this trigger belongs to another step, so this hit
    // is plain. An unpatched jack (normalled to 5 V) never rises, so it can accent
    // nothing and cannot linger after the cable is pulled either.
    if ((mozziMicros() - accent_rise_us) > ACCENT_RISE_WINDOW_US) accent_flag = false;

    latch_and_start(body_hz, decay_ms, sweep);

    setLed(true, true, false);   // orange
    led_active = true;
    led_end_us = mozziMicros() + LED_FLASH_US;
  }
}

// ------------------------------------------------------------- audio -------
AudioOutput updateAudio(){
  body_env.update();

  if (glide_counter){
    body_osc.setPhaseInc(glide.next());
    glide_counter--;
  }

  int32_t body = (int32_t)((uint8_t)body_env.next()) * (int8_t)body_osc.next();

  int32_t mixed = (body * BODY_MIX_NUM) >> 3;        // body takes BODY_MIX_NUM/8 of full scale

  // into the +/-8191 range, then the accent boost, then the drive switch: the
  // shaper rounds off whatever overshoot that leaves, so nothing hard-clips
  int32_t accent_step = ((int32_t)(accent_flag ? ACCENT_Q8 : 256) - (int32_t)accent_q8) >> 5;
  accent_q8 = (uint16_t)((int32_t)accent_q8 + accent_step);   // ~2 ms ramp, no click
  int32_t signal = ((mixed >> OUTPUT_SHIFT) * accent_q8) >> 8;
  int32_t driven = shape(signal);

  return MonoOutput::fromNBit(14, (int16_t)driven).clip();
}

// ------------------------------------------------------------- trigger -----
// A2 is PC2 on the ATmega328, i.e. PCINT10 in pin-change group 1.
ISR(PCINT1_vect){
  bool state = (PINC & _BV(PC2));
  if (state && !last_trigger_state){
    uint32_t now = micros();
    if (now - last_trigger_us > TRIGGER_DEBOUNCE_US){
      trigger_event = true;
      last_trigger_us = now;
    }
  }
  last_trigger_state = state;
}

void setup(){
  pinMode(PITCH_POT_PIN, INPUT);
  pinMode(DECAY_POT_PIN, INPUT);
  pinMode(SWEEP_POT_PIN, INPUT);
  pinMode(PITCH_CV_PIN, INPUT);
  pinMode(DECAY_CV_PIN, INPUT);
  pinMode(SWEEP_CV_PIN, INPUT);
  pinMode(GAIN_CV_PIN, INPUT);
  pinMode(TRIGGER_PIN, INPUT);
  pinMode(SW_PIN_1, INPUT_PULLUP);
  pinMode(SW_PIN_2, INPUT_PULLUP);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN, OUTPUT);

  setLed(false, false, false);

  body_osc.setTable(SIN512_DATA);

  PCMSK1 |= _BV(PCINT10);
  PCICR  |= _BV(PCIE1);

  startMozzi(MOZZI_CONTROL_RATE);
}

void loop(){
  audioHook();
}
