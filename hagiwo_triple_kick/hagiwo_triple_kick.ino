/*
  hagiwo-triple-kick
  ------------------
  Kick drum firmware for the Testbild-synth / HAGIWO "HAGIWO 019/022/023 Triple
  oscillator" 4 HP board -- the same hardware the original triple VCO firmware
  runs on. It turns that board into a bass drum synth: one sine oscillator with
  a pitch sweep, a separate click oscillator, a VCA on the gain input, a
  three-position drive switch and an RGB trigger LED.

  Pin map (follows the board and the original triple VCO firmware, NOT the
  outdated arduino_pins.txt in the old repository):

    A0  pitch pot      the original FRQ pot
    A7  pitch CV       the original V/oct input, sampled at each trigger
    A1  decay pot      the original P1 pot
    A4  decay CV       the original P1 CV jack
    A3  click pot      the original P2 pot
    A5  click CV       the original P2 CV jack
    A6  gain CV        the original gain input: a VCA, normalled to 5 V = full
    A2  trigger        the original mode CV jack, used as the trigger input
    D4  switch         three-position switch, position 1
    D5  switch         three-position switch, position 3 (middle = both open)
    D6  LED red
    D7  LED green
    D8  LED blue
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
#define DECAY_POT_PIN   A1
#define DECAY_CV_PIN    A4
#define CLICK_POT_PIN   A3
#define CLICK_CV_PIN    A5
#define GAIN_CV_PIN     A6
#define TRIGGER_PIN     A2
#define SW_PIN_1         4
#define SW_PIN_2         5
#define LED_RED_PIN      6
#define LED_GREEN_PIN    7
#define LED_BLUE_PIN     8

// ------------------------------------------------------------ parameters ---
// Pitch: the pot tunes the BODY frequency exponentially, the V/oct jack
// transposes it in octaves and the attack sweeps up from SWEEP_RATIO x body.
constexpr float BODY_FREQ_MIN   = 35.0f;   // Hz, pot fully left
constexpr float BODY_FREQ_MAX   = 100.0f;  // Hz, pot fully right
constexpr float SWEEP_RATIO     = 3.5f;    // start = body x this (+1.8 octaves)
constexpr float PITCH_CV_OCTAVES = 5.0f;   // 1 V/oct across a 0-5 V jack

// Decay: exponential, so the pot is useful over its whole travel.
constexpr float DECAY_MIN_MS    = 20.0f;
constexpr float DECAY_MAX_MS    = 1200.0f;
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

// Click: a short burst from its own oscillator, ADDED to the body (never a
// crossfade, which would thin the body out as the pot is turned up).
constexpr int16_t  CLICK_FREQ_HZ   = 2200;
constexpr uint16_t CLICK_ENV_A_MS  = 1;
constexpr uint16_t CLICK_ENV_D_MS  = 8;
constexpr uint16_t CLICK_ENV_S_MS  = 0;
constexpr uint16_t CLICK_ENV_R_MS  = 3;
constexpr uint8_t  CLICK_LEVEL_A   = 255;
constexpr uint8_t  CLICK_LEVEL_D   = 96;
constexpr uint8_t  CLICK_LEVEL_S   = 0;
constexpr uint8_t  CLICK_LEVEL_R   = 0;
constexpr uint8_t  CLICK_MAX_LEVEL = 150;  // 255 = the click alone fills the mix

// Output: shift 2 is hot, 3 is 6 dB quieter and cleaner.
constexpr uint8_t  OUTPUT_SHIFT = 2;

// Drive switch: 0 = clean clip, 1 = soft knee, 2 = hard drive.
constexpr uint32_t TRIGGER_DEBOUNCE_US = 4000;  // ignore re-triggers inside this
constexpr uint32_t LED_FLASH_US        = 60000;

// ---------------------------------------------------------------- globals ---
ADSR<AUDIO_RATE, AUDIO_RATE> body_env;
ADSR<AUDIO_RATE, AUDIO_RATE> click_env;
Oscil<512, AUDIO_RATE> body_osc(SIN512_DATA);
Oscil<512, AUDIO_RATE> click_osc(SIN512_DATA);
Line<uint32_t> glide;                       // phase increment sweep

volatile bool trigger_event = false;
volatile bool last_trigger_state = false;
volatile uint32_t last_trigger_us = 0;

uint16_t pitch_pot = 0, decay_pot = 0, click_pot = 0;
uint16_t pitch_cv = 0, decay_cv = 0, click_cv = 0, gain_cv = 1023;

float    gain = 1.0f;                       // smoothed VCA value, 0..1
uint8_t  drive_mode = 0;
uint32_t glide_steps = 0, glide_counter = 0;
uint8_t  click_level = 0;
bool     led_active = false;
uint32_t led_end_us = 0;

// ------------------------------------------------------------------ led ----
// Only D6 has PWM on this board (Mozzi claims the timers behind 9, 10 and, in
// two-pin mode, 3 and 11), so the colours are switched, not dimmed: purple is
// red + blue lit together.
void setLed(bool r, bool g, bool b){
  digitalWrite(LED_RED_PIN, r ? HIGH : LOW);
  digitalWrite(LED_GREEN_PIN, g ? HIGH : LOW);
  digitalWrite(LED_BLUE_PIN, b ? HIGH : LOW);
}

void bootLedTest(){
  // one channel at a time, so you can see which pin lights which colour
  const uint8_t pins[3] = {LED_RED_PIN, LED_GREEN_PIN, LED_BLUE_PIN};
  for (uint8_t i = 0; i < 3; i++){
    digitalWrite(pins[i], HIGH);
    delay(400);
    digitalWrite(pins[i], LOW);
    delay(150);
  }
}

// ------------------------------------------------------------- helpers -----
inline float potNorm(uint16_t v){ return (float)v / 1023.0f; }

inline int16_t cleanClip(int32_t x){
  if (x >  8191) x =  8191;
  if (x < -8192) x = -8192;
  return (int16_t)x;
}

// Soft saturator: three linear segments with a 1/2 then 1/16 slope, so it
// rounds peaks off without a multiply or divide in the audio path.
inline int16_t softClip(int32_t x){
  int32_t s = (x < 0) ? -1 : 1;
  uint32_t a = (x < 0) ? (uint32_t)(-x) : (uint32_t)x;
  uint32_t y;
  if      (a <= 4096) y = a;
  else if (a <= 8192) y = 4096 + ((a - 4096) >> 1);
  else                y = 6144 + ((a - 8192) >> 4);
  if (y > 8191) y = 8191;
  return (int16_t)(s * (int32_t)y);
}

inline int16_t hardDrive(int32_t x){ return cleanClip((x * 5) >> 2); }

inline int16_t shape(int32_t x){
  if (drive_mode == 1) return softClip(x);
  if (drive_mode == 2) return hardDrive(x);
  return cleanClip(x);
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
    click_pot = mozziAnalogRead(CLICK_POT_PIN);
    pitch_cv  = mozziAnalogRead(PITCH_CV_PIN);
  } else {
    decay_cv  = mozziAnalogRead(DECAY_CV_PIN);
    click_cv  = mozziAnalogRead(CLICK_CV_PIN);
    gain_cv   = mozziAnalogRead(GAIN_CV_PIN);
  }
}

void read_switch(){
  bool sw1_open = digitalRead(SW_PIN_1);   // pull-ups: open = HIGH
  bool sw2_open = digitalRead(SW_PIN_2);
  if      (!sw1_open) drive_mode = 0;      // position 1: clean
  else if (!sw2_open) drive_mode = 2;      // position 3: hard
  else                drive_mode = 1;      // middle: soft
}

// ------------------------------------------------------------ the kick -----
void latch_and_start(float body_hz, float decay_ms, uint8_t click_mix){
  uint16_t d = (uint16_t)decay_ms;

  uint16_t t_d = (uint16_t)(d * ENV_D_FRACTION);
  uint16_t t_s = (uint16_t)(d * ENV_S_FRACTION);
  uint16_t t_r = (uint16_t)(d * ENV_R_FRACTION);
  if (t_d < 2) t_d = 2;
  if (t_s < 2) t_s = 2;
  if (t_r < 2) t_r = 2;

  body_env.setTimes(KICK_ATTACK_MS, t_d, t_s, t_r);
  body_env.setLevels(ENV_LEVEL_A, ENV_LEVEL_D, ENV_LEVEL_S, ENV_LEVEL_R);

  // pitch sweep: from body x SWEEP_RATIO down to body, in real milliseconds
  float start_hz = body_hz * SWEEP_RATIO;
  if (start_hz > 3000.0f) start_hz = 3000.0f;
  uint16_t sweep_ms = (uint16_t)(decay_ms / 12.0f);
  if (sweep_ms < SWEEP_MIN_MS) sweep_ms = SWEEP_MIN_MS;
  if (sweep_ms > SWEEP_MAX_MS) sweep_ms = SWEEP_MAX_MS;

  uint32_t inc_start = body_osc.phaseIncFromFreq(start_hz);
  uint32_t inc_end   = body_osc.phaseIncFromFreq(body_hz);
  glide_steps = ((uint32_t)(AUDIO_RATE / 1000)) * sweep_ms;
  glide.set(inc_start, inc_end, glide_steps);
  glide_counter = glide_steps;

  click_level = (uint8_t)((uint16_t)click_mix * CLICK_MAX_LEVEL / 255);
  if (click_level > 0){
    click_env.setTimes(CLICK_ENV_A_MS, CLICK_ENV_D_MS, CLICK_ENV_S_MS, CLICK_ENV_R_MS);
    click_env.setLevels(CLICK_LEVEL_A, CLICK_LEVEL_D, CLICK_LEVEL_S, CLICK_LEVEL_R);
    click_osc.setFreq((int)CLICK_FREQ_HZ);
    click_env.noteOn();
  }

  body_env.noteOn();
}

void updateControl(){
  read_inputs();
  read_switch();

  // A6 is the gain input: a CV-controlled VCA, normalled to 5 V so it is wide
  // open when nothing is patched.
  float target = potNorm(gain_cv);
  if (target > 1.0f) target = 1.0f;
  gain += (target - gain) * 0.25f;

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

    // click: added to the body, both sides scaled in the same 0..1 units
    float c = potNorm(click_pot) + potNorm(click_cv);
    if (c > 1.0f) c = 1.0f;
    uint8_t click_mix = (uint8_t)(c * 255.0f);

    latch_and_start(body_hz, decay_ms, click_mix);

    // LED: purple on a trigger, red when the gain input is close to wide open
    if (gain > 0.85f) setLed(true, false, false);
    else              setLed(true, false, true);
    led_active = true;
    led_end_us = mozziMicros() + LED_FLASH_US;
  }
}

// ------------------------------------------------------------- audio -------
AudioOutput updateAudio(){
  body_env.update();
  click_env.update();

  if (glide_counter){
    body_osc.setPhaseInc(glide.next());
    glide_counter--;
  }

  int32_t body = (int32_t)((uint8_t)body_env.next()) * (int8_t)body_osc.next();

  int32_t mixed = body;
  if (click_level){
    int32_t click = (int32_t)((uint8_t)click_env.next()) * (int8_t)click_osc.next();
    mixed += (click * click_level) / 255;            // additive, not a crossfade
  }

  int32_t signal = mixed >> OUTPUT_SHIFT;            // scale to the +/-8191 range
  int32_t driven = shape(signal);                    // drive switch
  int32_t out    = (int32_t)(driven * (gain * 256.0f)) >> 8;   // VCA

  return MonoOutput::fromNBit(14, (int16_t)out).clip();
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
  pinMode(CLICK_POT_PIN, INPUT);
  pinMode(PITCH_CV_PIN, INPUT);
  pinMode(DECAY_CV_PIN, INPUT);
  pinMode(CLICK_CV_PIN, INPUT);
  pinMode(GAIN_CV_PIN, INPUT);
  pinMode(TRIGGER_PIN, INPUT);
  pinMode(SW_PIN_1, INPUT_PULLUP);
  pinMode(SW_PIN_2, INPUT_PULLUP);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN, OUTPUT);

  bootLedTest();

  body_osc.setTable(SIN512_DATA);
  click_osc.setTable(SIN512_DATA);

  PCMSK1 |= _BV(PCINT10);
  PCICR  |= _BV(PCIE1);

  startMozzi(MOZZI_CONTROL_RATE);
}

void loop(){
  audioHook();
}
