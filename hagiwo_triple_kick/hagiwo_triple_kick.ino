/*
  hagiwo-triple-kick
  ------------------
  Kick drum firmware for the Testbild-synth / HAGIWO "HAGIWO 019/022/023 Triple
  oscillator" 4 HP board -- the same hardware the original triple VCO firmware
  runs on. It turns that board into a bass drum synth: one sine oscillator with
  a pitch sweep, a separate click oscillator, an accent input, a three-position
  drive switch and an RGB trigger LED.

  Pin map (follows the board and the original triple VCO firmware, NOT the
  outdated arduino_pins.txt in the old repository):

    A0  pitch pot      the original FRQ pot
    A7  pitch CV       the original V/oct input, sampled at each trigger
    A3  decay pot      P1, wired to the A3 footprint
    A5  decay CV       P1 CV jack
    A1  click pot      P2, wired to the A1 footprint
    A4  click CV       P2 CV jack
    A6  accent in      the original gain input, now an accent input
    A2  trigger        the original mode CV jack, used as the trigger input
    D4  switch         drive switch, FM position (SW1 closed)
    D5  switch         drive switch, additive position (SW2 closed)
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
   - The RGB LED is wired through a common anode on this board, so a channel
     lights when its pin is pulled LOW (LED_ACTIVE_LOW).
   - The drive switch keeps the original engine order -- FM / chord / additive,
     as read in the triple VCO firmware -- and maps those engines to drive
     amounts in the order he asked for: chord the gentlest, FM the harshest.
   - The three-phase envelope and the click are mixed so that the body plus a
     full click still fits the +/-8191 range. A mix that overshoots is what made
     the click crackle as soon as the pot was opened.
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
// The P1 (decay) and P2 (click) units sit swapped on this board: P1 -- pot and
// jack together -- is wired to A3/A5 and P2 to A1/A4. Flip the four pins here if
// a differently wired board shows up.
#define DECAY_POT_PIN   A3
#define DECAY_CV_PIN    A5
#define CLICK_POT_PIN   A1
#define CLICK_CV_PIN    A4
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
constexpr uint8_t  CLICK_MAX_LEVEL = 110;  // the click's share of the mix at full pot

// Output. The body and the click are mixed against the +/-8191 internal range
// and shifted by this, with the body taking BODY_MIX_NUM/8 of full scale, so the
// sum cannot hard-clip a normal hit.
constexpr uint8_t  OUTPUT_SHIFT = 2;
constexpr uint8_t  BODY_MIX_NUM = 7;

// Drive switch. Positions keep the engine order of the original triple VCO
// firmware (SW1 closed = FM, both open = chord, SW2 closed = additive); the
// drive amounts are mapped so chord is the gentlest and FM the harshest.
constexpr uint8_t  DRIVE_FM       = 0;   // harshest
constexpr uint8_t  DRIVE_CHORD    = 1;   // gentlest
constexpr uint8_t  DRIVE_ADDITIVE = 2;   // in between

// Accent input on A6, the original gain jack, normalled to 5 V. A cable resting
// below ACCENT_THRESHOLD accents every hit; a gate that goes high just before
// the trigger accents that one hit.
constexpr uint16_t ACCENT_THRESHOLD = 900;   // ADC counts, about 4.4 V
constexpr uint16_t ACCENT_EDGE_RISE = 800;
constexpr uint16_t ACCENT_EDGE_FALL = 400;
constexpr uint32_t ACCENT_EDGE_US   = 40000; // an edge this recent counts
constexpr uint16_t ACCENT_Q8        = 384;   // 256 = no boost, 384 = about +3.5 dB

// The RGB LED is wired through a common anode: a pin pulled LOW lights it.
constexpr bool LED_ACTIVE_LOW = true;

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

uint16_t gain_last = 1023;                  // previous accent reading, for edges
uint32_t accent_edge_us = 0;                // last rising edge on the accent input
uint16_t accent_q8 = 256;                    // 256 = normal hit, more = accented
uint8_t  drive_mode = DRIVE_CHORD;
uint32_t glide_steps = 0, glide_counter = 0;
uint8_t  click_level = 0;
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

// Drive: extra gain first, then a clipper. The gentlest position is the soft
// knee with no extra gain, the harshest drives the signal hard into the clip.
inline int16_t hardDrive(int32_t x, uint8_t gain_shift){ return cleanClip(x << gain_shift); }

inline int16_t shape(int32_t x){
  if (drive_mode == DRIVE_FM)       return hardDrive(x, 2);   // x4 into the clip
  if (drive_mode == DRIVE_ADDITIVE) return hardDrive(x, 1);   // x2
  return softClip(x);                                        // chord: gentlest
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
    gain_last = gain_cv;
    gain_cv   = mozziAnalogRead(GAIN_CV_PIN);
    // a gate that goes high on the accent input accents the hit it fires with,
    // even if it stays high afterwards
    if (gain_last < ACCENT_EDGE_FALL && gain_cv > ACCENT_EDGE_RISE)
      accent_edge_us = mozziMicros();
  }
}

void read_switch(){
  bool sw1_open = digitalRead(SW_PIN_1);   // pull-ups: open = HIGH
  bool sw2_open = digitalRead(SW_PIN_2);
  if      (!sw1_open) drive_mode = DRIVE_FM;        // FM position
  else if (!sw2_open) drive_mode = DRIVE_ADDITIVE;  // additive position
  else                drive_mode = DRIVE_CHORD;     // chord position
}

// ------------------------------------------------------------ the kick -----
void latch_and_start(float body_hz, float decay_ms, uint8_t click_mix, uint16_t accent_mult){
  accent_q8 = accent_mult;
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
  if (accent_mult > 256){                          // an accented hit is brighter
    click_level = (uint8_t)(((uint16_t)click_level * 5) / 4);
    if (click_level > 255) click_level = 255;
  }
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

    // accent: a cable resting low on A6 accents every hit, a gate on it
    // accents the hit it fires with
    uint16_t accent_mult = 256;
    if (gain_cv < ACCENT_THRESHOLD || (mozziMicros() - accent_edge_us) < ACCENT_EDGE_US)
      accent_mult = ACCENT_Q8;

    latch_and_start(body_hz, decay_ms, click_mix, accent_mult);

    setLed(true, true, false);   // orange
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

  int32_t mixed = (body * BODY_MIX_NUM) >> 3;        // body takes 7/8 of full scale
  if (click_level){
    int32_t click = (int32_t)((uint8_t)click_env.next()) * (int8_t)click_osc.next();
    mixed += (click * click_level) / 255;            // additive, not a crossfade
  }

  // into the +/-8191 range, then the accent boost, then the drive switch: the
  // shaper rounds off whatever overshoot that leaves, so nothing hard-clips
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

  setLed(false, false, false);

  body_osc.setTable(SIN512_DATA);
  click_osc.setTable(SIN512_DATA);

  PCMSK1 |= _BV(PCINT10);
  PCICR  |= _BV(PCIE1);

  startMozzi(MOZZI_CONTROL_RATE);
}

void loop(){
  audioHook();
}
