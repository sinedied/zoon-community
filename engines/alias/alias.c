/*
 * alias — an NES-style chiptune synth for the OP-Z's synth tracks (bass, lead, arp, chord), in a 5 KB slot.
 *
 *   P1        the wave, in six zones: pulses of 12.5, 25 and 50 % (each a saw minus another one a duty ahead, PolyBLEP
 *             band-limited), the triangle as the NES plays it (32 steps of 16 levels), noise (the 15-bit shift
 *             register, taps 0 and 1, clocked `noise_oct` octaves above the note, at most once a sample) and metal
 *             (the register's short loop, taps 0 and 6: its 93 steps as a bit table read at the note's pitch, its two
 *             levels set apart so it has no DC). The wave is picked per block, at once: every wave is made of steps
 *   P2        the arpeggio: 0 off, then eight chords of 32 bytes, each a list of semitones over the note played
 *             upward from the root, the root again at each note
 *   attack    below its centre the OS's attack index 0..76 (0.9 ms .. 6 s), above it an instant attack and a pitch
 *             sweep, down (128..191) or up (192..255), from 2^`sweep_slow` to 2^`sweep_fast` octaves a second across
 *             each zone (exponential), held `sweep_range` semitones away from the note
 *   decay     below its centre a pluck: the OS's decay index 1..99 squared, no sustain, the release the same index,
 *             above it a hold: full sustain, the release the OS's index 0..120 squared
 *   sustain   the arpeggio's rate: below its centre locked to the tempo (1/8, 1/8T, 1/16, 1/16T, 1/32, 1/32T,
 *             1/64, 1/64T), above it in frames of a 60 Hz console (8 frames .. 1 frame at 255, the classic)
 *   release   vibrato: its depth (squared, up to `vib_max` cents), after `vib_delay` ms, faded in over 186 ms,
 *             a triangle at `vib_rate` tenths of a hertz
 *
 * The pitch moves once a block (1.45 ms: a NES moves it once a frame, 16.7 ms): the note's pitch from the host (its
 * glide kept), times 2 to the arpeggio's, the sweep's and the vibrato's semitones, held below Nyquist. The arpeggio
 * steps at the first block after its count rolls over: at most 1.45 ms late. The arpeggio, the sweep and the vibrato
 * restart at each note (not on a legato glide). Each voice keeps its own noise register, running from note to note.
 * From 5.5 kHz (F8) a pulse plays its fundamental alone, a sine in phase with it at its amplitude ((2 / pi) sin(pi
 * duty)): its next partials are near or past Nyquist there, and its PolyBLEP would run on most samples. The triangle,
 * noise and metal cost the same at any pitch, and alias at the top as the console's do.
 *
 * The host's ADSR (updated every block), velocity, the track's gain, the key gain at the sounding pitch (so a sweep
 * up fades out past C9) and a gain per wave set the output, level and pan as TE's engines apply them. The filter is
 * the OS's (no flag 0x04). Loudness: each wave's gain puts it at TE's lead median at level 128 (K -28.0 .. -28.2 for
 * a line of sixteenths at velocity 100 on lead, against -28.1).
 *
 * Size (`opz build`, version 1's code): 4,200 of the slot's 5,120 bytes. Each wave has its own sample loop (an
 * always-inline kernel, five copies: 12 cycles a sample less than one loop branching on the wave, 900 bytes more),
 * the per-block work is built for size.
 *
 * CPU (`opz cycles`, version 1's code, each wave forced with --define ALIAS_WAVE=0..5): per voice, the triangle 80,
 * metal 99, noise 105, the pulses 101 .. 109 below C7 and 128 steady at C7 .. E8 (the PolyBLEP on more samples), worst
 * block 146 there (budget: target 150, sustained 167, one block 188). `opz crashcheck --soak 1000000`: its costliest
 * render 151 (a thin pulse near 5.5 kHz), 102 on average. Built with -mspecld-anomaly and -mcsync-anomaly (plug.json
 * cflags, dev/docs/engines.md rule 10), and no Q31 0.5 held in a register (the 25 % duty and the noise's level are
 * one below it).
 */
#include "opz_dsp.h"
#include "opz_engine.h"
#include "opz_env.h"
#include "opz_tweak.h"

#define HALF_W 0x40000000u            /* between bytes 127 (0x3fbfbfbf) and 128 (0x40404040): a knob's two halves */
#define WAVE_TRI 3
#define WAVE_NOISE 4
#define WAVE_METAL 5
#define NOISE_A 0x3fffffff            /* the noise's two levels, +-0.5 (never 0x40000000: rule 10) */
#define METAL_HI 0x70000000           /* the metal's levels: 16 high steps and 77 low ones in its 93, no DC */
#define METAL_LO (-(METAL_HI / 77 * 16))
#define RAMP_SHIFT 18                 /* the vibrato's fade-in: 2^13 samples, 186 ms */
#define SEMI_Q16 65536
#define TOP_INC 0x20000000u           /* 5.5 kHz: from there a pulse plays its fundamental alone */

/* The short loop of the noise register from 1 (taps 0 and 6), bit k = step k: 93 steps, 16 of them high. */
static const uint32_t k_metal[3] = { 0x41008001u, 0x00492402u, 0x00824824u };

/* The chords: the semitones of steps 1..3 in nibbles from the low one, the step count in the top nibble. */
static const uint16_t k_chords[8] = {
    0x200c, /* octave 0 12 */
    0x30c7, /* fifth  0 7 12 */
    0x3074, /* major  0 4 7 */
    0x3073, /* minor  0 3 7 */
    0x3075, /* sus4   0 5 7 */
    0x4b74, /* maj7   0 4 7 11 */
    0x4a73, /* min7   0 3 7 10 */
    0x3063, /* dim    0 3 6 */
};

/* A pulse's fundamental, (2 / pi) sin(pi duty), for 12.5, 25 and 50 %: what it plays at the top of the keyboard. */
static const fract32 k_fund[3] = { 0x1f2f10e4, 0x399ec853, 0x517cc1b7 };

/* The arpeggio's count per block, a step each time it rolls over 2^32: 2^32 x 64 / (735 x frames) for 8 frames down to 1 of
 * a 60 Hz console, and for the tempo-locked rates BPM x steps per beat x 103,884 (2^32 x 64 / 2,646,000, the samples
 * in a minute). */
static const uint32_t k_frames[8] = { 46747943u, 53426221u, 62330591u, 74796709u,
                                      93495887u, 124661182u, 186991773u, 373983547u };
static const uint8_t k_per_beat[8] = { 2, 3, 4, 6, 8, 12, 16, 24 };

typedef struct State {
    uint32_t phase;       /* the oscillator, Q32 turns (the noise: its clock) */
    uint32_t lfsr;        /* the noise register, 15 bits, never 0 */
    uint32_t arp_count;   /* the arpeggio's count, rolling over at each step */
    uint32_t vib_phase;   /* the vibrato's triangle, Q32 turns */
    uint32_t age;         /* samples since the note started, held at 2^30 */
    int32_t sweep;        /* the sweep's offset, semitones Q16 */
    fract32 track_gain;   /* TE's gain for this track, from init */
    fract32 amp;          /* velocity x track gain, from onNoteOn */
    OpzGains gains;       /* level and pan, ramped per block */
    uint8_t arp_step;     /* the chord's step sounding */
    uint8_t fresh;        /* set last by onNoteOn: render restarts the note's arpeggio, sweep and vibrato */
} State;

_Static_assert(sizeof(State) <= OPZ_VOICE_STATE_BYTES, "the voice state must fit in OPZ_VOICE_STATE_BYTES");

static const ModuleCallbackInterface *s_cb;

/* Per-block work, built for size: the sample loops alone are built for speed (the lab's clang build ignores it). */
#if defined(__clang__)
#define PER_BLOCK __attribute__((noinline))
#else
#define PER_BLOCK __attribute__((noinline, optimize("Os")))
#endif

uint32_t initModule(uint32_t version, const ModuleCallbackInterface *cb, uint32_t *memRequest)
{
    (void)version;
    s_cb = cb;
    *memRequest = 0;
    return 1;
}

void init(void *state, uint32_t track, uint32_t arg2, void *mem, void *scratch)
{
    (void)arg2; (void)mem; (void)scratch;
    State *s = state;
    opz_clear(s, sizeof(State));
    s->track_gain = opz_track_gain(track);
    s->lfsr = 1;
}

void onNoteOn(int note, uint8_t velocity, void *state, const uint32_t *params)
{
    (void)note; (void)params;
    State *s = state;
    s->amp = opz_mul_q31(opz_velocity_q31(velocity), s->track_gain);
    s->gains.started = 0;
    __asm__ volatile("" ::: "memory");
    s->fresh = 1;
}

void onNoteOff(int note, void *state)
{
    (void)note; (void)state;
}

/* The envelope's knobs to the host's words (see the header), once a block. */
PER_BLOCK static void envelope(ADSR *env, const uint32_t *params)
{
    uint32_t aw = params[OPZ_P_ATTACK] & 0x7fffffffu, dw = params[OPZ_P_DECAY] & 0x7fffffffu;
    uint32_t ai = aw >= HALF_W ? 0 : ((aw >> 15) * 77u) >> 15;
    int hold = dw >= HALF_W;
    uint32_t f = ((hold ? dw - HALF_W : dw) >> 15) & 0x7fffu;
    f = (f * f) >> 15;
    uint32_t di = hold ? (f * 121u) >> 15 : 1u + ((f * 99u) >> 15);
    s_cb->updateParametersADSR(env, ai << 24, di << 24, hold ? 0x7fffffffu : 0, di << 24);
}

/* The semitones (Q16) the arpeggio, the sweep and the vibrato add to the note this block; moves them on. */
PER_BLOCK static int32_t offsets(State *s, const uint32_t *params)
{
    int32_t semis = 0;

    /* The arpeggio: this block's step, then the count towards the next one. */
    uint32_t b2 = (params[OPZ_P_P2] & 0x7fffffffu) >> 23;
    if (b2) {
        uint32_t chord = k_chords[((b2 - 1) >> 5) & 7];
        uint32_t n = chord >> 12, k = s->arp_step;
        if (k >= n) k = 0;
        if (k) semis = (int32_t)((chord >> ((k - 1) << 2)) & 15u) << 16;
        uint32_t sw = params[OPZ_P_SUSTAIN] & 0x7fffffffu, add;
        if (sw >= HALF_W) {
            add = k_frames[((sw - HALF_W) >> 27) & 7];
        } else {
            int bpm = s_cb->sequencerGetValue(OPZ_SEQ_TEMPO);
            if (bpm < 20) bpm = 20;
            if (bpm > 400) bpm = 400;
            add = (uint32_t)bpm * k_per_beat[(sw >> 27) & 7] * 103884u;
        }
        uint32_t c = s->arp_count + add;
        if (c < add) k = k + 1 >= n ? 0 : k + 1;
        s->arp_count = c;
        s->arp_step = (uint8_t)k;
    }

    /* The sweep: attack's upper half, down then up, held within sweep_range semitones. */
    int32_t sweep = s->sweep;
    uint32_t aw = params[OPZ_P_ATTACK] & 0x7fffffffu;
    if (aw >= HALF_W) {
        uint32_t z = aw - HALF_W;
        int32_t span = opz_tweak(OPZ_TWEAK_SWEEP_FAST) - opz_tweak(OPZ_TWEAK_SWEEP_SLOW);
        uint32_t m = opz_exp2_q16((int32_t)(((z & 0x1fffffffu) >> 13) * (uint32_t)span) - (span << 16));
        int32_t step = (int32_t)opz_mul_u32_shr16(m, 1141u << opz_tweak(OPZ_TWEAK_SWEEP_FAST));
        int32_t range = opz_tweak(OPZ_TWEAK_SWEEP_RANGE) * SEMI_Q16;
        if (z & 0x20000000u) {
            sweep += step;
            if (sweep > range) sweep = range;
        } else {
            sweep -= step;
            if (sweep < -range) sweep = -range;
        }
        s->sweep = sweep;
    }
    semis += sweep;

    /* The vibrato: past its delay, faded in, its triangle moving on every block. */
    uint32_t rw = params[OPZ_P_RELEASE] & 0x7fffffffu, age = s->age;
    uint32_t delay = (uint32_t)opz_tweak(OPZ_TWEAK_VIB_DELAY) * 441u / 10u;
    if (rw && age > delay) {
        uint32_t ramp = age - delay;
        fract32 in = ramp >= (1u << (31 - RAMP_SHIFT)) ? OPZ_ONE : (fract32)(ramp << RAMP_SHIFT);
        fract32 depth = opz_mul_q31(opz_mul_q31((fract32)rw, (fract32)rw), in);
        int32_t max = opz_tweak(OPZ_TWEAK_VIB_MAX) * 655;   /* cents to semitones Q16 */
        semis += opz_mul_q31(opz_mul_q31(opz_tri(s->vib_phase), depth), max);
    }
    s->vib_phase += (uint32_t)opz_tweak(OPZ_TWEAK_VIB_RATE) * 623306u;   /* tenths of a hertz, per block */
    s->age = age >= 0x40000000u ? age : age + OPZ_BLOCK_FRAMES;
    return semis;
}

/* One block of one wave kind (a constant at each call: five loops, each without a branch on the wave). */
__attribute__((always_inline)) static inline void voice_block(fract32 *out, State *s, ADSR *env, uint32_t inc,
                                                              int32_t slope, uint32_t duty, uint32_t rc, fract32 dl,
                                                              fract32 dr, int kind)
{
    fract32 level = OPZ_ADSR_LEVEL(env), coef = OPZ_ADSR_COEF(env), step = OPZ_ADSR_STEP(env);
    fract32 gl = s->gains.l, gr = s->gains.r;
    uint32_t p = s->phase, r = s->lfsr;
    for (int i = 0; i < OPZ_BLOCK_FRAMES; i++) {
        fract32 x;
        if (kind == 0) {
            x = (opz_saw(p, inc, rc) >> 1) - (opz_saw(p + duty, inc, rc) >> 1);
        } else if (kind == 1) {
            uint32_t t = p >> 27;
            x = (fract32)((((t ^ ((t >> 4) - 1u)) & 15u) << 28) - 0x78000000u);
        } else if (kind == 2) {
            if (p + inc < p) r = (r >> 1) | (((r ^ (r >> 1)) & 1u) << 14);
            x = (r & 1u) ? -NOISE_A : NOISE_A;
        } else if (kind == 4) {
            x = opz_mul_q31(opz_sine(p + duty), (fract32)rc);
        } else {
            uint32_t k = ((p >> 16) * 93u) >> 16;
            x = (k_metal[k >> 5] >> (k & 31u)) & 1u ? METAL_HI : METAL_LO;
        }
        fract32 y = opz_mul_q31(x, level);
        out[2 * i] = opz_add_q31(out[2 * i], opz_mul_q31(y, gl));
        out[2 * i + 1] = opz_add_q31(out[2 * i + 1], opz_mul_q31(y, gr));
        level = opz_env_tick(level, coef, step);
        gl = opz_add_q31(gl, dl);
        gr = opz_add_q31(gr, dr);
        p += inc;
        inc += (uint32_t)slope;
    }
    OPZ_ADSR_LEVEL(env) = level;
    s->gains.l = gl;
    s->gains.r = gr;
    s->phase = p;
    s->lfsr = r;
}

/* What a block's loop needs, worked out once a block. */
typedef struct Block {
    uint32_t inc, end, wave;
    int32_t slope;
    fract32 dl, dr;
} Block;

/* The block's pitch (the host's, its glide kept, transposed by the offsets, held below Nyquist), wave and gains. */
PER_BLOCK static void prepare(Block *b, State *s, uint32_t pitch, int32_t pitchSlope, const uint32_t *params)
{
    int32_t semis = offsets(s, params);
    uint32_t mult = opz_exp2_q16(opz_mul_q31(semis, 0x0aaaaaab));          /* / 12: octaves */
    b->inc = opz_mul_u32_shr16_sat(pitch, mult);
    b->end = opz_mul_u32_shr16_sat(pitch + ((uint32_t)pitchSlope << 6), mult);
    b->slope = (int32_t)(b->end - b->inc) >> 6;
#ifdef ALIAS_WAVE
    b->wave = ALIAS_WAVE;                                                  /* opz cycles --define: one wave */
#else
    b->wave = (((params[OPZ_P_P1] & 0x7fffffffu) >> 16) * 6u) >> 15;
#endif
    fract32 amp = opz_mul_q31(s->amp, opz_tweak(OPZ_TWEAK_G_THIN + b->wave) * 21474836);
    opz_voice_gains(&s->gains, params, amp, opz_key_gain(b->inc), &b->dl, &b->dr);
}

void render(fract32 *out, uint32_t pitch, int32_t pitchSlope, void *state, const uint32_t *params, ADSR *env)
{
    State *s = state;
    if (OPZ_ADSR_STAGE(env) == OPZ_STAGE_IDLE) return;

    envelope(env, params);

    if (s->fresh) {
        s->fresh = 0;
        s->phase = 0;
        s->arp_count = 0;
        s->arp_step = 0;
        s->vib_phase = 0;
        s->age = 0;
        s->sweep = 0;
    }

    Block b;
    prepare(&b, s, pitch, pitchSlope, params);
    uint32_t wave = b.wave, inc = b.inc;
    if (wave < WAVE_TRI) {
        /* 12.5, 25, 50 % less one in 2^32 of a turn: 25 % would be Q31 0.5 (engines.md rule 10) */
        uint32_t duty = (0x20000000u << wave) - 1u;
        if (inc < TOP_INC && b.end < TOP_INC)
            voice_block(out, s, env, inc, b.slope, duty, opz_saw_recip(inc), b.dl, b.dr, 0);
        else   /* the fundamental, in phase with the pulse: its high part centred at 1 - duty / 2 */
            voice_block(out, s, env, inc, b.slope, (duty >> 1) + 0x40000000u, (uint32_t)k_fund[wave], b.dl, b.dr, 4);
    } else if (wave == WAVE_TRI) {
        voice_block(out, s, env, inc, b.slope, 0, 0, b.dl, b.dr, 1);
    } else if (wave == WAVE_NOISE) {
        int sh = opz_tweak(OPZ_TWEAK_NOISE_OCT);
        voice_block(out, s, env, inc >= (0xffffffffu >> sh) ? 0xffffffffu : inc << sh, 0, 0, 0, b.dl, b.dr, 2);
    } else {
        voice_block(out, s, env, inc, b.slope, 0, 0, b.dl, b.dr, 3);
    }
}

OPZ_EXPORTS_INSTRUMENT();
