# neowave-plugins

This is a small collection of basic LV2 plugins, some of them made for [Neowave audio editor](https://github.com/tomrasq/neowave).

Most are interoperable with other DAWs that support the LV2 protocol, but a few are written with Neowave's LV2 extended protocol (they may work with other editors as well but the specifics will be ignored).

I've made these plugins based on my own needs, so do not expect something extremely good, meant to be used in professional setups.

As a guitar player, the most important ones are the Convolver (cab simulation with proper impulse responses), Tubescreamer, Delay, etc. Reverb can be achieved either using DSP simulation or the Convolver.

All plugins were made using AI-assisted methods, with different models.

## Dependencies

You will need the following libraries and headers installed on your system to compile:

- **lv2-dev**: The core LV2 SDK.
- **libfftw3-dev**: Required for the Convolver (FFT processing).
- **libsndfile1-dev**: Required for reading audio files in the Convolver.

## Build and Install

Run the following commands in your terminal:

```sh
make
make install
```

The plugins will be installed to $HOME/.lv2, making them available to your favorite DAW or plugin host.

To uninstall the plugin, just use `make clean`.


## Included Plugins

### 1. Chorus

A clean, warm, wide stereo chorus inspired by the classic Boss CE-1 / CE-2 analog character. Two delay lines are modulated by LFOs running 180° out of phase, giving the classic shimmering stereo image that sits beautifully on guitar, Wurlitzer, Rhodes, synths and vocals.

**Controls:**
- **Rate** — modulation speed (log sweep, ~0.03 Hz → 8 Hz). Precise at slow, subtle settings.
- **Depth** — how far the delay time is modulated.
- **Mix** — dry/wet blend.
- **Warmth** — high-cut on the wet signal. Higher = darker, smoother and more vintage; keeps it clean and non-harsh on guitar and keys.
- **Feedback** — subtle regeneration into the delay lines for a little extra body (CE-1 richness). Keep low for a clean chorus.

**Usage:** Works with mono or stereo input and always produces a wide stereo output. For guitar, feed a mono signal to both inputs — the inverted LFOs create the stereo width automatically.

### 2. Compressor LA2A

An optical-style stereo compressor with linked gain reduction and a soft tube output stage. Both channels share one level detector so the stereo image stays stable, while the tube colouring is applied per channel.

**Controls:**
- **Attack (ms)** — optical attack time (1..60 ms, default 10).
- **Peak Reduction** — amount of compression (0..1, default 0).
- **Clean / Drive** — tube saturation on the output stage (0 = clean, 1 = saturated).
- **Output Gain** — output trim (0.5 = unity).
- **Time Constant** — optical release character (1..6).

### 3. Convolver

A high-performance convolution engine that lets you load Impulse Response (IR) files to simulate real spaces or cabinets. Stereo IR files are processed in true stereo; mono IR files are applied equally to both channels.

**Usage**: Select a .wav file (currently the only supported format).

**Controls**: Includes parameters for Wet/Dry mix, Master Gain, and unique Sample Start/End sliders to trim your impulse response in real-time.  

### 4. Delay

A stereo delay with three modes: clean dual stereo, ping-pong, and a cross-fed tape echo with filtering, wow/flutter and soft saturation in the feedback path. Control values 0..1 map to 0..1000 ms for the delay times.

**Controls:**
- **Time**, **Time Right** — independent left and right delay times.
- **Feedback**, **Wet Amount** — feedback level and dry/wet blend.
- **Mode** — 0 = clean dual stereo, 1 = ping-pong stereo, 2 = tape echo.
- **Tone** — feedback low-pass cutoff (1000..16000 Hz), most audible in tape echo mode.
- **Wow / Flutter**, **Tape Drive** — slow modulation depth and gentle feedback saturation, mainly for tape echo mode.

### 5. Equalizer

A 12-band peaking EQ with Butterworth high-pass and low-pass filters. Each band is a ±12 dB control (0 dB = flat), with smoothed parameter changes.

**Controls:** **Band 1** through **Band 12**, **Low Pass**, and **High Pass**.

### 6. Grumpy Limiter

A stereo-linked true-peak brickwall limiter designed to push loudness as high as possible without exceeding the ceiling. It uses 4× linear-phase oversampling, 2 ms lookahead, and a program-dependent release (fast on transients, smooth on sustained material). There is no fixed LUFS target: Auto Level raises the input until true peaks reach the ceiling.

**Controls:**
- **Ceiling** — maximum true peak in dBTP (-12..0, default -0.3).
- **Drive** — extra input gain in dB (-12..18, default 0) for more aggressive limiting.
- **Release** — recovery time in ms (10..500, default 100).
- **Auto Level** — automatically make up gain up to the ceiling (default on).

Reports 177 samples of latency at 48 kHz via the LV2 latency port, so hosts with latency compensation stay in sync.

### 7. Neowave Poly Synth

An 8-voice analog-style LV2 instrument made specifically for Neowave's extended UI protocol. Two oscillators (sine, square, saw, triangle), a resonant ladder filter, separate amp and filter ADSRs, a global LFO, and velocity modulation. Uses `nw:` widget annotations for knobs and radio buttons.

**Controls:** Master Volume; per-oscillator Wave, Level and Detune; Osc Mix; Cutoff, Resonance, Filter Env Amount and Key Track; Amp Attack/Decay/Sustain/Release and filter envelope controls; LFO Rate/Depth/Target; and velocity modulation.

### 8. Plate Reverb

A true-stereo algorithmic plate reverb based on Jon Dattorro's 1997 figure-eight topology, with two decorrelated tanks, modulated decay diffusion, damping and multi-tap stereo outputs.

**Controls:** **Decay Time (s)**, **High Damp (Hz)**, **Room Size**, **Pre-delay (ms)**, **Wet Amount**, **Dry Amount**, **Diffusion**, **Low Cut (Hz)**, and **High Cut (Hz)**.

### 9. Polysynth (legacy)

The original 16-voice polysynth with dual oscillators, ADSR amp and filter envelopes, LFO, portamento, unison and velocity modulation. Superseded by the Neowave Poly Synth; the source file is currently commented out, so only the prebuilt bundle is usable.

### 10. SoundFont

A simple SF2/SF3 instrument. MIDI in, stereo out, one Gain control, and a file picker for the SoundFont. The path is saved with the project.

FluidSynth is loaded at runtime, so no dev headers are needed to build. Install the FluidSynth shared library to use the plugin; without it, the plugin stays silent and logs a message.

### 11. Tremolo

A classic volume modulation effect. It varies the amplitude of the signal over time using an LFO, creating a rhythmic "pulsing" or "stuttering" sound ranging from subtle vintage vibes to modern chopped effects.

### 12. Tubeamp

A light "hot tube" studio saturator for warming guitar, keys and mixes without heavy distortion. Uses a small asymmetric tanh lookup table plus DC blocking and a gentle output roll-off; no impulse responses, oversampling, or per-sample division.

**Controls:**
- **Drive** — input level into the saturator. Start low; 0 is exact bypass.
- **Volume** — output level, with makeup gain so the stage still behaves like a hot amplifier.
- **Warmth** — tube-style glue: gentle level-dependent compression, even harmonics, and a little HF softening. Default 0.5.

### 13. Tubescreamer

A digital recreation of the legendary mid-boost overdrive pedal. It features a characteristic "hump" in the frequency response and symmetrical soft-clipping, providing a creamy, sustained drive that cuts through any mix.
