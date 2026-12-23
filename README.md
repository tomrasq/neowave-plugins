# neowave-plugins

This is a small collection of basic LV2 plugins, some of them made for [Neowave audio editor](github.com/tomrasq/neowave).

Most are interoperable with other DAWs that support the LV2 protocol, but a few are written with the Neowave's LV2 extended protocol (they may work with other editors as well but the specifics will be ignored).

I've made these plugins based on my own needs, so do not expect something extremely good, meant to be used in professional setups.

As a guitarplayer, the most important ones are the Convolver (cab simulation with proper impulse responses), Tubescreamer, Delay, etc. Reverb can be either be achieved using DSP simulation or the Convolver.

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

### 1. Convolver

A high-performance convolution engine that lets you load Impulse Response (IR) files to simulate real spaces or cabinets. Stereo IR files are processed in true stereo; mono IR files are applied equally to both channels.

**Usage**: Select a .wav file (currently the only supported format).

**Controls**: Includes parameters for Wet/Dry mix, Master Gain, and unique Sample Start/End sliders to trim your impulse response in real-time.  

### 2. Tubeamp

A light "hot tube" studio saturator for warming guitar, keys and mixes without heavy distortion. Uses a small asymmetric tanh lookup table plus DC blocking and a gentle output roll-off; no impulse responses, oversampling, or per-sample division.

**Controls:**
- **Drive** — input level into the saturator. Start low; 0 is exact bypass.
- **Volume** — output level, with makeup gain so the stage still behaves like a hot amplifier.
- **Warmth** — tube-style glue: gentle level-dependent compression, even harmonics, and a little HF softening. Default 0.5.

### 3. Chorus

A clean, warm, wide stereo chorus inspired by the classic Boss CE-1 / CE-2 analog character. Two delay lines are modulated by LFOs running 180° out of phase, giving the classic shimmering stereo image that sits beautifully on guitar, Wurlitzer, Rhodes, synths and vocals.

**Controls:**
- **Rate** — modulation speed (log sweep, ~0.03 Hz → 8 Hz). Precise at slow, subtle settings.
- **Depth** — how far the delay time is modulated.
- **Mix** — dry/wet blend.
- **Warmth** — high-cut on the wet signal. Higher = darker, smoother and more vintage; keeps it clean and non-harsh on guitar and keys.
- **Feedback** — subtle regeneration into the delay lines for a little extra body (CE-1 richness). Keep low for a clean chorus.

**Usage:** Works with mono or stereo input and always produces a wide stereo output. For guitar, feed a mono signal to both inputs — the inverted LFOs create the stereo width automatically.

### 4. Tremolo

A classic volume modulation effect. It varies the amplitude of the signal over time using an LFO, creating a rhythmic "pulsing" or "stuttering" sound ranging from subtle vintage vibes to modern chopped effects.

### 5. Tubescreamer

A digital recreation of the legendary mid-boost overdrive pedal. It features a characteristic "hump" in the frequency response and symmetrical soft-clipping, providing a creamy, sustained drive that cuts through any mix.

### 6. SoundFont

A simple SF2/SF3 instrument. MIDI in, stereo out, one Gain control, and a file picker for the SoundFont. The path is saved with the project.

FluidSynth is loaded at runtime, so no dev headers are needed to build. Install the FluidSynth shared library to use the plugin; without it, the plugin stays silent and logs a message.


