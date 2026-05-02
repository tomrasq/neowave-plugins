# lv2-plugins

A collection of simple, basic LV2 plugins for Linux that can be used on any host available (Ardour, Carla, etc.).
Instructions
Dependencies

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

## Included Plugins

### 1. Convolver

A high-performance convolution engine that lets you load Impulse Response (IR) files to simulate real spaces or cabinets.

    Usage: Select a .wav file (currently the only supported format).

    Controls: Includes parameters for Wet/Dry mix, Master Gain, and unique Sample Start/End sliders to trim your impulse response in real-time.  

### 2. Tube Sim

Simulates the warm, non-linear characteristics of vacuum tube amplifiers.  

- 12AT7: Provides an asymmetric soft-clipping effect, rich in even harmonics for a classic preamp feel.  
- EL84: A harder, more compressed saturation typical of power tubes.  
- Both: Chains the 12AT7 (preamp) into the EL84 (power) for maximum harmonic saturation.  

### 3. Chorus

Adds thickness and width to your signal by modulating the pitch of a delayed version of the input. It uses a Low-Frequency Oscillator (LFO) to create a "shimmering" ensemble effect, perfect for adding movement to guitars or synths.

### 4. Tremolo

A classic volume modulation effect. It varies the amplitude of the signal over time using an LFO, creating a rhythmic "pulsing" or "stuttering" sound ranging from subtle vintage vibes to modern chopped effects.

### 5. Tubescreamer

A digital recreation of the legendary mid-boost overdrive pedal. It features a characteristic "hump" in the frequency response and symmetrical soft-clipping, providing a creamy, sustained drive that cuts through any mix.

## Credits

Maintained by tomrasq [grumpydog.dev](https://grumpydog.dev).
