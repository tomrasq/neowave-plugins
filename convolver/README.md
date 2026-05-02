# grumpy-convolver

A simple LV2 convolver plugin written in C.

This is an experiment on "vibe-coding" (a.k.a.) "assisted development" where I use Gemini AI to produce some usable stuff.

It's a convolution plugin which takes an IR (impulse response) file and applies to the audio input in real time.

Also, internally it uses the highly efficient FFT3W for fast Fourier transformations.

It works pretty well and doesn't suck all the CPU cycles (DSP usage) in the process.

## Installation

Just run `make` as usual and `make install`:

```
make
make install
```

It'll be installed in your home directory as `~/.lv2/grumpy-convolver.lv2`.

## Usage

Re-scan your plugins on your favorite DAW or plugin host (like Carla, perhaps).

Then select an impulse response file and voilà.

Enjoy (I guess).
