# Grumpy SoundFont

A simple LV2 SoundFont instrument. It accepts MIDI on the atom input port and
outputs stereo audio. Use the **Select file...** button in the host to choose an
`.sf2`/`.sf3` file; the path is saved with the project.

The plugin loads FluidSynth at runtime, so it builds without FluidSynth headers.
Install the FluidSynth shared library (`libfluidsynth.so.3` on most systems) to
use it. Missing library: the plugin stays silent and logs a clear message.
