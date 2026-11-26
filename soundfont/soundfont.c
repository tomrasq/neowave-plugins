#include <dlfcn.h>
#include <limits.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <lv2/atom/atom.h>
#include <lv2/atom/forge.h>
#include <lv2/atom/util.h>
#include <lv2/core/lv2.h>
#include <lv2/midi/midi.h>
#include <lv2/patch/patch.h>
#include <lv2/urid/urid.h>
#include <lv2/worker/worker.h>

#define SF_MAX_PATH 4096

typedef struct _fluid_settings_t fluid_settings_t;
typedef struct _fluid_synth_t fluid_synth_t;

typedef fluid_settings_t* (*SFNewSettings)(void);
typedef void (*SFDeleteSettings)(fluid_settings_t*);
typedef int (*SFSetNum)(fluid_settings_t*, const char*, double);
typedef int (*SFSetInt)(fluid_settings_t*, const char*, int);
typedef fluid_synth_t* (*SFNewSynth)(fluid_settings_t*);
typedef void (*SFDeleteSynth)(fluid_synth_t*);
typedef int (*SFLoadFont)(fluid_synth_t*, const char*, int);
typedef int (*SFNoteOn)(fluid_synth_t*, int, int, int);
typedef int (*SFNoteOff)(fluid_synth_t*, int, int);
typedef int (*SFControlChange)(fluid_synth_t*, int, int, int);
typedef int (*SFPitchBend)(fluid_synth_t*, int, int);
typedef int (*SFProgramChange)(fluid_synth_t*, int, int);
typedef int (*SFAllNotesOff)(fluid_synth_t*, int);
typedef int (*SFSetGain)(fluid_synth_t*, float);
typedef int (*SFSetOnOff)(fluid_synth_t*, int);
typedef int (*SFProcess)(fluid_synth_t*, int, int, float**, int, float**);

typedef struct Synth {
    fluid_synth_t* handle;
    fluid_settings_t* settings;
    struct Synth* next;   /* lock-free retired stack link */
} Synth;

typedef struct {
    SFNewSettings new_settings;
    SFDeleteSettings delete_settings;
    SFSetNum set_num;
    SFSetInt set_int;
    SFNewSynth new_synth;
    SFDeleteSynth delete_synth;
    SFLoadFont load_font;
    SFNoteOn note_on;
    SFNoteOff note_off;
    SFControlChange control_change;
    SFPitchBend pitch_bend;
    SFProgramChange program_change;
    SFAllNotesOff all_notes_off;
    SFSetGain set_gain;
    SFSetOnOff set_reverb;
    SFSetOnOff set_chorus;
    SFProcess process;
} FluidApi;

typedef struct {
    LV2_URID midi_event;
    LV2_URID atom_object;
    LV2_URID atom_blank;
    LV2_URID atom_urid;
    LV2_URID atom_path;
    LV2_URID atom_string;
    LV2_URID patch_set;
    LV2_URID patch_property;
    LV2_URID patch_value;
    LV2_URID soundfont_prop;
} SFURIs;

typedef struct LoadMsg {
    struct LoadMsg* next;
    Synth* synth;
    char path[SF_MAX_PATH];
} LoadMsg;

typedef struct {
    const LV2_Atom_Sequence* midi_in;
    float* out_l;
    float* out_r;
    const float* gain;

    LV2_Worker_Schedule* schedule;
    SFURIs uris;
    double sample_rate;
    bool available;

    Synth* synth;
    /* Audio thread pushes old synths here; the LV2 worker pops and
     * destroys them. No teardown ever happens in run(). */
    _Atomic(Synth*) retired_synths;

    _Atomic(LoadMsg*) pending;
    _Atomic(LoadMsg*) retired_msgs;
    atomic_bool panic;

    char current_path[SF_MAX_PATH];
} Soundfont;

static FluidApi g_fluid;
static void* g_fluid_lib;

static void
destroy_synth(Synth* synth)
{
    if (!synth) {
        return;
    }
    g_fluid.delete_synth(synth->handle);
    g_fluid.delete_settings(synth->settings);
    free(synth);
}

static bool
bind_symbol(void* lib, const char* name, void* target)
{
    void* symbol = dlsym(lib, name);
    if (!symbol) {
        fprintf(stderr, "[soundfont] Missing FluidSynth symbol: %s\n", name);
        return false;
    }
    memcpy(target, &symbol, sizeof(symbol));
    return true;
}

static bool
load_fluid_api(void)
{
    static const char* const names[] = {
        "libfluidsynth.so.3", "libfluidsynth.so.2",
        "libfluidsynth.so.1", "libfluidsynth.so"
    };

    if (g_fluid_lib) {
        return g_fluid.process != NULL;
    }
    void* lib = NULL;
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        lib = dlopen(names[i], RTLD_LAZY | RTLD_LOCAL);
        if (lib) {
            break;
        }
    }
    if (!lib) {
        fprintf(stderr, "[soundfont] FluidSynth not found; install "
                        "libfluidsynth to use this plugin\n");
        return false;
    }

    FluidApi api = {0};
    bool ok =
        bind_symbol(lib, "new_fluid_settings", &api.new_settings) &&
        bind_symbol(lib, "delete_fluid_settings", &api.delete_settings) &&
        bind_symbol(lib, "fluid_settings_setnum", &api.set_num) &&
        bind_symbol(lib, "fluid_settings_setint", &api.set_int) &&
        bind_symbol(lib, "new_fluid_synth", &api.new_synth) &&
        bind_symbol(lib, "delete_fluid_synth", &api.delete_synth) &&
        bind_symbol(lib, "fluid_synth_sfload", &api.load_font) &&
        bind_symbol(lib, "fluid_synth_noteon", &api.note_on) &&
        bind_symbol(lib, "fluid_synth_noteoff", &api.note_off) &&
        bind_symbol(lib, "fluid_synth_cc", &api.control_change) &&
        bind_symbol(lib, "fluid_synth_pitch_bend", &api.pitch_bend) &&
        bind_symbol(lib, "fluid_synth_program_change", &api.program_change) &&
        bind_symbol(lib, "fluid_synth_all_notes_off", &api.all_notes_off) &&
        bind_symbol(lib, "fluid_synth_set_gain", &api.set_gain) &&
        bind_symbol(lib, "fluid_synth_set_reverb_on", &api.set_reverb) &&
        bind_symbol(lib, "fluid_synth_set_chorus_on", &api.set_chorus) &&
        bind_symbol(lib, "fluid_synth_process", &api.process);

    if (!ok) {
        dlclose(lib);
        return false;
    }
    g_fluid = api;
    g_fluid_lib = lib;
    return true;
}

static Synth*
make_synth(double sample_rate)
{
    fluid_settings_t* settings = g_fluid.new_settings();
    if (!settings) {
        return NULL;
    }
    Synth* synth = calloc(1, sizeof(*synth));
    if (!synth) {
        g_fluid.delete_settings(settings);
        return NULL;
    }
    synth->settings = settings;
    g_fluid.set_num(settings, "synth.sample-rate", sample_rate);
    g_fluid.set_int(settings, "synth.polyphony", 64);
    g_fluid.set_int(settings, "synth.threadsafe-api", 0);
    g_fluid.set_int(settings, "synth.chorus.active", 0);
    g_fluid.set_int(settings, "synth.reverb.active", 0);

    synth->handle = g_fluid.new_synth(settings);
    if (!synth->handle) {
        destroy_synth(synth);
        return NULL;
    }
    g_fluid.set_gain(synth->handle, 1.0f);
    g_fluid.set_reverb(synth->handle, 0);
    g_fluid.set_chorus(synth->handle, 0);
    return synth;
}

static Synth*
make_loaded_synth(const Soundfont* self, const char* path)
{
    Synth* synth = make_synth(self->sample_rate);
    if (!synth) {
        fprintf(stderr, "[soundfont] Failed to create FluidSynth instance\n");
        return NULL;
    }
    if (!path || !*path) {
        return synth;
    }
    if (g_fluid.load_font(synth->handle, path, 1) < 0) {
        fprintf(stderr, "[soundfont] Failed to load SoundFont: %s\n", path);
        destroy_synth(synth);
        return NULL;
    }
    fprintf(stderr, "[soundfont] Loaded SoundFont: %s\n", path);
    return synth;
}

static void
free_msgs(LoadMsg* msg)
{
    while (msg) {
        LoadMsg* next = msg->next;
        destroy_synth(msg->synth);
        free(msg);
        msg = next;
    }
}

static void
recycle_msg(Soundfont* self, LoadMsg* msg)
{
    msg->synth = NULL;
    LoadMsg* head = atomic_load_explicit(&self->retired_msgs, memory_order_relaxed);
    do {
        msg->next = head;
    } while (!atomic_compare_exchange_weak_explicit(
        &self->retired_msgs, &head, msg,
        memory_order_release, memory_order_relaxed));
}

/* Audio-thread side of retirement: just publish the old synth on a lock-free
 * stack. `destroy_synth()` (FluidSynth teardown + free) runs in the worker. */
static void
retire_synth(Soundfont* self, Synth* synth)
{
    if (!synth) {
        return;
    }
    Synth* head = atomic_load_explicit(&self->retired_synths,
                                       memory_order_relaxed);
    do {
        synth->next = head;
    } while (!atomic_compare_exchange_weak_explicit(
        &self->retired_synths, &head, synth,
        memory_order_release, memory_order_relaxed));
}

/* Nudge the worker even when the font switch itself arrives without a new
 * load job (e.g. a late load message applied after another one). */
static void
request_retire(Soundfont* self)
{
    if (self->schedule) {
        self->schedule->schedule_work(self->schedule->handle, 2, "R");
    }
}

static void
apply_pending_font(Soundfont* self)
{
    LoadMsg* msg = atomic_exchange_explicit(&self->pending, NULL,
                                            memory_order_acquire);
    if (!msg) {
        return;
    }
    Synth* next = msg->synth;
    memcpy(self->current_path, msg->path, sizeof(self->current_path));
    recycle_msg(self, msg);

    if (next) {
        retire_synth(self, self->synth);
        request_retire(self);
        self->synth = next;
    }
}

/* Worker-thread side: take everything the audio thread has retired. */
static void
drain_retired_synths(Soundfont* self)
{
    Synth* synth = atomic_exchange_explicit(&self->retired_synths, NULL,
                                            memory_order_acquire);
    while (synth) {
        Synth* next = synth->next;
        destroy_synth(synth);
        synth = next;
    }
}

static void
request_load(Soundfont* self, const char* path, uint32_t size)
{
    if (!self->schedule || size == 0) {
        return;
    }
    while (size && path[size - 1] == '\0') {
        --size;
    }
    if (size >= SF_MAX_PATH) {
        size = SF_MAX_PATH - 1;
    }
    char message[SF_MAX_PATH + 1];
    message[0] = 'L';
    memcpy(message + 1, path, size);
    message[size + 1] = '\0';
    self->schedule->schedule_work(self->schedule->handle, size + 2, message);
}

static bool
path_matches(const Soundfont* self, const char* path, uint32_t size)
{
    while (size && path[size - 1] == '\0') {
        --size;
    }
    if (size >= SF_MAX_PATH) {
        return false;
    }
    return strncmp(self->current_path, path, size) == 0 &&
           self->current_path[size] == '\0';
}

static void
handle_patch(Soundfont* self, const LV2_Atom_Object* object)
{
    if (object->body.otype != self->uris.patch_set) {
        return;
    }
    const LV2_Atom* property = NULL;
    const LV2_Atom* value = NULL;
    lv2_atom_object_get(object, self->uris.patch_property, &property,
                        self->uris.patch_value, &value, 0);
    if (!property || property->type != self->uris.atom_urid ||
        ((const LV2_Atom_URID*)property)->body != self->uris.soundfont_prop ||
        !value) {
        return;
    }
    if (value->type != self->uris.atom_path &&
        value->type != self->uris.atom_string) {
        return;
    }
    const char* path = (const char*)LV2_ATOM_BODY_CONST(value);
    if (path_matches(self, path, value->size)) {
        return;
    }
    request_load(self, path, value->size);
}

static void
handle_midi(Soundfont* self, const LV2_Atom* atom)
{
    if (!atom || atom->size < 2 || !self->synth) {
        return;
    }
    const uint8_t* data = LV2_ATOM_BODY_CONST(atom);
    const uint8_t command = data[0] & 0xf0;
    const int channel = data[0] & 0x0f;
    const int note = data[1];
    const int value = atom->size > 2 ? data[2] : 0;

    switch (command) {
    case LV2_MIDI_MSG_NOTE_ON:
        if (value) {
            g_fluid.note_on(self->synth->handle, channel, note, value);
        } else {
            g_fluid.note_off(self->synth->handle, channel, note);
        }
        break;
    case LV2_MIDI_MSG_NOTE_OFF:
        g_fluid.note_off(self->synth->handle, channel, note);
        break;
    case LV2_MIDI_MSG_CONTROLLER:
        g_fluid.control_change(self->synth->handle, channel, note, value);
        break;
    case LV2_MIDI_MSG_BENDER:
        g_fluid.pitch_bend(self->synth->handle, channel, note | (value << 7));
        break;
    case LV2_MIDI_MSG_PGM_CHANGE:
        g_fluid.program_change(self->synth->handle, channel, note);
        break;
    default:
        break;
    }
}

static void
handle_events(Soundfont* self)
{
    if (!self->midi_in) {
        return;
    }
    LV2_ATOM_SEQUENCE_FOREACH(self->midi_in, event) {
        if (event->body.type == self->uris.midi_event) {
            handle_midi(self, &event->body);
        } else if (event->body.type == self->uris.atom_object ||
                   event->body.type == self->uris.atom_blank) {
            handle_patch(self, (const LV2_Atom_Object*)&event->body);
        }
    }
}

static LV2_Handle
instantiate(const LV2_Descriptor* descriptor, double sample_rate,
            const char* bundle_path, const LV2_Feature* const* features)
{
    Soundfont* self = calloc(1, sizeof(*self));
    const LV2_URID_Map* map = NULL;
    (void)descriptor;
    (void)bundle_path;
    if (!self) {
        return NULL;
    }

    for (int i = 0; features && features[i]; ++i) {
        if (!strcmp(features[i]->URI, LV2_URID__map)) {
            map = features[i]->data;
        } else if (!strcmp(features[i]->URI, LV2_WORKER__schedule)) {
            self->schedule = features[i]->data;
        }
    }
    if (!map) {
        free(self);
        return NULL;
    }

    self->sample_rate = sample_rate;
    self->uris.midi_event = map->map(map->handle, LV2_MIDI__MidiEvent);
    self->uris.atom_object = map->map(map->handle, LV2_ATOM__Object);
    self->uris.atom_blank = map->map(map->handle, LV2_ATOM__Blank);
    self->uris.atom_urid = map->map(map->handle, LV2_ATOM__URID);
    self->uris.atom_path = map->map(map->handle, LV2_ATOM__Path);
    self->uris.atom_string = map->map(map->handle, LV2_ATOM__String);
    self->uris.patch_set = map->map(map->handle, LV2_PATCH__Set);
    self->uris.patch_property = map->map(map->handle, LV2_PATCH__property);
    self->uris.patch_value = map->map(map->handle, LV2_PATCH__value);
    self->uris.soundfont_prop = map->map(
        map->handle, "https://grumpydog.dev/plugins/soundfont#soundfont");

    atomic_init(&self->pending, NULL);
    atomic_init(&self->retired_msgs, NULL);
    atomic_init(&self->retired_synths, NULL);
    atomic_init(&self->panic, false);

    self->available = load_fluid_api();
    if (self->available) {
        self->synth = make_synth(sample_rate);
        self->available = self->synth != NULL;
    }
    return self;
}

static void
connect_port(LV2_Handle instance, uint32_t port, void* data)
{
    Soundfont* self = instance;
    switch (port) {
    case 0: self->midi_in = data; break;
    case 1: self->out_l = data; break;
    case 2: self->out_r = data; break;
    case 3: self->gain = data; break;
    default: break;
    }
}

static void
silence(Soundfont* self, uint32_t nframes)
{
    if (self->out_l) {
        memset(self->out_l, 0, nframes * sizeof(float));
    }
    if (self->out_r) {
        memset(self->out_r, 0, nframes * sizeof(float));
    }
}

static void
run(LV2_Handle instance, uint32_t nframes)
{
    Soundfont* self = instance;
    if (!self->available) {
        silence(self, nframes);
        return;
    }

    apply_pending_font(self);
    /* Panic is only a flag; the host already synchronises worker jobs. */
    if (atomic_exchange_explicit(&self->panic, false, memory_order_relaxed)) {
        g_fluid.all_notes_off(self->synth->handle, -1);
    }
    handle_events(self);

    if (!self->synth || !self->out_l || !self->out_r) {
        silence(self, nframes);
        return;
    }
    float* outputs[2] = { self->out_l, self->out_r };
    g_fluid.process(self->synth->handle, nframes, 0, NULL, 2, outputs);

    const float gain = self->gain ? *self->gain : 1.0f;
    if (isfinite(gain) && gain >= 0.0f && gain != 1.0f) {
        for (uint32_t i = 0; i < nframes; ++i) {
            self->out_l[i] *= gain;
            self->out_r[i] *= gain;
        }
    }
}

static uint32_t
work(LV2_Handle instance, LV2_Worker_Respond_Function respond,
     LV2_Worker_Respond_Handle handle, uint32_t size, const void* data)
{
    Soundfont* self = instance;
    (void)respond;
    (void)handle;
    if (size < 2 || !data) {
        return 0;
    }
    free_msgs(atomic_exchange_explicit(&self->retired_msgs, NULL,
                                       memory_order_acquire));
    /* All FluidSynth teardown happens here, never in run(). */
    drain_retired_synths(self);

    const char* message = data;
    if (message[0] == 'P') {
        atomic_store_explicit(&self->panic, true, memory_order_relaxed);
        return 0;
    }
    if (message[0] == 'R') {
        return 0;
    }
    if (message[0] != 'L') {
        return 0;
    }

    const char* path = message + 1;
    Synth* synth = make_loaded_synth(self, path);
    if (!synth) {
        return 0;
    }
    LoadMsg* msg = calloc(1, sizeof(*msg));
    if (!msg) {
        destroy_synth(synth);
        return 0;
    }
    msg->synth = synth;
    snprintf(msg->path, sizeof(msg->path), "%s", path);

    LoadMsg* old = atomic_exchange_explicit(&self->pending, msg,
                                            memory_order_release);
    if (old) {
        free_msgs(old);
    }
    return 0;
}

static void
deactivate(LV2_Handle instance)
{
    Soundfont* self = instance;
    if (self->available && self->synth) {
        g_fluid.all_notes_off(self->synth->handle, -1);
    }
    atomic_store_explicit(&self->panic, true, memory_order_relaxed);
}

static void
cleanup(LV2_Handle instance)
{
    Soundfont* self = instance;
    free_msgs(atomic_exchange_explicit(&self->pending, NULL,
                                       memory_order_relaxed));
    free_msgs(atomic_exchange_explicit(&self->retired_msgs, NULL,
                                       memory_order_relaxed));
    destroy_synth(self->synth);
    /* The host has stopped the worker by now; catch anything still queued. */
    drain_retired_synths(self);
    free(self);
}

static const void*
extension_data(const char* uri)
{
    if (!strcmp(uri, LV2_WORKER__interface)) {
        static const LV2_Worker_Interface worker = { work, NULL, NULL };
        return &worker;
    }
    return NULL;
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/soundfont",
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = NULL,
    .run = run,
    .deactivate = deactivate,
    .cleanup = cleanup,
    .extension_data = extension_data
};

LV2_SYMBOL_EXPORT
const LV2_Descriptor*
lv2_descriptor(uint32_t index)
{
    return index == 0 ? &descriptor : NULL;
}
