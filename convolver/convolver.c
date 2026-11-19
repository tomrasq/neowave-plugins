#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include <stdatomic.h>
#include <sndfile.h>
#include <fftw3.h>
#include <lv2/core/lv2.h>
#include <lv2/worker/worker.h>
#include <lv2/urid/urid.h>
#include <lv2/atom/atom.h>
#include <lv2/atom/util.h>
#include <lv2/patch/patch.h>
#include <lv2/state/state.h>
#include <lv2/atom/forge.h>

// Partitioning Constants
#define PARTITION_SIZE 1024
#define FFT_SIZE (PARTITION_SIZE * 2)
#define MAX_PARTITIONS 512
#define ANTI_DENORMAL 1e-15f

typedef struct {
    LV2_URID atom_Object, atom_Blank, atom_Path, atom_URID;
    LV2_URID patch_Set, patch_Get, patch_property, patch_value, file_prop;
} URIDs;

/* All DSP state that must exist once per channel. */
typedef struct {
    float* ir_raw;
    uint32_t ir_raw_len;
    volatile bool ir_loaded;
    volatile bool force_ir_update;

    // Partitioning Buffers
    int num_partitions;
    fftwf_complex* ir_parts[MAX_PARTITIONS];
    fftwf_complex* audio_history[MAX_PARTITIONS];
    fftwf_complex* y_freq;
    int history_idx;

    // FFTW Working Memory
    float* fft_in;
    float* fft_out;
    fftwf_plan plan_fwd;
    fftwf_plan plan_inv;

    // I/O Ring Buffering
    float prev_input[PARTITION_SIZE];
    float in_fifo[PARTITION_SIZE];
    float out_fifo[PARTITION_SIZE];
    int fifo_pos;

    float last_start;
    float last_end;
} ConvolverChannel;

/* IR data is loaded on the LV2 worker thread and applied on the audio thread. */
typedef struct {
    float* channels[2];
    uint32_t len;
    char path[1024];
} PendingIR;

typedef struct {
    float* ports[10];

    ConvolverChannel ch[2];
    _Atomic(PendingIR*) pending_ir;

    LV2_URID_Map* map;
    LV2_Worker_Schedule* schedule;
    URIDs urids;

    char current_ir_path[1024];
    bool needs_initial_load;
    LV2_State_Map_Path* state_map;

    volatile bool notify_path_change;
    LV2_Atom_Forge forge;
} Convolver;

static void free_pending_ir(PendingIR* p) {
    if (!p) return;
    free(p->channels[0]);
    free(p->channels[1]);
    free(p);
}

static LV2_Worker_Status work(LV2_Handle instance, LV2_Worker_Respond_Function respond,
                              LV2_Worker_Respond_Handle handle, uint32_t size, const void* data) {
    Convolver* self = (Convolver*)instance;
    (void)respond;
    (void)handle;

    if (!data || size == 0) return LV2_WORKER_ERR_UNKNOWN;

    SF_INFO sfinfo = {0};
    SNDFILE* f = sf_open((const char*)data, SFM_READ, &sfinfo);
    if (!f) return LV2_WORKER_ERR_UNKNOWN;

    int file_channels = sfinfo.channels;
    if (file_channels < 1) {
        sf_close(f);
        return LV2_WORKER_ERR_UNKNOWN;
    }

    uint32_t max_frames = MAX_PARTITIONS * PARTITION_SIZE;
    uint32_t new_len = (sfinfo.frames > (sf_count_t)max_frames)
                       ? max_frames
                       : (uint32_t)sfinfo.frames;
    if (new_len == 0) {
        sf_close(f);
        return LV2_WORKER_ERR_UNKNOWN;
    }

    float* raw[2] = {
        (float*)calloc(new_len, sizeof(float)),
        (float*)calloc(new_len, sizeof(float))
    };
    float* interleaved = (float*)malloc((size_t)new_len * (size_t)file_channels * sizeof(float));

    if (!raw[0] || !raw[1] || !interleaved) {
        free(raw[0]);
        free(raw[1]);
        free(interleaved);
        sf_close(f);
        return LV2_WORKER_ERR_NO_SPACE;
    }

    sf_count_t got = sf_readf_float(f, interleaved, (sf_count_t)new_len);
    sf_close(f);

    uint32_t frames = (got > 0) ? (uint32_t)got : 0;
    int right_channel = (file_channels > 1) ? 1 : 0;
    for (uint32_t i = 0; i < frames; i++) {
        raw[0][i] = interleaved[(size_t)i * file_channels];
        raw[1][i] = interleaved[(size_t)i * file_channels + right_channel];
    }
    free(interleaved);

    PendingIR* pending = (PendingIR*)malloc(sizeof(PendingIR));
    if (!pending) {
        free(raw[0]);
        free(raw[1]);
        return LV2_WORKER_ERR_NO_SPACE;
    }

    pending->channels[0] = raw[0];
    pending->channels[1] = raw[1];
    pending->len = new_len;
    strncpy(pending->path, (const char*)data, sizeof(pending->path) - 1);
    pending->path[sizeof(pending->path) - 1] = '\0';

    /* If another load arrived before the audio thread applied the previous
     * one, the older pending buffers are no longer needed. */
    PendingIR* old = atomic_exchange_explicit(&self->pending_ir, pending, memory_order_acq_rel);
    free_pending_ir(old);

    printf("[grumpy convolver] IR loaded: %u frames, %d channel(s), %s\n",
           new_len, file_channels, pending->path);
    return LV2_WORKER_SUCCESS;
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    (void)desc; (void)rate; (void)path;

    Convolver* self = (Convolver*)calloc(1, sizeof(Convolver));
    if (!self) return NULL;

    atomic_init(&self->pending_ir, NULL);

    for (int i = 0; features[i]; ++i) {
        if (!strcmp(features[i]->URI, LV2_URID__map))
            self->map = (LV2_URID_Map*)features[i]->data;
        else if (!strcmp(features[i]->URI, LV2_WORKER__schedule))
            self->schedule = (LV2_Worker_Schedule*)features[i]->data;
        else if (!strcmp(features[i]->URI, LV2_STATE__mapPath))
            self->state_map = (LV2_State_Map_Path*)features[i]->data;
    }

    if (!self->map || !self->schedule) {
        free(self);
        return NULL;
    }

    self->urids.atom_Object    = self->map->map(self->map->handle, LV2_ATOM__Object);
    self->urids.atom_Blank     = self->map->map(self->map->handle, LV2_ATOM__Blank);
    self->urids.atom_Path      = self->map->map(self->map->handle, LV2_ATOM__Path);
    self->urids.atom_URID      = self->map->map(self->map->handle, LV2_ATOM__URID);
    self->urids.patch_Set      = self->map->map(self->map->handle, LV2_PATCH__Set);
    self->urids.patch_property = self->map->map(self->map->handle, LV2_PATCH__property);
    self->urids.patch_value    = self->map->map(self->map->handle, LV2_PATCH__value);
    self->urids.file_prop      = self->map->map(self->map->handle, "https://grumpydog.dev/plugins/convolver#file");
    self->urids.patch_Get      = self->map->map(self->map->handle, LV2_PATCH__Get);

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            ch->ir_parts[i] = fftwf_alloc_complex(FFT_SIZE / 2 + 1);
            ch->audio_history[i] = fftwf_alloc_complex(FFT_SIZE / 2 + 1);
            memset(ch->audio_history[i], 0, (FFT_SIZE / 2 + 1) * sizeof(fftwf_complex));
        }

        ch->y_freq = fftwf_alloc_complex(FFT_SIZE / 2 + 1);
        ch->fft_in = fftwf_alloc_real(FFT_SIZE);
        ch->fft_out = fftwf_alloc_real(FFT_SIZE);

        ch->plan_fwd = fftwf_plan_dft_r2c_1d(FFT_SIZE, ch->fft_in, ch->audio_history[0], FFTW_MEASURE);
        ch->plan_inv = fftwf_plan_dft_c2r_1d(FFT_SIZE, ch->y_freq, ch->fft_out, FFTW_MEASURE);
    }

    self->needs_initial_load = false;
    lv2_atom_forge_init(&self->forge, self->map);

    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    ((Convolver*)instance)->ports[port] = (float*)data;
}

/* Clear the convolution history and FIFO delay lines. Without this, stopping
 * the transport freezes whatever audio is still in the partition histories;
 * the next play resumes from that state and plays the leftover tail even
 * when there is no clip under the playhead. */
static void activate(LV2_Handle instance) {
    Convolver* self = (Convolver*)instance;
    if (!self) return;

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            if (ch->audio_history[i]) {
                memset(ch->audio_history[i], 0,
                       (FFT_SIZE / 2 + 1) * sizeof(fftwf_complex));
            }
        }

        memset(ch->prev_input, 0, sizeof(ch->prev_input));
        memset(ch->in_fifo, 0, sizeof(ch->in_fifo));
        memset(ch->out_fifo, 0, sizeof(ch->out_fifo));
        memset(ch->y_freq, 0, (FFT_SIZE / 2 + 1) * sizeof(fftwf_complex));
        memset(ch->fft_in, 0, FFT_SIZE * sizeof(float));
        memset(ch->fft_out, 0, FFT_SIZE * sizeof(float));

        ch->history_idx = 0;
        ch->fifo_pos = 0;
    }
}

/* Take ownership of any IR loaded by the worker thread. Runs on the audio
 * thread, so freeing the previous IR here avoids a cross-thread free race. */
static void apply_pending_ir(Convolver* self) {
    PendingIR* pending = atomic_exchange_explicit(&self->pending_ir, NULL, memory_order_acquire);
    if (!pending) return;

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];
        float* old = ch->ir_raw;

        ch->ir_raw = pending->channels[c];
        ch->ir_raw_len = pending->len;
        ch->ir_loaded = true;
        ch->force_ir_update = true;

        free(old);
    }

    strncpy(self->current_ir_path, pending->path, sizeof(self->current_ir_path) - 1);
    self->current_ir_path[sizeof(self->current_ir_path) - 1] = '\0';
    self->notify_path_change = true;

    free(pending);
}

static void handle_ir_state_load(Convolver *self) {
    apply_pending_ir(self);

    bool ui_requested_state = false;

    if (self->needs_initial_load && self->current_ir_path[0] != '\0') {
        self->schedule->schedule_work(self->schedule->handle, strlen(self->current_ir_path) + 1, self->current_ir_path);
        self->needs_initial_load = false;
    }

    LV2_Atom_Sequence* seq = (LV2_Atom_Sequence*)self->ports[6];
    LV2_ATOM_SEQUENCE_FOREACH(seq, ev) {
        if (ev->body.type == self->urids.atom_Object || ev->body.type == self->urids.atom_Blank) {
            const LV2_Atom_Object* obj = (const LV2_Atom_Object*)&ev->body;

            // The UI is asking: "What are your current properties?"
            if (obj->body.otype == self->urids.patch_Get) {
                ui_requested_state = true;
            }
            // The UI is commanding: "Load this file!"
            else if (obj->body.otype == self->urids.patch_Set) {
                const LV2_Atom *prop = NULL, *val = NULL;
                lv2_atom_object_get(obj,
                        self->urids.patch_property,
                        &prop, self->urids.patch_value, &val, 0);

                if (prop && prop->type == self->urids.atom_URID && ((LV2_Atom_URID*)prop)->body == self->urids.file_prop && val) {
                    if (val->type == self->urids.atom_Path) {
                        const char* path = (const char*)LV2_ATOM_BODY_CONST(val);
                        self->schedule->schedule_work(self->schedule->handle, val->size + 1, path);
                        self->notify_path_change = true; // Echo back to confirm
                    }
                }
            }
        }
    }

    LV2_Atom_Sequence* out_seq = (LV2_Atom_Sequence*)self->ports[7];
    LV2_Atom_Forge_Frame frame;
    lv2_atom_forge_set_buffer(&self->forge, (uint8_t*)out_seq, out_seq->atom.size + sizeof(LV2_Atom_Sequence));
    lv2_atom_forge_sequence_head(&self->forge, &frame, 0);

    // If the UI asked for it OR we just loaded a new file, broadcast the path
    if ((ui_requested_state || self->notify_path_change) && self->current_ir_path[0] != '\0') {
        lv2_atom_forge_frame_time(&self->forge, 0);
        LV2_Atom_Forge_Frame object_frame;

        lv2_atom_forge_object(&self->forge, &object_frame, 0, self->urids.patch_Set);
        lv2_atom_forge_key(&self->forge, self->urids.patch_property);
        lv2_atom_forge_urid(&self->forge, self->urids.file_prop);
        lv2_atom_forge_key(&self->forge, self->urids.patch_value);
        lv2_atom_forge_path(&self->forge, self->current_ir_path, strlen(self->current_ir_path));
        lv2_atom_forge_pop(&self->forge, &object_frame);

        self->notify_path_change = false;
    }
    lv2_atom_forge_pop(&self->forge, &frame);
}

static void process_channel(ConvolverChannel* ch, const float* in, float* out,
                            uint32_t n_samples, float wet, float gain,
                            float current_start, float current_end) {
    if (!ch || !in || !out) return;

    if (!ch->ir_loaded || !ch->ir_raw) {
        for (uint32_t i = 0; i < n_samples; ++i) out[i] = in[i] * gain;
        return;
    }

    if (ch->force_ir_update ||
            fabsf(current_start - ch->last_start) > 0.001f ||
            fabsf(current_end - ch->last_end) > 0.001f) {
        uint32_t start_idx = (uint32_t)(current_start * ch->ir_raw_len);
        uint32_t end_idx   = (uint32_t)(current_end * ch->ir_raw_len);

        if (start_idx >= ch->ir_raw_len) start_idx = ch->ir_raw_len - 1;
        if (end_idx <= start_idx) end_idx = start_idx + 1;

        uint32_t active_len = end_idx - start_idx;
        ch->num_partitions = (active_len + PARTITION_SIZE - 1) / PARTITION_SIZE;
        if (ch->num_partitions > MAX_PARTITIONS) ch->num_partitions = MAX_PARTITIONS;

        for (int p = 0; p < ch->num_partitions; p++) {
            memset(ch->fft_in, 0, FFT_SIZE * sizeof(float));
            int offset = p * PARTITION_SIZE;
            int to_copy = (int)active_len - offset;

            if (to_copy > PARTITION_SIZE) to_copy = PARTITION_SIZE;
            if (to_copy > 0) {
                memcpy(ch->fft_in, &ch->ir_raw[start_idx + offset], (size_t)to_copy * sizeof(float));
            }
            fftwf_execute_dft_r2c(ch->plan_fwd, ch->fft_in, ch->ir_parts[p]);
        }

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            memset(ch->audio_history[i], 0, (FFT_SIZE / 2 + 1) * sizeof(fftwf_complex));
        }

        ch->last_start = current_start;
        ch->last_end = current_end;
        ch->force_ir_update = false;
    }

    uint32_t processed = 0;
    while (processed < n_samples) {
        uint32_t chunk = PARTITION_SIZE - (uint32_t)ch->fifo_pos;
        if (chunk > (n_samples - processed)) chunk = n_samples - processed;

        for (uint32_t i = 0; i < chunk; ++i) {
            ch->in_fifo[ch->fifo_pos + i] = in[processed + i] + ANTI_DENORMAL;
        }

        for (uint32_t i = 0; i < chunk; i++) {
            float dry_sig = in[processed + i];
            float wet_sig = ch->out_fifo[ch->fifo_pos + i];
            out[processed + i] = (dry_sig * (1.0f - wet) + wet_sig * wet) * gain;
        }

        ch->fifo_pos += (int)chunk;
        processed += chunk;

        if (ch->fifo_pos == PARTITION_SIZE) {
            memcpy(ch->fft_in, ch->prev_input, PARTITION_SIZE * sizeof(float));
            memcpy(ch->fft_in + PARTITION_SIZE, ch->in_fifo, PARTITION_SIZE * sizeof(float));
            memcpy(ch->prev_input, ch->in_fifo, PARTITION_SIZE * sizeof(float));

            fftwf_execute_dft_r2c(ch->plan_fwd, ch->fft_in, ch->audio_history[ch->history_idx]);
            memset(ch->y_freq, 0, (FFT_SIZE / 2 + 1) * sizeof(fftwf_complex));

            for (int p = 0; p < ch->num_partitions; p++) {
                int h_idx = (ch->history_idx - p + MAX_PARTITIONS) % MAX_PARTITIONS;
                fftwf_complex* H_p = ch->ir_parts[p];
                fftwf_complex* X_p = ch->audio_history[h_idx];

                for (int i = 0; i < (FFT_SIZE / 2 + 1); i++) {
                    ch->y_freq[i][0] += X_p[i][0] * H_p[i][0] - X_p[i][1] * H_p[i][1];
                    ch->y_freq[i][1] += X_p[i][0] * H_p[i][1] + X_p[i][1] * H_p[i][0];
                }
            }

            fftwf_execute_dft_c2r(ch->plan_inv, ch->y_freq, ch->fft_out);

            float scale = 1.0f / FFT_SIZE;
            for (int i = 0; i < PARTITION_SIZE; i++) {
                ch->out_fifo[i] = ch->fft_out[PARTITION_SIZE + i] * scale;
            }

            ch->history_idx = (ch->history_idx + 1) % MAX_PARTITIONS;
            ch->fifo_pos = 0;
        }
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    Convolver* self = (Convolver*)instance;

    handle_ir_state_load(self);

    float gain = *self->ports[3];
    float raw_wet = *self->ports[2];
    // Using a cubic curve for better resolution at low values
    float wet = raw_wet * raw_wet * raw_wet;

    float current_start = *self->ports[4];
    float current_end = *self->ports[5];

    const float* in_l = self->ports[0];
    const float* in_r = self->ports[8] ? self->ports[8] : self->ports[0];
    float* out_l = self->ports[1];
    float* out_r = self->ports[9];

    process_channel(&self->ch[0], in_l, out_l, n_samples, wet, gain, current_start, current_end);
    process_channel(&self->ch[1], in_r, out_r, n_samples, wet, gain, current_start, current_end);
}

static void cleanup(LV2_Handle instance) {
    Convolver* self = (Convolver*)instance;
    if (!self) return;

    free_pending_ir(atomic_exchange_explicit(&self->pending_ir, NULL, memory_order_acq_rel));

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];

        if (ch->plan_fwd) fftwf_destroy_plan(ch->plan_fwd);
        if (ch->plan_inv) fftwf_destroy_plan(ch->plan_inv);

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            fftwf_free(ch->ir_parts[i]);
            fftwf_free(ch->audio_history[i]);
        }
        fftwf_free(ch->y_freq);
        fftwf_free(ch->fft_in);
        fftwf_free(ch->fft_out);
        free(ch->ir_raw);
    }

    free(self);
}

static LV2_State_Status state_save(LV2_Handle instance, LV2_State_Store_Function store,
                                   LV2_State_Handle handle, uint32_t flags, const LV2_Feature* const* features) {
    (void)flags; (void)features;
    Convolver* self = (Convolver*)instance;

    if (self->current_ir_path[0] != '\0') {
        store(handle, self->urids.file_prop, self->current_ir_path,
              strlen(self->current_ir_path) + 1, self->urids.atom_Path,
              LV2_STATE_IS_POD);
    }
    return LV2_STATE_SUCCESS;
}

static LV2_State_Status state_restore(LV2_Handle instance, LV2_State_Retrieve_Function retrieve,
                                      LV2_State_Handle handle, uint32_t flags, const LV2_Feature* const* features) {
    (void)flags; (void)features;
    Convolver* self = (Convolver*)instance;
    size_t size; uint32_t type, flags_ret;
    const void* value = retrieve(handle, self->urids.file_prop, &size, &type, &flags_ret);

    if (value && type == self->urids.atom_Path) {
        strncpy(self->current_ir_path, (const char*)value, sizeof(self->current_ir_path) - 1);
        self->current_ir_path[sizeof(self->current_ir_path) - 1] = '\0';
        self->needs_initial_load = true;
    }

    return LV2_STATE_SUCCESS;
}

static const LV2_Worker_Interface worker = { work, NULL, NULL };
static const LV2_State_Interface state_iface = { state_save, state_restore };

static const void* extension_data(const char* uri) {
    if (!strcmp(uri, LV2_WORKER__interface)) return &worker;
    if (!strcmp(uri, LV2_STATE__interface)) return &state_iface;
    return NULL;
}

static const LV2_Descriptor descriptor = {
    .URI = "https://grumpydog.dev/plugins/convolver",
    .instantiate = instantiate, .connect_port = connect_port, .activate = activate,
    .run = run, .deactivate = NULL, .cleanup = cleanup, .extension_data = extension_data
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
