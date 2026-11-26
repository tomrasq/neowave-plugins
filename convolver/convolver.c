#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#if defined(__x86_64__) || defined(__i386__)
#    include <immintrin.h>
#endif

static bool g_use_avx2 = false;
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
#define BINS (FFT_SIZE / 2 + 1)
#define MAX_PARTITIONS 512
#define ANTI_DENORMAL 1e-15f
#define PREPARED_POOL 3
#define WORK_JOB_MAGIC 0x4E574352u /* "NWCR" */

static void cleanup(LV2_Handle instance);

typedef struct {
    LV2_URID atom_Object, atom_Blank, atom_Path, atom_URID;
    LV2_URID patch_Set, patch_Get, patch_property, patch_value, file_prop;
} URIDs;

/* IR FFT data prepared off the audio thread. The audio thread copies the bins
 * into its private ir_parts arrays, then returns the slot to the worker via
 * recycle_stack. No allocation or free happens in run(). */
typedef struct PreparedIR {
    uint32_t len;
    char path[1024];
    int num_partitions;
    float start;
    float end;
    fftwf_complex* parts[2][MAX_PARTITIONS];
    struct PreparedIR* next;
} PreparedIR;

typedef struct {
    uint32_t magic;
    uint32_t kind; /* 0 = trim change */
    float start;
    float end;
} WorkJob;

/* All DSP state that must exist once per channel. */
typedef struct {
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
    bool ir_loaded;
} ConvolverChannel;

typedef struct {
    float* ports[10];

    ConvolverChannel ch[2];

    /* Worker -> audio mailbox and audio -> worker recycle stack. */
    _Atomic(PreparedIR*) ready_ir;
    _Atomic(PreparedIR*) recycle_stack;
    PreparedIR* free_list;
    PreparedIR prepared_pool[PREPARED_POOL];

    /* Owned by the worker thread only. */
    float* worker_raw[2];
    uint32_t worker_raw_len;
    char worker_path[1024];
    float* worker_fft_in;

    /* Audio thread writes these; worker reads them for IR-load jobs. */
    _Atomic(uint32_t) request_start_bits;
    _Atomic(uint32_t) request_end_bits;
    float requested_start;
    float requested_end;
    bool trim_request_pending;

    LV2_URID_Map* map;
    LV2_Worker_Schedule* schedule;
    URIDs urids;

    char current_ir_path[1024];
    bool needs_initial_load;
    LV2_State_Map_Path* state_map;

    volatile bool notify_path_change;
    LV2_Atom_Forge forge;
} Convolver;

static uint32_t float_bits(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static float bits_float(uint32_t bits) {
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void free_prepared_parts(PreparedIR* p) {
    if (!p) return;
    for (int c = 0; c < 2; ++c) {
        for (int i = 0; i < MAX_PARTITIONS; ++i) {
            if (p->parts[c][i]) {
                fftwf_free(p->parts[c][i]);
                p->parts[c][i] = NULL;
            }
        }
    }
}

static void drain_recycled(Convolver* self) {
    PreparedIR* list =
        atomic_exchange_explicit(&self->recycle_stack, NULL, memory_order_acquire);
    while (list) {
        PreparedIR* next = list->next;
        list->next = self->free_list;
        self->free_list = list;
        list = next;
    }
}

/* Compute the same trim window and partition count the old audio-thread path
 * used, then FFT each slice into a worker-owned prepared slot. */
static void build_and_publish(Convolver* self, float start, float end) {
    if (!self->worker_raw[0] || self->worker_raw_len == 0 ||
        !self->worker_fft_in || !self->ch[0].plan_fwd) return;

    drain_recycled(self);

    /* An unpublished slot can be reclaimed directly; the audio thread has not
     * seen it yet. */
    PreparedIR* stale = atomic_exchange_explicit(&self->ready_ir, NULL,
                                                 memory_order_acq_rel);
    if (stale) {
        stale->next = self->free_list;
        self->free_list = stale;
    }

    PreparedIR* p = self->free_list;
    if (!p) {
        /* All slots are still in flight. The audio thread keeps requesting
         * this trim while it differs from the adopted one, so a later worker
         * job will build it. */
        return;
    }
    self->free_list = p->next;
    p->next = NULL;

    uint32_t len = self->worker_raw_len;
    uint32_t start_idx = (uint32_t)(start * (float)len);
    uint32_t end_idx = (uint32_t)(end * (float)len);

    if (start_idx >= len) start_idx = len - 1;
    if (end_idx <= start_idx) end_idx = start_idx + 1;

    uint32_t active_len = end_idx - start_idx;
    int num_partitions = (int)((active_len + PARTITION_SIZE - 1) / PARTITION_SIZE);
    if (num_partitions > MAX_PARTITIONS) num_partitions = MAX_PARTITIONS;

    for (int c = 0; c < 2; ++c) {
        for (int part = 0; part < num_partitions; ++part) {
            memset(self->worker_fft_in, 0, FFT_SIZE * sizeof(float));
            int offset = part * PARTITION_SIZE;
            int to_copy = (int)active_len - offset;
            if (to_copy > PARTITION_SIZE) to_copy = PARTITION_SIZE;
            if (to_copy > 0) {
                memcpy(self->worker_fft_in,
                       &self->worker_raw[c][start_idx + offset],
                       (size_t)to_copy * sizeof(float));
            }
            fftwf_execute_dft_r2c(self->ch[0].plan_fwd, self->worker_fft_in,
                                  p->parts[c][part]);
        }
    }

    p->len = len;
    p->num_partitions = num_partitions;
    p->start = start;
    p->end = end;
    strncpy(p->path, self->worker_path, sizeof(p->path) - 1);
    p->path[sizeof(p->path) - 1] = '\0';

    atomic_store_explicit(&self->ready_ir, p, memory_order_release);
}

static LV2_Worker_Status work(LV2_Handle instance, LV2_Worker_Respond_Function respond,
                               LV2_Worker_Respond_Handle handle, uint32_t size, const void* data) {
    Convolver* self = (Convolver*)instance;
    (void)respond;
    (void)handle;

    if (!data || size == 0) return LV2_WORKER_ERR_UNKNOWN;

    if (size == sizeof(WorkJob)) {
        WorkJob job;
        memcpy(&job, data, sizeof(job));
        if (job.magic == WORK_JOB_MAGIC && job.kind == 0) {
            build_and_publish(self, job.start, job.end);
            return LV2_WORKER_SUCCESS;
        }
    }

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
        (float*)malloc((size_t)new_len * sizeof(float)),
        (float*)malloc((size_t)new_len * sizeof(float))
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

    free(self->worker_raw[0]);
    free(self->worker_raw[1]);
    self->worker_raw[0] = raw[0];
    self->worker_raw[1] = raw[1];
    self->worker_raw_len = new_len;
    strncpy(self->worker_path, (const char*)data, sizeof(self->worker_path) - 1);
    self->worker_path[sizeof(self->worker_path) - 1] = '\0';

    const float start = bits_float(atomic_load_explicit(&self->request_start_bits,
                                                        memory_order_acquire));
    const float end = bits_float(atomic_load_explicit(&self->request_end_bits,
                                                      memory_order_acquire));
    build_and_publish(self, start, end);
    return LV2_WORKER_SUCCESS;
}

static void destroy_prepared_pool(Convolver* self) {
    for (int i = 0; i < PREPARED_POOL; ++i) {
        free_prepared_parts(&self->prepared_pool[i]);
    }
    self->free_list = NULL;
    atomic_store_explicit(&self->ready_ir, NULL, memory_order_relaxed);
    atomic_store_explicit(&self->recycle_stack, NULL, memory_order_relaxed);
}

static LV2_Handle instantiate(const LV2_Descriptor* desc, double rate, const char* path, const LV2_Feature* const* features) {
    (void)desc; (void)rate; (void)path;

    Convolver* self = (Convolver*)calloc(1, sizeof(Convolver));
    if (!self) return NULL;

    atomic_init(&self->ready_ir, NULL);
    atomic_init(&self->recycle_stack, NULL);
    atomic_init(&self->request_start_bits, float_bits(0.0f));
    atomic_init(&self->request_end_bits, float_bits(1.0f));
    self->requested_start = 0.0f;
    self->requested_end = 1.0f;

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
            ch->ir_parts[i] = fftwf_alloc_complex(BINS);
            ch->audio_history[i] = fftwf_alloc_complex(BINS);
            if (!ch->ir_parts[i] || !ch->audio_history[i]) {
                cleanup((LV2_Handle)self);
                return NULL;
            }
            memset(ch->audio_history[i], 0, BINS * sizeof(fftwf_complex));
        }

        ch->y_freq = fftwf_alloc_complex(BINS);
        ch->fft_in = fftwf_alloc_real(FFT_SIZE);
        ch->fft_out = fftwf_alloc_real(FFT_SIZE);
        if (!ch->y_freq || !ch->fft_in || !ch->fft_out) {
            cleanup((LV2_Handle)self);
            return NULL;
        }

        ch->plan_fwd = fftwf_plan_dft_r2c_1d(FFT_SIZE, ch->fft_in, ch->audio_history[0], FFTW_MEASURE);
        ch->plan_inv = fftwf_plan_dft_c2r_1d(FFT_SIZE, ch->y_freq, ch->fft_out, FFTW_MEASURE);
        if (!ch->plan_fwd || !ch->plan_inv) {
            cleanup((LV2_Handle)self);
            return NULL;
        }
    }

    self->worker_fft_in = fftwf_alloc_real(FFT_SIZE);
    if (!self->worker_fft_in) {
        cleanup((LV2_Handle)self);
        return NULL;
    }

    for (int slot = 0; slot < PREPARED_POOL; ++slot) {
        PreparedIR* p = &self->prepared_pool[slot];
        for (int c = 0; c < 2; ++c) {
            for (int i = 0; i < MAX_PARTITIONS; ++i) {
                p->parts[c][i] = fftwf_alloc_complex(BINS);
                if (!p->parts[c][i]) {
                    cleanup((LV2_Handle)self);
                    return NULL;
                }
            }
        }
        p->next = self->free_list;
        self->free_list = p;
    }

    self->needs_initial_load = false;
#if defined(__x86_64__) || defined(__i386__)
    __builtin_cpu_init();
    g_use_avx2 = __builtin_cpu_supports("avx2");
#endif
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
                memset(ch->audio_history[i], 0, BINS * sizeof(fftwf_complex));
            }
        }

        memset(ch->prev_input, 0, sizeof(ch->prev_input));
        memset(ch->in_fifo, 0, sizeof(ch->in_fifo));
        memset(ch->out_fifo, 0, sizeof(ch->out_fifo));
        memset(ch->y_freq, 0, BINS * sizeof(fftwf_complex));
        memset(ch->fft_in, 0, FFT_SIZE * sizeof(float));
        memset(ch->fft_out, 0, FFT_SIZE * sizeof(float));

        ch->history_idx = 0;
        ch->fifo_pos = 0;
    }
}

/* Audio thread: publish a trim change to the worker. Repeated requests while
 * the change is outstanding are harmless; build_and_publish() drops jobs when
 * every prepared slot is still in flight. */
static void request_trim_prep(Convolver* self, float start, float end) {
    if (!self || !self->schedule) return;
    if (fabsf(start - self->requested_start) <= 0.001f &&
        fabsf(end - self->requested_end) <= 0.001f) return;

    self->requested_start = start;
    self->requested_end = end;
    atomic_store_explicit(&self->request_start_bits, float_bits(start),
                          memory_order_release);
    atomic_store_explicit(&self->request_end_bits, float_bits(end),
                          memory_order_release);

    WorkJob job = {
        .magic = WORK_JOB_MAGIC,
        .kind = 0,
        .start = start,
        .end = end,
    };
    self->schedule->schedule_work(self->schedule->handle, sizeof(job), &job);
    self->trim_request_pending = true;
}

/* Audio thread: adopt the newest prepared IR. The history clear here is the
 * same one the old force_ir_update path performed; dropping it produced the
 * loud stale-tail regression. */
static void adopt_ready_ir(Convolver* self) {
    PreparedIR* p = atomic_exchange_explicit(&self->ready_ir, NULL,
                                             memory_order_acquire);
    if (!p) return;

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];
        for (int part = 0; part < p->num_partitions; ++part) {
            memcpy(ch->ir_parts[part], p->parts[c][part],
                   BINS * sizeof(fftwf_complex));
        }
        ch->num_partitions = p->num_partitions;
        ch->ir_loaded = true;
        ch->last_start = p->start;
        ch->last_end = p->end;

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            memset(ch->audio_history[i], 0, BINS * sizeof(fftwf_complex));
        }
    }

    strncpy(self->current_ir_path, p->path, sizeof(self->current_ir_path) - 1);
    self->current_ir_path[sizeof(self->current_ir_path) - 1] = '\0';
    self->notify_path_change = true;
    self->trim_request_pending = false;

    p->next = atomic_load_explicit(&self->recycle_stack, memory_order_relaxed);
    atomic_store_explicit(&self->recycle_stack, p, memory_order_release);
}

static void handle_ir_state_load(Convolver *self) {
    adopt_ready_ir(self);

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


#if defined(__x86_64__) || defined(__i386__)
__attribute__((target("avx2")))
static void accumulate_partition_avx2(fftwf_complex* restrict y,
                                      const fftwf_complex* restrict x,
                                      const fftwf_complex* restrict h,
                                      int bins) {
    const __m256i idx_r = _mm256_set_epi32(6, 6, 4, 4, 2, 2, 0, 0);
    const __m256i idx_i = _mm256_set_epi32(7, 7, 5, 5, 3, 3, 1, 1);
    int i = 0;
    for (; i + 3 < bins; i += 4) {
        __m256 xv = _mm256_loadu_ps(&x[i][0]);
        __m256 hv = _mm256_loadu_ps(&h[i][0]);
        __m256 xr = _mm256_permutevar8x32_ps(xv, idx_r);
        __m256 xi = _mm256_permutevar8x32_ps(xv, idx_i);
        __m256 hr = _mm256_permutevar8x32_ps(hv, idx_r);
        __m256 hi = _mm256_permutevar8x32_ps(hv, idx_i);
        __m256 real = _mm256_sub_ps(_mm256_mul_ps(xr, hr), _mm256_mul_ps(xi, hi));
        __m256 imag = _mm256_add_ps(_mm256_mul_ps(xr, hi), _mm256_mul_ps(xi, hr));
        __m256 inc = _mm256_blend_ps(real, imag, 0xAA);
        _mm256_storeu_ps(&y[i][0], _mm256_add_ps(_mm256_loadu_ps(&y[i][0]), inc));
    }
    for (; i < bins; ++i) {
        y[i][0] += x[i][0] * h[i][0] - x[i][1] * h[i][1];
        y[i][1] += x[i][0] * h[i][1] + x[i][1] * h[i][0];
    }
}
#endif

static void process_channel(ConvolverChannel* ch, const float* in,
                            float* out, uint32_t n_samples,
                            float wet, float gain) {
    if (!ch || !in || !out) return;

    if (!ch->ir_loaded) {
        for (uint32_t i = 0; i < n_samples; ++i) out[i] = in[i] * gain;
        return;
    }

    const int bins = BINS;
    const float one_minus_wet = 1.0f - wet;
    const float scale = 1.0f / FFT_SIZE;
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
            out[processed + i] = (dry_sig * one_minus_wet + wet_sig * wet) * gain;
        }

        ch->fifo_pos += (int)chunk;
        processed += chunk;

        if (ch->fifo_pos == PARTITION_SIZE) {
            memcpy(ch->fft_in, ch->prev_input, PARTITION_SIZE * sizeof(float));
            memcpy(ch->fft_in + PARTITION_SIZE, ch->in_fifo, PARTITION_SIZE * sizeof(float));
            memcpy(ch->prev_input, ch->in_fifo, PARTITION_SIZE * sizeof(float));

            fftwf_execute_dft_r2c(ch->plan_fwd, ch->fft_in, ch->audio_history[ch->history_idx]);
            memset(ch->y_freq, 0, bins * sizeof(fftwf_complex));

            for (int p = 0; p < ch->num_partitions; p++) {
                int h_idx = (ch->history_idx - p + MAX_PARTITIONS) % MAX_PARTITIONS;
                fftwf_complex* H_p = ch->ir_parts[p];
                fftwf_complex* X_p = ch->audio_history[h_idx];

#if defined(__x86_64__) || defined(__i386__)
                if (g_use_avx2) {
                    accumulate_partition_avx2(ch->y_freq, X_p, H_p, bins);
                } else
#endif
                {
                    for (int i = 0; i < bins; ++i) {
                        ch->y_freq[i][0] += X_p[i][0] * H_p[i][0] - X_p[i][1] * H_p[i][1];
                        ch->y_freq[i][1] += X_p[i][0] * H_p[i][1] + X_p[i][1] * H_p[i][0];
                    }
                }
            }

            fftwf_execute_dft_c2r(ch->plan_inv, ch->y_freq, ch->fft_out);

            for (int i = 0; i < PARTITION_SIZE; i++) {
                ch->out_fifo[i] = ch->fft_out[PARTITION_SIZE + i] * scale;
            }

            if (++ch->history_idx == MAX_PARTITIONS) ch->history_idx = 0;
            ch->fifo_pos = 0;
        }
    }
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    Convolver* self = (Convolver*)instance;

    float gain = *self->ports[3];
    float raw_wet = *self->ports[2];
    // Using a cubic curve for better resolution at low values
    float wet = raw_wet * raw_wet * raw_wet;

    float current_start = *self->ports[4];
    float current_end = *self->ports[5];

    request_trim_prep(self, current_start, current_end);
    handle_ir_state_load(self);

    const float* in_l = self->ports[0];
    const float* in_r = self->ports[8] ? self->ports[8] : self->ports[0];
    float* out_l = self->ports[1];
    float* out_r = self->ports[9];

    process_channel(&self->ch[0], in_l, out_l, n_samples, wet, gain);
    process_channel(&self->ch[1], in_r, out_r, n_samples, wet, gain);
}

static void cleanup(LV2_Handle instance) {
    Convolver* self = (Convolver*)instance;
    if (!self) return;

    destroy_prepared_pool(self);
    free(self->worker_raw[0]);
    free(self->worker_raw[1]);
    if (self->worker_fft_in) fftwf_free(self->worker_fft_in);

    for (int c = 0; c < 2; c++) {
        ConvolverChannel* ch = &self->ch[c];

        if (ch->plan_fwd) fftwf_destroy_plan(ch->plan_fwd);
        if (ch->plan_inv) fftwf_destroy_plan(ch->plan_inv);

        for (int i = 0; i < MAX_PARTITIONS; i++) {
            if (ch->ir_parts[i]) fftwf_free(ch->ir_parts[i]);
            if (ch->audio_history[i]) fftwf_free(ch->audio_history[i]);
        }
        if (ch->y_freq) fftwf_free(ch->y_freq);
        if (ch->fft_in) fftwf_free(ch->fft_in);
        if (ch->fft_out) fftwf_free(ch->fft_out);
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
    .instantiate = instantiate,
    .connect_port = connect_port,
    .activate = activate,
    .run = run,
    .deactivate = NULL,
    .cleanup = cleanup,
    .extension_data = extension_data
};

LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0) ? &descriptor : NULL;
}
