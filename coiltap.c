#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_rfid.h>
#include <furi_hal_cortex.h>
#include <gui/gui.h>
#include <gui/view_dispatcher.h>
#include <gui/modules/submenu.h>
#include <gui/modules/text_input.h>
#include <input/input.h>
#include <storage/storage.h>

#define SNIFF_FREQ_HZ 125000.0f
#define OUT_DIR "/ext/apps_data/coiltap"
#define STREAM_BUF_BYTES 32768u
#define STREAM_TRIGGER 64u
#define READ_CHUNK 512u
#define RECORD_BYTES (sizeof(uint32_t))
#define SETTLE_MS 400u
#define CT_NAME_MAX 32u
#define FIELD_POLL_MS 250u
#define RATE_WINDOW_MS 500u
#define ACT_FULL_RATE 3000u

typedef enum {
    ViewMenu,
    ViewName,
    ViewCapture,
} CoilTapView;

typedef enum {
    MenuNewCapture,
    MenuHelp,
} CoilTapMenuItem;

typedef struct {
    bool running;
    bool field_present;
    uint32_t field_hz;
    uint32_t edges;
    uint32_t rate;
    uint32_t elapsed_s;
    uint32_t overrun;
    uint32_t spinner;
    char name[CT_NAME_MAX];
} CaptureModel;

typedef struct {
    Gui* gui;
    ViewDispatcher* view_dispatcher;
    Submenu* submenu;
    TextInput* text_input;
    View* capture_view;

    FuriThread* worker;
    FuriStreamBuffer* stream;
    volatile bool worker_run;
    bool running;

    FuriTimer* field_timer;
    bool field_monitoring;

    char name_buf[CT_NAME_MAX];
    char out_path[192];
} App;

// --- capture ISR: one raw record per comparator edge ---

static volatile uint32_t g_overrun;
static volatile uint32_t g_last_cyc;
static uint32_t g_cyc_per_us;

// bit31 = comparator level, bits0..30 = microseconds since the previous
// edge. The delta is timestamped from DWT here rather than taken from the
// read timer, which stays paused, so edge timing does not depend on a
// stopped timer. No reduction, so the reader's envelope dips survive.
static void coiltap_comp_cb(bool level, void* context) {
    FuriStreamBuffer* stream = context;
    uint32_t now = DWT->CYCCNT;
    uint32_t delta_us = (now - g_last_cyc) / g_cyc_per_us;
    g_last_cyc = now;
    uint32_t record = (delta_us > 0x7FFFFFFFu ? 0x7FFFFFFFu : delta_us) |
                      (level ? 0x80000000u : 0u);
    if(furi_stream_buffer_send(stream, &record, RECORD_BYTES, 0) != RECORD_BYTES) {
        g_overrun++;
    }
}

// --- field monitor: idle-only carrier probe, releases the comparator before capture ---

static void coiltap_field_timer_cb(void* context) {
    App* app = context;
    uint32_t hz = 0;
    bool present = furi_hal_rfid_field_is_present(&hz);
    with_view_model(
        app->capture_view,
        CaptureModel * m,
        {
            m->field_present = present;
            m->field_hz = present ? hz : 0;
        },
        true);
}

static void coiltap_field_monitor_start(App* app) {
    if(app->field_monitoring || app->running) return;
    furi_hal_rfid_field_detect_start();
    app->field_timer =
        furi_timer_alloc(coiltap_field_timer_cb, FuriTimerTypePeriodic, app);
    furi_timer_start(app->field_timer, furi_ms_to_ticks(FIELD_POLL_MS));
    app->field_monitoring = true;
}

static void coiltap_field_monitor_stop(App* app) {
    if(!app->field_monitoring) return;
    furi_timer_stop(app->field_timer);
    furi_timer_free(app->field_timer);
    app->field_timer = NULL;
    furi_hal_rfid_field_detect_stop();
    app->field_monitoring = false;
}

// --- worker thread: owns the radio during capture, drains the stream to a file ---

static int32_t coiltap_worker(void* context) {
    App* app = context;

    Storage* storage = furi_record_open(RECORD_STORAGE);
    storage_common_mkdir(storage, OUT_DIR);
    File* file = storage_file_alloc(storage);
    bool ok = storage_file_open(file, app->out_path, FSAM_WRITE, FSOM_CREATE_ALWAYS);

    if(ok) {
        // Configure the read pins and comparator reference, then stop driving
        // our own field so we listen to the terminal instead of a tag.
        furi_hal_rfid_tim_read_start(SNIFF_FREQ_HZ, 0.5f);
        furi_hal_rfid_tim_read_pause();
        furi_delay_ms(SETTLE_MS);

        g_cyc_per_us = furi_hal_cortex_instructions_per_microsecond();
        if(g_cyc_per_us == 0) g_cyc_per_us = 64;
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        g_last_cyc = DWT->CYCCNT;
        g_overrun = 0;

        furi_hal_rfid_comp_set_callback(coiltap_comp_cb, app->stream);
        furi_hal_rfid_comp_start();

        uint8_t chunk[READ_CHUNK];
        uint64_t total = 0;
        uint32_t tick_hz = furi_kernel_get_tick_frequency();
        uint32_t start_tick = furi_get_tick();
        uint32_t rate_tick = start_tick;
        uint32_t rate_edges = 0;
        uint32_t rate = 0;

        while(app->worker_run && ok) {
            size_t n = furi_stream_buffer_receive(app->stream, chunk, sizeof(chunk), 100);
            if(n > 0) {
                ok = storage_file_write(file, chunk, n) == n;
                total += n;
            }

            uint32_t now = furi_get_tick();
            uint32_t edges = (uint32_t)(total / RECORD_BYTES);
            uint32_t window = now - rate_tick;
            if(window >= furi_ms_to_ticks(RATE_WINDOW_MS)) {
                rate = ((edges - rate_edges) * tick_hz) / window;
                rate_tick = now;
                rate_edges = edges;
            }
            uint32_t elapsed = (now - start_tick) / tick_hz;
            uint32_t ov = g_overrun;
            with_view_model(
                app->capture_view,
                CaptureModel * m,
                {
                    m->edges = edges;
                    m->rate = rate;
                    m->elapsed_s = elapsed;
                    m->overrun = ov;
                    m->spinner++;
                },
                true);
        }

        furi_hal_rfid_comp_stop();
        furi_hal_rfid_comp_set_callback(NULL, NULL);
        furi_hal_rfid_tim_read_stop();
        furi_hal_rfid_pins_reset();
    }

    storage_file_close(file);
    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
    return 0;
}

static void coiltap_start(App* app) {
    coiltap_field_monitor_stop(app);
    snprintf(app->out_path, sizeof(app->out_path), OUT_DIR "/%s.bin", app->name_buf);
    app->worker_run = true;
    app->running = true;
    app->stream = furi_stream_buffer_alloc(STREAM_BUF_BYTES, STREAM_TRIGGER);
    with_view_model(
        app->capture_view,
        CaptureModel * m,
        {
            m->running = true;
            m->edges = 0;
            m->rate = 0;
            m->elapsed_s = 0;
            m->overrun = 0;
        },
        true);
    app->worker = furi_thread_alloc_ex("CoilTapWorker", 2 * 1024, coiltap_worker, app);
    furi_thread_start(app->worker);
}

static void coiltap_stop(App* app) {
    if(!app->running) return;
    app->worker_run = false;
    furi_thread_join(app->worker);
    furi_thread_free(app->worker);
    furi_stream_buffer_free(app->stream);
    app->running = false;
    with_view_model(app->capture_view, CaptureModel * m, { m->running = false; }, true);
    coiltap_field_monitor_start(app);
}

// --- capture view ---

static void coiltap_fmt_field(const CaptureModel* m, char* buf, size_t len) {
    if(m->field_present) {
        snprintf(
            buf, len, "Field: %lu.%01lu kHz", m->field_hz / 1000,
            (m->field_hz % 1000) / 100);
    } else {
        snprintf(buf, len, "Field: none");
    }
}

static void coiltap_draw(Canvas* canvas, void* model) {
    CaptureModel* m = model;
    char line[64];

    canvas_draw_box(canvas, 0, 0, 128, 13);
    canvas_set_color(canvas, ColorWhite);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 3, 10, "CoilTap");
    canvas_draw_str_aligned(
        canvas, 125, 10, AlignRight, AlignBottom, m->running ? "REC" : "idle");
    canvas_set_color(canvas, ColorBlack);
    canvas_set_font(canvas, FontSecondary);

    if(m->running) {
        coiltap_fmt_field(m, line, sizeof(line));
        canvas_draw_str(canvas, 3, 24, line);

        snprintf(line, sizeof(line), "Edges: %lu   %lu/s", m->edges, m->rate);
        canvas_draw_str(canvas, 3, 35, line);

        snprintf(line, sizeof(line), "Time %02lu:%02lu", m->elapsed_s / 60, m->elapsed_s % 60);
        canvas_draw_str(canvas, 3, 45, line);
        const char* sp = "|/-\\";
        char s[2] = {sp[m->spinner & 3], 0};
        canvas_draw_str(canvas, 119, 45, s);

        uint32_t fill = m->rate >= ACT_FULL_RATE ? 122u : (m->rate * 122u) / ACT_FULL_RATE;
        canvas_draw_frame(canvas, 3, 49, 122, 7);
        if(fill > 0) canvas_draw_box(canvas, 3, 49, fill, 7);

        if(m->overrun > 0) {
            snprintf(line, sizeof(line), "Overruns: %lu (move closer)", m->overrun);
            canvas_draw_str(canvas, 3, 63, line);
        } else {
            canvas_draw_str(canvas, 3, 63, "OK: stop   Back: menu");
        }
    } else {
        snprintf(line, sizeof(line), "Name: %s", m->name);
        canvas_draw_str(canvas, 3, 24, line);
        coiltap_fmt_field(m, line, sizeof(line));
        canvas_draw_str(canvas, 3, 37, line);
        canvas_draw_str(
            canvas, 3, 50, m->field_present ? "Reader field detected." : "Hold coil to reader.");
        canvas_draw_str(canvas, 3, 63, "OK: start   Back: menu");
    }
}

static bool coiltap_capture_input(InputEvent* event, void* context) {
    App* app = context;
    if(event->type != InputTypeShort) return false;

    if(event->key == InputKeyOk) {
        if(app->running)
            coiltap_stop(app);
        else
            coiltap_start(app);
        return true;
    }
    if(event->key == InputKeyBack) {
        if(app->running) {
            coiltap_stop(app);
            return true;
        }
        return false;
    }
    return false;
}

static void coiltap_capture_enter(void* context) {
    App* app = context;
    coiltap_field_monitor_start(app);
}

static void coiltap_capture_exit(void* context) {
    App* app = context;
    coiltap_field_monitor_stop(app);
}

// --- navigation ---

static uint32_t coiltap_capture_prev(void* context) {
    UNUSED(context);
    return ViewMenu;
}

static uint32_t coiltap_name_prev(void* context) {
    UNUSED(context);
    return ViewMenu;
}

static bool coiltap_nav(void* context) {
    UNUSED(context);
    return false;
}

static void coiltap_name_done(void* context) {
    App* app = context;
    if(app->name_buf[0] == '\0') strncpy(app->name_buf, "capture", CT_NAME_MAX);
    with_view_model(
        app->capture_view,
        CaptureModel * m,
        {
            strncpy(m->name, app->name_buf, CT_NAME_MAX - 1);
            m->field_present = false;
            m->field_hz = 0;
        },
        false);
    view_dispatcher_switch_to_view(app->view_dispatcher, ViewCapture);
}

static void coiltap_menu_cb(void* context, uint32_t index) {
    App* app = context;
    if(index == MenuNewCapture) {
        app->name_buf[0] = '\0';
        text_input_set_header_text(app->text_input, "Name this capture");
        text_input_set_result_callback(
            app->text_input, coiltap_name_done, app, app->name_buf, CT_NAME_MAX, true);
        view_dispatcher_switch_to_view(app->view_dispatcher, ViewName);
    } else {
        strncpy(app->name_buf, "capture", CT_NAME_MAX);
        coiltap_name_done(app);
    }
}

int32_t coiltap_app(void* p) {
    UNUSED(p);
    App* app = malloc(sizeof(App));
    app->running = false;
    app->field_timer = NULL;
    app->field_monitoring = false;
    app->name_buf[0] = '\0';

    app->gui = furi_record_open(RECORD_GUI);
    app->view_dispatcher = view_dispatcher_alloc();
    view_dispatcher_attach_to_gui(app->view_dispatcher, app->gui, ViewDispatcherTypeFullscreen);
    view_dispatcher_set_event_callback_context(app->view_dispatcher, app);
    view_dispatcher_set_navigation_event_callback(app->view_dispatcher, coiltap_nav);

    app->submenu = submenu_alloc();
    submenu_add_item(app->submenu, "New capture", MenuNewCapture, coiltap_menu_cb, app);
    submenu_add_item(app->submenu, "How to use", MenuHelp, coiltap_menu_cb, app);
    view_dispatcher_add_view(app->view_dispatcher, ViewMenu, submenu_get_view(app->submenu));

    app->text_input = text_input_alloc();
    view_set_previous_callback(text_input_get_view(app->text_input), coiltap_name_prev);
    view_dispatcher_add_view(app->view_dispatcher, ViewName, text_input_get_view(app->text_input));

    app->capture_view = view_alloc();
    view_set_context(app->capture_view, app);
    view_allocate_model(app->capture_view, ViewModelTypeLocking, sizeof(CaptureModel));
    view_set_draw_callback(app->capture_view, coiltap_draw);
    view_set_input_callback(app->capture_view, coiltap_capture_input);
    view_set_previous_callback(app->capture_view, coiltap_capture_prev);
    view_set_enter_callback(app->capture_view, coiltap_capture_enter);
    view_set_exit_callback(app->capture_view, coiltap_capture_exit);
    view_dispatcher_add_view(app->view_dispatcher, ViewCapture, app->capture_view);

    view_dispatcher_switch_to_view(app->view_dispatcher, ViewMenu);
    view_dispatcher_run(app->view_dispatcher);

    coiltap_stop(app);
    coiltap_field_monitor_stop(app);

    view_dispatcher_remove_view(app->view_dispatcher, ViewMenu);
    view_dispatcher_remove_view(app->view_dispatcher, ViewName);
    view_dispatcher_remove_view(app->view_dispatcher, ViewCapture);
    submenu_free(app->submenu);
    text_input_free(app->text_input);
    view_free(app->capture_view);
    view_dispatcher_free(app->view_dispatcher);
    furi_record_close(RECORD_GUI);
    free(app);
    return 0;
}
