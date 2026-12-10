#include <furi.h>
#include <furi_hal_rfid.h>
#include <gui/gui.h>
#include <gui/view_dispatcher.h>
#include <gui/modules/submenu.h>
#include <gui/modules/text_input.h>
#include <input/input.h>
#include <storage/storage.h>

#define SNIFF_FREQ_HZ 125000.0f
#define GAP_THRESHOLD_US 24u
#define OUT_DIR "/ext/apps_data/coiltap"
#define STREAM_BUF_BYTES 8192u
#define STREAM_TRIGGER 64u
#define READ_CHUNK 512u
#define RECORD_BYTES (2u * sizeof(uint32_t))
#define SETTLE_MS 400u
#define CT_NAME_MAX 32u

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
    uint32_t cells;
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

    char name_buf[CT_NAME_MAX];
    char out_path[192];
} App;

// --- capture ISR: carrier cycles accumulate, a field gap flushes one command cell ---

static volatile uint32_t g_carrier_accum_us;
static volatile uint32_t g_overrun;

static void coiltap_capture(bool level, uint32_t duration, void* context) {
    UNUSED(level);
    FuriStreamBuffer* stream = context;
    if(duration < GAP_THRESHOLD_US) {
        uint32_t acc = g_carrier_accum_us + duration;
        g_carrier_accum_us = (acc > 0x3FFFFFFFu) ? 0x3FFFFFFFu : acc;
        return;
    }
    uint32_t record[2] = {g_carrier_accum_us, duration};
    g_carrier_accum_us = 0;
    if(furi_stream_buffer_send(stream, record, RECORD_BYTES, 0) != RECORD_BYTES) {
        g_overrun++;
    }
}

// --- worker thread: owns the radio, drains the stream to a file ---

static int32_t coiltap_worker(void* context) {
    App* app = context;

    Storage* storage = furi_record_open(RECORD_STORAGE);
    storage_common_mkdir(storage, OUT_DIR);
    File* file = storage_file_alloc(storage);
    bool ok = storage_file_open(file, app->out_path, FSAM_WRITE, FSOM_CREATE_ALWAYS);

    if(ok) {
        // Configure read pins + comparator, then stop driving our own field so we
        // listen to the terminal instead of energizing a tag.
        furi_hal_rfid_tim_read_start(SNIFF_FREQ_HZ, 0.5f);
        furi_hal_rfid_tim_read_pause();
        furi_delay_ms(SETTLE_MS);

        g_carrier_accum_us = 0;
        g_overrun = 0;
        furi_hal_rfid_tim_read_capture_start(coiltap_capture, app->stream);

        uint8_t chunk[READ_CHUNK];
        uint64_t total = 0;
        while(app->worker_run && ok) {
            size_t n = furi_stream_buffer_receive(app->stream, chunk, sizeof(chunk), 100);
            if(n == 0) continue;
            ok = storage_file_write(file, chunk, n) == n;
            total += n;
            uint32_t cells = (uint32_t)(total / RECORD_BYTES);
            uint32_t ov = g_overrun;
            with_view_model(
                app->capture_view,
                CaptureModel * m,
                {
                    m->cells = cells;
                    m->overrun = ov;
                    m->spinner++;
                },
                true);
        }

        furi_hal_rfid_tim_read_capture_stop();
        furi_hal_rfid_tim_read_stop();
        furi_hal_rfid_pins_reset();
    }

    storage_file_close(file);
    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
    return 0;
}

static void coiltap_start(App* app) {
    snprintf(app->out_path, sizeof(app->out_path), OUT_DIR "/%s.bin", app->name_buf);
    app->worker_run = true;
    app->running = true;
    app->stream = furi_stream_buffer_alloc(STREAM_BUF_BYTES, STREAM_TRIGGER);
    with_view_model(
        app->capture_view,
        CaptureModel * m,
        {
            m->running = true;
            m->cells = 0;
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
}

// --- capture view drawing ---

static void coiltap_draw(Canvas* canvas, void* model) {
    CaptureModel* m = model;

    canvas_draw_box(canvas, 0, 0, 128, 13);
    canvas_set_color(canvas, ColorWhite);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 3, 10, "CoilTap");
    canvas_draw_str_aligned(
        canvas, 125, 10, AlignRight, AlignBottom, m->running ? "REC" : "idle");
    canvas_set_color(canvas, ColorBlack);

    canvas_set_font(canvas, FontSecondary);
    char line[64];
    snprintf(line, sizeof(line), "Name: %s", m->name);
    canvas_draw_str(canvas, 3, 25, line);

    if(m->running) {
        canvas_set_font(canvas, FontPrimary);
        snprintf(line, sizeof(line), "Cells: %lu", (unsigned long)m->cells);
        canvas_draw_str(canvas, 3, 42, line);
        canvas_set_font(canvas, FontSecondary);
        const char* sp = "|/-\\";
        char s[2] = {sp[m->spinner & 3], 0};
        canvas_draw_str(canvas, 100, 42, s);
        if(m->overrun > 0) {
            snprintf(line, sizeof(line), "Overruns: %lu (move closer)", (unsigned long)m->overrun);
            canvas_draw_str(canvas, 3, 53, line);
        }
        canvas_draw_str(canvas, 3, 63, "OK: stop   Back: menu");
    } else {
        canvas_draw_str(canvas, 3, 40, "Hold coil to the reader,");
        canvas_draw_str(canvas, 3, 50, "trigger a badge read.");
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
        { strncpy(m->name, app->name_buf, CT_NAME_MAX - 1); },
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
    view_dispatcher_add_view(app->view_dispatcher, ViewCapture, app->capture_view);

    view_dispatcher_switch_to_view(app->view_dispatcher, ViewMenu);
    view_dispatcher_run(app->view_dispatcher);

    coiltap_stop(app);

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