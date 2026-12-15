/* Private SDL thread dispatcher included by gui_sdl.c. */

/* The app thread owns SDL events and window operations. The emulator worker
 * submits synchronous lifecycle and input requests at guest boundaries. */
typedef void (*GuiOwnerCall)(void *arg);
static struct {
    SDL_mutex *lock;
    SDL_cond *changed;
    SDL_threadID owner;
    GuiOwnerCall call;
    void *arg;
    uint64_t submitted, running, completed;
    bool done;
    atomic_bool quit;
    int status;
} gui_owner;

typedef struct {
    int (*run)(int, char **);
    int argc;
    char **argv;
} GuiWorkerArgs;

static int gui_quit_pending_owner(void);

static void gui_call_owner(GuiOwnerCall call, void *arg)
{
    if (!gui_owner.lock || SDL_ThreadID() == gui_owner.owner) {
        call(arg);
        return;
    }
    SDL_LockMutex(gui_owner.lock);
    const uint64_t sequence = ++gui_owner.submitted;
    gui_owner.arg = arg;
    gui_owner.call = call;
    SDL_CondSignal(gui_owner.changed);
    while (gui_owner.completed < sequence)
        SDL_CondWait(gui_owner.changed, gui_owner.lock);
    SDL_UnlockMutex(gui_owner.lock);
}

static void gui_complete_owner_call(void)
{
    SDL_LockMutex(gui_owner.lock);
    gui_owner.completed = gui_owner.running;
    SDL_CondSignal(gui_owner.changed);
    SDL_UnlockMutex(gui_owner.lock);
}

static int gui_worker_main(void *opaque)
{
    GuiWorkerArgs *args = opaque;
    int status = args->run(args->argc, args->argv);
    SDL_LockMutex(gui_owner.lock);
    gui_owner.status = status;
    gui_owner.done = true;
    SDL_CondSignal(gui_owner.changed);
    SDL_UnlockMutex(gui_owner.lock);
    return 0;
}

int gui_run_on_worker(int (*run)(int, char **), int argc, char **argv)
{
    gui_owner.lock = SDL_CreateMutex();
    gui_owner.changed = SDL_CreateCond();
    gui_owner.owner = SDL_ThreadID();
    GuiWorkerArgs args = {run, argc, argv};
    SDL_Thread *worker = NULL;
    if (gui_owner.lock && gui_owner.changed)
        worker = SDL_CreateThread(gui_worker_main, "dct3-mcu", &args);
    if (!worker) {
        fprintf(stderr, "[gui] could not start MCU worker: %s\n", SDL_GetError());
        gui_owner.status = 2;
    } else {
        fprintf(stderr, "[gui] MCU worker active\n");
        SDL_LockMutex(gui_owner.lock);
        while (!gui_owner.done) {
            if (!gui_owner.call) {
                if (SDL_CondWaitTimeout(gui_owner.changed, gui_owner.lock, 5) ==
                    SDL_MUTEX_TIMEDOUT && gui_quit_pending_owner())
                    atomic_store_explicit(&gui_owner.quit, true, memory_order_relaxed);
                continue;
            }
            GuiOwnerCall call = gui_owner.call;
            void *arg = gui_owner.arg;
            gui_owner.running = gui_owner.submitted;
            gui_owner.call = NULL;
            SDL_UnlockMutex(gui_owner.lock);
            call(arg);
            SDL_LockMutex(gui_owner.lock);
            if (gui_owner.completed < gui_owner.running) {
                gui_owner.completed = gui_owner.running;
                SDL_CondSignal(gui_owner.changed);
            }
        }
        SDL_UnlockMutex(gui_owner.lock);
        SDL_WaitThread(worker, NULL);
    }
    if (gui_owner.changed) SDL_DestroyCond(gui_owner.changed);
    if (gui_owner.lock) SDL_DestroyMutex(gui_owner.lock);
    gui_owner.lock = NULL;
    gui_owner.changed = NULL;
    return gui_owner.status;
}
