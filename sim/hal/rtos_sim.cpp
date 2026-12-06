// Deterministic FreeRTOS emulation.
//
// Every firmware task is a real thread, but only one thread (a task or the simulator
// itself) ever runs at a time. Virtual time only advances in run_until(): each 1 ms
// tick the simulator steps the world, then hands the CPU to every task whose wake
// time has come (highest priority first) and waits until it blocks again in
// vTaskDelay/vTaskDelayUntil/delay. Task code therefore executes in zero virtual time,
// and runs are bit-for-bit reproducible.
#include <algorithm>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "freertos/FreeRTOS.h"
#include "../src/hal_bridge.h"

struct SimTask {
    int id;
    std::string name;
    int priority;
    TaskFunction_t fn;
    void *arg;
    uint64_t wake_us = 0;
    uint64_t runs = 0;
    uint64_t overruns = 0;
    std::thread thread;
};

struct SimMutex {
    int owner = -2;  // -2 = free, -1 = simulator/setup context, >=0 task id
};

namespace {
std::mutex g_m;
std::condition_variable g_cv;
int g_running = -1;  // who holds the CPU: -1 = simulator thread
uint64_t g_now_us = 0;
std::vector<SimTask *> g_tasks;
std::function<void(uint64_t)> g_tick_hook;
thread_local int t_self = -1;
bool g_in_run_until = false;

// Called by a task thread: give the CPU back to the simulator and sleep until rescheduled.
void block_until(uint64_t wake_us) {
    SimTask *t = g_tasks[t_self];
    t->wake_us = wake_us;
    std::unique_lock<std::mutex> lk(g_m);
    g_running = -1;
    g_cv.notify_all();
    g_cv.wait(lk, [&] { return g_running == t->id; });
}

void task_entry(SimTask *t) {
    t_self = t->id;
    {
        std::unique_lock<std::mutex> lk(g_m);
        g_cv.wait(lk, [&] { return g_running == t->id; });
    }
    t->fn(t->arg);
    // FreeRTOS tasks must never return. Park forever.
    fprintf(stderr, "[sim] task %s returned (illegal in FreeRTOS)\n", t->name.c_str());
    block_until(UINT64_MAX);
}

void run_task(SimTask *t) {
    t->runs++;
    std::unique_lock<std::mutex> lk(g_m);
    g_running = t->id;
    g_cv.notify_all();
    g_cv.wait(lk, [] { return g_running == -1; });
}

void run_ready_tasks() {
    // Run each ready task; a task that is still ready after running (yielded with a wake
    // time <= now) gets another turn only after the others, and at most a bounded number
    // of times per tick to avoid live-lock.
    for (int guard = 0; guard < 64; guard++) {
        SimTask *best = nullptr;
        for (SimTask *t : g_tasks) {
            if (t->wake_us <= g_now_us && (!best || t->priority > best->priority ||
                                          (t->priority == best->priority && t->wake_us < best->wake_us))) {
                best = t;
            }
        }
        if (!best) return;
        run_task(best);
    }
}

SimTask *create_task(TaskFunction_t fn, const char *name, void *param, UBaseType_t prio) {
    SimTask *t = new SimTask();
    t->id = (int)g_tasks.size();
    t->name = name ? name : "task";
    t->priority = (int)prio;
    t->fn = fn;
    t->arg = param;
    t->wake_us = g_now_us;  // ready immediately
    g_tasks.push_back(t);
    t->thread = std::thread(task_entry, t);
    t->thread.detach();
    return t;
}
}  // namespace

namespace simhal {
uint64_t now_us() { return g_now_us; }
void set_tick_hook(std::function<void(uint64_t)> hook) { g_tick_hook = std::move(hook); }
int task_count() { return (int)g_tasks.size(); }
TaskStats task_stats(int i) {
    SimTask *t = g_tasks[i];
    return {t->name, t->priority, t->runs, t->overruns};
}

void run_until(uint64_t t_us) {
    if (t_self != -1) {  // called from a task: behave like a blocking delay
        block_until(t_us);
        return;
    }
    g_in_run_until = true;
    while (g_now_us + 1000 <= t_us) {
        g_now_us += 1000;
        if (g_tick_hook) g_tick_hook(g_now_us);
        run_ready_tasks();
    }
    g_in_run_until = false;
}

static void (*g_loop_fn)() = nullptr;
static void loop_task(void *) {
    for (;;) g_loop_fn();  // loop() itself calls vTaskDelay
}
void start_loop_task(void (*loop_fn)()) {
    g_loop_fn = loop_fn;
    create_task(loop_task, "loopTask", nullptr, 1);
}
}  // namespace simhal

// ---- FreeRTOS API -------------------------------------------------------------
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t, void *param,
                                   UBaseType_t priority, TaskHandle_t *handle, BaseType_t) {
    SimTask *t = create_task(fn, name, param, priority);
    if (handle) *handle = t;
    return pdPASS;
}
BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t depth, void *param,
                       UBaseType_t priority, TaskHandle_t *handle) {
    return xTaskCreatePinnedToCore(fn, name, depth, param, priority, handle, 0);
}
void vTaskDelete(TaskHandle_t) { block_until(UINT64_MAX); }

TickType_t xTaskGetTickCount(void) { return (TickType_t)(g_now_us / 1000); }

void vTaskDelay(TickType_t ticks) {
    if (t_self == -1) {
        simhal::run_until(g_now_us + (uint64_t)ticks * 1000);
        return;
    }
    if (ticks == 0) ticks = 1;  // a pure yield: let the clock move
    block_until(g_now_us + (uint64_t)ticks * 1000);
}

void vTaskDelayUntil(TickType_t *prev_wake, TickType_t increment) {
    TickType_t next = *prev_wake + increment;
    *prev_wake = next;
    uint64_t wake = (uint64_t)next * 1000;
    if (t_self == -1) {
        simhal::run_until(wake);
        return;
    }
    if (wake <= g_now_us) {  // deadline already passed: FreeRTOS returns immediately
        g_tasks[t_self]->overruns++;
        return;
    }
    block_until(wake);
}

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return new SimMutex(); }

BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t timeout) {
    if (!m) return pdFALSE;
    if (m->owner == -2) {
        m->owner = t_self;
        return pdTRUE;
    }
    // Held by someone else (only possible if the holder blocked while holding it).
    if (timeout == 0 || t_self == -1) return pdFALSE;
    uint64_t deadline = g_now_us + (uint64_t)timeout * 1000;
    while (g_now_us < deadline) {
        block_until(g_now_us + 1000);
        if (m->owner == -2) {
            m->owner = t_self;
            return pdTRUE;
        }
    }
    return pdFALSE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t m) {
    if (!m || m->owner != t_self) return pdFALSE;
    m->owner = -2;
    return pdTRUE;
}
