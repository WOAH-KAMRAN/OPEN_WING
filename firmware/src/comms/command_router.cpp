#include "command_router.h"
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

CommandRouter g_commands;

void CommandRouter::begin() {
    if (!lock_) lock_ = (void *)xSemaphoreCreateMutex();
}

bool CommandRouter::lock() {
    return lock_ && xSemaphoreTake((SemaphoreHandle_t)lock_, pdMS_TO_TICKS(5)) == pdTRUE;
}

void CommandRouter::unlock() { xSemaphoreGive((SemaphoreHandle_t)lock_); }

uint32_t CommandRouter::post(CmdType type, int32_t arg, float farg, CmdSource src) {
    if (!lock()) return 0;
    uint32_t t = 0;
    if (count_ < kQueueLen) {
        t = next_ticket_++;
        if (next_ticket_ == 0) next_ticket_ = 1;
        queue_[(head_ + count_) % kQueueLen] = {t, type, arg, farg, src};
        count_++;
        // Slot for the result, marked pending
        Res &r = results_[t % kResultLen];
        r.ticket = t;
        r.result = CmdResult::PENDING;
    }
    unlock();
    return t;
}

bool CommandRouter::take(Command &out) {
    if (!lock()) return false;
    bool got = count_ > 0;
    if (got) {
        out = queue_[head_];
        head_ = (head_ + 1) % kQueueLen;
        count_--;
    }
    unlock();
    return got;
}

void CommandRouter::complete(uint32_t ticket, CmdResult result) {
    if (!ticket || !lock()) return;
    Res &r = results_[ticket % kResultLen];
    if (r.ticket == ticket) r.result = result;
    unlock();
}

CmdResult CommandRouter::result(uint32_t ticket) {
    if (!ticket || !lock()) return CmdResult::UNKNOWN;
    Res r = results_[ticket % kResultLen];
    unlock();
    return r.ticket == ticket ? r.result : CmdResult::UNKNOWN;
}

const char *cmdResultText(CmdResult r) {
    switch (r) {
        case CmdResult::PENDING: return "pending";
        case CmdResult::ACCEPTED: return "accepted";
        case CmdResult::DENIED: return "denied";
        case CmdResult::FAILED: return "failed";
        case CmdResult::UNKNOWN: return "unknown";
    }
    return "?";
}
