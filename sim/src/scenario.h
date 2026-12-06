#pragma once
#include <string>
#include <vector>

// Scenario script (see sim/README.md for the language):
//   name / description / duration / seed
//   set <key> <values...>              configuration applied before boot
//   at <time> <action> [; <action>...] timed actions
//   when <condition> : <action> [; ...] fires once, the first time the condition holds
//   assert <kind> ...                   pass/fail checks
struct ScenarioEvent {
    double t;
    std::string actions;  // ';'-separated
    int line;
};

struct ScenarioTrigger {
    std::string condition;
    std::string actions;
    double not_before = 0;
    bool fired = false;
    int line;
};

struct ScenarioAssert {
    enum Kind { ALWAYS, EVENTUALLY, AT, LOG, NOLOG, NO_CRASH } kind;
    double t0 = 0, t1 = 1e9;   // window (t1 = 1e9 -> end of run)
    std::string expr;          // condition, or text for LOG/NOLOG
    std::string source;        // original line
    int line = 0;
    // result
    bool decided = false, passed = false, armed_at = false;
    std::string detail;
};

struct Scenario {
    std::string path, name = "unnamed", description;
    std::string known_issue;  // non-empty: failure is expected (XFAIL), tracked hazard
    double duration = 120;
    unsigned long long seed = 1;
    std::vector<std::pair<std::string, int>> settings;  // "key values", line
    std::vector<ScenarioEvent> events;
    std::vector<ScenarioTrigger> triggers;
    std::vector<ScenarioAssert> asserts;

    bool load(const std::string &path, std::string &err);
    bool parseLine(const std::string &line, int lineno, std::string &err);
};

std::string trim(const std::string &s);
std::vector<std::string> splitWs(const std::string &s);
std::vector<std::string> splitTop(const std::string &s, char sep);  // respects "quotes"
