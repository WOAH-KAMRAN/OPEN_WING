#include "scenario.h"
#include <cstdlib>
#include <fstream>
#include <sstream>

std::string trim(const std::string &s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

std::vector<std::string> splitWs(const std::string &s) {
    std::vector<std::string> out;
    std::istringstream is(s);
    std::string w;
    while (is >> w) out.push_back(w);
    return out;
}

std::vector<std::string> splitTop(const std::string &s, char sep) {
    std::vector<std::string> out;
    std::string cur;
    bool q = false;
    for (char c : s) {
        if (c == '"') q = !q;
        if (c == sep && !q) { out.push_back(trim(cur)); cur.clear(); }
        else cur.push_back(c);
    }
    if (!trim(cur).empty()) out.push_back(trim(cur));
    return out;
}

static bool parseTime(const std::string &s, double &t) {
    if (s == "end") { t = 1e9; return true; }
    char *e = nullptr;
    t = strtod(s.c_str(), &e);
    if (e && *e == 's') e++;
    return e && *e == 0;
}

static std::string stripComment(const std::string &l) {
    bool q = false;
    for (size_t i = 0; i < l.size(); i++) {
        if (l[i] == '"') q = !q;
        if (l[i] == '#' && !q) return l.substr(0, i);
    }
    return l;
}

static std::string unquote(const std::string &s) {
    std::string t = trim(s);
    if (t.size() >= 2 && t.front() == '"' && t.back() == '"') return t.substr(1, t.size() - 2);
    return t;
}

bool Scenario::parseLine(const std::string &raw, int ln, std::string &err) {
    std::string l = trim(stripComment(raw));
    if (l.empty()) return true;
    std::string kw = l.substr(0, l.find_first_of(" \t"));
    std::string rest = trim(l.substr(kw.size()));
    char buf[256];

    if (kw == "name") { name = rest; return true; }
    if (kw == "description") { description += (description.empty() ? "" : " ") + rest; return true; }
    if (kw == "known_issue") { known_issue += (known_issue.empty() ? "" : " ") + rest; return true; }
    if (kw == "duration") { duration = atof(rest.c_str()); return true; }
    if (kw == "seed") { seed = strtoull(rest.c_str(), nullptr, 10); return true; }
    if (kw == "set") { settings.push_back({rest, ln}); return true; }
    if (kw == "at") {
        std::string ts = rest.substr(0, rest.find_first_of(" \t"));
        double t;
        if (!parseTime(ts, t)) { snprintf(buf, sizeof buf, "line %d: bad time '%s'", ln, ts.c_str()); err = buf; return false; }
        events.push_back({t, trim(rest.substr(ts.size())), ln});
        return true;
    }
    if (kw == "when") {
        size_t c = rest.find(':');
        if (c == std::string::npos) { snprintf(buf, sizeof buf, "line %d: 'when <cond> : <actions>'", ln); err = buf; return false; }
        ScenarioTrigger tr;
        tr.condition = trim(rest.substr(0, c));
        tr.actions = trim(rest.substr(c + 1));
        tr.line = ln;
        // optional "after <t>" prefix: when after 30 alt > 20 : ...
        auto w = splitWs(tr.condition);
        if (w.size() >= 2 && w[0] == "after") {
            tr.not_before = atof(w[1].c_str());
            tr.condition = trim(tr.condition.substr(tr.condition.find(w[1]) + w[1].size()));
        }
        triggers.push_back(tr);
        return true;
    }
    if (kw == "assert") {
        ScenarioAssert a;
        a.source = l;
        a.line = ln;
        auto w = splitWs(rest);
        if (w.empty()) { snprintf(buf, sizeof buf, "line %d: empty assert", ln); err = buf; return false; }
        const std::string &k = w[0];
        auto exprFrom = [&](size_t nwords) {
            size_t pos = 0;
            for (size_t i = 0; i < nwords; i++) { pos = rest.find(w[i], pos) + w[i].size(); }
            return trim(rest.substr(pos));
        };
        if (k == "always" || k == "eventually") {
            if (w.size() < 5 || !parseTime(w[1], a.t0) || !parseTime(w[2], a.t1)) {
                snprintf(buf, sizeof buf, "line %d: assert %s <t0> <t1> <condition>", ln, k.c_str()); err = buf; return false;
            }
            a.kind = k == "always" ? ScenarioAssert::ALWAYS : ScenarioAssert::EVENTUALLY;
            a.expr = exprFrom(3);
        } else if (k == "at") {
            if (w.size() < 4 || !parseTime(w[1], a.t0)) { snprintf(buf, sizeof buf, "line %d: assert at <t> <condition>", ln); err = buf; return false; }
            a.kind = ScenarioAssert::AT;
            a.t1 = a.t0;
            a.expr = exprFrom(2);
        } else if (k == "log" || k == "nolog") {
            a.kind = k == "log" ? ScenarioAssert::LOG : ScenarioAssert::NOLOG;
            size_t q1 = rest.find('"'), q2 = rest.find('"', q1 + 1);
            if (q1 == std::string::npos || q2 == std::string::npos) { snprintf(buf, sizeof buf, "line %d: assert %s \"text\" [t0 t1]", ln, k.c_str()); err = buf; return false; }
            a.expr = rest.substr(q1 + 1, q2 - q1 - 1);
            auto tw = splitWs(rest.substr(q2 + 1));
            if (tw.size() >= 2) { parseTime(tw[0], a.t0); parseTime(tw[1], a.t1); }
        } else if (k == "no_crash") {
            a.kind = ScenarioAssert::NO_CRASH;
        } else {
            snprintf(buf, sizeof buf, "line %d: unknown assert kind '%s'", ln, k.c_str()); err = buf; return false;
        }
        asserts.push_back(a);
        return true;
    }
    snprintf(buf, sizeof buf, "line %d: unknown keyword '%s'", ln, kw.c_str());
    err = buf;
    return false;
}

bool Scenario::load(const std::string &p, std::string &err) {
    path = p;
    std::ifstream f(p);
    if (!f) { err = "cannot open " + p; return false; }
    std::string line;
    int ln = 0;
    while (std::getline(f, line)) {
        ln++;
        if (!parseLine(line, ln, err)) return false;
    }
    (void)unquote;
    return true;
}
