#include <vector>
// OpenWing software-in-the-loop simulator.
//
// The unmodified flight-controller firmware (firmware/src, including main.cpp with its
// FreeRTOS tasks) runs against simulated hardware: register-level MPU6050 / BMP280 /
// QMC5883L on I2C, NMEA GPS and FlySky IBUS receiver on UARTs, servos/ESC reading LEDC
// PWM, all driven by a 6-DOF flight model with wind, turbulence and sensor errors.
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <fcntl.h>
#include <unistd.h>

#include "fw_access.h"
#include "hal_bridge.h"
#include "output.h"
#include "simulation.h"
#include "ws_bridge.h"
#include "viz_out.h"
#include "mavlink_udp.h"

static void usage() {
    printf(
        "Usage: openwing_sim [options] <scenario.scn>\n"
        "       openwing_sim --interactive [options]\n\n"
        "Options:\n"
        "  -o, --out DIR        output directory (default: sim/out/<scenario>)\n"
        "  -s, --seed N         override the scenario's random seed\n"
        "  -d, --duration S     override the scenario duration (seconds)\n"
        "  -v, --verbose        echo firmware console + events while running\n"
        "  -q, --quiet          only print the final result line\n"
        "  -r, --realtime [X]   run at X times wall-clock speed (default 1)\n"
        "  -i, --interactive    real-time, read commands from stdin (implies -r)\n"
        "      --ws PORT        MAVLink for the web GCS on ws://localhost:PORT\n"
        "      --viz [HOST:]PORT  stream live state as JSON over UDP (RViz2: ros2_ws/src/openwing_viz)\n"
        "      --mavlink [HOST:]PORT  MAVLink link to a ground station over UDP (QGroundControl: 14550)\n"
        "      --nvs FILE       persist the simulated flash (NVS) in FILE\n"
        "      --no-report      skip report.html\n"
        "      --set \"K V\"      extra scenario setting, e.g. --set \"fdm jsbsim\" --set \"aircraft rascal110\"\n"
        "      --template FILE  report template (default: next to the binary)\n");
}

static std::string dirOf(const std::string &p) {
    size_t s = p.find_last_of('/');
    return s == std::string::npos ? "." : p.substr(0, s);
}
static std::string baseName(const std::string &p) {
    size_t s = p.find_last_of('/');
    std::string b = s == std::string::npos ? p : p.substr(s + 1);
    size_t d = b.find_last_of('.');
    return d == std::string::npos ? b : b.substr(0, d);
}

static Simulation *g_sim = nullptr;

int main(int argc, char **argv) {
    std::string scn_path, out_dir, tmpl, nvs;
    long long seed = -1;
    double duration = -1, rt_factor = 0;
    bool verbose = false, quiet = false, interactive = false, report = true;
    int ws_port = 0;
    std::string viz_spec, mav_spec;
    std::vector<std::string> extra_settings;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&](const char *what) -> std::string {
            if (i + 1 >= argc) { fprintf(stderr, "%s needs a value\n", what); exit(2); }
            return argv[++i];
        };
        if (a == "-o" || a == "--out") out_dir = next("--out");
        else if (a == "-s" || a == "--seed") seed = atoll(next("--seed").c_str());
        else if (a == "-d" || a == "--duration") duration = atof(next("--duration").c_str());
        else if (a == "-v" || a == "--verbose") verbose = true;
        else if (a == "-q" || a == "--quiet") quiet = true;
        else if (a == "-r" || a == "--realtime") {
            rt_factor = 1.0;
            if (i + 1 < argc && argv[i + 1][0] != '-' && atof(argv[i + 1]) > 0 && !strstr(argv[i + 1], ".scn")) rt_factor = atof(argv[++i]);
        }
        else if (a == "-i" || a == "--interactive") { interactive = true; if (rt_factor == 0) rt_factor = 1.0; }
        else if (a == "--ws") ws_port = atoi(next("--ws").c_str());
        else if (a == "--viz") viz_spec = next("--viz");
        else if (a == "--mavlink") mav_spec = next("--mavlink");
        else if (a == "--nvs") nvs = next("--nvs");
        else if (a == "--no-report") report = false;
        else if (a == "--set") extra_settings.push_back(next("--set"));
        else if (a == "--template") tmpl = next("--template");
        else if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (a[0] == '-') { fprintf(stderr, "unknown option %s\n", a.c_str()); usage(); return 2; }
        else scn_path = a;
    }
    if (scn_path.empty() && !interactive) { usage(); return 2; }

    static Simulation sim;
    g_sim = &sim;
    std::string err;
    if (!scn_path.empty()) {
        if (!sim.scn.load(scn_path, err)) { fprintf(stderr, "scenario error: %s\n", err.c_str()); return 2; }
    } else {
        sim.scn.name = "interactive";
        sim.scn.duration = 3600;
    }
    for (auto &x : extra_settings) {
        if (!sim.scn.parseLine("set " + x, 0, err)) { fprintf(stderr, "--set %s: %s\n", x.c_str(), err.c_str()); return 2; }
    }
    if (seed >= 0) sim.scn.seed = (unsigned long long)seed;
    if (duration > 0) sim.scn.duration = duration;
    if (out_dir.empty()) out_dir = dirOf(argv[0]) + "/../out/" + (scn_path.empty() ? "interactive" : baseName(scn_path));
    if (tmpl.empty()) tmpl = dirOf(argv[0]) + "/../report/report_template.html";
    if (!nvs.empty()) simhal::nvs_set_backing_file(nvs);

    sim.echo_console = verbose || interactive;
    if (!sim.configure(err)) { fprintf(stderr, "scenario error: %s\n", err.c_str()); return 2; }
    sim.attachHardware();

    VizUdp viz;
    if (!viz_spec.empty()) {
        if (!viz.start(viz_spec, err)) { fprintf(stderr, "--viz: %s\n", err.c_str()); return 2; }
        printf("Visualisation stream: UDP %s (JSON, one datagram per log row)\n", viz_spec.c_str());
        if (rt_factor <= 0) printf("  tip: add -r to watch in real time\n");
    }
    size_t viz_rows = 0;
    WsBridge ws;
    if (ws_port > 0) {
        if (!ws.start(ws_port, err)) { fprintf(stderr, "websocket: %s\n", err.c_str()); return 2; }
        ws.on_rx = [](const uint8_t *d, size_t n) { simhal::serial_input_bytes(d, n); };
        printf("GCS MAVLink bridge: ws://localhost:%d (web GCS: choose 'Simulator' and connect)\n", ws_port);
        if (rt_factor <= 0) printf("  tip: add -r (real time), or the GCS will time out\n");
    }

    MavlinkUdp mav;
    if (!mav_spec.empty()) {
        if (!mav.start(mav_spec, err)) { fprintf(stderr, "--mavlink: %s\n", err.c_str()); return 2; }
        printf("MAVLink: UDP to %s (QGroundControl listens on 14550 and connects by itself)\n", mav_spec.c_str());
        if (rt_factor <= 0) printf("  tip: add -r (real time), or the GCS will time out\n");
    }

    if (ws_port > 0 || mav.active()) {
        simhal::serial_set_mavlink_tap([&](const uint8_t *f, size_t n) {
            if (mav.active()) mav.queueFrame(f, n);
            if (ws_port > 0) ws.broadcast(f, n);
        });
    }
    simhal::serial_set_output([](const std::string &l) { g_sim->onConsoleLine(l); });
    simhal::set_tick_hook([](uint64_t us) { g_sim->tick(us); });

    if (!quiet) printf("== %s ==\n%s%s", sim.scn.name.c_str(), sim.scn.description.c_str(), sim.scn.description.empty() ? "" : "\n");
    if (interactive) {
        printf("Interactive mode. Lines are sent to the firmware CLI (try HELP);\n"
               "prefix with '!' for simulator actions, e.g. '!launch', '!throttle 1700', '!switch fbwa',\n"
               "'!rc_link off', '!wind 6 270', '!pilot heading 90 alt 60', '!end'.\n");
        fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    }

    auto wall0 = std::chrono::steady_clock::now();
    setup();                         // firmware boot (runs on the virtual clock)
    simhal::start_loop_task(loop);

    const uint64_t end_us = (uint64_t)(sim.scn.duration * 1e6);
    double last_status = -10;
    std::string stdin_buf;
    while (simhal::now_us() < end_us && !sim.stop_requested) {
        simhal::run_until(simhal::now_us() + 10000);  // 10 ms slices
        if (rt_factor > 0) {
            double sim_s = simhal::now_us() / 1e6;
            auto target = wall0 + std::chrono::duration<double>(sim_s / rt_factor);
            std::this_thread::sleep_until(target);
        }
        if (interactive) {
            char b[256];
            ssize_t n;
            while ((n = read(0, b, sizeof b)) > 0) stdin_buf.append(b, (size_t)n);
            size_t nl;
            while ((nl = stdin_buf.find('\n')) != std::string::npos) {
                std::string line = trim(stdin_buf.substr(0, nl));
                stdin_buf.erase(0, nl + 1);
                if (line.empty()) continue;
                if (line[0] == '!') {
                    std::string e;
                    if (!sim.doAction(line.substr(1), e)) printf("sim: %s\n", e.c_str());
                } else {
                    sim.doAction("cli " + line, err);
                }
            }
            if (sim.t - last_status >= 5.0) { last_status = sim.t; printf("%s\n", sim.statusLine().c_str()); }
        } else if (!quiet && !verbose && sim.t - last_status >= 10.0) {
            last_status = sim.t;
            printf("  %s\n", sim.statusLine().c_str());
            fflush(stdout);
        }
        if (ws_port > 0) ws.poll();
        if (mav.active()) mav.poll(simhal::now_us());
        if (viz.active() && sim.rows.size() != viz_rows) { viz_rows = sim.rows.size(); viz.send(vizJson(sim)); }
    }
    sim.finish();

    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    if (!writeOutputs(sim, out_dir, report ? tmpl : "", err)) fprintf(stderr, "output: %s\n", err.c_str());

    bool pass = sim.passed();
    if (!quiet) {
        printf("\n-- %.1f s simulated in %.1f s (%.0fx) --\n", sim.t, wall, sim.t / std::max(wall, 1e-3));
        for (auto &a : sim.scn.asserts)
            printf("  [%s] %s%s%s\n", a.passed ? "PASS" : "FAIL", a.source.c_str(), a.detail.empty() ? "" : "  -> ", a.detail.c_str());
        if (sim.ac.crashed) printf("  CRASH at t=%.1f s: %s\n", sim.ac.crash_time, sim.ac.crash_reason.c_str());
        for (auto &w : sim.warnings) printf("  warning: %s\n", w.c_str());
        printf("  output: %s/{report.html,log.csv,console.log,events.log,summary.json}\n", out_dir.c_str());
    }
    const bool known = !sim.scn.known_issue.empty();
    const char *verdict = known ? (pass ? "XPASS" : "XFAIL") : (pass ? "PASS" : "FAIL");
    if (known && !quiet) printf("  known issue: %s\n", sim.scn.known_issue.c_str());
    printf("%s  %s\n", verdict, sim.scn.name.c_str());
    fflush(stdout);
    // Exit codes: 0 pass, 1 fail, 3 expected failure (known issue), 4 known issue now passes
    int code = known ? (pass ? 4 : 3) : (pass ? 0 : 1);
    std::_Exit(code);  // firmware tasks are parked threads: skip static destructors
}
