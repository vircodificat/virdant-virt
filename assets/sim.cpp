// sim.cpp — the virtual FPGA board, emulated with Verilator.
//
// This harness is part of the `virt` tool (virdant-virt/).  It implements
// the "board" side of the `virt::Virt` platform (virdant/lib/virt.vir):
//
//   - UART at 115200 8N1, wired to stdin/stdout.
//   - A 16 MiB SPI flash device (initially all 0xFF), readable with the
//     standard `0x03` READ command, continuously, with auto-incrementing
//     address until CS deasserts.  Preload with --flash=<FILE>.
//
// Memories inside the design can be preloaded at startup with
// --memory/-m PATH:FILE (like `vir run`'s --memory), overriding any
// @image annotation baked into the generated Verilog.
//
// The compiled design is always instantiated as class `Vvirt` because
// `virt build` passes Verilator `--prefix Vvirt`.  The harness therefore
// works for any top module name, as long as the top conforms to the
// virt::Virt port contract:
//
//   incoming clock  : Clock -> top->clock
//   outgoing tx     : Bit   -> top->tx
//   incoming rx     : Bit   -> top->rx
//   outgoing exit    : Valid[Word[8]] -> top->exit (10 bits: [1:0] tag,
//     [9:2] payload; tag 2'b10 = @Valid(n), 2'b01 = @Invalid())
//   outgoing debug   : Valid[Word[8]] -> top->debug (same packing; a
//     @Valid(ch) on a clock tick prints ch as an ASCII char on stderr)
//   outgoing spi_ck : Bit   -> top->spi_ck
//   outgoing spi_cs : Bit   -> top->spi_cs
//   outgoing spi_mosi : Bit -> top->spi_mosi
//   incoming spi_miso : Bit -> top->spi_miso
//
// Exit semantics: while `exit` is @Invalid(), the simulation runs.  When
// it reads @Valid(n) on a clock tick, the simulator exits with exit code
// n.  Reaching the --cycles cap without an exit request exits with code
// 124 (so test harnesses can tell a hang from a pass).
//
// Pacing: like `vir run`, the simulation is paced to real time by
// default (simulated time tracks the wall clock); `--fps-no-cap` runs
// it as fast as possible, and `--fps` reports the average clock
// frequency achieved (MHz) when the run ends.

#include "Vvirt.h"
#include "verilated.h"
#include "verilated_sym_props.h"
#include "verilated_vcd_c.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <chrono>
#include <deque>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <signal.h>

// ─────────────────────────────────────────────────────────────────────────
// Clocking and baud
// ─────────────────────────────────────────────────────────────────────────

static const uint64_t CLOCK_HZ   = 1'000'000; // virt::Virt clock
static const uint64_t BAUD       = 115'200;    // fixed 115200 8N1
static const uint64_t FLASH_SIZE = 1ull << 24; // 16 MiB

// Baud timing, exact:
//   cycles per bit = CLOCK_HZ / BAUD = 1000000 / 115200 = 625 / 72.
// We count time in *ticks* of 1/72 cycle.  One clock cycle advances
// the tick counter by 72; one bit-time is exactly 625 ticks.  All
// sample points are therefore exact integers — no long-run drift.
static const uint64_t TICKS_PER_CYCLE = 72;
static const uint64_t TICKS_PER_BIT   = 625;

// Simulation time reported to Verilator.  The VCD is declared in
// picoseconds ($timescale 1ps), so advance one 1000000 ps clock
// period (500000 ps per half cycle = 1 MHz) per emulated cycle.
static uint64_t sim_time_ps = 0;
double sc_time_stamp() { return (double)sim_time_ps; }

// ─────────────────────────────────────────────────────────────────────────
// Real-time pacing (--fps-no-cap) and the --fps frequency report
// ─────────────────────────────────────────────────────────────────────────
//
// Mirrors `vir run`: simulated time is paced to real time by default
// (the main loop sleeps whenever it runs ahead of the wall clock);
// `--fps-no-cap` removes the cap and runs as fast as possible.  With
// `--fps`, the average clock frequency achieved (MHz) is reported when
// the run ends — naturally or via Ctrl+C.

static bool fps_report = false;  // --fps
static bool fps_no_cap = false;  // --fps-no-cap
static std::chrono::steady_clock::time_point fps_start = std::chrono::steady_clock::now();
static uint64_t fps_cycles = 0;  // cycles completed so far (sigint-safe)

// Sleep until simulated time catches up with wall time (a no-op with
// --fps-no-cap).  The wall clock is only consulted once per millisecond
// of simulated time (not once per cycle: a per-cycle steady_clock::now()
// costs real nanoseconds and the loop often cannot keep up with real
// time anyway); between checks the loop may run up to ~2 ms of
// simulated time ahead of the wall clock, which no interactive use
// (UART, monitor) can notice.  The 1 ms of slack keeps tiny catch-ups
// from churning the scheduler.
static uint64_t next_pace_target_ns = 0;
static void pace(void) {
    if (fps_no_cap) return;
    uint64_t target_ns = sim_time_ps / 1000;
    if (target_ns < next_pace_target_ns) return;
    next_pace_target_ns = target_ns + 1'000'000ull;
    uint64_t elapsed_ns = (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - fps_start).count();
    if (target_ns > elapsed_ns + 1'000'000ull) {
        std::this_thread::sleep_for(std::chrono::nanoseconds(target_ns - elapsed_ns));
    }
}

// Print the --fps summary (the average clock frequency in MHz) after
// the simulation loop ends.  Writes straight to stdout (dprintf) so it
// works even when stdout has been redirected oddly.
static void report_fps(void) {
    if (!fps_report) return;
    double secs = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - fps_start).count();
    if (fps_cycles == 0 || secs <= 0.0) return;
    double mhz = (double)fps_cycles / secs / 1e6;
    char buf[32];
    snprintf(buf, sizeof buf, "%.4f", mhz);
    std::string s(buf);
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    dprintf(STDOUT_FILENO, "Average clock frequency: %s MHz\n", s.c_str());
}

// ─────────────────────────────────────────────────────────────────────────
// Terminal raw mode (so keystrokes go straight to the simulated UART)
// ─────────────────────────────────────────────────────────────────────────

static struct termios saved_term;
static bool term_saved = false;

static void restore_term() {
    if (term_saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &saved_term);
        term_saved = false;
    }
}

extern "C" void sigint_handler(int) {
    // --fps: report even when interrupted (matches vir run's graceful
    // Ctrl+C shutdown).
    report_fps();
    restore_term();
    _exit(0);
}

// ─────────────────────────────────────────────────────────────────────────
// SPI flash model
// ─────────────────────────────────────────────────────────────────────────
//
// SPI mode 0: the device samples MOSI on rising edges of CK and updates
// MISO on falling edges.  Transactions are framed by CS (active low).

struct SpiFlash {
    std::vector<uint8_t> mem; // FLASH_SIZE bytes, initially 0xFF

    enum State { IDLE, CMD, ADDR, DATA, IGNORE };
    State state = IDLE;

    // Previous pin values, for edge detection.
    bool prev_cs = true;
    bool prev_ck = false;
    bool prev_mosi = false;

    uint8_t  cmd       = 0;
    int      cmd_bits  = 0;
    uint32_t addr      = 0;
    int      addr_bits = 0;

    uint8_t tx_byte = 0;
    int     tx_bits = 0;
    bool    miso    = false; // value driven on spi_miso while in DATA

    bool trace = false; // set by main(); logs device traffic to stderr
    uint64_t cycle = 0;  // current sim cycle (for trace timestamps)

    SpiFlash() : mem(FLASH_SIZE, 0xFF) {}

    void load(const std::string& path) {
        FILE* f = fopen(path.c_str(), "rb");
        if (!f) {
            fprintf(stderr, "virt: cannot open flash image: %s\n", path.c_str());
            exit(1);
        }
        size_t n = fread(mem.data(), 1, FLASH_SIZE, f);
        fclose(f);
        fprintf(stderr, "virt: loaded %zu bytes from %s\n", n, path.c_str());
    }

    // Called once after every eval() with the current (post-edge) pin
    // values.  To match Verilog non-blocking-assignment semantics — the
    // contract under which the controller designs are written and tested
    // (see virdant-riscv/tb/spi_tb.sv) — a device's always-block at a
    // posedge reads the PRE-edge values of its inputs.  So:
    //
    //   - a ck edge is processed only if cs was LOW *before* the edge
    //     (an edge coinciding with the cs falling edge is ignored),
    //   - a rising ck edge samples the PRE-edge mosi (latched prev_mosi),
    //   - the device's miso changes after a falling ck edge (i.e. is
    //     stable through the following rising edge, SPI mode 0).
    //
    void step(bool cs, bool ck, bool mosi) {
        bool cs_fell = prev_cs && !cs;
        bool cs_rose = !prev_cs && cs;
        bool ck_rose = !prev_ck && ck;
        bool ck_fell = prev_ck && !ck;
        bool active = prev_cs == false; // cs was low before this edge

        if (cs_fell) {
            // New transaction: expect a command byte.  Any ck edge at this
            // same instant is ignored (cs was high pre-edge).
            state = CMD;
            cmd = 0; cmd_bits = 0;
            addr = 0; addr_bits = 0;
            tx_bits = 0;
            miso = false;
        }
        if (cs_rose) {
            // Transaction complete.
            state = IDLE;
            miso = false;
        }

        if (active) {
            if (ck_rose) {
                bool bit = prev_mosi; // sample pre-edge mosi (NBA semantics)
                switch (state) {
                case CMD:
                    cmd = (uint8_t)((cmd << 1) | (bit ? 1 : 0));
                    if (++cmd_bits == 8) {
                        if (trace) fprintf(stderr, "[virt spi %llu] cmd 0x%02X\n", (unsigned long long)cycle, cmd);
                        if (cmd == 0x03) { // READ
                            state = ADDR;
                            addr = 0; addr_bits = 0;
                        } else {
                            // Only READ is emulated; ignore until CS releases.
                            state = IGNORE;
                        }
                    }
                    break;
                case ADDR:
                    addr = (addr << 1) | (bit ? 1 : 0);
                    if (++addr_bits == 24) {
                        // Address complete: begin streaming data.  The first
                        // data bit goes out on the *next falling edge* of CK.
                        uint32_t a = addr & (FLASH_SIZE - 1);
                        if (trace) fprintf(stderr, "[virt spi %llu] READ addr 0x%06X\n", (unsigned long long)cycle, a);
                        tx_byte = mem[a];
                        tx_bits = 0;
                        state = DATA;
                    }
                    break;
                default:
                    break;
                }
            }
            if (ck_fell && state == DATA) {
                miso = (tx_byte >> (7 - tx_bits)) & 1;
                if (++tx_bits == 8) {
                    tx_bits = 0;
                    uint32_t a = (addr + 1) & (FLASH_SIZE - 1); // auto-increment, wraps
                    addr = a;
                    tx_byte = mem[a];
                }
            }
        }

        prev_cs = cs;
        prev_ck = ck;
        prev_mosi = mosi;
    }

    bool miso_active() const { return state == DATA; }
    bool miso_value()  const { return miso; }
};

// ─────────────────────────────────────────────────────────────────────────
// UART emulation
// ─────────────────────────────────────────────────────────────────────────

// TX: decode the design's transmission on `tx` (design → host stdout).
struct UartTx {
    enum State { IDLE, RECEIVING } state = IDLE;
    uint64_t t = 0;      // tick counter (1 tick = 1/72 cycle)
    uint64_t next = 0;   // tick count of the next sample point
    int      bit = 0;    // sample index: 0 = start, 1..8 = data, 9 = stop
    uint8_t  data = 0;
    bool     last = true;

    // One clock cycle.  `tx` is the current pin value.
    void cycle(bool tx) {
        switch (state) {
        case IDLE:
            // Detect the start-bit falling edge.
            if (last && !tx) {
                state = RECEIVING;
                bit = 0;
                data = 0;
                t = 0;
                // First sample at 0.5 bit-times (mid-start-bit).  Samples
                // k = 0..9 then land at 0.5 + k bit-times: k=0 validates
                // the start bit, k=1..8 are the 8 data bits (LSB first),
                // k=9 is the stop bit.
                next = TICKS_PER_BIT / 2;
            }
            break;
        case RECEIVING:
            t += TICKS_PER_CYCLE;
            if (t >= next) {
                next += TICKS_PER_BIT;
                // Sample index k happens at (1.5 + k) bit-times.
                if (bit == 0) {
                    // start bit: expected low; nothing to store
                } else if (bit >= 1 && bit <= 8) {
                    data |= (tx ? 1u : 0u) << (bit - 1); // LSB first
                } else { // bit == 9: stop bit
                    if (tx) {
                        uint8_t b = data;
                        ssize_t n = write(STDOUT_FILENO, &b, 1);
                        (void)n;
                    }
                    // Framing error (stop low) → discard silently.
                    state = IDLE;
                }
                bit++;
            }
            break;
        }
        last = tx;
    }
};

// RX: shift bytes from stdin into the design on `rx` (host → design).
struct UartRx {
    enum State { IDLE, SENDING } state = IDLE;
    uint64_t t = 0;    // tick counter
    uint64_t next = 0; // tick count of the next bit change
    int      bit = 0;  // 0 = start, 1..8 = data, 9 = stop
    uint8_t  data = 0;
    bool     pin = true; // value to drive on rx (true = idle)
    bool     trace = false; // set by main()
    std::deque<uint8_t> pending;
    bool     eof = false; // set once stdin reaches end-of-file

    void poll_stdin() {
        uint8_t buf[256];
        for (;;) {
            ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
            if (n == 0) { eof = true; break; } // EOF: no more data ever
            if (n < 0) break;                  // EAGAIN: no data right now
            for (ssize_t i = 0; i < n; i++) pending.push_back(buf[i]);
        }
    }

    // One clock cycle: update the state machine and the pin value.
    void cycle() {
        switch (state) {
        case IDLE:
            pin = true;
            if (!pending.empty()) {
                data = pending.front();
                pending.pop_front();
                if (trace) fprintf(stderr, "[virt uart %p] rx byte 0x%02X\n", (void*)this, data);
                state = SENDING;
                bit = 0;
                t = 0;
                next = TICKS_PER_BIT;
            }
            break;
        case SENDING:
            t += TICKS_PER_CYCLE;
            if (t >= next) {
                next += TICKS_PER_BIT;
                bit++;
                if (bit == 10) { // start + 8 data + stop all done
                    state = IDLE;
                }
            }
            break;
        }
        if (state == SENDING) {
            if (bit == 0)                  pin = false;                    // start bit
            else if (bit >= 1 && bit <= 8) pin = (data >> (bit - 1)) & 1;  // LSB first
            else                           pin = true;                    // stop bit
        }
    }
};

// ─────────────────────────────────────────────────────────────────────────
// Memory image overrides (--memory PATH:FILE, like `vir run`)
// ─────────────────────────────────────────────────────────────────────────
//
// Each override preloads the memory at component path PATH (e.g.
// `top.cpu.ram`) with the raw binary FILE, replacing whatever image
// annotation was baked into the generated Verilog at `vir build` time.
//
// PATH is resolved against the design hierarchy: the leading `top`
// instance maps to the top module (its FQN, baked in as VIRT_TOP_NAME
// by `virt build`), and the remaining components name module instances
// down to the memory.  The memory itself is found through Verilator's
// runtime scope tables, which only exist when the model was built with
// --public-flat-rw — `virt build` passes that flag; an older binary
// errors out below with a hint to rebuild.

#ifndef VIRT_TOP_NAME
#error "VIRT_TOP_NAME must be defined (virt build passes -DVIRT_TOP_NAME=\"<top FQN>\")"
#endif

// Load FILE's raw bytes into the memory at component path PATH,
// replacing whatever the generated initial blocks put there: the whole
// memory is zeroed, then words are packed from FILE's bytes exactly
// like Virdant's `@image` format (bytes packed big-endian into words
// of the memory's width, in declaration order; a trailing partial word
// is left-aligned).  Words past the file's end read 0 (vir run fills
// them pseudorandomly; zeros keep the simulator deterministic).
static void load_memory_override(Vvirt* top, const std::string& path,
                                 const std::string& file, bool trace) {
    if (path == "top" || path.rfind("top.", 0) != 0 || path.back() == '.') {
        fprintf(stderr,
                "virt: --memory: PATH must be a component path beginning with 'top.'"
                " (got '%s')\n",
                path.c_str());
        exit(1);
    }

    // PATH minus the leading `top` instance: `top.cpu.ram` names the
    // memory `ram` under scope "<VIRT_TOP_NAME>.cpu".
    std::vector<std::string> parts;
    for (size_t start = 4; start < path.size();) {
        size_t dot = path.find('.', start);
        if (dot == std::string::npos) dot = path.size();
        std::string part = path.substr(start, dot - start);
        if (part.empty()) {
            fprintf(stderr,
                    "virt: --memory: PATH must be a component path beginning with 'top.'"
                    " (got '%s')\n",
                    path.c_str());
            exit(1);
        }
        parts.push_back(part);
        start = dot + 1;
    }
    std::string varname = parts.back();
    parts.pop_back();
    std::string scope_name = std::string(top->name()) + "." + VIRT_TOP_NAME;
    for (const std::string& part : parts) scope_name += "." + part;

    const VerilatedScope* scope = top->contextp()->scopeFind(scope_name.c_str());
    if (!scope) {
        fprintf(stderr, "virt: --memory '%s:%s': no component at path '%s'\n",
                path.c_str(), file.c_str(), path.c_str());
        exit(1);
    }
    const VerilatedVar* var = scope->varFind(varname.c_str());
    if (!var) {
        fprintf(stderr,
                "virt: --memory '%s:%s': no memory named '%s' at '%s'\n"
                "virt: (if the memory exists, the simulator binary may predate --memory"
                " support — run `virt build` to rebuild)\n",
                path.c_str(), file.c_str(), varname.c_str(), scope_name.c_str());
        exit(1);
    }
    if (var->udims() != 1 || var->pdims() != 1 || var->vltype() == VLVT_WDATA) {
        // Virdant memories are 1-D words; widths over 64 bits cannot be
        // packed from raw bytes (the same limit `vir run` hits).
        fprintf(stderr,
                "virt: --memory '%s:%s': not a simple 1-D memory of at most 64-bit words\n",
                path.c_str(), file.c_str());
        exit(1);
    }

    const VerilatedRange& range = var->unpackedRanges()[0];
    const uint32_t width = var->entBits();           // packed word width, bits
    const uint32_t entsz = var->entSize();           // bytes per word
    const uint32_t depth = (uint32_t)range.elements();

    FILE* f = fopen(file.c_str(), "rb");
    if (!f) {
        fprintf(stderr, "virt: --memory '%s:%s': cannot open image file\n",
                path.c_str(), file.c_str());
        exit(1);
    }
    std::vector<uint8_t> bytes;
    uint8_t buf[4096];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) bytes.insert(bytes.end(), buf, buf + n);
    bool read_err = ferror(f);
    fclose(f);
    if (read_err) {
        fprintf(stderr, "virt: --memory '%s:%s': error reading image file\n",
                path.c_str(), file.c_str());
        exit(1);
    }

    // Pack the bytes into words, big-endian per word (see above).
    const uint32_t bytes_per_word = (width + 7) / 8;
    const size_t nwords = (bytes.size() + bytes_per_word - 1) / bytes_per_word;
    if (nwords > depth) {
        fprintf(stderr,
                "virt: --memory '%s:%s': image file is %zu bytes (%zu words)"
                " but the memory holds only %u words\n",
                path.c_str(), file.c_str(), bytes.size(), nwords, depth);
        exit(1);
    }

    // Zero the whole memory first: the override replaces any baked-in
    // image, and never-written words read 0.
    for (uint32_t i = 0; i < depth; i++) {
        void* p = var->datapAdjustIndex((void*)var->datap(), 1, range.low() + (int)i);
        memset(p, 0, entsz);
    }
    for (size_t i = 0; i < nwords; i++) {
        uint64_t word = 0;
        for (size_t b = 0; b < bytes_per_word; b++) {
            size_t idx = i * bytes_per_word + b;
            uint8_t byte = idx < bytes.size() ? bytes[idx] : 0;
            word = (word << 8) | byte;
        }
        void* p = var->datapAdjustIndex((void*)var->datap(), 1, range.low() + (int)i);
        // Little-endian within the element (Verilator's storage order);
        // bits above the word width are already zero.
        uint8_t le[8];
        for (uint32_t b = 0; b < entsz && b < 8; b++) le[b] = (uint8_t)(word >> (8 * b));
        memcpy(p, le, entsz);
    }
    if (trace) {
        fprintf(stderr, "[virt] loaded %zu bytes into memory %s\n", bytes.size(),
                path.c_str());
    }
}

// ─────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    std::string flash_path;
    std::string vcd_path;
    uint64_t max_cycles = ~0ull;
    bool trace = false;
    std::vector<std::pair<std::string, std::string>> memory_overrides;

    // Flag values may be given either as `--flag=value` or `--flag value`
    // (the latter is what `virt run` forwards when invoked as
    // `virt run --flash echo.flash`).
    auto value_of = [&](const std::string& name, int& i) -> std::string {
        std::string a = argv[i];
        size_t eq = a.find('=');
        if (eq != std::string::npos) return a.substr(eq + 1);
        if (i + 1 < argc) return argv[++i];
        fprintf(stderr, "virt: missing value for %s\n", name.c_str());
        exit(2);
    };
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a.rfind("--flash=", 0) == 0 || a == "--flash") {
            flash_path = value_of("--flash", i);
        } else if (a.rfind("--vcd=", 0) == 0 || a == "--vcd") {
            vcd_path = value_of("--vcd", i);
        } else if (a.rfind("--cycles=", 0) == 0 || a == "--cycles") {
            max_cycles = strtoull(value_of("--cycles", i).c_str(), nullptr, 0);
        } else if (a.rfind("--memory=", 0) == 0 || a == "--memory" || a == "-m") {
            std::string spec = value_of("--memory", i);
            size_t colon = spec.find(':');
            if (colon == std::string::npos || colon == 0 || colon + 1 >= spec.size()) {
                fprintf(stderr,
                        "virt: --memory expects PATH:FILE (got '%s'), where PATH is a memory"
                        " component path like top.cpu.ram\n",
                        spec.c_str());
                exit(2);
            }
            memory_overrides.push_back({spec.substr(0, colon), spec.substr(colon + 1)});
        } else if (a == "--trace") {
            trace = true;
        } else if (a == "--fps") {
            fps_report = true;
        } else if (a == "--fps-no-cap") {
            fps_no_cap = true;
        } else if (a == "-h" || a == "--help") {
            printf("usage: %s [--flash=<FILE>] [-m/--memory=PATH:FILE]... [--vcd=<FILE>] [--trace] [--cycles=<N>] [--fps] [--fps-no-cap]\n", argv[0]);
            return 0;
        }
        // Unknown flags are ignored (Verilator also consumes +args).
    }

    SpiFlash flash;
    flash.trace = trace;
    if (!flash_path.empty()) flash.load(flash_path);

    // Interactive stdin: raw mode so characters reach the simulated UART
    // as they are typed.  In both cases stdin is made non-blocking: the
    // main loop polls it periodically and must never stall the simulation.
    bool stdin_is_tty = isatty(STDIN_FILENO) == 1;
    int stdin_flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (stdin_flags != -1) fcntl(STDIN_FILENO, F_SETFL, stdin_flags | O_NONBLOCK);
    if (stdin_is_tty) {
        if (tcgetattr(STDIN_FILENO, &saved_term) == 0) {
            term_saved = true;
            struct termios raw = saved_term;
            cfmakeraw(&raw);
            // Re-enable output processing so \n still maps to \r\n.
            raw.c_oflag |= OPOST | ONLCR;
            // Re-enable ICRNL so Enter sends \n instead of raw \r.
            raw.c_iflag |= ICRNL;
            // Keep Ctrl+C working: ISIG generates SIGINT (restores term).
            raw.c_lflag |= ISIG;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        }
        signal(SIGINT, sigint_handler);
    }

    Vvirt* top = new Vvirt;

    // Start inputs in a sane state.
    top->rx       = 1; // UART idle high
    top->spi_miso = 0;

    UartTx uart_tx;
    UartRx uart_rx;
    uart_rx.trace = trace;

    // Optional VCD tracing (requires the model to be built with verilator
    // --trace, which `virt build` always does).
    VerilatedVcdC* tfp = nullptr;
    if (!vcd_path.empty()) {
        tfp = new VerilatedVcdC;
        top->trace(tfp, 99);
        tfp->open(vcd_path.c_str());
    }

    uint64_t cycles = 0;
    const uint64_t stdin_poll_interval = 1000; // ~20.8 µs of simulated time
    int exit_code = 0;
    bool exit_requested = false;

    // ── Debug output (virt::Virt `debug` port) ──
    // Valid[Word[8]] packs as tag [1:0] + payload [9:2]; tag 2'b10 is
    // @Valid.  A @Valid(ch) on a clock tick prints ch as an ASCII
    // character on stderr.
    auto emit_debug = [&]() {
        if ((top->debug & 0x3) == 0x2) {
            int ch = (int)((top->debug >> 2) & 0xFF);
            fputc(ch, stderr);
            if (trace) {
                fprintf(stderr, "[virt debug %llu] 0x%02X\n",
                        (unsigned long long)cycles, ch);
            }
        }
    };

    // Termination: the `exit` port (@Valid(n) exits with code n), the
    // --cycles cap (124), $finish, or Ctrl+C (interactive).  There is no
    // stdin-EOF exit: per the platform contract the simulation runs for
    // as long as `exit` is @Invalid().

    // ── Initial sample (the design's state before the first posedge) ──
    // The per-cycle sampling below runs only after each posedge, so an
    // output presented in the initial state — before any clock edge —
    // would never be observed (e.g. a counter whose output changes on
    // the very first posedge).  Evaluate once with the clock low and
    // sample here as well.  `cycles` is still 0, so a trace line for
    // this sample shares its cycle number with the first post-posedge
    // sample.
    //
    // The first eval also runs the generated `initial` blocks (memory
    // images, $readmemh): --memory overrides are applied after it, so
    // they replace the baked-in image contents, then one more eval
    // settles the design's outputs over the new memory contents.
    top->clock = 0;
    top->eval();
    for (size_t i = 0; i < memory_overrides.size(); i++) {
        load_memory_override(top, memory_overrides[i].first, memory_overrides[i].second, trace);
    }
    if (!memory_overrides.empty()) top->eval();
    top->clock = 0;
    top->eval();
    emit_debug();

    // The --fps elapsed-time baseline (matches vir run: measured from
    // the start of the stepping loop, not process start).
    fps_start = std::chrono::steady_clock::now();

    for (;;) {
        // ── Real-time pacing (--fps-no-cap removes the cap) ──
        pace();
        fps_cycles = cycles;

        // ── Low phase ──
        top->clock = 0;
        top->rx       = uart_rx.pin;
        top->spi_miso = flash.miso_active() ? flash.miso_value() : 0;
        top->eval();
        flash.step(top->spi_cs, top->spi_ck, top->spi_mosi);
        sim_time_ps += 1000000;
        if (tfp) tfp->dump(sim_time_ps);

        // ── High phase (posedge: the design samples rx / spi_miso here) ──
        top->clock = 1;
        top->eval();
        flash.step(top->spi_cs, top->spi_ck, top->spi_mosi);
        sim_time_ps += 1000000;
        if (tfp) tfp->dump(sim_time_ps);

        // ── Per-cycle emulation ──
        flash.cycle = cycles;
        uart_tx.cycle(top->tx);
        if (cycles % stdin_poll_interval == 0) uart_rx.poll_stdin();
        uart_rx.cycle(); // computes uart_rx.pin for the next cycle

        // ── Debug output (virt::Virt `debug` port) ──
        // Valid[Word[8]] packs as tag [1:0] + payload [9:2]; tag 2'b10
        // is @Valid.  A @Valid(ch) on a clock tick prints ch as an
        // ASCII character on stderr.  Sampled before the exit check so
        // a byte offered in the same cycle as the exit request is not
        // dropped.
        emit_debug();

        // ── Exit request (virt::Virt `exit` port) ──
        // Valid[Word[8]] packs as tag [1:0] + payload [9:2]; tag 2'b10
        // is @Valid.  A @Valid(n) on a clock tick ends the simulation
        // with exit code n.
        if ((top->exit & 0x3) == 0x2) {
            exit_code = (int)((top->exit >> 2) & 0xFF);
            exit_requested = true;
            if (trace) {
                fprintf(stderr, "[virt] exit request @%llu cycles: code %d\n",
                        (unsigned long long)cycles, exit_code);
            }
            break;
        }

        if (++cycles >= max_cycles) break;
        if (Verilated::gotFinish()) break;
    }

    restore_term();
    if (tfp) {
        tfp->close();
        delete tfp;
    }
    top->final();
    delete top;

    // --fps: report the average clock frequency achieved (no-op without
    // the flag, or when the run was too short to measure).
    report_fps();

    // Distinct status for hitting the cycle cap without an exit request,
    // so test drivers can distinguish a hang (124) from a clean run (0).
    if (!exit_requested && cycles >= max_cycles) return 124;
    return exit_code;
}
