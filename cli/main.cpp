#include <cstdio>
#include <functional>
#include <string_view>
#include <vector>

#include "common.hpp"
#include "sail/version.hpp"

namespace sailcli {
int run_polar(const Args& args);
}

namespace {

using sailcli::Args;

struct Command {
    std::string_view name;
    std::string_view summary;
    std::function<int(const Args&)> run;
};

int print_version(const Args&) {
    std::printf("%.*s\n", static_cast<int>(sail::version().size()), sail::version().data());
    return 0;
}

const std::vector<Command>& commands();

int print_help(const Args&) {
    std::puts("usage: sailsim <command> [args]\n\ncommands:");
    for (const Command& c : commands()) {
        std::printf("  %-12.*s %.*s\n", static_cast<int>(c.name.size()), c.name.data(),
                    static_cast<int>(c.summary.size()), c.summary.data());
    }
    return 0;
}

const std::vector<Command>& commands() {
    static const std::vector<Command> table = {
        {"--version", "print the version", print_version},
        {"--help", "show this help", print_help},
        {"hydro", "upright flat-water equilibrium as JSON", sailcli::run_hydro},
        {"gz", "righting-moment and GZ curve over 0-180 deg heel as JSON", sailcli::run_gz},
        {"bench", "per-module step cost of the J/80 simulation held at a heel, as JSON", sailcli::run_bench},
        {"tow", "steady tow resistance and side force by component over speed, as JSON", sailcli::run_tow},
        {"turn", "turning-circle manoeuvre at constant thrust and tiller, as JSON", sailcli::run_turn},
        {"tack", "scripted close-hauled tack with the auto jib crew, metrics against targets", sailcli::run_tack},
        {"gybe", "scripted broad-reach gybe, controlled or crash, metrics against targets", sailcli::run_gybe},
        {"polar", "auto-trimmed steady polar by dynamic simulation, as CSV", sailcli::run_polar},
    };
    return table;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        print_help({});
        return 2;
    }
    const std::string_view name = argv[1];
    const Args rest(argv + 2, argv + argc);
    for (const Command& c : commands()) {
        if (c.name == name) {
            return c.run(rest);
        }
    }
    std::fprintf(stderr, "sailsim: unknown command '%s'\n", argv[1]);
    return 1;
}
