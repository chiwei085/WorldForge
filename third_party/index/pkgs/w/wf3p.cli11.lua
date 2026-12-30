-- Build CLI11's upstream module target, as in src/modules/CMakeLists.txt.
package = {
    spec = "1", namespace = "wf3p", name = "cli11",
    description = "CLI11 command-line parser, exposed as module cli11",
    licenses = { "BSD-3-Clause" },
    repo = "https://github.com/CLIUtils/CLI11", type = "package",
    xpm = {
        linux = {
            ["2.7.2"] = {
                url = { GLOBAL = "https://github.com/CLIUtils/CLI11/archive/refs/tags/v2.7.2.tar.gz" },
                sha256 = "46eef3101da70852ec7af026e09d485ccee81813331c8c6052d39344443b83da",
            },
        },
    },
    mcpp = {
        schema = "0.1",
        language = "c++23", import_std = false,
        license_files = { "*/LICENSE*" },
        modules = { "cli11" },
        include_dirs = { "*/include" },
        cxxflags = { "-DCLI11_COMPILE" },
        sources = { "*/src/modules/CLI11.cppm", "*/src/Precompile.cpp" },
        targets = { ["cli11"] = { kind = "lib" } },
        deps = {},
    },
}
