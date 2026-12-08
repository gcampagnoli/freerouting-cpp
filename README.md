# freerouting-cpp

C++20 port of [Freerouting](https://github.com/freerouting/freerouting), the autorouter for
printed circuit boards. It reads Specctra designs (`.dsn`), routes and optimizes them and writes
Specctra sessions (`.ses`), the files KiCad and other EDA tools export and import.

The port follows the Java code class by class and keeps its semantics, so for the same design and
settings it produces the same routing. See [PORTING.md](PORTING.md) for the design decisions and
what is not ported yet.

## Status

- Router core, autorouter, optimizer, DSN reader and SES writer: ported.
- `freerouting_cli`: command line router.
- `freerouting_gui`: gtkmm 4 front end — placeholder, the Java GUI is not ported yet.

## Building

Requirements: a C++20 compiler (GCC or Clang), CMake >= 3.20, Boost >= 1.80 (headers only) and,
for the GUI, gtkmm-4.0 >= 4.10.

```sh
./configure --prefix=/usr [--enable-gui] [--enable-tests]
make
make check        # with --enable-tests
make install      # DESTDIR is honoured
```

`./configure --help` lists every option. CMake can also be used directly:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFREEROUTING_BUILD_GUI=ON
cmake --build build
```

On Gentoo the package is in the [gentoo-mcp-lab](https://github.com/gcampagnoli/gentoo-mcp-lab)
overlay as `sci-electronics/freerouting-cpp`. The default build is headless (CLI only, no X or
Wayland dependencies); USE `gui` adds the gtkmm 4 front end.

## Usage

```sh
freerouting_cli -de board.dsn -do board.ses
freerouting_cli -de board.dsn -do board.ses --router.autorouter.max_passes=20 -ll warn
```

## Tests

`tests/data` holds the designs the unit tests use, taken from the Freerouting repository
(`fixtures/`, `examples/`). To run the opt-in test that reads every Freerouting fixture, configure
with `-DFREEROUTING_REPO_ROOT=/path/to/freerouting` and set `FREEROUTING_ALL_FIXTURES=1`.

## License

GPL-3.0, like Freerouting. See [LICENSE](LICENSE).
