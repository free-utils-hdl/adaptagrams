Adaptagrams
===========

Adaptagrams is a library of tools and reusable code for adaptive diagramming
applications, for example: drawing tools, automated document and diagram
layout, smart presentation software, graph drawing, chart layout, etc.

Currently, the [Adaptagrams repository][repo] includes five cross-platform C++ 
libraries:

 *  [libvpsc][libvpsc]  
              - a solver for the Variable Placement with Separation 
		Constraints problem. This is a quadratic programming 
		problem in which the squared differences between a 
		placement vector and some ideal placement are minimised 
		subject to a set of separation constraints. This is very 
		useful in a number of layout problems.
 *  [libcola][libcola]  
    	      - a library for constraint graph layout.  Specifically, 
    		force-directed layout using the stress-majorization 
		method subject to separation constraints. Applications 
		include layout with non-overlapping nodes and clusters, 
		directed graph layout and layout preserving the crossing 
		properties of a given starting layout.  
	      - libcola depends on libvpsc.
 *  [libavoid][libavoid]  
    	      - a library providing high-quality object-avoiding polyline 
		and orthogonal connector routing for use in interactive 
		diagram editors. 
 *  [libtopology][libtopology]  
              - a library containing extensions to libcola to support 
		topology preserving constraint-based layout.  
	      - libtopology depends on libavoid, libcola and libvpsc.
 *  [libdialect][libdialect]  
              - a library for computing human-like orthogonal network
	        (DiAlEcT) layouts via the following steps: 
		D = Decompose/Distribute; A = Arrange; 
                E = Expand/Emend; and T = Transform.  
	      - libdialect depends on libavoid, libcola and libvpsc.

These libraries are collectively known as cola (for Constraint Layout). The
newest version of the C++ source code for cola can be found in the 
Adaptagrams GitHub repository maintained by [Michael Wybrow][mw]:

 *  [https://github.com/mjwybrow/adaptagrams/][repo]

The algorithms were developed by members of the [Immersive Analytics Lab][ialab] 
at [Monash University][monash] in Melbourne, Australia.  The Adaptagrams libraries 
were written by [Tim Dwyer][td], [Michael Wybrow][mw] and [Steve Kieffer][sk].

All code in the Adaptagrams repository is released as open source software
under the terms of the LGPL 2.1 or later, see the LICENSE file. 

We also dual-license the Adaptagrams libraries and for a fee we can provide
them under a less-restrictive commercial license as well as extend them to fit
your needs (contact us).  For this reason, if you contribute code to the
project and would like it to appear in the main Adaptagrams repository, we
require that you assign the copyright on your changes to Monash University with
the following statement: "I hereby assign copyright in this code to Monash
University, to be licensed under the same terms as the rest of the code."
 
Software using one or more of the Adaptagrams libraries include: 

 *  [Dunnart][dunnart], constraint-based diagram editor,
 *  [Inkscape][inkscape], the popular open source vector graphics editor,
 *  [Graphviz][graphviz], open source graph visualisation software,
 *  [Arcadia][arcadia], a visualisation tool for metabolic pathways,
 *  [Gaphas][gaphor], an open source Python-based diagramming widget for GTK+, and
 *  [BRL-CAD][brlcad], a powerful cross-platform open source solid modeling system that includes interactive geometry editing, high-performance ray-tracing for rendering and geometric analysis, image and signal-processing tools, a system performance analysis benchmark suite, libraries for robust geometric representation, with more than 20 years of active development.



Building
--------

The library code is all contained in the `cola` directory of the repository.

The only dependency is [Cairo][cairo] (through cairomm) if debugging SVG output
is to be included in several example test cases.  The libraries themselves have
no dependencies.  The build is C++11 by default; cairomm 1.16 and later need
C++14/17, so configure with `-DCMAKE_CXX_STANDARD=17` (CMake) or
`CXXFLAGS="-std=gnu++17"` (autotools) to enable the CairoMM output.

### CMake

```sh
cmake -S cola -B build
cmake --build build --parallel
cmake --install build --prefix /some/prefix
```

Options (passed to `cmake -S cola -B build`):

* `-DBUILD_TESTING=ON`: build and register the tests (ctest); `-DBUILD_SLOW_TESTS=ON`
  additionally builds the slow libdialect tests.
* `-DADAPTAGRAMS_SANITIZE=ON`: build everything with ASan/UBSan (GCC/Clang).
* `-DADAPTAGRAMS_BENCHMARKS=ON`: build `libavoid_benchmarks` (Google Benchmark is
  fetched at configure time).
* `-DAVOID_PROFILE=ON`: time libavoid's routing phases.
* `-DADAPTAGRAMS_CLANG_TIDY=ON`: run clang-tidy while compiling (requires
  clang-tidy on `PATH`; warnings go to the build log and do not fail the build;
  `-DADAPTAGRAMS_CLANG_TIDY_CHECKS=...` selects the checks; CI runs this as a
  non-blocking job).
* `-DBUILD_SWIG_PYTHON=ON`: build the SWIG Python extension.
* `-DBUILD_SHARED_LIBS=ON|OFF`: shared or static libraries (default: shared on
  Unix, static on Windows).

The root `Makefile` wraps the common commands: `make build`, `make test`,
`make python`, `make install`, `make uninstall`.  `tools/bench-compare.sh`
compares two revisions on the libavoid benchmarks; `tools/run-disabled-tests.sh`
checks that disabled GoogleTest tests still fail with the failure signatures
recorded in `cola/libavoid/tests/disabled-tests.txt` (write or update the file
from a Debug sanitizer build with `tools/run-disabled-tests.sh --update BUILD_DIR`).
The old-style libavoid tests in `cola/libavoid/tests/*.cpp` instrumented for
Aksem #79 verify that every connector still has a finite orthogonal display
route of at least two points (and finite raw route points when present), and
compare their platform-neutral route structure with
`cola/libavoid/tests/oldroutesbaseline.h` in Debug and Release builds.
The structure records endpoint attachment identities, vertex identities, fixed
anchor endpoints and segment orientations, not the absolute coordinates of
free segments moved by orthogonal nudging or platform-variable hyperedge
junction geometry.  Connectors with junction endpoints record their endpoint
attachment graph (shape pins, free points and junction ids) and are validated
for finite orthogonal routes; this keeps the baseline free of platform-specific
hashes.  To refresh the baseline after an intentional routing change, run those
tests with `AVOID_UPDATE_ROUTE_BASELINES=1` and replace the baseline table; set
`AVOID_PRINT_ROUTE_KEYS=1` to print the structural keys used for the hash.

### Visual Studio

The old Visual Studio 2010 projects (`cola/libavoid/libavoid.sln`,
`cola/libavoid/libavoid.vcxproj` and `cola/libavoid/tests/msctests/`) were
stale and unmaintained (missing sources and headers, outdated toolset, and no
projects for the newer tests), so they have been removed (Aksem #115).
Visual Studio can open the `cola` CMake folder directly (File > Open > Folder),
or generate a solution from CMake:

```sh
cmake -S cola -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release --parallel
```

The MSYS2 UCRT64 CMake build is also supported, as the CI configuration
shows.

### GNU automake

The original autotools build is kept working as well.  You'll need to call
`aclocal`, `autoconf`, and `automake` before `configure`; run `./autogen.sh`
from `cola` to compile from scratch.  The package version is read from
`project()` in `cola/CMakeLists.txt`.

### Troubleshooting

* **`ninja: warning: premature end of file; recovering`, and every build
  rebuilds all targets.**  Ninja records the header dependencies of each
  object file in `build/.ninja_deps`, an append-only log whose path records
  carry a checksum of the node index.  If two Ninja processes have written
  to the same build directory at the same time, the log can end in a record
  whose index does not match what the loader expects; Ninja then reports
  `premature end of file; recovering` and only reads up to that record.
  Everything recorded after it is lost, each output's stored dependency
  information is out of date (`ninja -d explain` says `stored deps info out
  of date for ...`), and every run rebuilds from scratch.  Cleaning does not
  help: `ninja -t clean` (what `cmake --build build --target clean` runs)
  removes build outputs but leaves `.ninja_deps` and `.ninja_log` alone.
  To recover, delete the two state files (they are only caches) and build
  again; after one full rebuild incremental builds work again:

  ```sh
  rm -f build/.ninja_deps build/.ninja_log
  cmake --build build --parallel
  ```

  Removing the build directory works as well, as does the top-level
  `make clean` (it runs `rm -rf build`); `ninja -C build -t recompact`
  rewrites the logs from the records that could be read and drops the bad
  one.  To avoid this, do not run two `ninja` or `cmake --build`
  invocations on the same build directory at the same time, for example a
  `clean` while a build is running.

Use from other languages
------------------------

Bindings for use of the Adaptagrams libraries can be generated using [SWIG][swig].  The repository contains a SWIG interface file `cola/adaptagrams.i`.  We have successfully tested and used Adaptagrams from Java and Python in this way.  In these bindings, libavoid's `Rectangle` class is named `AvoidRectangle` to avoid clashing with libvpsc's `Rectangle` (`cola/adaptagrams.i` has `%rename(AvoidRectangle) Avoid::Rectangle;`).

Cola in the browser
-------------------

[cola.js][webcola] (a.k.a. WebCola) is a JavaScript based rewrite of libcola which works well with [D3.js][d3]

[d3]: http://d3js.org/
[webcola]: http://ialab.it.monash.edu/webcola/
[swig]: http://www.swig.org/
[td]: http://users.monash.edu/~tdwyer/
[km]: http://users.monash.edu/~kmarriott/
[mw]: http://users.monash.edu/~mwybrow/
[sk]: http://skieffer.info/
[ialab]: http://ialab.it.monash.edu/
[monash]: http://wwww.csse.monash.edu.au/
[libvpsc]: http://www.adaptagrams.org/documentation/libvpsc.html
[libavoid]: http://www.adaptagrams.org/documentation/libavoid.html
[libcola]: http://www.adaptagrams.org/documentation/libcola.html
[libtopology]: http://www.adaptagrams.org/documentation/libtopology.html
[libdialect]: http://www.adaptagrams.org/documentation/libdialect.html
[dunnart]: http://users.monash.edu/~mwybrow/dunnart/
[inkscape]: http://www.inkscape.org/
[graphviz]: http://www.graphviz.org/
[arcadia]: http://arcadiapathways.sourceforge.net/
[gaphor]: http://gaphor.sourceforge.net/
[cairo]: http://cairographics.org/
[repo]: https://github.com/mjwybrow/adaptagrams/
[brlcad]: http://brlcad.org/

