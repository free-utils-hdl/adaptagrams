PREFIX ?= $(CURDIR)/build/install

.PHONY: all build python test clean install uninstall

all: build

build:
	@cmake -S cola -B build \
	&& cmake --build build --config Release

python:
	@cmake -S cola -B build -DBUILD_SWIG_PYTHON=ON \
	&& cmake --build build --config Release \
	&& cmake --install build --prefix $(PREFIX)

test:
	@cmake -S cola -B build -DBUILD_TESTING=ON \
	&& cmake --build build --config Debug \
	&& ctest --test-dir build -C Debug --output-on-failure

install: build
	@cmake --install build --prefix $(PREFIX)

uninstall:
	@if [ -f build/install_manifest.txt ]; then \
		cmake --build build --target uninstall; \
	else \
		echo "Nothing to uninstall: no build/install_manifest.txt (run 'make install' first)"; \
	fi

clean:
	@rm -rf build
