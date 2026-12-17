# Builds and runs every test_*.cpp in this folder on your computer, no hardware needed.
# Usage: make -C extras/test

LIB     := ../..
SOURCES := $(LIB)/goBILDA_Pinpoint.cpp $(LIB)/CRC8.c
HEADERS := $(LIB)/goBILDA_Pinpoint.h $(LIB)/CRC8.h $(wildcard stubs/*.h)
TESTS   := $(basename $(wildcard test_*.cpp))

.PHONY: test clean

# Always runs the tests, even if they are already built
test: $(TESTS)
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t; done

$(TESTS): %: %.cpp $(SOURCES) $(HEADERS)
	$(CXX) -std=c++17 -Wall -Istubs -I$(LIB) -x c++ $(SOURCES) $< -o $@

clean:
	rm -f $(TESTS) $(addsuffix .exe,$(TESTS))
