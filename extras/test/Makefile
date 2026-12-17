# Builds and runs every test_*.cpp in this folder on your computer, no hardware needed.
# Usage: make -C extras/test
#
# Each test is built twice: normally, and as *_avr with __AVR__ defined to test the code
# that splits up bulk reads for the small AVR I2C buffer.

LIB      := ../..
SOURCES  := $(LIB)/goBILDA_Pinpoint.cpp $(LIB)/CRC8.c
HEADERS  := $(LIB)/goBILDA_Pinpoint.h $(LIB)/CRC8.h test.h $(wildcard stubs/*.h)
TESTS    := $(basename $(wildcard test_*.cpp))
AVR      := $(addsuffix _avr,$(TESTS))
COMPILE   = $(CXX) -std=c++17 -Wall -Istubs -I$(LIB) -x c++ $(SOURCES) $< -o $@

.PHONY: test clean

# Always runs the tests, even if they are already built
test: $(TESTS) $(AVR)
	@failed=0; for t in $^; do echo "== $$t"; ./$$t || failed=1; done; exit $$failed

$(TESTS): %: %.cpp $(SOURCES) $(HEADERS)
	$(COMPILE)

$(AVR): %_avr: %.cpp $(SOURCES) $(HEADERS)
	$(COMPILE) -D__AVR__

clean:
	rm -f $(TESTS) $(AVR) $(addsuffix .exe,$(TESTS) $(AVR))
