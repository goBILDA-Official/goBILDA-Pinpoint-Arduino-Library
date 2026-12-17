# Builds and runs every test_*.cpp in this folder on your computer, no hardware needed.
# Usage: make -C extras/test
#
# Each test is built three times: normally, as *_avr, and as *_nrf52. The last two define the same
# macros as those boards, to test the code that splits up bulk reads for their smaller I2C buffers.

LIB      := ../..
SOURCES  := $(LIB)/goBILDA_Pinpoint.cpp $(LIB)/CRC8.c
HEADERS  := $(LIB)/goBILDA_Pinpoint.h $(LIB)/CRC8.h test.h $(wildcard stubs/*.h)
TESTS    := $(basename $(wildcard test_*.cpp))
AVR      := $(addsuffix _avr,$(TESTS))
NRF52    := $(addsuffix _nrf52,$(TESTS))
ALL      := $(TESTS) $(AVR) $(NRF52)
COMPILE   = $(CXX) -std=c++17 -Wall -Istubs -I$(LIB) -x c++ $(SOURCES) $< -o $@

.PHONY: test clean

# Always runs the tests, even if they are already built
test: $(ALL)
	@failed=0; for t in $^; do echo "== $$t"; ./$$t || failed=1; done; exit $$failed

$(TESTS): %: %.cpp $(SOURCES) $(HEADERS)
	$(COMPILE)

$(AVR): %_avr: %.cpp $(SOURCES) $(HEADERS)
	$(COMPILE) -D__AVR__

$(NRF52): %_nrf52: %.cpp $(SOURCES) $(HEADERS)
	$(COMPILE) -DARDUINO_ARCH_NRF52

clean:
	rm -f $(ALL) $(addsuffix .exe,$(ALL))
