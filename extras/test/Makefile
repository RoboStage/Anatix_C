# Testes no PC (sem placa): make -C extras/test
CXX      ?= g++
CXXFLAGS ?= -std=c++11 -Wall -Wextra -Wno-unused-parameter
INC      = -I. -I../../src
BUILD    = build
LIBSRC   = ../../src/Anatix.cpp ../../src/AnatixATP.cpp
DEPS     = $(LIBSRC) ../../src/Anatix.h Arduino.h

test: $(BUILD)/test_anatix $(BUILD)/test_atp $(BUILD)/test_noatp $(BUILD)/test_disable
	./$(BUILD)/test_anatix
	./$(BUILD)/test_atp
	./$(BUILD)/test_noatp
	./$(BUILD)/test_disable && echo "ANATIX_DISABLE compila sem codigo de telemetria"

$(BUILD)/test_anatix: test_anatix.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(INC) test_anatix.cpp $(LIBSRC) -o $@

# Buffer pequeno (como no Arduino Uno) para exercitar a divisão de pacotes.
$(BUILD)/test_atp: test_atp.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -DANATIX_TX_BUFFER=256 $(INC) test_atp.cpp $(LIBSRC) -o $@

$(BUILD)/test_noatp: test_noatp.cpp $(DEPS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(INC) test_noatp.cpp ../../src/Anatix.cpp -o $@

$(BUILD)/test_disable: test_disable.cpp ../../src/Anatix.h Arduino.h
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(INC) test_disable.cpp -o $@

clean:
	rm -rf $(BUILD)

.PHONY: test clean
