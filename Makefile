CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -D_DEFAULT_SOURCE
INC     := -Ifirmware/include -Ifirmware/sim
CORE    := firmware/src/flight.c firmware/src/kalman.c firmware/src/telemetry.c

SHELL := /bin/bash
.PHONY: all test montecarlo clean
all: build/sim build/tests

build/sim: sim/sim.c firmware/sim/vehicle.c $(CORE) | build
	$(CC) $(CFLAGS) $(INC) -o $@ $^ -lm

build/tests: tests/test_main.c $(CORE) | build
	$(CC) $(CFLAGS) $(INC) -o $@ $^ -lm

build:
	mkdir -p build

test: build/tests build/sim
	./build/tests
	@echo "--- SIL regression: 50 seeded flights ---"
	@for s in $$(seq 1 50); do ./build/sim --seed $$s --quiet --check | head -1; [ $${PIPESTATUS[0]} -eq 0 ] || exit 1; done

clean:
	rm -rf build

# Monte Carlo summary across N seeded flights (default 200)
N ?= 200
montecarlo: build/sim
	@for s in $$(seq 1 $(N)); do ./build/sim --seed $$s --quiet; done | awk \
	  '{e=$$10-$$3; if(e<0)e=-e; l=$$14+0; if(l<0)l=-l; se+=e; sl+=l; if(e>me)me=e; if(l>ml)ml=l; n++} \
	   END{printf "%d flights | apogee alt error mean %.2f m, max %.2f m | deploy timing mean %.0f ms, max %.0f ms\n",n,se/n,me,1000*sl/n,1000*ml}'
