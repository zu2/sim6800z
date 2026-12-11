CC = gcc
CFLAGS = -std=c11 -O3 -Wall -Wextra -Wpedantic

sim6800z: sim6800z.c acia.h pia.h mikbug-tty.h instruction-timing.inc
	$(CC) $(CPPFLAGS) $(CFLAGS) -pthread $(LDFLAGS) -o $@ $< $(LDLIBS)

instruction-timing.inc: sim6800z.c instruction-timing.awk
	awk -f instruction-timing.awk $< > $@.tmp && mv $@.tmp $@

test: sim6800z
	sh tests/check.sh ./sim6800z

test-fail-fast: sim6800z
	sh tests/check.sh ./sim6800z --fail-fast

test-%: tests/%.s19 sim6800z
	sh tests/check.sh ./sim6800z "$<"

clean:
	rm -f sim6800z instruction-timing.inc instruction-timing.inc.tmp

.PHONY: test test-fail-fast clean
