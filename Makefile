CC = gcc
CFLAGS = -std=c11 -O2 -Wall -Wextra -Wpedantic

sim6800z: sim6800z.c
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LDLIBS)

test: sim6800z
	sh tests/check.sh ./sim6800z

test-fail-fast: sim6800z
	sh tests/check.sh ./sim6800z --fail-fast

test-%: tests/%.bin sim6800z
	sh tests/check.sh ./sim6800z "$<"

clean:
	rm -f sim6800z

.PHONY: test test-fail-fast clean
