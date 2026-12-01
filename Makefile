CC      = gcc
CFLAGS  = -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -municode -DUNICODE -D_UNICODE
LDFLAGS = -mwindows -lgdi32 -luser32 -lcomdlg32 -lkernel32

SRC = src/main.c src/gui.c src/engine.c src/map.c
OBJ = $(SRC:.c=.o)
BIN = em_raytracer.exe

all: $(BIN)

$(BIN): $(OBJ)
	$(CC) $(OBJ) -o $@ $(LDFLAGS)

src/%.o: src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

src/gui.o:    src/gui.c    src/engine.h src/map.h src/rtmath.h
src/engine.o: src/engine.c src/engine.h src/map.h src/rtmath.h
src/map.o:    src/map.c    src/map.h    src/rtmath.h
src/main.o:   src/main.c

clean:
	rm -f $(OBJ) $(BIN)

.PHONY: all clean