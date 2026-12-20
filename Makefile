# rexd -- X68000 (Human68k) 用のリモートコマンド実行デーモン
# elf2x68k (m68k-xelf-gcc + libsocket) でクロスビルドする

CC      = m68k-xelf-gcc
CFLAGS  = -O2 -Wall
LDFLAGS = -s
LIBS    = -lsocket

all: rexd.x

rexd.x: rexd.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LIBS)

clean:
	rm -f rexd.x rexd.x.elf *.o

.PHONY: all clean
