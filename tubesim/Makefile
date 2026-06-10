PLUGIN_NAME = tubesim
BUNDLE = $(PLUGIN_NAME).lv2
INSTALL_DIR = $(HOME)/.lv2

CC = gcc
CFLAGS = -fPIC -shared -O3 -Wall
LIBS = -lm

$(BUNDLE)/tubesim.so: tubesim.c tables.h
	mkdir -p $(BUNDLE)
	cp *.ttl $(BUNDLE)/
	$(CC) $(CFLAGS) -o $@ $< $(LIBS)

tables.h: tools/gen_tables.c
	$(CC) tools/gen_tables.c -o gen_tables $(LIBS)
	./gen_tables > tables.h

install: $(BUNDLE)/tubesim.so
	mkdir -p $(INSTALL_DIR)
	cp -rv $(BUNDLE) $(INSTALL_DIR)/

clean:
	rm -rf $(BUNDLE)
	rm -f gen_tables tables.h
	rm -rf $(INSTALL_DIR)/$(BUNDLE)
