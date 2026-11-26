PLUGIN_NAME = soundfont
BUNDLE = $(PLUGIN_NAME).lv2
INSTALL_DIR = $(HOME)/.lv2

CC = gcc
CFLAGS = -std=gnu11 -fPIC -shared -O3 -Wall -Wextra -Wl,-z,nodelete
LIBS = -ldl -lm

$(BUNDLE)/$(PLUGIN_NAME).so: $(PLUGIN_NAME).c $(PLUGIN_NAME).ttl manifest.ttl
	mkdir -p $(BUNDLE)
	cp *.ttl $(BUNDLE)/
	$(CC) $(CFLAGS) -o $@ $< $(LIBS)

install: $(BUNDLE)/$(PLUGIN_NAME).so
	mkdir -p $(INSTALL_DIR)
	cp -rv $(BUNDLE) $(INSTALL_DIR)/

clean:
	rm -rf $(BUNDLE)
	rm -rf $(INSTALL_DIR)/$(BUNDLE)

.PHONY: install clean
