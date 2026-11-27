PLUGIN_NAME = neopoly
BUNDLE = $(PLUGIN_NAME).lv2
INSTALL_DIR = $(HOME)/.lv2

CC ?= gcc
CFLAGS ?= -O3 -Wall -Wextra -Wpedantic
LV2_CFLAGS = -std=c99 -fPIC -shared $(CFLAGS)
LIBS = -lm

.PHONY: all install clean validate

all: $(BUNDLE)/$(PLUGIN_NAME).so

$(BUNDLE)/$(PLUGIN_NAME).so: $(PLUGIN_NAME).c manifest.ttl $(PLUGIN_NAME).ttl
	mkdir -p $(BUNDLE)
	cp manifest.ttl $(PLUGIN_NAME).ttl $(BUNDLE)/
	$(CC) $(LV2_CFLAGS) -o $@ $< $(LIBS)

install: all
	mkdir -p $(INSTALL_DIR)
	cp -rv $(BUNDLE) $(INSTALL_DIR)/

validate: all
	lv2_validate $(BUNDLE)/manifest.ttl

clean:
	rm -rf $(BUNDLE)
	rm -rf $(INSTALL_DIR)/$(BUNDLE)
