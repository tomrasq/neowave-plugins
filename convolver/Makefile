# Variables
PLUGIN_NAME = grumpy-convolver
BUNDLE = $(PLUGIN_NAME).lv2
INSTALL_DIR = $(HOME)/.lv2

CC = gcc
# Added -Wl,-z,nodelete to prevent some DAWs from crashing on reload
CFLAGS = -fPIC -shared -O3 -Wall
LIBS = -lsndfile -lfftw3f -lm

# 1. Build the binary inside the local bundle folder
$(BUNDLE)/convolver.so: convolver.c
	mkdir -p $(BUNDLE)
	# cp ./{*.ttl,*.wav} $(BUNDLE)/
	cp *.ttl $(BUNDLE)/
	# cp ./{*.ttl,*.wav} $(BUNDLE)/
	$(CC) $(CFLAGS) -o $@ $< $(LIBS)

# 2. Install: Syncs the whole folder (so, ttl, and wav) to ~/.lv2
install: $(BUNDLE)/convolver.so
	@echo "Installing bundle to $(INSTALL_DIR)..."
	mkdir -p $(INSTALL_DIR)
	# -r: recursive, -v: verbose, -u: only copy if newer
	cp -rv $(BUNDLE) $(INSTALL_DIR)/
	@echo "------------------------------------------------"
	@echo "Installation complete."
	@echo "Ensure $(INSTALL_DIR)/$(BUNDLE) contains:"
	@ls -1 $(INSTALL_DIR)/$(BUNDLE)

clean:
	rm -rf $(BUNDLE)
	rm -rf ~/.lv2/$(BUNDLE)

.PHONY: install clean
