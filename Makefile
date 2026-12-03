#---------------------------------------------------------------------
# Makefile - koala library, examples and virtual robot demo (Linux)
#---------------------------------------------------------------------

PYTHON ?= python3

all:
	$(MAKE) -C src
	$(MAKE) -C examples

# koala_test against the virtual Koala (tools/koala_sim.py): no robot needed
demo: all
	$(PYTHON) tools/koala_demo.py

# same, but you type the koala_test menu commands yourself
demo-interactive: all
	$(PYTHON) tools/koala_demo.py --interactive

test: all
	cd tools && $(PYTHON) -m unittest discover -v
	$(PYTHON) tools/koala_demo.py

clean:
	$(MAKE) -C src clean
	$(MAKE) -C examples clean
	rm -rf build-x86

.PHONY: all demo demo-interactive test clean
