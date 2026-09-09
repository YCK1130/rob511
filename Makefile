# Pack an assignment folder into a submission tarball, stripping build
# artifacts and editor/VCS cruft that shouldn't ship in a submission.
#
# Usage:
#   make submission DIR=a-star
#   make submission DIR=a-star OUT=a-star-submission.tar.gz
#   make submission DIR=a-star EXTRA_EXCLUDES="--exclude='$(DIR)/data'"
#   make list DIR=a-star            # show what's in the last tarball made from DIR

# Strip a trailing slash so --exclude patterns line up with the archived paths.
DIR := $(patsubst %/,%,$(DIR))
OUT ?= submission.tar.gz

# Common build artifacts / editor / VCS junk, regardless of the assignment's
# language.
DEFAULT_EXCLUDES := \
	--exclude='$(DIR)/target' \
	--exclude='$(DIR)/.git' \
	--exclude='$(DIR)/.vscode' \
	--exclude='$(DIR)/.idea' \
	--exclude='$(DIR)/node_modules' \
	--exclude='$(DIR)/__pycache__' \
	--exclude='$(DIR)/.pytest_cache' \
	--exclude='*.DS_Store'

.PHONY: submission clean-submission list

submission:
	@if [ -z "$(DIR)" ]; then \
		echo "Usage: make submission DIR=<folder> [OUT=<name.tar.gz>]" >&2; \
		exit 1; \
	fi
	@if [ ! -d "$(DIR)" ]; then \
		echo "error: directory '$(DIR)' not found" >&2; \
		exit 1; \
	fi
	@if [ ! -f "$(DIR)/Makefile" ]; then \
		echo "error: '$(DIR)/Makefile' not found -- the grader requires a top-level Makefile" >&2; \
		exit 1; \
	fi
	COPYFILE_DISABLE=1 tar -czf $(OUT) $(DEFAULT_EXCLUDES) $(EXTRA_EXCLUDES) $(DIR)
	@echo "wrote $(OUT) ($$(du -h $(OUT) | cut -f1)) from $(DIR)/"
	@tops=$$(tar -tzf $(OUT) | awk -F/ '{print $$1}' | sort -u); \
	n=$$(echo "$$tops" | wc -l | tr -d ' '); \
	if [ "$$n" != "1" ]; then \
		echo "error: archive has $$n top-level entries, not a single obvious project root:" >&2; \
		echo "$$tops" >&2; \
		echo "(on macOS this is almost always AppleDouble '._*' sidecar files -- rerun with COPYFILE_DISABLE=1, already set above)" >&2; \
		exit 1; \
	fi
	@$(MAKE) --no-print-directory list OUT=$(OUT)

list:
	tar -tzf $(OUT) | sort

clean-submission:
	rm -f $(OUT)
