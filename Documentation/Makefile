##############################################################################
# Documentation/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
##############################################################################

# Minimal makefile for Sphinx documentation
#

# You can set these variables from the command line, and also
# from the environment for the first two.
# Ignore the _tags directory as per sphinx-tags docs to avoid infinite loop
SPHINXOPTS      ?= -j auto -W -A nuttx_versions="latest,${NUTTX_VERSIONS}"
SPHINXAUTOOPTS  ?= -j auto -W --ignore "_tags/*"
SPHINXBUILD     ?= sphinx-build
SPHINXAUTOBUILD ?= sphinx-autobuild
SOURCEDIR       = .
BUILDDIR        = _build

# The applications pages are in the apps tree: NUTTX_APPS_DIR (relative to
# this directory), else ../apps or ../nuttx-apps next to nuttx.
NUTTX_APPS_DIR  ?= $(firstword $(wildcard ../../apps ../../nuttx-apps))

# Put it first so that "make" without argument is like "make help".
help:
	$(info =>)
	$(info => Use `make autobuild` to build live preview of the documentation.)
	$(info => You can then watch live edit changes at http://localhost:8000.)
	$(info =>)
	@$(SPHINXBUILD) -M help "$(SOURCEDIR)" "$(BUILDDIR)" $(SPHINXOPTS) $(O)

.PHONY: help Makefile

html: clean

autobuild: clean applinks
	@$(SPHINXAUTOBUILD) "$(SOURCEDIR)" "$(BUILDDIR)" $(SPHINXAUTOOPTS) $(O)

# Link each entry of the apps Documentation/applications/ into applications/
# (applications/.gitignore ignores the links).  A tracked entry is kept.
# Without an apps tree, applications/index.rst links to noapps.txt.
applinks:
	@find applications -type l -delete
	@d="$(NUTTX_APPS_DIR)/Documentation/applications"; \
	if [ -n "$(NUTTX_APPS_DIR)" ] && [ -d "$$d" ]; then \
	  d=$$(cd "$$d" && pwd); \
	  for f in "$$d"/*; do \
	    [ -e "applications/$${f##*/}" ] || ln -s "$$f" applications/; \
	  done; \
	fi
	@[ -e applications/index.rst ] || ln -s noapps.txt applications/index.rst

.PHONY: applinks

# Catch-all target: route all unknown targets to Sphinx using the new
# "make mode" option.  $(O) is meant as a shortcut for $(SPHINXOPTS).
%: Makefile applinks
	@$(SPHINXBUILD) -M $@ "$(SOURCEDIR)" "$(BUILDDIR)" $(SPHINXOPTS) $(O)
