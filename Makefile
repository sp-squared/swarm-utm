# Common tasks. `make help` lists them. Native targets need `pip install -r requirements.txt`;
# docker-* and proofs need Docker (see README).
PYTHON ?= python3
DC     := docker compose -f docker/compose.yaml
WORLD  := data/worlds/mini_town/airspace.json
LINT   := swarm_sim detectbench scripts tests

.DEFAULT_GOAL := help
.PHONY: help world test lint demo hubs docker-build docker-test proofs clean

help: ## list targets
	@grep -E '^[a-zA-Z_-]+:.*## ' $(MAKEFILE_LIST) | awk -F':.*## ' '{printf "  %-14s %s\n", $$1, $$2}'

$(WORLD): tests/fixtures/mini_town.osm configs/hubs_mini_town.yaml scripts/osm_to_world.py
	$(PYTHON) scripts/osm_to_world.py --osm tests/fixtures/mini_town.osm --name mini_town \
	  --hubs configs/hubs_mini_town.yaml

world: $(WORLD) ## build the bundled mini_town world (no network)

test: world ## pytest, native (world built first so hub/twin tests do not skip)
	$(PYTHON) -m pytest -q

lint: ## ruff (syntax errors and pyflakes) on the Python sources
	$(PYTHON) -m ruff check --isolated --select E9,F $(LINT)

demo: ## OSM -> world -> Tier A policy x scheduler comparison
	bash scripts/demo.sh

hubs: ## hub sequencing sweep (63 runs, ~2-3 h)
	bash scripts/hubs_demo.sh

docker-build: ## build the eval and proofs images
	$(DC) build eval proofs

docker-test: ## pytest in the eval image
	$(DC) run --rm eval

proofs: ## Lean proofs, C library (ABI 3), FFI tests, twin audit test (Docker)
	$(DC) run --rm proofs

clean: ## remove generated worlds, runs and caches
	rm -rf data/worlds runs runs_twin .pytest_cache
	find . -name __pycache__ -type d -prune -exec rm -rf {} +
