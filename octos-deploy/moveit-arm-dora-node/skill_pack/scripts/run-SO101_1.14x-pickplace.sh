#!/usr/bin/env bash
# Deterministic SO101_1.14x pick-and-place (no LLM). DRIVER=skill wrapper.
exec env DRIVER=skill bash "$(dirname "$0")/run-SO101_1.14x-agent.sh" "$@"
