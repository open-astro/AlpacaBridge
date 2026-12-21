#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Mull gives the implicit Token cleanups the same coordinates as consume.
# D1 is a real void method whose mangled name also ends in D1Ev.
set -euo pipefail
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cat > "$work/probe.cpp" <<'CPP'
#include <initializer_list>
#include <new>
struct Token { ~Token(); static void D1(); };
struct Wrapper { Wrapper(const Token&); };
struct Catalog { void consume(Wrapper); void add(std::initializer_list<Token>); };
void probe(Catalog& c) { c.consume(
    Token{}); Token::D1(); }
void list(Catalog& c) { c.add({Token{}, Token{}}); }
void destroy() { Token t; t.~Token(); new (&t) Token; }
CPP
printf 'mutators: [cxx_all]\nincludePaths: ["probe.cpp"]\n' > "$work/mull.yml"
MULL_CONFIG="$work/mull.yml" clang++-18 -O0 -g -grecord-command-line "$@" \
    -S -emit-llvm "$work/probe.cpp" -o "$work/probe.ll"
# Only D1 and the explicit destructor are mutable. The D1 variant keeps
# consume and both cleanups. The destroy variant keeps the final scope cleanup.
sed -n '/^define .*@"cxx_remove_void_call:/,/^}/p' "$work/probe.ll" > "$work/variants"
trap 'echo "Mull probe failed at line $LINENO. Expected only D1 and explicit destructor variants." >&2; cat "$work/variants" >&2' ERR
test "$(grep -c '^define ' "$work/variants")" -eq 2
grep -q 'invoke void @_ZN7Catalog7consumeE7Wrapper' "$work/variants"
test "$(grep -c 'call void @_ZN5TokenD1Ev' "$work/variants")" -eq 3
test "$(grep -c 'call void @_ZN5Token2D1Ev' "$work/variants")" -eq 0
