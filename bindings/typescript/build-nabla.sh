#!/usr/bin/env bash
# Build local browser tarball inputs only. Never publishes to any registry.
set -euo pipefail
cd "$(dirname "$0")"

export RAPIER_COMPAT_VARIANTS="${RAPIER_COMPAT_VARIANTS:-3d-simd 3d}"
for variant in $RAPIER_COMPAT_VARIANTS; do
    case "$variant" in 3d|3d-simd) ;; *) echo "Unsupported variant: $variant" >&2; exit 1 ;; esac
done

npm ci
npm ci --prefix rapier-compat
export PATH="$PWD/node_modules/.bin:$PATH"

# A fresh checkout has no generated workspace members yet. Preserve their
# locked resolution while bootstrapping the generator, then restore it before
# compiling either browser package.
lock_backup=Cargo.lock.nabla-backup
if [ -f Cargo.lock ]; then
    [ ! -e "$lock_backup" ] || { echo "Existing lock backup: $lock_backup" >&2; exit 1; }
    cp Cargo.lock "$lock_backup"
    trap 'cp "$lock_backup" Cargo.lock; rm -f "$lock_backup"' EXIT
fi

for variant in $RAPIER_COMPAT_VARIANTS; do
    feature=non-deterministic
    [ "$variant" != 3d-simd ] || feature=simd
    cargo run -p prepare_builds -- -d dim3 -f "$feature"
done

if [ -f "$lock_backup" ]; then
    cp "$lock_backup" Cargo.lock
    rm -f "$lock_backup"
    trap - EXIT
fi

cd rapier-compat
for variant in $RAPIER_COMPAT_VARIANTS; do
    feature=non-deterministic
    [ "$variant" != 3d-simd ] || feature=simd
    npm run "build-rust-3d-$feature"
done
npm run build-genjs
npm run build-js
npm run fix-raw-file
