#!/bin/sh
#
# prepare-source.sh - rebuild a source tree exactly as it was compiled for the Asimov robot, from
# the upstream archive and the patches next to this script.
#
# Usage: ./prepare-source.sh [<output-dir>]     (default: ./source)
#
# Reads the file `recipe` in this script's directory and runs its lines in order:
#   archive <file> <strip>   extract the upstream archive into the output directory, dropping
#                            <strip> leading path components
#   patch <file>             apply a patch with GNU patch (-p1), as the Armbian build framework
#                            does: files the patch creates are removed first, then
#                            `patch --batch -p1 -N`; any failed hunk stops the script
#   copy <file> <path>       copy a file to <path> in the tree (files the framework adds bare)
#   tree <id>                the git tree id the finished tree must have; checked when git is
#                            installed (a tree id covers every file's content, name, executable
#                            bit and symlink, so equal ids mean identical trees)
# Lines starting with # are comments.
#
# Needs: sh, tar (with xz and gzip), GNU patch, awk; git for the final check.
set -eu

here="$(cd "$(dirname "$0")" && pwd)"
out="${1:-source}"
recipe="$here/recipe"
[ -f "$recipe" ] || { echo "error: no recipe in $here" >&2; exit 1; }
if [ -e "$out" ]; then
	echo "error: $out exists; give a new directory" >&2
	exit 1
fi
mkdir -p "$out"
out="$(cd "$out" && pwd)"

# The files a patch creates: the "+++" side of every file whose "---" side is /dev/null (or has
# the epoch date of `diff -N`), with the first path component stripped. Hunk bodies are skipped,
# so that a removed line starting with "-- " is not read as a file header.
created_files() {
	awk '
		function strip1(p) { sub(/\t.*/, "", p); sub(/^[^\/]*\//, "", p); return p }
		/^@@ / {
			split($2, o, ","); split($3, n, ",")
			old = (o[2] == "" ? 1 : o[2]); new = (n[2] == "" ? 1 : n[2])
			while ((old > 0 || new > 0) && (getline line) > 0) {
				c = substr(line, 1, 1)
				if (c == "-") old--; else if (c == "+") new--; else if (c == "\\") continue; else { old--; new-- }
			}
			next
		}
		/^--- / { from = substr($0, 5); next }
		/^\+\+\+ / {
			if (from ~ /^\/dev\/null/ || from ~ /1970-01-01 00:00:00/) print strip1(substr($0, 5))
		}
	' "$1"
}

steps=0
expected_tree=""
while IFS= read -r line || [ -n "$line" ]; do
	case "$line" in '' | '#'*) continue ;; esac
	# shellcheck disable=SC2086  # the fields are file names without spaces, by construction
	set -- $line
	steps=$((steps + 1))
	case "$1" in
		archive)
			echo "==> extracting $2"
			tar -xf "$here/$2" -C "$out" --strip-components="$3"
			;;
		patch)
			echo "==> patch $2"
			created_files "$here/$2" | while IFS= read -r f; do
				rm -f "$out/$f"
			done
			(cd "$out" && patch --batch -p1 -N --quiet --reject-file=- --input="$here/$2") || {
				echo "error: $2 did not apply" >&2
				exit 1
			}
			;;
		copy)
			mkdir -p "$out/$(dirname "$3")"
			cp "$here/$2" "$out/$3"
			;;
		tree)
			expected_tree="$2"
			;;
		*)
			echo "error: recipe line $steps: unknown step '$1'" >&2
			exit 1
			;;
	esac
done < "$recipe"

echo "==> $steps steps done: $out"
if [ -z "$expected_tree" ]; then
	exit 0
fi
if ! command -v git >/dev/null 2>&1; then
	echo "note: git is not installed, so the tree was not checked against tree id $expected_tree"
	exit 0
fi
# Index the tree in a throwaway repository outside it, so the check leaves the tree untouched.
scratch="$(mktemp -d)"
trap 'rm -rf "$scratch"' EXIT
actual_tree="$(
	export GIT_CONFIG_NOSYSTEM=1 GIT_CONFIG_GLOBAL=/dev/null
	git init -q "$scratch/repo"
	export GIT_DIR="$scratch/repo/.git" GIT_WORK_TREE="$out"
	cd "$out"
	git add -A -f .
	git write-tree
)"
if [ "$actual_tree" = "$expected_tree" ]; then
	echo "==> verified: tree $actual_tree is the tree that was compiled"
else
	echo "error: tree $actual_tree, expected $expected_tree" >&2
	exit 1
fi
