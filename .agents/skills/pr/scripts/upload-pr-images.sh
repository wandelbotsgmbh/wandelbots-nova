#!/usr/bin/env bash
# Upload screenshots to the repo's `pr-assets` orphan branch (never merged, no
# code) and print one Markdown image line per file, ready for the PR body.
#
# Usage: upload-pr-images.sh <pr-number> <image>...
# Needs: gh (authenticated), jq, base64.
set -euo pipefail

if [[ $# -lt 2 ]]; then
	echo "usage: $0 <pr-number> <image>..." >&2
	exit 2
fi

pr="$1"
shift
# Run inside the checkout, or set GH_REPO=owner/name.
repo=${GH_REPO:-$(gh repo view --json nameWithOwner --jq .nameWithOwner)}
branch=pr-assets

# A missing branch (first upload) is a 404, whose error body gh still prints.
parent=$(gh api "repos/$repo/git/ref/heads/$branch" --jq .object.sha 2>/dev/null) || parent=""
base_tree=""
if [[ -n "$parent" ]]; then
	base_tree=$(gh api "repos/$repo/git/commits/$parent" --jq .tree.sha)
fi

entries=()
for file in "$@"; do
	blob=$(base64 <"$file" | tr -d '\n' | jq -Rs '{content: ., encoding: "base64"}' |
		gh api "repos/$repo/git/blobs" --input - --jq .sha)
	entries+=("$(jq -n --arg path "pr-$pr/$(basename "$file")" --arg sha "$blob" \
		'{path: $path, mode: "100644", type: "blob", sha: $sha}')")
done

tree=$(printf '%s\n' "${entries[@]}" |
	jq -s --arg base "$base_tree" 'if $base == "" then {tree: .} else {base_tree: $base, tree: .} end' |
	gh api "repos/$repo/git/trees" --input - --jq .sha)

commit=$(jq -n --arg tree "$tree" --arg parent "$parent" --arg msg "docs: screenshots for PR #$pr" \
	'{message: $msg, tree: $tree, parents: (if $parent == "" then [] else [$parent] end)}' |
	gh api "repos/$repo/git/commits" --input - --jq .sha)

if [[ -n "$parent" ]]; then
	gh api -X PATCH "repos/$repo/git/refs/heads/$branch" -f sha="$commit" >/dev/null
else
	gh api "repos/$repo/git/refs" -f ref="refs/heads/$branch" -f sha="$commit" >/dev/null
fi

# Pinned to the commit, so a later upload with the same name cannot change it.
# GitHub renders only images inline from repo URLs, so videos become links.
for file in "$@"; do
	name=$(basename "$file")
	url="https://github.com/$repo/blob/$commit/pr-$pr/$name?raw=true"
	case "${name##*.}" in
	webm | mp4 | mov) echo "[▶ ${name%.*}]($url)" ;;
	*) echo "![${name%.*}]($url)" ;;
	esac
done
