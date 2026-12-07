#!/usr/bin/env bash
# Dev-loop guardrail for coding agents (installed from wb-int/ndx-skills, hooks/dev-loop).
# Agent pre-tool hooks call it with the tool call as JSON on stdin; it refuses shell
# commands that skip the dev loop's gates. Claude Code, Codex and Copilot send
# `tool_input.command` (Copilot's camelCase events: `toolArgs`), Cursor sends `command`.
#
# Usage: dev-loop-gate.sh [--cursor]   (--cursor: always answer with Cursor's JSON)
# Exit 0 allows (no output, or {"permission":"allow"} for Cursor); exit 2 denies with
# the reason on stderr and as JSON on stdout. It must never fail otherwise: some
# agents treat a crashing pre-tool hook as a deny for every tool call. Needs jq; without
# it every command is allowed.

cursor=false
[[ "${1:-}" == "--cursor" ]] && cursor=true

allow() {
	$cursor && echo '{"permission":"allow"}'
	exit 0
}

deny() {
	local reason="Blocked by the dev-loop guardrail (hooks/dev-loop from wb-int/ndx-skills): $1 If the user explicitly asked for this, ask them to run it themselves."
	echo "$reason" >&2
	jq -cn --arg r "$reason" '{permission: "deny", agent_message: $r, user_message: $r,
		permissionDecision: "deny", permissionDecisionReason: $r}' 2>/dev/null
	exit 2
}

# The pr skill's ready script, as installed in this repository.
ready_hint() {
	local root d
	root=$(git rev-parse --show-toplevel 2>/dev/null) || root=.
	for d in .agents .claude; do
		if [[ -f "$root/$d/skills/pr/scripts/ready.sh" ]]; then
			echo "Mark it ready with: bash $d/skills/pr/scripts/ready.sh <number> (after the pr skill's review-and-fix steps; it also waits for CI safely)."
			return
		fi
	done
	echo "Mark it ready through the pr skill's ready-for-review step (scripts/ready.sh); it is not installed here, so ask the user."
}

command -v jq >/dev/null 2>&1 || allow

cmd=$(jq -r '
	(.tool_input.command? // .command?
	 // (.toolArgs? | if type == "string" then (fromjson? // {command: .}) else . end | .command?)
	 // "") | if type == "string" then . else "" end' 2>/dev/null) || allow

# Normalize in one linear awk pass: replace quoted strings with Q, drop heredoc bodies
# (also `"$(cat <<'EOF' ... EOF)"`), split into simple commands at ; | & ( ) and newlines,
# and keep only those that can matter (git, gh, hook-skip variables).
segments=$(printf '%s\n' "$cmd" | awk -v sq="'" '
	function emit() {
		if (seg ~ /(^|[ \t\/=])(git|gh|HUSKY|SKIP|LEFTHOOK)([ \t=]|$)/) print seg
		seg = ""
	}
	hd != "" { l = $0; sub(/^\t+/, "", l); if (l == hd) hd = ""; next }
	{
		line = $0; n = length(line); i = 1; pend = ""
		while (i <= n) {
			c = substr(line, i, 1)
			heredoc = (q == "" || (q == "\"" && subst)) && substr(line, i, 2) == "<<" && substr(line, i, 3) != "<<<"
			if (heredoc) {
				j = i + 2
				if (substr(line, j, 1) == "-") j++
				while (substr(line, j, 1) == " " || substr(line, j, 1) == "\t") j++
				qq = substr(line, j, 1)
				if (qq == "\"" || qq == sq) j++; else qq = ""
				k = j
				while (k <= n && substr(line, k, 1) ~ /[A-Za-z0-9_]/) k++
				if (k > j) {
					pend = substr(line, j, k - j)
					if (qq != "" && substr(line, k, 1) == qq) k++
					if (q == "") seg = seg " Q "
					i = k; continue
				}
			}
			if (q == "\"") {
				if (c == "\\") { i += 2; continue }
				if (substr(line, i, 2) == "$(") subst = 1
				if (c == "\"") { q = ""; subst = 0; seg = seg "Q" }
				i++; continue
			}
			if (q == sq) { if (c == sq) { q = ""; seg = seg "Q" }; i++; continue }
			if (c == "\"" || c == sq) { q = c; i++; continue }
			if (c == ";" || c == "|" || c == "&" || c == "(" || c == ")") { emit(); i++; continue }
			seg = seg c; i++
		}
		if (q == "") emit(); else seg = seg " "
		if (pend != "") hd = pend
	}
	END { emit() }
' 2>/dev/null) || allow
[[ -n "$segments" ]] || allow

set -f
hook_skip=""
# core.hooksPath in any letter case (git config keys are case-insensitive); no subshells,
# so even thousands of segments stay fast.
hp='[Cc][Oo][Rr][Ee].[Hh][Oo][Oo][Kk][Ss][Pp][Aa][Tt][Hh]'
while IFS= read -r seg; do
	# shellcheck disable=SC2206  # word splitting is the point; globbing is off
	w=($seg)
	n=${#w[@]}
	i=0
	# Leading `env`/`export` and VAR=value assignments; a hook skip counts for the rest.
	while [[ $i -lt $n ]]; do
		case "${w[$i]}" in
		env | export | -i | -u) ;;
		HUSKY=1) ;;
		HUSKY=* | SKIP=* | LEFTHOOK=0 | LEFTHOOK=false | LEFTHOOK=Q) hook_skip="${w[$i]}" ;;
		[A-Za-z_]*=*) ;;
		*) break ;;
		esac
		i=$((i + 1))
	done
	[[ $i -lt $n ]] || continue
	tool="${w[$i]##*/}"
	i=$((i + 1))

	case "$tool" in
	git)
		# Global options before the subcommand.
		while [[ $i -lt $n ]]; do
			a="${w[$i]}"
			case "$a" in
			-c$hp=*) deny "Don't override core.hooksPath; the project's git hooks must run." ;;
			-c)
				case "${w[$((i + 1))]:-}" in $hp=*) deny "Don't override core.hooksPath; the project's git hooks must run." ;; esac
				i=$((i + 2))
				;;
			-C | --git-dir | --work-tree | --namespace) i=$((i + 2)) ;;
			-*) i=$((i + 1)) ;;
			*) break ;;
			esac
		done
		sub="${w[$i]:-}"
		i=$((i + 1))
		case "$sub" in
		config)
			while [[ $i -lt $n ]]; do
				case "${w[$i]}" in
				$hp) [[ $((i + 1)) -lt $n ]] && deny "Don't change core.hooksPath; the project's git hooks must run." ;;
				esac
				i=$((i + 1))
			done
			;;
		add)
			paths=false
			while [[ $i -lt $n ]]; do
				a="${w[$i]}"
				i=$((i + 1))
				if $paths; then
					case "$a" in . | ./ | :/ | : | '*') deny "Stage explicit paths of this change (git add <path>...), never everything at once: '$a' also picks up generated, installed or local-only files." ;; esac
					continue
				fi
				case "$a" in
				--) paths=true ;;
				-A | --all | --no-ignore-removal | -f | --force | . | ./ | :/ | '*')
					deny "Stage explicit paths of this change (git add <path>...), never everything at once: '$a' also picks up generated, installed or local-only files."
					;;
				--*) ;;
				-?*)
					[[ "$a" == *[Af]* ]] && deny "Stage explicit paths of this change (git add <path>...), without -A or -f."
					;;
				esac
			done
			;;
		commit | push | merge | rebase | am | cherry-pick | revert)
			[[ -n "$hook_skip" ]] && deny "Don't disable git hooks ($hook_skip); fix what they report."
			while [[ $i -lt $n ]]; do
				a="${w[$i]}"
				i=$((i + 1))
				case "$a" in
				--no-verify) deny "Don't skip git hooks with --no-verify; fix what they report." ;;
				--force | --force-if-includes)
					[[ "$sub" == push ]] && deny "Don't force-push. Use --force-with-lease only when the user asked to rewrite the branch."
					;;
				+*) [[ "$sub" == push ]] && deny "Don't force-push with a +refspec." ;;
				--*) ;;
				-?*)
					# Short-option cluster: stop at an option that takes a value.
					c="${a#-}"
					while [[ -n "$c" ]]; do
						ch="${c:0:1}"
						c="${c:1}"
						if [[ "$sub" == commit ]]; then
							case "$ch" in
							n) deny "Don't skip git hooks with -n (--no-verify); fix what they report." ;;
							m | F | C | c | t)
								[[ -z "$c" ]] && i=$((i + 1))
								break
								;;
							u | S) break ;;
							esac
						elif [[ "$sub" == push ]]; then
							case "$ch" in
							f) deny "Don't force-push. Use --force-with-lease only when the user asked to rewrite the branch." ;;
							o)
								[[ -z "$c" ]] && i=$((i + 1))
								break
								;;
							esac
						else
							break
						fi
					done
					;;
				esac
			done
			;;
		esac
		;;
	gh)
		[[ "${w[$i]:-}" == pr ]] || continue
		sub="${w[$((i + 1))]:-}"
		draft=false
		undo=false
		for a in "${w[@]:$((i + 2))}"; do
			case "$a" in
			--draft | --draft=true | -d) draft=true ;;
			--undo) undo=true ;;
			esac
		done
		case "$sub" in
		ready) $undo || deny "Don't run gh pr ready directly. $(ready_hint)" ;;
		create) $draft || deny "Open pull requests as drafts (gh pr create --draft ...); the pr skill marks them ready after review." ;;
		esac
		;;
	esac
done <<<"$segments"
allow
