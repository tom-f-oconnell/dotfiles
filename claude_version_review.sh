#!/usr/bin/env bash
# SessionStart hook: once per Claude Code version change, asks the session to offer a comparison of the global
# CLAUDE.md with the (possibly changed) system prompt. The new version is recorded at once, so that only one session
# is asked.
cat >/dev/null
state="$HOME/.claude/reviewed-version"
now=$(timeout 8 claude --version 2>/dev/null | awk '{print $1}')
[ -n "$now" ] || exit 0
was=$(cat "$state" 2>/dev/null)
if [ -z "$was" ]; then
    printf '%s\n' "$now" > "$state"
    exit 0
fi
[ "$was" = "$now" ] && exit 0
printf '%s\n' "$now" > "$state"
note="Claude Code was updated from $was to $now since the user's global CLAUDE.md (~/src/dotfiles/claude_CLAUDE.md, \
linked from ~/.claude/CLAUDE.md) was last compared with the system prompt. Once, at a natural point in this session \
(after the user's current request if there is one), tell the user and offer to compare them: lines of CLAUDE.md now \
redundant with the system prompt, lines that now conflict with a new default, and new defaults that go against \
preferences the user has stated in CLAUDE.md or memory. Note which mode this session runs in, since the system \
prompt differs between modes. Change CLAUDE.md only with the user's OK."
python3 -I -c 'import json, sys; print(json.dumps({"hookSpecificOutput": {"hookEventName": "SessionStart", "additionalContext": sys.argv[1]}}))' "$note"
