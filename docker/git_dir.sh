#!/bin/bash
# Write the repository's real .git folder to .env, which docker-compose.yml reads to mount it.
# In a git worktree, .git is only a pointer to the main clone's .git folder; the container can
# follow that pointer only if the folder is mounted at the same path it has on the host.
# Run on the host; docker/shell.sh and the Dev Container's initializeCommand call it for you.

REPO="$(cd "$(dirname "$0")/.." && pwd)"
GIT_COMMON_DIR="$(git -C "$REPO" rev-parse --path-format=absolute --git-common-dir)"

# Replace only our line, keeping anything else someone put in .env.
touch "$REPO/.env"
grep -v '^GIT_COMMON_DIR=' "$REPO/.env" > "$REPO/.env.tmp"
echo "GIT_COMMON_DIR=$GIT_COMMON_DIR" >> "$REPO/.env.tmp"
mv "$REPO/.env.tmp" "$REPO/.env"
