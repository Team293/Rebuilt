#!/usr/bin/env bash
set -euo pipefail

version=2026.2.1
code_cli=(code)
if [[ -z "${VSCODE_IPC_HOOK_CLI:-}" ]]; then
    # Lifecycle hooks may run outside a terminal connected to the editor.
    for server_dir in "${VSCODE_AGENT_FOLDER:-$HOME/.vscode-server}" /vscode/vscode-server; do
        [[ -d "$server_dir" ]] || continue
        server_cli=$(find "$server_dir" -path '*/bin/code-server' -type f -print -quit)
        if [[ -n "$server_cli" ]]; then
            code_cli=("$server_cli" --server-data-dir "$server_dir")
            break
        fi
    done
fi

extension="wpilibsuite.vscode-wpilib@$version"
installed_extensions=$("${code_cli[@]}" --list-extensions --show-versions)
if grep -Fxiq "$extension" <<< "$installed_extensions"; then
    exit 0
fi

download_dir=$(mktemp -d)
trap 'rm -rf "$download_dir"' EXIT
vsix="$download_dir/vscode-wpilib-$version.vsix"

curl --fail --silent --show-error --location --retry 3 --output "$vsix" \
    "https://github.com/wpilibsuite/vscode-wpilib/releases/download/v$version/vscode-wpilib-$version.vsix"
printf '%s  %s\n' '423f421d093c38366220b1846e105d065e702e901ff51b186bb6af613e27b3b6' "$vsix" | sha256sum -c -
"${code_cli[@]}" --install-extension "$vsix" --force
installed_extensions=$("${code_cli[@]}" --list-extensions --show-versions)
grep -Fxi "$extension" <<< "$installed_extensions"
