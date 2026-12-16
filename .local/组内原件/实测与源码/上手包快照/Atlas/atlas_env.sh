#!/usr/bin/env bash
# Load the existing board toolkit if Python does not already see pyACL.
atlas_python() {
    ATLAS_PYTHON=$(command -v python3) || return 1
    if "$ATLAS_PYTHON" -c 'import acl' >/dev/null 2>&1; then
        return 0
    fi
    local env_script
    for env_script in "$HOME/Ascend/ascend-toolkit/set_env.sh" /usr/local/Ascend/ascend-toolkit/set_env.sh \
                      "$HOME/Ascend/nnrt/set_env.sh" /usr/local/Ascend/nnrt/set_env.sh; do
        if [[ -r "$env_script" ]]; then
            # Vendor environment files may read variables that are unset.
            if source "$env_script" && "$ATLAS_PYTHON" -c 'import acl' >/dev/null 2>&1; then
                printf '【环境】已加载 %s\n' "$env_script"
                break
            fi
        fi
    done
}
