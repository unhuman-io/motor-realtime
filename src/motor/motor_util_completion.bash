#!/usr/bin/env bash
# motor_util itself says what fits (motor_util_completion.h). The functions here ask it
# and fill in the lines that start with @. A caller has "local line typed".

# line: the words of the command line after the program $1, up to the cursor.
# typed: the last of them, which may be empty. Bash's own words are split at : and =.
_motor_util_words() {
    local all=${COMP_LINE:0:COMP_POINT} i
    read -ra line <<< "$all"
    [[ -z $all || $all == *[[:space:]] ]] && line+=("")
    for i in "${!line[@]}"; do
        if [[ ${line[i]} == "$1" ]]; then
            line=("${line[@]:i+1}")
            break
        fi
    done
    ((${#line[@]})) || line=("")
    typed=${line[-1]}
}

# COMPREPLY from what the program and arguments given print
_motor_util_offers() {
    local offers offer args key number='\#'
    mapfile -t offers < <("$@" 2> /dev/null)
    COMPREPLY=()
    for offer in "${offers[@]}"; do
        case $offer in
            "@files "*)
                compopt -o filenames
                mapfile -t -O ${#COMPREPLY[@]} COMPREPLY < <(compgen -o plusdirs -f -X "!*.${offer#@files }" -- "$typed") ;;
            @run$'\t'*)
                # what the program prints with these arguments: asked once for a command
                # line (number), as it asks a motor
                key="${number@P} $1 $offer"
                if [[ $key != "$_motor_util_run_key" ]]; then
                    IFS=$'\t' read -ra args <<< "${offer#@run$'\t'}"
                    _motor_util_run_output=$("$1" "${args[@]}" 2> /dev/null)
                    [[ -n $_motor_util_run_output ]] && _motor_util_run_key=$key
                fi
                mapfile -t -O ${#COMPREPLY[@]} COMPREPLY < <(compgen -W "$_motor_util_run_output" -- "$typed") ;;
            *) COMPREPLY+=("$offer") ;;
        esac
    done
    # can0: and eth0- go on
    if [[ ${#COMPREPLY[@]} -eq 1 && ${COMPREPLY[0]} == *[-:] ]]; then
        compopt -o nospace
    fi
    # bash replaces only what is after the last : of the typed word
    if [[ $typed == *:* && $COMP_WORDBREAKS == *:* ]]; then
        local start=${typed%"${typed##*:}"}
        COMPREPLY=("${COMPREPLY[@]#"$start"}")
    fi
}

_motor_util_completion() {
    local line typed
    _motor_util_words "$1"
    _motor_util_offers "${1/#\~/$HOME}" --complete "${line[@]}"
}

complete -F _motor_util_completion motor_util
