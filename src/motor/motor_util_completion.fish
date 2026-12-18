# motor_util itself says what fits, as in motor_util_completion.bash

function __motor_util_complete
    set -l words (commandline -opc)
    set -l typed (commandline -ct)
    set -l program (string replace -r '^~' $HOME -- $words[1])
    for offer in ($program --complete $words[2..-1] "$typed" 2>/dev/null)
        switch $offer
            case '@files *'
                __fish_complete_suffix .(string replace '@files ' '' -- $offer)
            case '@run*'
                # asked once for a command line, as it asks a motor
                set -l key "$program $offer"
                if test "$key" != "$__motor_util_run_key"
                    set -l args (string split \t -- $offer)[2..-1]
                    set -g __motor_util_run_output ($program $args 2>/dev/null | string split -n ' ')
                    test -n "$__motor_util_run_output"; and set -g __motor_util_run_key $key
                end
                string join \n -- $__motor_util_run_output
            case '*'
                printf '%s\n' $offer
        end
    end
end

function __motor_util_new_line --on-event fish_prompt
    set -e __motor_util_run_key
end

complete -c motor_util -f -a '(__motor_util_complete)'
