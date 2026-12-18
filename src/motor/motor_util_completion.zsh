#compdef motor_util
# motor_util itself says what fits, as in motor_util_completion.bash

local program=${words[1]/#\~/$HOME} offer key ret=1
local -a offers words_out args
offers=("${(@f)$($program --complete "${(@)words[2,CURRENT-1]}" "$PREFIX" 2> /dev/null)}")
for offer in $offers; do
    case $offer in
        "@files "*) _files -g "*.${offer#@files }" && ret=0 ;;
        @run$'\t'*)
            # asked once for a command line (HISTCMD), as it asks a motor
            key="$HISTCMD $program $offer"
            if [[ $key != $_motor_util_run_key ]]; then
                args=("${(@ps:\t:)${offer#@run$'\t'}}")
                typeset -g _motor_util_run_output=$($program $args 2> /dev/null)
                [[ -n $_motor_util_run_output ]] && typeset -g _motor_util_run_key=$key
            fi
            words_out+=(${=_motor_util_run_output}) ;;
        *) words_out+=($offer) ;;
    esac
done
# can0: and eth0- go on
compadd -S '' -- ${(M)words_out:#*[-:]} && ret=0
compadd -- ${words_out:#*[-:]} && ret=0
return ret
