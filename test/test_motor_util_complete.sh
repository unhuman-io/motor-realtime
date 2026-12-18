#!/bin/bash
# usage: test_motor_util_complete.sh MOTOR_UTIL
# What motor_util --complete offers for tab completion, without a motor.
motor_util=$1
failed=0
check() { # EXPECTED WORD(S): the offers for the line WORD(S), joined with spaces
    local expected=$1
    shift
    local offers
    offers=$("$motor_util" "$@" | tr '\n\t' ' ,')
    if [[ $offers != "$expected" ]]; then
        echo "motor_util $*: \"$offers\", expected \"$expected\""
        failed=1
    fi
}
json=$(mktemp --suffix .json)
echo '{"my_motor": "02:00:00:00:00:01", "other": "02:00:00:00:00:02"}' > "$json"

check "motor_torque " --complete set --mode mo
check "--iq --id " --complete set current --i
check "" --complete set --position ""
check "read " --complete set current --iq 1 re
check "tuning trajectory time_sync " --complete set --mode torque t
check "sine square triangle chirp random " --complete trajectory --wave ""
check "@files json " --complete -j ""
check "my_motor " --complete --json-mac-file "$json" -e my
check "other " --complete -j "$json" --ips my_motor o
check "@run,--names,a,b,--allow-simulated,--no-list,--list-api " --complete -n a b --allow-simulated --set-api ""
check "@run,--names,a,--check-messages-version,none,--no-list,--list-api " --complete -n a -c none --set-api=x y zz
check "major minor " --complete-value -c m
check "" --complete-value nosuch ""

rm "$json"
exit $failed
