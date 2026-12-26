#!/bin/bash
# delayed.sh <seconds> <command...>: launch-prefix that starts a node later
sleep "$1"
shift
exec "$@"
