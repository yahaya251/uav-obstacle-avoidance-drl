#!/usr/bin/env bash
bash "$HOME/uav-nav-runtime/flight-current/Desktop/session.sh" "$@"
rc=$?
if ((rc));then echo "Step stopped (exit $rc). See the displayed log folder.";fi
if [[ -t 0 ]];then read -rp "Press Enter to close this terminal. All viewers stay open. ";fi
exit "$rc"
