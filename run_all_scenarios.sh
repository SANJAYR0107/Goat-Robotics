#!/bin/bash

# ROS 2 Humble Butler Robot - Master Scenario Runner

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_BIN="${ROS2_BIN:-ros2}"
DRY_RUN=0
ARG_CHOICE=""
EXPLICIT_SCENARIO=""

usage() {
    cat <<'EOF'
Usage: ./run_all_scenarios.sh [--dry-run] [--scenario <id> | <menu_choice>]

Options:
  --dry-run         Print scenario details and exact command without executing.
  --scenario <id>   Select internal test ID (1, 2a, 2b, 3a, 3b, 4a, 4b, 5, 6, 7).
  -h, --help        Show this help message.

Menu Choices (mapped to the 7 original assessment scenarios):
  1..10             Run menu entry 1..10 (use --scenario 5/6/7 to select assessment IDs 5..7 directly).
  11                Execute all 10 internal test executions sequentially (covering Assessment 1..7).
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --scenario)
            if [[ $# -lt 2 ]]; then
                echo "ERROR: --scenario requires an argument." >&2
                exit 2
            fi
            EXPLICIT_SCENARIO="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            ARG_CHOICE="$1"
            shift
            ;;
    esac
done

if [[ "$DRY_RUN" -eq 0 ]]; then
    set +u
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash || exit 1
    cd "$SCRIPT_DIR" || exit 1
    # shellcheck source=/dev/null
    source install/setup.bash || exit 1
    set -u
fi

format_cmd() {
    local out=""
    local token
    for token in "$@"; do
        out+="$(printf '%q ' "$token")"
    done
    printf '%s' "${out% }"
}

print_menu() {
    echo "=========================================="
    echo " RESTAURANT BUTLER ROBOT - 7 ASSESSMENT SCENARIOS"
    echo " (10 internal test executions: 2=2a+2b, 3=3a/3b, 4=4a+4b)"
    echo "=========================================="
    echo " [1] Assessment 1    (internal ID: 1 ) - Automatic single-table delivery (table_1)"
    echo " [2] Assessment 2    (internal ID: 2a) - Confirmation timeout at kitchen"
    echo " [3] Assessment 2    (internal ID: 2b) - Confirmation timeout at table_1 (auto pickup)"
    echo " [4] Assessment 3a   (internal ID: 3a) - Kitchen timeout after reaching kitchen"
    echo " [5] Assessment 3b   (internal ID: 3b) - Table 2 timeout after manual kitchen confirm"
    echo " [6] Assessment 4    (internal ID: 4a) - Cancel while going to table_1"
    echo " [7] Assessment 4    (internal ID: 4b) - Cancel while going to kitchen"
    echo " [8] Assessment 5    (internal ID: 5 ) - Multiple automatic deliveries (table_1..3)"
    echo " [9] Assessment 6    (internal ID: 6 ) - Table 1 timeout; deliver Table 2 and Table 3"
    echo "[10] Assessment 7    (internal ID: 7 ) - Cancel Table 2; deliver Table 1 and Table 3"
    echo "[11] Execute ALL 10 internal test executions sequentially"
    echo " [0] Exit"
    echo "=========================================="
}

resolve_scenario_key() {
    if [[ -n "$EXPLICIT_SCENARIO" ]]; then
        case "$EXPLICIT_SCENARIO" in
            1) echo "1" ;;
            2a) echo "2" ;;
            2b) echo "3" ;;
            3a) echo "4" ;;
            3b) echo "5" ;;
            4a) echo "6" ;;
            4b) echo "7" ;;
            5) echo "8" ;;
            6) echo "9" ;;
            7) echo "10" ;;
            *) return 1 ;;
        esac
        return 0
    fi
    echo "$1"
}

build_scenario_cmd() {
    local key
    key="$(resolve_scenario_key "$1")" || return 1
    case "$key" in
        1|1_cmd)
            SCENARIO_ID="1"
            SCENARIO_TITLE="Scenario 1 — Automatic Delivery (table_1)"
            SCENARIO_POLICY="auto (no manual confirmations needed)"
            SCENARIO_ACTION="None — automatic pickup at kitchen and automatic delivery at table_1."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_1 -> home | Final: COMPLETED (7), success=True, delivered=['table_1']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 1 --tables table_1 --confirm-mode auto --wait-ready 10.0)
            ;;
        2|2a)
            SCENARIO_ID="2a"
            SCENARIO_TITLE="Assessment Scenario 2 [Internal 2a] — General Timeout (Kitchen)"
            SCENARIO_POLICY="manual (kitchen wait timeout=8.0s)"
            SCENARIO_ACTION="Do NOT run butler_confirm at kitchen; wait 8.0s for timeout."
            SCENARIO_EXPECTED="Route: home -> kitchen -> home | Final: FAILED (9), success=False, delivered=[], timed_out=[]"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 2a --tables table_1 --confirm-mode manual --timeout 8.0 --wait-ready 10.0)
            ;;
        3|2b)
            SCENARIO_ID="2b"
            SCENARIO_TITLE="Assessment Scenario 2 [Internal 2b] — General Timeout (Table)"
            SCENARIO_POLICY="table_only (auto kitchen pickup, table wait timeout=8.0s)"
            SCENARIO_ACTION="Do NOT run butler_confirm at table_1; wait 8.0s for timeout."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_1 -> kitchen -> home | Final: FAILED (9), success=False, timed_out=['table_1']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 2b --tables table_1 --confirm-mode table_only --timeout 8.0 --wait-ready 10.0)
            ;;
        4|3a)
            SCENARIO_ID="3a"
            SCENARIO_TITLE="Assessment Scenario 3a [Internal 3a] — Kitchen Timeout After Reaching Kitchen"
            SCENARIO_POLICY="manual (kitchen wait timeout=8.0s)"
            SCENARIO_ACTION="Do NOT run butler_confirm at kitchen; robot skips table_1."
            SCENARIO_EXPECTED="Route: home -> kitchen -> home | Final: FAILED (9), success=False, delivered=[], timed_out=[]"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 3a --tables table_1 --confirm-mode manual --timeout 8.0 --wait-ready 10.0)
            ;;
        5|3b)
            SCENARIO_ID="3b"
            SCENARIO_TITLE="Assessment Scenario 3b [Internal 3b] — Table 2 Timeout After Receiving Food"
            SCENARIO_POLICY="manual (kitchen confirm required, table_2 timeout=15.0s)"
            SCENARIO_ACTION="Run 'ros2 run butler_tools butler_confirm --location kitchen' at kitchen; omit confirm at table_2."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_2 -> kitchen -> home | Final: FAILED (9), success=False, timed_out=['table_2']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 3b --tables table_2 --confirm-mode manual --timeout 15.0 --wait-ready 10.0)
            ;;
        6|4a)
            SCENARIO_ID="4a"
            SCENARIO_TITLE="Assessment Scenario 4 [Internal 4a] — Cancellation While Going to Table"
            SCENARIO_POLICY="table_only (auto kitchen pickup, cancel en route to table_1)"
            SCENARIO_ACTION="Wait until robot leaves kitchen toward table_1, then run 'ros2 run butler_tools butler_cancel --all'."
            SCENARIO_EXPECTED="Route: home -> kitchen -> (cancel) -> kitchen -> home | Final: CANCELLED (8), success=False, cancelled=['table_1']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 4a --tables table_1 --confirm-mode table_only --timeout 20.0 --wait-ready 10.0)
            ;;
        7|4b)
            SCENARIO_ID="4b"
            SCENARIO_TITLE="Assessment Scenario 4 [Internal 4b] — Cancellation While Going to Kitchen"
            SCENARIO_POLICY="manual (cancel en route to kitchen before pickup)"
            SCENARIO_ACTION="While robot heads toward kitchen, run 'ros2 run butler_tools butler_cancel --all'."
            SCENARIO_EXPECTED="Route: home -> (cancel) -> home | Final: CANCELLED (8), success=False, cancelled=['table_1']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 4b --tables table_1 --confirm-mode manual --timeout 20.0 --wait-ready 10.0)
            ;;
        8|s5)
            SCENARIO_ID="5"
            SCENARIO_TITLE="Scenario 5 — Multiple Automatic Deliveries (table_1, table_2, table_3)"
            SCENARIO_POLICY="auto (auto pickup and delivery at all 3 tables)"
            SCENARIO_ACTION="None — observe robot visit kitchen -> table_1 -> table_2 -> table_3 -> home directly."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_1 -> table_2 -> table_3 -> home | Final: COMPLETED (7), success=True, delivered=['table_1', 'table_2', 'table_3']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 5 --tables table_1 table_2 table_3 --confirm-mode auto --wait-ready 10.0)
            ;;
        9|s6)
            SCENARIO_ID="6"
            SCENARIO_TITLE="Scenario 6 — Table 1 Timeout in Multi-Table Order"
            SCENARIO_POLICY="table_only (auto pickup, table timeout=15.0s)"
            SCENARIO_ACTION="Omit confirm at table_1; confirm table_2 and table_3 using 'ros2 run butler_tools butler_confirm --location <table_i>'."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_1 -> table_2 -> table_3 -> kitchen -> home | Final: COMPLETED (7), delivered=['table_2', 'table_3'], timed_out=['table_1']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 6 --tables table_1 table_2 table_3 --confirm-mode table_only --timeout 15.0 --wait-ready 10.0)
            ;;
        10|s7)
            SCENARIO_ID="7"
            SCENARIO_TITLE="Scenario 7 — Specific Table Cancellation (table_2)"
            SCENARIO_POLICY="table_only (auto pickup, table timeout=15.0s)"
            SCENARIO_ACTION="Cancel table_2 ('ros2 run butler_tools butler_cancel --tables table_2') before arrival; confirm table_1 and table_3."
            SCENARIO_EXPECTED="Route: home -> kitchen -> table_1 -> table_3 -> kitchen -> home | Final: COMPLETED (7), delivered=['table_1', 'table_3'], cancelled=['table_2']"
            SCENARIO_CMD=("$ROS2_BIN" run butler_tools butler_order --scenario 7 --tables table_1 table_2 table_3 --confirm-mode table_only --timeout 15.0 --wait-ready 10.0)
            ;;
        *)
            return 1
            ;;
    esac
    return 0
}

run_scenario() {
    build_scenario_cmd "$1" || return 1
    local formatted_cmd
    formatted_cmd="$(format_cmd "${SCENARIO_CMD[@]}")"
    echo ""
    echo "------------------------------------------"
    echo "$SCENARIO_TITLE"
    echo "Scenario ID    : $SCENARIO_ID"
    echo "Confirm Policy : $SCENARIO_POLICY"
    echo "Operator Action: $SCENARIO_ACTION"
    echo "Expected Result: $SCENARIO_EXPECTED"
    echo "Command        : $formatted_cmd"
    echo "------------------------------------------"
    if [[ "$DRY_RUN" -eq 1 ]]; then
        return 0
    fi
    "${SCENARIO_CMD[@]}"
}

if [[ -n "$EXPLICIT_SCENARIO" ]]; then
    if run_scenario "$EXPLICIT_SCENARIO"; then
        exit $?
    fi
    echo "Invalid scenario ID: $EXPLICIT_SCENARIO" >&2
    exit 2
fi

if [[ -n "$ARG_CHOICE" ]]; then
    choice="$ARG_CHOICE"
else
    print_menu
    read -r -p "Select scenario: " choice
fi

if [[ "$choice" == "0" ]]; then
    exit 0
elif [[ "$choice" == "11" ]]; then
    for scenario in {1..10}; do
        echo ""
        echo "========== EXECUTING TEST $scenario =========="
        run_scenario "$scenario"
        if [[ "$DRY_RUN" -eq 0 ]]; then
            read -r -p "Press Enter after robot returns IDLE at home to continue..."
        fi
    done
elif run_scenario "$choice"; then
    exit $?
else
    echo "Invalid selection: $choice" >&2
    exit 2
fi
