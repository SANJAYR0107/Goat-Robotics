
#!/bin/bash

# ROS 2 Humble Butler Robot - Master Scenario Runner

source /opt/ros/humble/setup.bash

cd ~/ros2_ws || exit 1
source install/setup.bash

echo "=========================================="
echo " RESTAURANT BUTLER ROBOT - MASTER TEST"
echo "=========================================="

echo "1. Scenario 1 - Single successful delivery"
echo "2. Scenario 2(a) - Kitchen confirmation timeout"
echo "3. Scenario 2(b) - Table confirmation timeout"
echo "4. Scenario 3(a) - Kitchen timeout"
echo "5. Scenario 3(b) - Table 2 timeout"
echo "6. Scenario 4(a) - Cancel while travelling to table"
echo "7. Scenario 4(b) - Cancel while travelling to kitchen"
echo "8. Scenario 5 - Multiple successful deliveries"
echo "9. Scenario 6 - Table 1 timeout, deliver Tables 2 and 3"
echo "10. Scenario 7 - Cancel Table 2"
echo "11. Execute ALL scenarios"
echo "0. Exit"

echo "=========================================="

read -p "Select scenario: " choice

run_scenario() {
    case "$1" in

    1)
        ros2 run butler_tools butler_order --tables table_1
        ;;

    2|4)
        ros2 run butler_tools butler_order --tables table_1 --timeout 3
        ;;

    3|5)
        ros2 run butler_tools butler_order --tables table_1 --timeout 3
        ;;

    6)
        ros2 run butler_tools butler_order --tables table_1
        ;;

    7)
        ros2 run butler_tools butler_order --tables table_1
        ;;

    8)
        ros2 run butler_tools butler_order --tables table_1 table_2 table_3
        ;;

    9)
        ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --timeout 3
        ;;

    10)
        ros2 run butler_tools butler_order --tables table_1 table_2 table_3
        ;;

    esac
}

if [[ "$choice" == "0" ]]; then
    exit 0
elif [[ "$choice" == "11" ]]; then
    for scenario in {1..10}; do
        echo ""
        echo "========== EXECUTING TEST $scenario =========="
        run_scenario "$scenario"
        read -p "Press Enter after resetting/finishing this test..."
    done
elif [[ "$choice" =~ ^([1-9]|10)$ ]]; then
    run_scenario "$choice"
else
    echo "Invalid selection"
fi
