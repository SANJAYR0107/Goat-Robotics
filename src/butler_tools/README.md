# butler_tools

Operator CLI tools for the Restaurant Butler Robot.

## 1. Launch Full System
```bash
ros2 launch butler_bringup restaurant_butler.launch.py
```

## 2. Submit Orders
Single table:
```bash
ros2 run butler_tools butler_order --tables table_1
```

Multiple tables with custom 20 s confirmation timeout:
```bash
ros2 run butler_tools butler_order --tables table_1 table_2 table_3 --timeout 20.0
```

Submit asynchronously without blocking terminal:
```bash
ros2 run butler_tools butler_order --tables table_1 table_2 --no-wait
```

## 3. Confirm Kitchen Pickup & Table Delivery
Confirm kitchen pickup:
```bash
ros2 run butler_tools butler_confirm --location kitchen
```

Confirm delivery at Table 1:
```bash
ros2 run butler_tools butler_confirm --location table_1
```

Confirm whichever stop is currently waiting:
```bash
ros2 run butler_tools butler_confirm
```

## 4. Cancel Selected Tables or Full Order
Cancel only `table_2`:
```bash
ros2 run butler_tools butler_cancel --tables table_2
```

Cancel the entire active order:
```bash
ros2 run butler_tools butler_cancel --all
```

## 5. Check Current Order Status
One-shot status snapshot:
```bash
ros2 run butler_tools butler_status
```

Continuous status stream:
```bash
ros2 run butler_tools butler_status --watch
```

## Direct ROS 2 CLI Equivalents
```bash
ros2 action send_goal /butler/deliver_order butler_interfaces/action/DeliverOrder "{table_ids: ['table_1', 'table_2'], confirm_timeout_sec: 15.0}" --feedback
ros2 service call /butler/confirm butler_interfaces/srv/ConfirmStep "{location: 'kitchen', accept: true}"
ros2 service call /butler/cancel butler_interfaces/srv/CancelTables "{table_ids: ['table_2']}"
ros2 service call /butler/cancel butler_interfaces/srv/CancelTables "{table_ids: []}"
ros2 topic echo /butler/status
```
