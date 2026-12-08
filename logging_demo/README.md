## **What Is This?**

This demo shows how to use the ROS 2 logging macros in C++ and how to change a logger's severity level while a node is running.

It contains two components, which can also be run together with the `logging_demo_main` executable:

- **`logging_demo::LoggerUsage`** creates the `logger_usage_demo` node. Every 500 ms it publishes a counter on the `logging_demo_count` topic and logs messages with different macros:
  - `RCLCPP_INFO_ONCE`: logged only the first time it is reached.
  - `RCLCPP_INFO`: logged every time.
  - `RCLCPP_DEBUG_FUNCTION` and `RCLCPP_DEBUG_EXPRESSION`: logged only when the function or expression is true. These are evaluated only when DEBUG severity is enabled, which is useful when building the debug output is expensive.
  - `RCLCPP_WARN`: logged when the counter is reset to 0 after reaching 15.

  After about 5.5 seconds, the node sets its own severity level to DEBUG, so the DEBUG messages start to appear.
- **`logging_demo::LoggerConfig`** creates the `logger_config` node, which offers a `config_logger` service (type `logging_demo/srv/ConfigLogger`). It sets the severity level of any logger by name.

## **Build**

```bash
colcon build --packages-up-to logging_demo
```

## **Run**

### **1 - Run the demo**

```bash
# Open new terminal
source install/setup.bash
ros2 run logging_demo logging_demo_main
```

You should see INFO messages such as `Publishing: 'Current count: 0'`, followed a few seconds later by `Setting severity threshold to DEBUG` and then DEBUG messages such as `Count is even (expression evaluated to true)`.

Once DEBUG is enabled, you will also see the error `Modulo divisor cannot be 0` each time the counter is 0. This is expected: the function evaluated by `RCLCPP_DEBUG_FUNCTION` checks whether the counter divides 12, and it logs this error instead of dividing by 0.

### **2 - Change the severity level at runtime**

The demo sets `logger_usage_demo` to DEBUG about 5.5 seconds after it starts, which overrides any level set before then. Wait until you see `Setting severity threshold to DEBUG`, then call the `config_logger` service from another terminal. For example, to show only WARN and more severe messages from `logger_usage_demo`:

```bash
# Open new terminal
source install/setup.bash
ros2 service call /config_logger logging_demo/srv/ConfigLogger "{logger_name: 'logger_usage_demo', level: WARN}"
```

Valid levels are `DEBUG`, `INFO`, `WARN`, `ERROR` and `FATAL`. The response's `success` field is `false` if the level is not valid or could not be set.

### **3 - Set the severity level from the command line**

You can also set a logger's level when starting the demo:

```bash
source install/setup.bash
ros2 run logging_demo logging_demo_main --ros-args --log-level logger_usage_demo:=warn
```

The level set this way only lasts until the demo switches `logger_usage_demo` to DEBUG after about 5.5 seconds.

## **More Information**

See the [Logging and logger configuration](https://docs.ros.org/en/rolling/Developer-Tools/Introspection-and-analysis/Logging-and-logger-configuration.html) tutorial for more details, including how to change the console output format.
