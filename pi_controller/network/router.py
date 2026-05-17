# pi-daemon/network/router.py

def route_command(command_msg: dict, head, cmd_listener, controller):
    """
    Parses incoming network commands and executes the corresponding hardware actions.
    """
    try:
        match command_msg.get("command"):
            case "move_abs":
                dxl_id = command_msg.get("id", 1)
                value = command_msg.get("value", 180)
                unit = command_msg.get("unit", "deg")
                t_total = command_msg.get("total_time_ms", 1000)
                t_accel = command_msg.get("accel_time_ms", 200)
                
                target = head.move_absolute(dxl_id, value, unit, t_total, t_accel)
                cmd_listener.send_reply("ok", f"Moving ID {dxl_id} to {target} ticks")

            case "move_rel":
                dxl_id = command_msg.get("id", 1)
                delta = command_msg.get("delta", 0)
                unit = command_msg.get("unit", "deg")
                t_total = command_msg.get("total_time_ms", 500)
                t_accel = command_msg.get("accel_time_ms", 100)
                
                target = head.move_relative(dxl_id, delta, unit, t_total, t_accel)
                cmd_listener.send_reply("ok", f"Moved ID {dxl_id} to new position {target} ticks")

            case "go_to":
                positions = command_msg.get("positions", {})
                unit = command_msg.get("unit", "deg")
                t_total = command_msg.get("total_time_ms", 1000)
                t_accel = command_msg.get("accel_time_ms", 200)
                
                if not positions:
                    cmd_listener.send_reply("error", "No positions provided")
                else:
                    targets = head.go_to(positions, unit, t_total, t_accel)
                    cmd_listener.send_reply("ok", f"Head moving to {targets} ticks")
            
            case "go_to_ruckig":
                controller.set_target(
                    yaw=command_msg.get("yaw", 0.0),
                    pitch=command_msg.get("pitch", 0.0),
                    roll=command_msg.get("roll", 0.0),
                    v=command_msg.get("v_max", 1000.0),
                    a=command_msg.get("a_max", 2000.0),
                    j=command_msg.get("j_max", 10000.0)
                )
                cmd_listener.send_reply("ok", "Trajectory Updated")

            case "center_head":
                t_total = command_msg.get("total_time_ms", 2000)
                head.go_to({"1": 180, "2": 180, "3": 180}, "deg", t_total, int(t_total/3))
                cmd_listener.send_reply("ok", "Centering head.")

            case _:
                cmd_type = command_msg.get("command", "None")
                cmd_listener.send_reply("error", f"Unknown command: {cmd_type}")

    except Exception as e:
        cmd_listener.send_reply("error", str(e))