# pi-daemon/network/router.py

def route_command(command_msg: dict, cmd_listener, session_manager, servo_controller, controller, playback_engine):
    """
    Parses incoming network commands and executes the corresponding hardware actions.
    """

    client_id = command_msg.get("client_id")

    # 2. The Gatekeeper: Reject the command if another client owns the lock
    if not session_manager.check_access(client_id):
        cmd_listener.send_reply("error", "Robot is currently locked by another client.")
        return

    # 3. If access is granted, route the command normally
    command = command_msg.get("command")

    try:
        match command:
            case "go_to":
                yaw=command_msg.get("yaw", 0.0),
                pitch=command_msg.get("pitch", 0.0),
                roll=command_msg.get("roll", 0.0),
                t_total = command_msg.get("total_time_ms", 1000)
                t_accel = command_msg.get("accel_time_ms", 200)
                
                if not (yaw or pitch or roll):
                    cmd_listener.send_reply("error", "No positions provided")
                else:
                    targets = servo_controller.go_to(yaw, pitch, roll, t_total, t_accel)
                    cmd_listener.send_reply("ok", f"Head moving to {targets} ticks")
            
            case "go_to_ruckig":
                controller.set_target(
                    yaw=command_msg.get("yaw", 0.0),
                    pitch=command_msg.get("pitch", 0.0),
                    roll=command_msg.get("roll", 0.0),
                    v_max=command_msg.get("v_max", 100.0),
                    a_max=command_msg.get("a_max", 400.0),
                    j_max=command_msg.get("j_max", 400.0),
                    duration=command_msg.get("duration")
                )
                cmd_listener.send_reply("ok", "Trajectory Updated")

            case "center_head":
                t_total = command_msg.get("total_time_ms", 2000)
                servo_controller.go_to({"1": 180, "2": 180, "3": 180}, "deg", t_total, int(t_total/3))
                cmd_listener.send_reply("ok", "Centering head.")

            case "is_moving":
                # Fetch the current state from the thread-safe dictionary
                state: dict = controller.get_telemetry()
                is_moving = state.get("is_moving", False)
                
                # Send the boolean back to the Mac
                cmd_listener.send_reply("ok", is_moving)

            case "upload_and_play":
                frames = command_msg.get("frames", [])
                
                if not frames:
                    cmd_listener.send_reply("error", "No frames received")
                    return

                # Pass the data to the engine
                playback_engine.play(frames)
                
                # Instantly acknowledge receipt over the network
                cmd_listener.send_reply("ok", f"Received {len(frames)} frames. Playing locally.")

            case "stop_animation":
                # Safely trigger the engine's halt method
                playback_engine.stop()
                cmd_listener.send_reply("ok", "Playback stopped.")
            
            case "release_lock":
                session_manager.release(client_id)
                cmd_listener.send_reply("ok", "Lock released.")

            case _:
                cmd_type = command_msg.get("command", "None")
                cmd_listener.send_reply("error", f"Unknown command: {cmd_type}")

    except Exception as e:
        cmd_listener.send_reply("error", str(e))