from helm_pi.motor import ArduinoMotorDriver, encode_motor_cmd, format_motor_log_entry, parse_uno_status, xor_checksum


def test_encode_motor_cmd_checksum_and_clamp():
    raw, lp, rp = encode_motor_cmd(0.5, -1.5)
    assert lp == 128
    assert rp == -255
    text = raw.decode("ascii").strip()
    prefix, crc = text.rsplit(" ", 1)
    assert prefix == "M 128 -255"
    assert crc == xor_checksum(prefix)


def test_parse_uno_status_valid_and_invalid():
    parsed = parse_uno_status("OK 128 -128 F R 0\n")
    assert parsed == {
        "left_pwm": 128,
        "right_pwm": -128,
        "dir_l": "F",
        "dir_r": "R",
        "estop": False,
    }
    estop = parse_uno_status("OK 0 0 S S 1")
    assert estop is not None and estop["estop"] is True
    assert parse_uno_status("ERR CRC") is None


def test_motor_log_records_changes_without_flooding():
    drv = ArduinoMotorDriver(port_spec="")
    drv._record_log("S", "OK 0 0 S S 0", force=True)
    drv._record_log("S", "OK 0 0 S S 0")
    drv._record_log("M 128 128 32", "OK 128 128 F F 0")
    logs = drv.recent_logs(10)
    assert len(logs) == 2
    assert logs[0]["tx"] == "S"
    assert logs[1]["rx"] == "OK 128 128 F F 0"


def test_format_motor_log_entry_human_readable():
    fwd = format_motor_log_entry({"t": "12:00:01", "tx": "M 128 128 4D", "rx": "OK 128 128 F F 0"})
    assert "Forward" in fwd and "L: 50% Fwd" in fwd and "R: 50% Fwd" in fwd
    left = format_motor_log_entry({"t": "12:00:02", "tx": "M -128 128 60", "rx": "OK -128 128 R F 0"})
    assert "Turn Left" in left and "L: 50% Rev" in left and "R: 50% Fwd" in left
    stop = format_motor_log_entry({"t": "12:00:03", "tx": "S", "rx": "OK 0 0 S S 0"})
    assert "Stopped" in stop and "L: 0%" in stop


