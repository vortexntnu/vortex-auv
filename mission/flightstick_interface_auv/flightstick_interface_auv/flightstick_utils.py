from vortex_msgs.msg import OperationMode

modes = {
    OperationMode.AUTONOMOUS: "Autonomous",
    OperationMode.MANUAL: "Manual",
    OperationMode.REFERENCE: "Reference",
}


class LogitechExtreme3DPro:
    joystick_buttons_map = [
        "trigger",
        "thumb",
        "button_3",
        "button_4",
        "button_5",
        "button_6",
        "button_7",
        "button_8",
        "button_9",
        "button_10",
        "button_11",
        "button_12",
    ]

    joystick_axes_map = [
        "horizontal_axis_stick",
        "vertical_axis_stick",
        "twist_axis_stick",
        "throttle_lever",
        "hat_horizontal",
        "hat_vertical",
    ]

    num_axes = 6
    num_buttons = 12
