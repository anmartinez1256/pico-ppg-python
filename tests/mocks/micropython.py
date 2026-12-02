_intr_char = 3                  # Ctrl-C raises KeyboardInterrupt (tests/fw_host.py reads this)


def const(x):
    return x


def kbd_intr(c):
    global _intr_char
    _intr_char = c
