from machine import Pin
import utime


# SC12A BCD0~BCD3 对应 GPIO
BCD0_GPIO = 29
BCD1_GPIO = 12
BCD2_GPIO = 15
BCD3_GPIO = 16


# cin0..cin9 -> key6,key1,key2,key3,key7,key8,key9,key10,key5,key4
CIN_TO_KEY = (6, 1, 2, 3, 7, 8, 9, 10, 5, 4)

KEY_COUNT = 10
DEBOUNCE_MS = 30
SCAN_MS = 10


def make_input_pin(gpio_no):
    try:
        pin_id = getattr(Pin, "GPIO{}".format(gpio_no))
    except Exception:
        pin_id = gpio_no
    return Pin(pin_id, Pin.IN, Pin.PULL_PU)


def read_bcd(pins):
    p0, p1, p2, p3 = pins
    return (p0.read() << 0) | (p1.read() << 1) | (p2.read() << 2) | (p3.read() << 3)


def decode_cin(bcd):
    if bcd == 0x0F:
        return -1
    if 0 <= bcd < KEY_COUNT:
        return bcd
    return -1


def cin_to_key(cin):
    if cin == -1:
        return -1
    return CIN_TO_KEY[cin]


if __name__ == "__main__":
    pins = (
        make_input_pin(BCD0_GPIO),
        make_input_pin(BCD1_GPIO),
        make_input_pin(BCD2_GPIO),
        make_input_pin(BCD3_GPIO),
    )

    print("SC12A 测试：按下会打印按键号")

    last_key = -1
    while True:
        cin = decode_cin(read_bcd(pins))
        key = cin_to_key(cin)

        # 只在“新按下”时打印，避免长按重复刷屏
        if key != -1 and last_key == -1:
            utime.sleep_ms(DEBOUNCE_MS)
            cin2 = decode_cin(read_bcd(pins))
            key2 = cin_to_key(cin2)
            if key2 == key:
                print("按键 {}".format(key))

        last_key = key
        utime.sleep_ms(SCAN_MS)
