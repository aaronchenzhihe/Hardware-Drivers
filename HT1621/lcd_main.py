import utime
from usr.ht1621_lcd import DualHT1621LCD

# 按原理图网名：TM1621B_CS0/TM1621B_CS1/TM1621B_WR/TM1621B_DATA。
# 若实板修订导致管脚变更，只需改这四个常量。
LCD_CS0_GPIO = 28
LCD_CS1_GPIO = 11
LCD_WR_GPIO = 13
LCD_DATA_GPIO = 34

SCENE_HOLD_MS = 5000
STEP_HOLD_MS = 350

57,59,62,63,

def _all_segment_test(lcd):
    # 全亮用于快速确认 LCD 玻璃、排线和两颗 TM1621B 通道都正常。
    lcd.clear(fill=0xFF, update=True)
    utime.sleep_ms(SCENE_HOLD_MS)
    lcd.clear(update=True)


def _pulse(lcd, on_action, off_action=None, chip_index=0, hold_ms=STEP_HOLD_MS):
    lcd.clear(fill=0x00, update=False)
    on_action(chip_index)
    lcd.write_all()
    utime.sleep_ms(hold_ms)

    if off_action is not None:
        off_action(chip_index)
    else:
        lcd.clear(fill=0x00, update=False)
    lcd.write_all()
    utime.sleep_ms(max(80, hold_ms // 2))


def _scan_icons_and_labels(lcd, chip_index=0, hold_ms=STEP_HOLD_MS):
    items = (
        ("报警E", lambda idx: lcd.set_alarm_icon(True, chip_index=idx)),
        ("故障暂停文案", lambda idx: lcd.set_fault_pause_text(True, chip_index=idx)),
        ("扫码刷卡文案", lambda idx: lcd.set_charge_prompt_text(True, chip_index=idx)),
        ("蓝牙", lambda idx: lcd.set_bluetooth_icon(True, chip_index=idx)),
        ("4G", lambda idx: lcd.set_4g_icon(True, chip_index=idx)),
        ("设置", lambda idx: lcd.set_settings_icon(True, chip_index=idx)),
        ("空闲", lambda idx: lcd.set_idle_icon(True, chip_index=idx)),
        ("电池", lambda idx: lcd.set_battery_icon_simple(True, chip_index=idx)),
        ("电量", lambda idx: lcd.set_label_energy(True, chip_index=idx)),
        ("金额", lambda idx: lcd.set_label_amount(True, chip_index=idx)),
        ("功率", lambda idx: lcd.set_label_power(True, chip_index=idx)),
        ("充电时长", lambda idx: lcd.set_label_charge_time(True, chip_index=idx)),
        ("单位瓦", lambda idx: lcd.set_unit_watt(True, chip_index=idx)),
        ("单位度", lambda idx: lcd.set_unit_kwh(True, chip_index=idx)),
        ("单位元", lambda idx: lcd.set_unit_yuan(True, chip_index=idx)),
        ("冒号", lambda idx: lcd.set_time_colon(True, chip_index=idx)),
    )

    for name, on_action in items:
        print("[scan] chip{} {}".format(chip_index, name))
        _pulse(lcd, on_action, chip_index=chip_index, hold_ms=hold_ms)


def _scan_signal_bars(lcd, chip_index=0, hold_ms=STEP_HOLD_MS):
    for level in (1, 2, 3):
        print("[scan] chip{} wifi level {}".format(chip_index, level))
        _pulse(
            lcd,
            lambda idx, lv=level: lcd.set_wifi_signal_bars(lv, chip_index=idx),
            chip_index=chip_index,
            hold_ms=hold_ms,
        )

    for level in (1, 2, 3, 4, 5):
        print("[scan] chip{} net level {}".format(chip_index, level))
        _pulse(
            lcd,
            lambda idx, lv=level: lcd.set_network_signal_bars(lv, chip_index=idx),
            chip_index=chip_index,
            hold_ms=hold_ms,
        )


def _scan_main_digits(lcd, chip_index=0, hold_ms=STEP_HOLD_MS):
    seg_bits = (0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80)
    for digit in (0, 1, 2, 3):
        for seg in seg_bits:
            print("[scan] chip{} digit{} seg 0x{:02X}".format(chip_index, digit + 1, seg))
            _pulse(
                lcd,
                lambda idx, d=digit, s=seg: lcd.set_digit_raw(d, s, chip_index=idx),
                chip_index=chip_index,
                hold_ms=hold_ms,
            )

    for value in ("0000", "1111", "1234", "5678", "8888"):
        print("[scan] chip{} number {}".format(chip_index, value))
        _pulse(
            lcd,
            lambda idx, text=value: lcd.show_number_4digit(text, chip_index=idx, update=False),
            chip_index=chip_index,
            hold_ms=hold_ms,
        )


def run_component_scan(chip_index=0, hold_ms=STEP_HOLD_MS, include_all_on=True, loop=False):
    """逐个部件亮灭测试。"""
    lcd = DualHT1621LCD(LCD_CS0_GPIO, LCD_CS1_GPIO, LCD_WR_GPIO, LCD_DATA_GPIO)
    lcd.init()

    while True:
        if include_all_on:
            _all_segment_test(lcd)

        _scan_icons_and_labels(lcd, chip_index=chip_index, hold_ms=hold_ms)
        _scan_signal_bars(lcd, chip_index=chip_index, hold_ms=hold_ms)
        _scan_main_digits(lcd, chip_index=chip_index, hold_ms=hold_ms)

        lcd.clear(update=True)
        if not loop:
            break

    return lcd


def run_bottom_bar_diagnose(hold_ms=500):
    """底部栏专项诊断：先分芯片全亮，再仅扫描 chip1。"""
    lcd = DualHT1621LCD(LCD_CS0_GPIO, LCD_CS1_GPIO, LCD_WR_GPIO, LCD_DATA_GPIO)
    lcd.init()

    print("[diag] step1: chip0 all on, chip1 all off")
    lcd.chip0.clear(fill=0xFF, update=False)
    lcd.chip1.clear(fill=0x00, update=False)
    lcd.write_all()
    utime.sleep_ms(max(300, hold_ms * 2))

    print("[diag] step2: chip0 all off, chip1 all on")
    lcd.chip0.clear(fill=0x00, update=False)
    lcd.chip1.clear(fill=0xFF, update=False)
    lcd.write_all()
    utime.sleep_ms(max(300, hold_ms * 2))

    print("[diag] step3: scan chip1 only (byte0..15 bit0..7)")
    for byte_index in range(16):
        for bit_index in range(8):
            lcd.chip0.clear(fill=0x00, update=False)
            lcd.chip1.clear(fill=0x00, update=False)
            lcd.set_ram_bit(1, byte_index, bit_index, on=True)
            lcd.write_all()
            print("[diag] chip1 byte{:02d} bit{} mask=0x{:02X}".format(byte_index, bit_index, 1 << bit_index))
            utime.sleep_ms(max(30, hold_ms))

    lcd.clear(update=True)
    print("[diag] done")
    return lcd


def run_mapping_showcase(loop=False, hold_ms=2000):
    """按最新映射表显示主区+底部栏，便于快速验收。"""
    lcd = DualHT1621LCD(LCD_CS0_GPIO, LCD_CS1_GPIO, LCD_WR_GPIO, LCD_DATA_GPIO)
    lcd.init()

    while True:
        lcd.clear(fill=0x00, update=False)

        # chip0 主区
        lcd.set_charge_prompt_text(True, chip_index=0)
        lcd.set_fault_pause_text(True, chip_index=0)
        lcd.set_4g_icon(True, chip_index=0)
        lcd.set_wifi_signal_bars(3, chip_index=0)
        lcd.set_network_signal_bars(5, chip_index=0)
        lcd.set_settings_icon(True, chip_index=0)
        lcd.set_bluetooth_icon(True, chip_index=0)
        lcd.set_label_energy(True, chip_index=0)
        lcd.set_label_amount(True, chip_index=0)
        lcd.set_label_power(True, chip_index=0)
        lcd.set_label_charge_time(True, chip_index=0)
        lcd.set_unit_watt(True, chip_index=0)
        lcd.set_unit_kwh(True, chip_index=0)
        lcd.set_unit_yuan(True, chip_index=0)
        lcd.show_number_4digit("8888", chip_index=0, update=False)

        # chip1 底部栏
        lcd.show_chip1_bottom_panel(
            temperature="28",
            voltage="220",
            current="058",
            socket_no="08",
            temp_minus=False,
            charging=True,
        )

        lcd.write_all()
        print("[showcase] chip0+chip1 mapping frame displayed")
        utime.sleep_ms(max(300, hold_ms))

        if not loop:
            break

    return lcd





if __name__ == "__main__":
    run_mapping_showcase(loop=False, hold_ms=2500)