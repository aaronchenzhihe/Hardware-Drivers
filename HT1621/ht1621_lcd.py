import utime
from machine import Pin




HT1621_DISPLAY_RAM_SIZE = 16

HT1621_CMD_SYS_DIS = 0x00
HT1621_CMD_SYS_EN = 0x02
HT1621_CMD_LCD_OFF = 0x04
HT1621_CMD_LCD_ON = 0x06
HT1621_CMD_TIMER_DIS = 0x08
HT1621_CMD_WDT_DIS = 0x0A
HT1621_CMD_RC_256K = 0x30
HT1621_CMD_BIAS_1_3_4COM = 0x52


DIGIT_PATTERNS = (
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07,
    0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71,
    0x00, 0x40,
)


class GPIOCtrler(object):

    def __init__(self, GPIOn, mode="output", pull="down", level=0):
        # mode: input 输入；output 输出
        # pull: up 上拉；down 下拉；disable 浮空
        # level: 0 低电平；1 高电平
        assert mode in ("input", "output"), "mode must be \"input\" or \"output\""
        assert pull in ("up", "down", "disable"), "pull must be \"up\", \"down\" or \"disable\""
        assert level in (0, 1), "level must be 0 or 1"
        self.__pin = Pin(
            getattr(Pin, 'GPIO{}'.format(GPIOn)),
            Pin.OUT if mode == "output" else Pin.IN,
            Pin.PULL_PD if pull == "down" else Pin.PULL_PU if pull == "up" else Pin.PULL_DISABLE,
            level
        )

    def on(self):
        return self.__pin.write(1)

    def off(self):
        return self.__pin.write(0)

    @property
    def level(self):
        return self.__pin.read()




class HT1621LCD(object):
    """QuecPython HT1621/TM1621B 测试驱动。

    这版先覆盖了附件里已经确认过的 4 位数码管和
    "扫码或刷卡开启充电" 图标位：HT1621_Buffer[5] bit0。
    其他段码可以继续按同样方式补映射。
    """

    # 实测映射（充电桩.txt）：
    # SEG1~SEG4 对应右到左第4~第1个大数字。
    DIGIT_MAP_1_TO_4 = (
        {
            "a": (11, 0x01), "b": (12, 0x10), "c": (12, 0x40), "d": (11, 0x08),
            "e": (11, 0x04), "f": (11, 0x02), "g": (12, 0x20), "dp": None,
        },
        {
            "a": (10, 0x01), "b": (11, 0x10), "c": (11, 0x40), "d": (10, 0x08),
            "e": (10, 0x04), "f": (10, 0x02), "g": (11, 0x20), "dp": (11, 0x80),
        },
        {
            "a": (9, 0x01), "b": (10, 0x10), "c": (10, 0x40), "d": (9, 0x08),
            "e": (9, 0x04), "f": (9, 0x02), "g": (10, 0x20), "dp": (10, 0x80),
        },
        {
            "a": (8, 0x01), "b": (9, 0x10), "c": (9, 0x40), "d": (8, 0x08),
            "e": (8, 0x04), "f": (8, 0x02), "g": (9, 0x20), "dp": (9, 0x80),
        },
    )

    def __init__(self, cs_gpio, wr_gpio, data_gpio, delay_us=2):
        self._cs = GPIOCtrler(cs_gpio, mode="output", pull="disable", level=1)
        self._wr = GPIOCtrler(wr_gpio, mode="output", pull="disable", level=1)
        self._data = GPIOCtrler(data_gpio, mode="output", pull="disable", level=0)
        self._delay_us = delay_us
        self.buffer = bytearray(HT1621_DISPLAY_RAM_SIZE)

    def _delay(self):
        utime.sleep_us(self._delay_us)

    def _write_pin(self, pin, level):
        if level:
            pin.on()
        else:
            pin.off()

    def _write_bits(self, data, bit_count):
        for _ in range(bit_count):
            self._write_pin(self._wr, 0)
            self._delay()
            self._write_pin(self._data, 1 if (data & 0x80) else 0)
            self._delay()
            self._write_pin(self._wr, 1)
            self._delay()
            data = (data << 1) & 0xFF

    def send_cmd(self, command):
        self._write_pin(self._cs, 0)
        self._delay()
        self._write_bits(0x80, 4)
        self._write_bits(command, 8)
        self._write_pin(self._cs, 1)
        self._delay()

    def write_data(self, addr, data):
        self._write_pin(self._cs, 0)
        self._delay()
        self._write_bits(0xA0, 3)
        self._write_bits((addr << 2) & 0xFF, 6)
        self._write_bits(data, 8)
        self._write_pin(self._cs, 1)
        self._delay()

    def write_all(self, addr=0):
        self._write_pin(self._cs, 0)
        self._delay()
        self._write_bits(0xA0, 3)
        self._write_bits((addr << 2) & 0xFF, 6)
        for value in self.buffer:
            self._write_bits(value, 8)
        self._write_pin(self._cs, 1)
        self._delay()

    def init(self):
        self.send_cmd(HT1621_CMD_SYS_EN)
        self.send_cmd(HT1621_CMD_RC_256K)
        self.send_cmd(HT1621_CMD_BIAS_1_3_4COM)
        self.send_cmd(HT1621_CMD_WDT_DIS)
        self.send_cmd(HT1621_CMD_TIMER_DIS)
        self.send_cmd(HT1621_CMD_LCD_ON)
        self.clear(update=True)

    def clear(self, fill=0x00, update=False):
        for index in range(HT1621_DISPLAY_RAM_SIZE):
            self.buffer[index] = fill
        if update:
            self.write_all()


class HT1621Bus(object):

    def __init__(self, wr_gpio, data_gpio, delay_us=2):
        self._wr = GPIOCtrler(wr_gpio, mode="output", pull="disable", level=1)
        self._data = GPIOCtrler(data_gpio, mode="output", pull="disable", level=0)
        self._delay_us = delay_us

    def delay(self):
        utime.sleep_us(self._delay_us)

    def write_pin(self, pin, level):
        if level:
            pin.on()
        else:
            pin.off()

    def write_bits(self, data, bit_count):
        for _ in range(bit_count):
            self.write_pin(self._wr, 0)
            self.delay()
            self.write_pin(self._data, 1 if (data & 0x80) else 0)
            self.delay()
            self.write_pin(self._wr, 1)
            self.delay()
            data = (data << 1) & 0xFF


class HT1621Chip(object):
    """单颗 HT1621 芯片实例，共享 WR/DATA，总线外部分配。"""

    def __init__(self, bus, cs_gpio):
        self._bus = bus
        self._cs = GPIOCtrler(cs_gpio, mode="output", pull="disable", level=1)
        self.buffer = bytearray(HT1621_DISPLAY_RAM_SIZE)

    def _select(self):
        self._bus.write_pin(self._cs, 0)
        self._bus.delay()

    def _deselect(self):
        self._bus.write_pin(self._cs, 1)
        self._bus.delay()

    def send_cmd(self, command):
        self._select()
        self._bus.write_bits(0x80, 4)
        self._bus.write_bits(command, 8)
        self._deselect()

    def write_data(self, addr, data):
        self._select()
        self._bus.write_bits(0xA0, 3)
        self._bus.write_bits((addr << 2) & 0xFF, 6)
        self._bus.write_bits(data, 8)
        self._deselect()

    def write_all(self, addr=0):
        self._select()
        self._bus.write_bits(0xA0, 3)
        self._bus.write_bits((addr << 2) & 0xFF, 6)
        for value in self.buffer:
            self._bus.write_bits(value, 8)
        self._deselect()

    def init(self):
        self.send_cmd(HT1621_CMD_SYS_EN)
        self.send_cmd(HT1621_CMD_RC_256K)
        self.send_cmd(HT1621_CMD_BIAS_1_3_4COM)
        self.send_cmd(HT1621_CMD_WDT_DIS)
        self.send_cmd(HT1621_CMD_TIMER_DIS)
        self.send_cmd(HT1621_CMD_LCD_ON)
        self.clear(update=True)

    def clear(self, fill=0x00, update=False):
        for index in range(HT1621_DISPLAY_RAM_SIZE):
            self.buffer[index] = fill
        if update:
            self.write_all()

    def set_bit(self, byte_index, bit_mask, on):
        if on:
            self.buffer[byte_index] |= bit_mask
        else:
            self.buffer[byte_index] &= ~bit_mask


class DualHT1621LCD(object):
    """双 HT1621 驱动。CS0/CS1 分别控制两颗，WR/DATA 共用。"""

    # byte5 的 4 位顺序扫描（用于故障码第二位段码验证）。
    BYTE5_ICON_ORDER = (0x01, 0x02, 0x04, 0x10)

    # chip1（底部栏）单个 7 段数字在单字节内的位映射。
    # 映射来源：充电桩.txt
    CHIP1_SMALL_DIGIT_MAP = {
        "a": 0x08,
        "b": 0x40,
        "c": 0x10,
        "d": 0x01,
        "e": 0x02,
        "f": 0x04,
        "g": 0x20,
        "dp": 0x80,
    }

    CHIP1_BOTTOM_BYTES = {
        "temp_tens": 4,
        "temp_ones": 5,
        "vol_hundreds": 6,
        "vol_tens": 7,
        "vol_ones": 8,
        "cur_hundreds": 9,
        "cur_tens": 10,
        "cur_ones": 11,
        "socket_tens": 12,
        "socket_ones": 13,
    }

    def __init__(self, cs0_gpio, cs1_gpio, wr_gpio, data_gpio, delay_us=2):
        self.bus = HT1621Bus(wr_gpio, data_gpio, delay_us=delay_us)
        self.chip0 = HT1621Chip(self.bus, cs0_gpio)
        self.chip1 = HT1621Chip(self.bus, cs1_gpio)
        self.chips = (self.chip0, self.chip1)
        self._channel_icon_cnt = [1, 1]

    def _chip(self, chip_index):
        return self.chips[chip_index]

    def _safe_pattern(self, value):
        try:
            value = int(value)
        except Exception:
            value = 16
        if 0 <= value < len(DIGIT_PATTERNS):
            return DIGIT_PATTERNS[value]
        return DIGIT_PATTERNS[16]

    def _to_int(self, value, default=0):
        try:
            return int(value)
        except Exception:
            return default

    def _read_value(self, obj, key, default=0):
        if isinstance(obj, dict):
            return obj.get(key, default)
        return getattr(obj, key, default)

    def _set_icon_bit(self, byte_index, bit_mask, on, chip_index=0):
        self._chip(chip_index).set_bit(byte_index, bit_mask, on)

    def set_bracket_icon(self, on, chip_index=0):
        self._set_icon_bit(7, 0x02, on, chip_index=chip_index)

    def set_card_icon(self, on, chip_index=0):
        self._set_icon_bit(7, 0x01, on, chip_index=chip_index)

    def set_password_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x10, on, chip_index=chip_index)

    def set_charge_icon(self, on, chip_index=0):
        self._set_icon_bit(5, 0x08, on, chip_index=chip_index)

    def set_currency_yuan_icon(self, on, chip_index=0):
        self._set_icon_bit(12, 0x04, on, chip_index=chip_index)

    def set_time_icon(self, on, chip_index=0):
        self._set_icon_bit(8, 0x10, on, chip_index=chip_index)

    def set_remaining_time_icon(self, on, chip_index=0):
        self._set_icon_bit(8, 0x20, on, chip_index=chip_index)

    def set_time_colon(self, on, chip_index=0):
        self._set_icon_bit(12, 0x80, on, chip_index=chip_index)

    def set_bluetooth_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x01, on, chip_index=chip_index)

    def set_4g_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x02, on, chip_index=chip_index)

    def set_settings_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x10, on, chip_index=chip_index)

    def set_wifi_signal_bars(self, level, chip_index=0):
        chip = self._chip(chip_index)
        chip.buffer[6] &= ~(0x20 | 0x40 | 0x80)
        if level >= 1:
            chip.buffer[6] |= 0x20
        if level >= 2:
            chip.buffer[6] |= 0x40
        if level >= 3:
            chip.buffer[6] |= 0x80

    def set_network_signal_bars(self, level, chip_index=0):
        chip = self._chip(chip_index)
        chip.buffer[6] &= ~(0x04 | 0x08)
        chip.buffer[7] &= ~(0x10 | 0x20 | 0x40)
        if level >= 1:
            chip.buffer[6] |= 0x04
        if level >= 2:
            chip.buffer[6] |= 0x08
        if level >= 3:
            chip.buffer[7] |= 0x10
        if level >= 4:
            chip.buffer[7] |= 0x20
        if level >= 5:
            chip.buffer[7] |= 0x40

    def set_charge_prompt_text(self, on, chip_index=0):
        self._set_icon_bit(7, 0x01, on, chip_index=chip_index)

    def set_fault_pause_text(self, on, chip_index=0):
        self._set_icon_bit(5, 0x08, on, chip_index=chip_index)

    def set_idle_icon(self, on, chip_index=0):
        self._set_icon_bit(7, 0x04, on, chip_index=chip_index)

    def set_battery_icon_simple(self, on, chip_index=0):
        self._set_icon_bit(7, 0x08, on, chip_index=chip_index)

    def set_label_charge_time(self, on, chip_index=0):
        self._set_icon_bit(8, 0x10, on, chip_index=chip_index)

    def set_label_power(self, on, chip_index=0):
        self._set_icon_bit(8, 0x20, on, chip_index=chip_index)

    def set_label_amount(self, on, chip_index=0):
        self._set_icon_bit(8, 0x40, on, chip_index=chip_index)

    def set_label_energy(self, on, chip_index=0):
        self._set_icon_bit(8, 0x80, on, chip_index=chip_index)

    def set_unit_watt(self, on, chip_index=0):
        self._set_icon_bit(12, 0x01, on, chip_index=chip_index)

    def set_unit_kwh(self, on, chip_index=0):
        self._set_icon_bit(12, 0x02, on, chip_index=chip_index)

    def set_unit_yuan(self, on, chip_index=0):
        self._set_icon_bit(12, 0x04, on, chip_index=chip_index)

    def init(self):
        for chip in self.chips:
            chip.init()

    def clear(self, fill=0x00, update=True):
        for chip in self.chips:
            chip.clear(fill=fill, update=update)

    def write_all(self):
        for chip in self.chips:
            chip.write_all()

    def set_ram_bit(self, chip_index, byte_index, bit_index, on=True):
        if chip_index < 0 or chip_index >= len(self.chips):
            return False
        if byte_index < 0 or byte_index >= HT1621_DISPLAY_RAM_SIZE:
            return False
        if bit_index < 0 or bit_index > 7:
            return False
        self.chips[chip_index].set_bit(byte_index, 1 << bit_index, on)
        return True

    def _set_small_digit_in_byte(self, chip_index, byte_index, pattern):
        chip = self._chip(chip_index)
        m = self.CHIP1_SMALL_DIGIT_MAP
        chip.set_bit(byte_index, m["a"], bool(pattern & 0x01))
        chip.set_bit(byte_index, m["b"], bool(pattern & 0x02))
        chip.set_bit(byte_index, m["c"], bool(pattern & 0x04))
        chip.set_bit(byte_index, m["d"], bool(pattern & 0x08))
        chip.set_bit(byte_index, m["e"], bool(pattern & 0x10))
        chip.set_bit(byte_index, m["f"], bool(pattern & 0x20))
        chip.set_bit(byte_index, m["g"], bool(pattern & 0x40))
        chip.set_bit(byte_index, m["dp"], bool(pattern & 0x80))

    def _safe_digit_char(self, ch):
        if ch is None:
            return DIGIT_PATTERNS[16]
        ch = str(ch)
        if ch == "-":
            return DIGIT_PATTERNS[17]
        if len(ch) == 1 and "0" <= ch <= "9":
            return DIGIT_PATTERNS[ord(ch) - ord("0")]
        return DIGIT_PATTERNS[16]

    def _set_chip1_digits(self, byte_indices, value_text, right_align=True, keep_dp=False):
        text = str(value_text)
        if right_align:
            if len(text) < len(byte_indices):
                text = (" " * (len(byte_indices) - len(text))) + text
        else:
            if len(text) < len(byte_indices):
                text = text + (" " * (len(byte_indices) - len(text)))
        if len(text) > len(byte_indices):
            text = text[-len(byte_indices):]

        for idx, ch in enumerate(text):
            pattern = self._safe_digit_char(ch)
            if not keep_dp:
                pattern &= 0x7F
            self._set_small_digit_in_byte(1, byte_indices[idx], pattern)

    def set_chip1_temperature(self, text, with_symbol=True, minus=False):
        b = self.CHIP1_BOTTOM_BYTES
        self._set_chip1_digits((b["temp_tens"], b["temp_ones"]), text, right_align=True)
        self._set_icon_bit(5, 0x80, with_symbol, chip_index=1)
        self._set_icon_bit(4, 0x80, minus, chip_index=1)

    def set_chip1_voltage(self, text, with_symbol=True):
        b = self.CHIP1_BOTTOM_BYTES
        self._set_chip1_digits((b["vol_hundreds"], b["vol_tens"], b["vol_ones"]), text, right_align=True)
        self._set_icon_bit(8, 0x80, with_symbol, chip_index=1)

    def set_chip1_current(self, text, with_symbol=True, dp_after_1st=False, dp_after_2nd=False):
        b = self.CHIP1_BOTTOM_BYTES
        self._set_chip1_digits((b["cur_hundreds"], b["cur_tens"], b["cur_ones"]), text, right_align=True)
        self._set_icon_bit(10, 0x80, dp_after_1st, chip_index=1)
        self._set_icon_bit(9, 0x80, dp_after_2nd, chip_index=1)
        self._set_icon_bit(11, 0x80, with_symbol, chip_index=1)

    def set_chip1_socket_number(self, text, show_label=True, show_charging=False):
        b = self.CHIP1_BOTTOM_BYTES
        self._set_chip1_digits((b["socket_tens"], b["socket_ones"]), text, right_align=True)
        self._set_icon_bit(12, 0x80, show_label, chip_index=1)
        # 映射记录里 byte13/byte14 bit7 都标注为“充电中”，这里两位同时兼容。
        self._set_icon_bit(13, 0x80, show_charging, chip_index=1)
        self._set_icon_bit(14, 0x80, show_charging, chip_index=1)

    def set_chip1_battery_bars(self, level):
        chip = self._chip(1)
        chip.buffer[14] &= ~(0x10 | 0x20 | 0x40 | 0x80)
        if level >= 1:
            chip.buffer[14] |= 0x10
        if level >= 2:
            chip.buffer[14] |= 0x20
        if level >= 3:
            chip.buffer[14] |= 0x40
        if level >= 4:
            chip.buffer[14] |= 0x80

    def show_chip1_bottom_panel(self, temperature, voltage, current, socket_no, temp_minus=False, charging=False):
        # 先清理 chip1 底部区，避免遗留段码干扰。
        chip = self._chip(1)
        for idx in range(4, 15):
            chip.buffer[idx] = 0x00

        self.set_chip1_temperature(temperature, with_symbol=True, minus=temp_minus)
        self.set_chip1_voltage(voltage, with_symbol=True)
        self.set_chip1_current(current, with_symbol=True, dp_after_1st=False, dp_after_2nd=True)
        self.set_chip1_socket_number(socket_no, show_label=True, show_charging=charging)
        self.set_chip1_battery_bars(4 if charging else 0)

    def _set_byte5_icon(self, bit_mask, on, chip_index=0):
        self.chips[chip_index].set_bit(5, bit_mask, on)

    def set_byte5_icon_by_order(self, order_1_to_4, on, chip_index=0):
        """按顺序控制 byte5 的 4 个图标位。

        order_1_to_4: 1~4 对应 BYTE5_ICON_ORDER 中的位。
        """
        if not (1 <= order_1_to_4 <= 4):
            return
        self._set_byte5_icon(self.BYTE5_ICON_ORDER[order_1_to_4 - 1], on, chip_index=chip_index)

    def set_scan_code_or_swipe_card_charging(self, on, chip_index=0):
        self._set_icon_bit(7, 0x01, on, chip_index=chip_index)

    def set_registered_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x02, on, chip_index=chip_index)

    def set_signal_icon(self, on, chip_index=0):
        self._set_icon_bit(6, 0x04, on, chip_index=chip_index)

    def set_network_icon(self, on, chip_index=0):
        self._set_icon_bit(7, 0x20, on, chip_index=chip_index)

    def set_alarm_icon(self, on, chip_index=0):
        self.chips[chip_index].set_bit(4, 0x08, on)

    def set_battery_icon(self, level, chip_index=0):
        chip = self._chip(chip_index)
        if level > 0:
            chip.buffer[7] |= 0x08
        else:
            chip.buffer[7] &= ~0x08

    def set_status_icon(self, status, chip_index=0):
        chip = self._chip(chip_index)
        chip.buffer[7] &= ~0x04
        chip.buffer[5] &= ~0x08
        if status == 3:
            chip.buffer[5] |= 0x08
        elif status in (5, 6):
            chip.buffer[7] |= 0x04

    def set_seg1_display(self, pattern, chip_index=0):
        self.set_digit_raw(0, pattern, chip_index=chip_index)

    def set_seg2_display(self, pattern, chip_index=0):
        self.set_digit_raw(1, pattern, chip_index=chip_index)

    def set_seg3_display(self, pattern, chip_index=0):
        self.set_digit_raw(2, pattern, chip_index=chip_index)

    def set_seg4_display(self, pattern, chip_index=0):
        self.set_digit_raw(3, pattern, chip_index=chip_index)

    def set_time_seg_display(self, offset, pattern, chip_index=0):
        if offset < 0 or offset >= 6:
            return
        chip = self._chip(chip_index)
        byte_index = 6 + offset

        chip.set_bit(byte_index, 0x01, bool(pattern & 0x01))
        chip.set_bit(byte_index, 0x02, bool(pattern & 0x02))
        chip.set_bit(byte_index, 0x04, bool(pattern & 0x04))
        chip.set_bit(byte_index, 0x08, bool(pattern & 0x08))
        chip.set_bit(byte_index, 0x40, bool(pattern & 0x10))
        chip.set_bit(byte_index, 0x10, bool(pattern & 0x20))
        chip.set_bit(byte_index, 0x20, bool(pattern & 0x40))

    def clear_main_digits_icons(self, chip_index=0):
        chip = self._chip(chip_index)
        chip.buffer[8] = 0x00
        chip.buffer[9] = 0x00
        chip.buffer[10] = 0x00
        chip.buffer[11] = 0x00
        chip.buffer[12] = 0x00

    def show_date(self, month, day, chip_index=0, update=True):
        self.clear_main_digits_icons(chip_index=chip_index)
        self.set_seg4_display(self._safe_pattern((month // 10) % 10), chip_index=chip_index)
        self.set_seg3_display(self._safe_pattern(month % 10) | 0x80, chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern((day // 10) % 10), chip_index=chip_index)
        self.set_seg1_display(self._safe_pattern(day % 10), chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def show_date_from_struct(self, time_struct, chip_index=0, update=True):
        month = self._read_value(time_struct, "nMonth", 0)
        day = self._read_value(time_struct, "nDay", 0)
        self.show_date(month, day, chip_index=chip_index, update=update)

    def show_time_hms(self, hour, minute, second, chip_index=0, update=True):
        self.set_remaining_time_icon(False, chip_index=chip_index)
        self.set_time_icon(True, chip_index=chip_index)
        self.set_time_colon(True, chip_index=chip_index)

        self.set_time_seg_display(0, self._safe_pattern((hour // 10) % 10), chip_index=chip_index)
        self.set_time_seg_display(1, self._safe_pattern(hour % 10), chip_index=chip_index)
        self.set_time_seg_display(2, self._safe_pattern((minute // 10) % 10), chip_index=chip_index)
        self.set_time_seg_display(3, self._safe_pattern(minute % 10), chip_index=chip_index)
        self.set_time_seg_display(4, self._safe_pattern((second // 10) % 10), chip_index=chip_index)
        self.set_time_seg_display(5, self._safe_pattern(second % 10), chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def show_time_from_struct(self, time_struct, chip_index=0, update=True):
        hour = self._read_value(time_struct, "nHour", 0)
        minute = self._read_value(time_struct, "nMin", 0)
        second = self._read_value(time_struct, "nSec", 0)
        self.show_time_hms(hour, minute, second, chip_index=chip_index, update=update)

    def show_key_input(self, key_buffer, key_index, chip_index=0, update=True):
        self.clear_main_digits_icons(chip_index=chip_index)
        chip = self._chip(chip_index)
        chip.buffer[12] |= 0x80

        def key_value(pos):
            if pos < 0 or pos >= len(key_buffer):
                return None
            return key_buffer[pos]

        v1 = key_value(key_index - 1)
        v2 = key_value(key_index - 2)
        v3 = key_value(key_index - 3)
        v4 = key_value(key_index - 4)

        self.set_seg1_display(self._safe_pattern(v1 if v1 is not None else 16), chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern(v2 if v2 is not None else 16), chip_index=chip_index)
        self.set_seg3_display(self._safe_pattern(v3 if v3 is not None else 16), chip_index=chip_index)
        self.set_seg4_display(self._safe_pattern(v4 if v4 is not None else 16), chip_index=chip_index)
        if update:
            chip.write_all()

    def show_channel(self, channel, channel_status=0, channel_workbit=0, chip_index=0, update=True):
        self.clear_main_digits_icons(chip_index=chip_index)
        chip = self._chip(chip_index)
        chip.buffer[12] |= 0x80

        self.set_seg4_display(DIGIT_PATTERNS[16], chip_index=chip_index)
        if channel > 9:
            self.set_seg3_display(self._safe_pattern((channel // 10) % 10), chip_index=chip_index)
        else:
            self.set_seg3_display(DIGIT_PATTERNS[16], chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern(channel % 10), chip_index=chip_index)
        self.set_seg1_display(DIGIT_PATTERNS[16], chip_index=chip_index)

        self.set_battery_icon(0, chip_index=chip_index)
        self.set_status_icon(0, chip_index=chip_index)

        if channel_status != 0:
            self.set_status_icon(3, chip_index=chip_index)
        else:
            if channel_workbit == 0:
                self.set_status_icon(6, chip_index=chip_index)
            elif channel_workbit == 1 or channel_workbit == 2:
                icon_level = self._channel_icon_cnt[chip_index]
                self.set_battery_icon(icon_level, chip_index=chip_index)
                icon_level += 1
                if icon_level > 5:
                    icon_level = 1
                self._channel_icon_cnt[chip_index] = icon_level
                self.set_status_icon(5, chip_index=chip_index)
            elif channel_workbit == 3:
                self.set_status_icon(5, chip_index=chip_index)

        if update:
            chip.write_all()

    def show_version(self, version, chip_index=0, update=True):
        major = 0
        minor = 0
        if isinstance(version, str):
            parts = version.split(".")
            if len(parts) > 0:
                major = self._to_int(parts[0], 0)
            if len(parts) > 1:
                minor = self._to_int(parts[1], 0)
        elif isinstance(version, (list, tuple, bytes, bytearray)):
            if len(version) > 0:
                major = self._to_int(version[0], 0)
            if len(version) > 1:
                minor = self._to_int(version[1], 0)
        else:
            major = self._to_int(version, 0)

        self.clear_main_digits_icons(chip_index=chip_index)
        self.set_bracket_icon(True, chip_index=chip_index)

        if major > 10:
            self.set_seg4_display(self._safe_pattern((major // 10) % 10), chip_index=chip_index)
        else:
            self.set_seg4_display(DIGIT_PATTERNS[16], chip_index=chip_index)
        self.set_seg3_display(self._safe_pattern(major % 10) | 0x80, chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern((minor // 10) % 10), chip_index=chip_index)
        self.set_seg1_display(self._safe_pattern(minor % 10), chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def show_rssi(self, rssi, chip_index=0, update=True):
        self.clear_main_digits_icons(chip_index=chip_index)
        self.set_bracket_icon(True, chip_index=chip_index)

        self.set_seg4_display(DIGIT_PATTERNS[16], chip_index=chip_index)
        self.set_seg3_display(DIGIT_PATTERNS[17], chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern((rssi // 10) % 10), chip_index=chip_index)
        self.set_seg1_display(self._safe_pattern(rssi % 10), chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def show_ota_load(self, percent, chip_index=0, update=True):
        self.clear_main_digits_icons(chip_index=chip_index)
        self.set_bracket_icon(True, chip_index=chip_index)

        self.set_seg4_display(self._safe_pattern((percent // 1000) % 10), chip_index=chip_index)
        self.set_seg3_display(self._safe_pattern((percent // 100) % 10) | 0x80, chip_index=chip_index)
        self.set_seg2_display(self._safe_pattern((percent // 10) % 10), chip_index=chip_index)
        self.set_seg1_display(self._safe_pattern(percent % 10), chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def show_balance(self, card_info, chip_index=0, update=True):
        status = self._to_int(self._read_value(card_info, "Status", 0), 0)
        balance = self._to_int(self._read_value(card_info, "Balance", 0), 0)

        self.clear_main_digits_icons(chip_index=chip_index)
        chip = self._chip(chip_index)
        chip.buffer[12] |= 0x80
        chip.buffer[12] |= 0x04
        chip.buffer[8] |= 0x40

        self.set_status_icon(0, chip_index=chip_index)
        if status == 1:
            self.set_status_icon(4, chip_index=chip_index)
        elif status == 2:
            self.set_status_icon(1, chip_index=chip_index)
        elif status == 3:
            self.set_status_icon(1, chip_index=chip_index)
        elif status == 4:
            self.set_status_icon(2, chip_index=chip_index)
        elif status == 5:
            self.set_status_icon(2, chip_index=chip_index)
        elif status == 6:
            self.set_status_icon(1, chip_index=chip_index)
        elif status == 7:
            self.set_status_icon(5, chip_index=chip_index)
        elif status == 8:
            self.set_status_icon(2, chip_index=chip_index)

        if balance > 99999:
            self.set_seg4_display(self._safe_pattern((balance // 100000) % 10), chip_index=chip_index)
            self.set_seg3_display(self._safe_pattern((balance // 10000) % 10), chip_index=chip_index)
            self.set_seg2_display(self._safe_pattern((balance // 1000) % 10), chip_index=chip_index)
            self.set_seg1_display(self._safe_pattern((balance // 100) % 10), chip_index=chip_index)
        elif balance > 9999:
            self.set_seg4_display(self._safe_pattern((balance // 10000) % 10), chip_index=chip_index)
            self.set_seg3_display(self._safe_pattern((balance // 1000) % 10), chip_index=chip_index)
            self.set_seg2_display(self._safe_pattern((balance // 100) % 10) | 0x80, chip_index=chip_index)
            self.set_seg1_display(self._safe_pattern((balance // 10) % 10), chip_index=chip_index)
        else:
            if balance > 999:
                self.set_seg4_display(self._safe_pattern((balance // 1000) % 10), chip_index=chip_index)
            else:
                self.set_seg4_display(DIGIT_PATTERNS[16], chip_index=chip_index)
            self.set_seg3_display(self._safe_pattern((balance // 100) % 10) | 0x80, chip_index=chip_index)
            self.set_seg2_display(self._safe_pattern((balance // 10) % 10), chip_index=chip_index)
            self.set_seg1_display(self._safe_pattern(balance % 10), chip_index=chip_index)
        if update:
            chip.write_all()


    def LCD_Battery_Icon(self, bat, chip_index=0, update=False):
        self.set_battery_icon(bat, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_Status_Icon(self, status, chip_index=0, update=False):
        self.set_status_icon(status, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_ScanCodeOrSwipeCardCharging(self, on, chip_index=0, update=False):
        self.set_scan_code_or_swipe_card_charging(on, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_SEG1_Display(self, data, chip_index=0, update=False):
        self.set_seg1_display(data, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_SEG2_Display(self, data, chip_index=0, update=False):
        self.set_seg2_display(data, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_SEG3_Display(self, data, chip_index=0, update=False):
        self.set_seg3_display(data, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_SEG4_Display(self, data, chip_index=0, update=False):
        self.set_seg4_display(data, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_Time_SEG_Display(self, offset, data, chip_index=0, update=False):
        self.set_time_seg_display(offset, data, chip_index=chip_index)
        if update:
            self._chip(chip_index).write_all()

    def LCD_Date_Display(self, times, chip_index=0, update=True):
        self.show_date_from_struct(times, chip_index=chip_index, update=update)

    def LCD_Time_Display(self, times, chip_index=0, update=True):
        self.show_time_from_struct(times, chip_index=chip_index, update=update)

    def LCD_KeyInput_Display(self, key_buff, key_index, chip_index=0, update=True):
        self.show_key_input(key_buff, key_index, chip_index=chip_index, update=update)

    def LCD_Channel_Display(self, channel, channel_status=0, channel_workbit=0, chip_index=0, update=True):
        self.show_channel(
            channel,
            channel_status=channel_status,
            channel_workbit=channel_workbit,
            chip_index=chip_index,
            update=update,
        )

    def LCD_Version_Display(self, version, chip_index=0, update=True):
        self.show_version(version, chip_index=chip_index, update=update)

    def LCD_Rssi_Display(self, rssi, chip_index=0, update=True):
        self.show_rssi(rssi, chip_index=chip_index, update=update)

    def LCD_OTA_Load_Display(self, percent, chip_index=0, update=True):
        self.show_ota_load(percent, chip_index=chip_index, update=update)

    def LCD_Balance_Display(self, card_info, chip_index=0, update=True):
        self.show_balance(card_info, chip_index=chip_index, update=update)

    def set_digit_raw(self, digit_index, pattern, chip_index=0):
        mapping = HT1621LCD.DIGIT_MAP_1_TO_4[digit_index]
        chip = self.chips[chip_index]
        byte_index, bit_mask = mapping["a"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x01))
        byte_index, bit_mask = mapping["b"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x02))
        byte_index, bit_mask = mapping["c"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x04))
        byte_index, bit_mask = mapping["d"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x08))
        byte_index, bit_mask = mapping["e"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x10))
        byte_index, bit_mask = mapping["f"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x20))
        byte_index, bit_mask = mapping["g"]
        chip.set_bit(byte_index, bit_mask, bool(pattern & 0x40))
        if mapping["dp"] is not None:
            byte_index, bit_mask = mapping["dp"]
            chip.set_bit(byte_index, bit_mask, bool(pattern & 0x80))

    def show_number_4digit(self, text, chip_index=0, update=True):
        text = str(text)
        if len(text) > 4:
            text = text[-4:]
        if len(text) < 4:
            text = (" " * (4 - len(text))) + text
        # Keep C firmware ordering: left->right maps to SEG4, SEG3, SEG2, SEG1.
        for index, char in enumerate(text):
            if char == " ":
                pattern = DIGIT_PATTERNS[16]
            elif char == "-":
                pattern = DIGIT_PATTERNS[17]
            elif "0" <= char <= "9":
                pattern = DIGIT_PATTERNS[ord(char) - ord("0")]
            else:
                pattern = DIGIT_PATTERNS[16]
            self.set_digit_raw(3 - index, pattern, chip_index=chip_index)
        if update:
            self.chips[chip_index].write_all()
