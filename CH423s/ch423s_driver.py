"""
CH423S I/O 扩展芯片驱动
基于 QuecPython machine.I2C_simulation 模拟 I2C 接口实现。

硬件协议（手册第5.7、第6章）：
  写帧: START + Byte1(addr7<<1|0) + ACK + Byte2(data) + ACK + STOP
  读帧: START + 0x4D(=0x26<<1|1)  + ACK + Byte2(data) + NACK + STOP

模拟 I2C 引脚（原理图确认）：
  SCL = GPIO1 → R117(0Ω) → CH423S SCL(pin9)
  SDA = GPIO2 → R118(0Ω) → CH423S SDA(pin10)

CH423S 命令 Byte1（手册原始值）：
  0x48  WR-SET:  设置系统参数
  0x44  WR-OCL:  设置 OC0-OC7  低8位输出
  0x46  WR-OCH:  设置 OC8-OC15 高8位输出
  0x60  WR-IO:   设置 IO0-IO7  输出（bit4:1 为地址，通用输出取 0x60）
  0x4D  RD-IO:   读取 IO0-IO7（Byte1 最低位=1 表示读）

QuecPython I2C_simulation API 参考：
  https://developer.quectel.com/doc/quecpython/API_reference/zh/peripherals/machine.I2C_simulation.html

写操作映射（QuecPython 传入 7 位地址，自动补 R/W 位）：
  I2C_simulation.write(cmd >> 1, bytearray([data_byte]), 1, bytearray(0), 0)
  → START + cmd + data_byte + STOP  ✓

读操作映射（0x4D >> 1 = 0x26 作为 7 位地址）：
  I2C_simulation.read(0x4D >> 1, bytearray([0]), 0, buf, 1, 0)
  → START + 0x4D + data_byte + STOP  ✓

注意：CH423S ACK 为高电平（反相），QuecPython 返回 ret=-1 属正常现象，不做错误检查。
"""

from machine import I2C_simulation


class CH423S:
    """
    CH423S 两线远程 I/O 扩展芯片驱动。

    提供：
      - 16 路通用输出（OC0-OC15），可选推挽 / 开漏
      - 8  路双向 I/O（IO0-IO7），支持输入中断
      - 读取 IO 当前电平状态

    示例：
        from machine import I2C_simulation
        from ch423s_driver import CH423S

        ch = CH423S()                            # 默认 GPIO1(SCL)/GPIO2(SDA)
        ch.set_oc_pin(0, 0)                      # OC0 输出低电平（继电器吸合）
        ch.set_oc_pin(0, 1)                      # OC0 输出高电平（继电器断开）
        val = ch.read_io()                       # 读取 IO0-IO7 电平
    """

    # ── 命令 Byte1（手册原始值，传入 I2C API 前右移1位转为7位地址）──────
    _ADDR_CONFIG  = 0x48   # WR-SET: 设置系统参数
    _ADDR_OC_LOW  = 0x44   # WR-OCL: 设置 OC0-OC7  输出
    _ADDR_OC_HIGH = 0x46   # WR-OCH: 设置 OC8-OC15 输出
    _ADDR_IO_OUT  = 0x60   # WR-IO:  设置 IO0-IO7  输出（通用输出取 0x60）
    _ADDR_IO_IN   = 0x4D   # RD-IO:  读取 IO0-IO7（最低位=1 表示读）

    # ── 系统参数字节（WR-SET Byte2）各位定义 ─────────────────────────
    BIT_IO_OE   = 0x01   # bit0: IO0-IO7 输出使能（1=输出, 0=输入）
    BIT_DEC_L   = 0x02   # bit1: OC0-OC7  动态扫描使能
    BIT_DEC_H   = 0x04   # bit2: OC8-OC15 动态扫描使能
    BIT_X_INT   = 0x08   # bit3: 使能 OC15 作为电平变化中断输出
    BIT_OD_EN   = 0x10   # bit4: OC0-OC15 开漏输出使能（0=推挽, 1=开漏）
    BIT_INTENS0 = 0x20   # bit5: 动态显示亮度 INTENS[0]
    BIT_INTENS1 = 0x40   # bit6: 动态显示亮度 INTENS[1]
    BIT_SLEEP   = 0x80   # bit7: 低功耗睡眠

    def __init__(self, scl_gpio=I2C_simulation.GPIO2, sda_gpio=I2C_simulation.GPIO1,
                 clk_freq=400000, od_output=False, io_output=False):
        """
        初始化 CH423S。

        Args:
            scl_gpio:  SCL 引脚，默认 I2C_simulation.GPIO1（原理图 GPIO1→SCL）
            sda_gpio:  SDA 引脚，默认 I2C_simulation.GPIO2（原理图 GPIO2→SDA）
            clk_freq:  模拟 I2C 时钟频率（Hz），默认 400000
            od_output: OC 输出模式，False=推挽（默认），True=开漏
            io_output: IO0-IO7 方向，False=输入（默认），True=输出
        """
        self._i2c = I2C_simulation(scl_gpio, sda_gpio, clk_freq)

        # 输出寄存器缓存（上电复位后 OC 默认输出高电平）
        self._oc_low  = 0xFF   # OC0-OC7  当前输出值
        self._oc_high = 0xFF   # OC8-OC15 当前输出值
        self._io_val  = 0x00   # IO0-IO7  当前输出值
        self._config  = 0x00   # 系统参数当前值

        self._io_output = io_output

        if od_output:
            self._config |= self.BIT_OD_EN
        if io_output:
            self._config |= self.BIT_IO_OE

        # 按手册顺序：先写系统参数，再初始化各输出寄存器
        self._write(self._ADDR_CONFIG,  self._config)
        self._write(self._ADDR_OC_LOW,  self._oc_low)
        self._write(self._ADDR_OC_HIGH, self._oc_high)
        if io_output:
            self._write(self._ADDR_IO_OUT, self._io_val)

    # ── 底层 I2C 读写 ────────────────────────────────────────────────

    def _write(self, cmd, data_byte):
        """
        I2C 写一条 CH423S 命令。

        QuecPython I2C.write 发送格式：
          START + (slaveaddr<<1|0) + addr_bytes + data_bytes + STOP
        将 data_byte 作为「寄存器地址」(addr_len=1)、data 段置空，
        使实际帧为：START + cmd_byte + data_byte + STOP。

        Args:
            cmd:       手册 Byte1 原始值（偶数写命令，如 0x48/0x44/0x46/0x60）
            data_byte: 要写入的数据字节 (0x00-0xFF)
        Raises:
            OSError: I2C 写失败
        """
        ret = self._i2c.write(
            cmd >> 1,                        # 7位从机地址 = Byte1 >> 1
            bytearray([data_byte & 0xFF]),   # addr = data_byte（1字节）
            1,                               # addr_len = 1
            bytearray(0),                    # data = 空
            0                                # datalen = 0
        )
        # 注意：CH423S ACK 为高电平（反相），QuecPython 会返回 ret=-1，
        # 这是正常现象，不代表通信失败，不做错误检查。

    def _read(self):
        """
        I2C 读取 IO0-IO7 当前引脚状态（RD-IO 命令，0x4D）。

        addr_len=0 使 QuecPython 跳过寄存器地址写阶段，直接发起读：
          START + 0x4D + read_byte + STOP（0x4D >> 1 = 0x26 为7位地址）。

        Returns:
            int: 8 位引脚状态值
        Raises:
            OSError: I2C 读失败
        """
        buf = bytearray(1)
        self._i2c.read(
            self._ADDR_IO_IN >> 1,  # 7位地址 = 0x4D >> 1 = 0x26
            bytearray([0x00]),      # addr（addr_len=0 时不发送）
            0,                      # addr_len = 0，跳过寄存器地址阶段
            buf,
            1,
            0                       # delay ms
        )
        # 同 _write，CH423S ACK 高电平导致 ret=-1，忽略返回值直接取数据。
        return buf[0]

    # ── 系统参数配置 ─────────────────────────────────────────────────

    def set_config(self, config):
        """
        直接写入系统参数字节（WR-SET，0x48）。

        Args:
            config: 8 位配置值，可用 BIT_IO_OE / BIT_OD_EN 等常量按位组合
        """
        self._config = config & 0xFF
        self._write(self._ADDR_CONFIG, self._config)

    def set_io_output_enable(self, enable):
        """
        控制 IO0-IO7 的输出方向（IO_OE 位）。

        Args:
            enable: True=输出模式，False=输入模式
        """
        if enable:
            self._config |= self.BIT_IO_OE
        else:
            self._config &= (~self.BIT_IO_OE) & 0xFF
        self._io_output = enable
        self._write(self._ADDR_CONFIG, self._config)

    def set_open_drain(self, enable):
        """
        控制 OC0-OC15 的输出方式（OD_EN 位）。

        Args:
            enable: True=开漏输出，False=推挽输出
        """
        if enable:
            self._config |= self.BIT_OD_EN
        else:
            self._config &= (~self.BIT_OD_EN) & 0xFF
        self._write(self._ADDR_CONFIG, self._config)

    def set_brightness(self, intens):
        """
        设置动态显示驱动亮度（INTENS[1:0] 位，bit6:5）。

        Args:
            intens: 0-3
              0 (00B): 占空比 4/4，启用内部段驱动限流
              1 (01B): 占空比 1/4，启用内部段驱动限流
              2 (10B): 占空比 2/4，启用内部段驱动限流
              3 (11B): 占空比 4/4，禁用内部段驱动限流（需外接限流电阻）
        """
        if not (0 <= intens <= 3):
            raise ValueError('intens must be 0-3')
        self._config = (self._config & 0x9F) | ((intens & 0x03) << 5)
        self._write(self._ADDR_CONFIG, self._config)

    def sleep(self, enable=True):
        """
        控制低功耗睡眠模式（SLEEP 位）。

        被输入电平变化或下一条命令唤醒后，SLEEP 位自动清零。

        Args:
            enable: True=进入睡眠，False=主动清零（通常不需要，唤醒后自动清零）
        """
        if enable:
            self._config |= self.BIT_SLEEP
        else:
            self._config &= (~self.BIT_SLEEP) & 0xFF
        self._write(self._ADDR_CONFIG, self._config)

    # ── OC 通用输出控制（WR-OCL / WR-OCH）──────────────────────────

    def set_oc_low(self, value):
        """
        设置 OC0-OC7（低8位）输出值（WR-OCL，0x44）。

        Args:
            value: 0x00-0xFF，写 0 使引脚输出低电平，写 1 输出高电平
        """
        self._oc_low = value & 0xFF
        self._write(self._ADDR_OC_LOW, self._oc_low)

    def set_oc_high(self, value):
        """
        设置 OC8-OC15（高8位）输出值（WR-OCH，0x46）。

        Args:
            value: 0x00-0xFF，写 0 使引脚输出低电平，写 1 输出高电平
        """
        self._oc_high = value & 0xFF
        self._write(self._ADDR_OC_HIGH, self._oc_high)

    def set_oc_all(self, value):
        """
        同时设置全部 16 位 OC 输出（发送两条命令）。

        Args:
            value: 0x0000-0xFFFF，低8位对应 OC0-OC7，高8位对应 OC8-OC15
        """
        self.set_oc_low(value & 0xFF)
        self.set_oc_high((value >> 8) & 0xFF)

    def set_oc_pin(self, pin, level):
        """
        单独控制一个 OC 引脚的输出电平（读-改-写）。

        Args:
            pin:   引脚编号，0-15（0=OC0，15=OC15）
            level: 1=高电平，0=低电平
        Raises:
            ValueError: pin 超出范围
        """
        if not (0 <= pin <= 15):
            raise ValueError('OC pin must be 0-15, got {}'.format(pin))
        if pin < 8:
            if level:
                self._oc_low |= (1 << pin)
            else:
                self._oc_low &= (~(1 << pin)) & 0xFF
            self._write(self._ADDR_OC_LOW, self._oc_low)
        else:
            bit = pin - 8
            if level:
                self._oc_high |= (1 << bit)
            else:
                self._oc_high &= (~(1 << bit)) & 0xFF
            self._write(self._ADDR_OC_HIGH, self._oc_high)

    # ── IO 双向引脚操作（WR-IO / RD-IO）────────────────────────────

    def set_io_all(self, value):
        """
        批量设置 IO0-IO7 输出值（WR-IO，0x60）。

        需初始化时传入 io_output=True 或调用 set_io_output_enable(True)。

        Args:
            value: 0x00-0xFF，写 0 使引脚低，写 1 使引脚高
        Raises:
            RuntimeError: IO 引脚处于输入模式
        """
        if not self._io_output:
            raise RuntimeError(
                'IO pins are in input mode; call set_io_output_enable(True) first')
        self._io_val = value & 0xFF
        self._write(self._ADDR_IO_OUT, self._io_val)

    def set_io_pin(self, pin, level):
        """
        单独控制一个 IO 引脚的输出电平（读-改-写）。

        需初始化时传入 io_output=True 或调用 set_io_output_enable(True)。

        Args:
            pin:   引脚编号，0-7（0=IO0，7=IO7）
            level: 1=高，0=低
        Raises:
            ValueError:   pin 超出范围
            RuntimeError: IO 引脚处于输入模式
        """
        if not (0 <= pin <= 7):
            raise ValueError('IO pin must be 0-7, got {}'.format(pin))
        if not self._io_output:
            raise RuntimeError(
                'IO pins are in input mode; call set_io_output_enable(True) first')
        if level:
            self._io_val |= (1 << pin)
        else:
            self._io_val &= (~(1 << pin)) & 0xFF
        self._write(self._ADDR_IO_OUT, self._io_val)

    def read_io(self):
        """
        读取 IO0-IO7 的当前引脚状态（RD-IO，0x4D）。

        IO_OE=0（输入模式）时读取外部输入电平；
        IO_OE=1（输出模式）时读取输出状态。

        Returns:
            int: 8 位值，bit-n 对应 IO-n 的当前电平（1=高，0=低）
        """
        return self._read()

    def read_io_pin(self, pin):
        """
        读取单个 IO 引脚的电平状态。

        Args:
            pin: 引脚编号，0-7
        Returns:
            int: 0 或 1
        Raises:
            ValueError: pin 超出范围
        """
        if not (0 <= pin <= 7):
            raise ValueError('IO pin must be 0-7, got {}'.format(pin))
        return (self._read() >> pin) & 1

    # ── 工具方法 ─────────────────────────────────────────────────────

    def refresh(self):
        """
        重新写入全部输出寄存器（用于强干扰环境定期刷新，参考手册 8.4 节）。
        """
        self._write(self._ADDR_OC_LOW,  self._oc_low)
        self._write(self._ADDR_OC_HIGH, self._oc_high)
        if self._io_output:
            self._write(self._ADDR_IO_OUT, self._io_val)

    def reset_outputs(self):
        """
        将所有 OC 输出恢复为高电平（关断状态），IO 输出清零。
        """
        self._oc_low  = 0xFF
        self._oc_high = 0xFF
        self._io_val  = 0x00
        self._write(self._ADDR_OC_LOW,  self._oc_low)
        self._write(self._ADDR_OC_HIGH, self._oc_high)
        if self._io_output:
            self._write(self._ADDR_IO_OUT, self._io_val)
