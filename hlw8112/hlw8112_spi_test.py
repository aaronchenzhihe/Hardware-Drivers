"""HLW8112 reference-compatible SPI driver for QuecPython.

This module mirrors the STM32 reference C driver behavior as closely as possible:
- init flow and register values
- write-enable/write-protect sequence
- coefficient checksum check
- A/B channel measurement formulas
- energy clear strategy when accumulated energy >= 1 kWh
- interrupt and threshold configuration helpers
"""

import utime
from machine import SPI, Pin


def _wait_us(delay_us):
    """Busy-wait microsecond delay based on ticks_us."""
    delay_us = int(delay_us)
    if delay_us <= 0:
        return
    start = utime.ticks_us()
    while utime.ticks_diff(utime.ticks_us(), start) < delay_us:
        pass


class Hlw8112SpiRef(object):
    # register addresses
    REG_SYSCON = 0x00
    REG_EMUCON = 0x01
    REG_EMUCON2 = 0x13
    REG_HFCONST = 0x02
    REG_PASTART = 0x03
    REG_PBSTART = 0x04
    REG_PAGAIN = 0x05 #chip 1A:047C    B:047C
    REG_PBGAIN = 0x06 #chip 0B:03CC    A:0435
    REG_SAGCYC = 0x17 #chip 2B:04A4
    REG_SAGLVL = 0x18
    REG_OVLVL = 0x19
    REG_OIALVL = 0x1A
    REG_OIBLVL = 0x1B
    REG_OPLVL = 0x1C
    REG_INT = 0x1D
    REG_ANGLE = 0x22
    REG_UFREQ = 0x23
    REG_RMSIA = 0x24
    REG_RMSIB = 0x25
    REG_RMSU = 0x26
    REG_PF = 0x27
    REG_ENERGY_PA = 0x28
    REG_ENERGY_PB = 0x29
    REG_POWER_PA = 0x2C
    REG_POWER_PB = 0x2D
    REG_IE = 0x40
    REG_IF = 0x41
    REG_RIF = 0x42
    REG_SYSSTATUS = 0x43
    REG_CHECKSUM = 0x6F
    REG_RMS_IAC = 0x70
    REG_RMS_IBC = 0x71
    REG_RMS_UC = 0x72
    REG_POWER_PAC = 0x73
    REG_POWER_PBC = 0x74
    REG_POWER_SC = 0x75
    REG_ENERGY_AC = 0x76
    REG_ENERGY_BC = 0x77

    D_CHANNEL_A = 1
    D_CHANNEL_B = 2
    D_INT_1 = 1
    D_INT_2 = 2

    # Per-chip gain init table from现场标定值。
    # chip_idx: {"A": PAGAIN(0x05), "B": PBGAIN(0x06)}
    _GAIN_INIT_TABLE = {
        0: {"A": 0x0435, "B": 0x03CC},
        1: {"A": 0x047C, "B": 0x047C},
        2: {"B": 0x04A4},
    }

    def __init__(self, cs_gpio_list=(23,25,26,3,4), spi_port=1, spi_mode=1, spi_clk=0, d_k1=1.0, d_k2=1.0,
                 d_cal_u=1.0, d_cal_a_i=1.0, d_cal_b_i=1.0, d_cal_a_p=1.0, d_cal_b_p=1.0,
                 d_cal_a_e=1.0, d_cal_b_e=1.0):
        """创建参考驱动实例，支持单芯片或多芯片 CS 列表。"""
        if cs_gpio_list is None:
            cs_gpio_list = (23,25,26,3,4)
        elif isinstance(cs_gpio_list, int):
            cs_gpio_list = (cs_gpio_list,)
        self._cs_gpio_list = tuple(cs_gpio_list)
        self._spi_port = spi_port
        self._spi_mode = spi_mode
        self._spi_clk = spi_clk
        self._spi = None
        self._cs_pins = []

        # same parameter meaning as reference C driver
        self.D_K1 = float(d_k1)
        self.D_K2 = float(d_k2)
        self.D_CAL_U = float(d_cal_u)
        self.D_CAL_A_I = float(d_cal_a_i)
        self.D_CAL_B_I = float(d_cal_b_i)
        self.D_CAL_A_P = float(d_cal_a_p)
        self.D_CAL_B_P = float(d_cal_b_p)
        self.D_CAL_A_E = float(d_cal_a_e)
        self.D_CAL_B_E = float(d_cal_b_e)

        self._reset_runtime_cache()

    def _reset_runtime_cache(self):
        # coefficient registers
        self.U16_RMSIAC_RegData = 0
        self.U16_RMSIBC_RegData = 0
        self.U16_RMSUC_RegData = 0
        self.U16_PowerPAC_RegData = 0
        self.U16_PowerPBC_RegData = 0
        self.U16_PowerSC_RegData = 0
        self.U16_EnergyAC_RegData = 0
        self.U16_EnergyBC_RegData = 0
        self.U16_CheckSUM_RegData = 0
        self.U16_CheckSUM_Data = 0

        # raw measurement registers
        self.U32_RMSIA_RegData = 0
        self.U32_RMSIB_RegData = 0
        self.U32_RMSU_RegData = 0
        self.U32_POWERPA_RegData = 0
        self.U32_POWERPB_RegData = 0
        self.U32_ENERGY_PA_RegData = 0
        self.U32_ENERGY_PB_RegData = 0

        self.U16_LineFData = 0
        self.U16_AngleData = 0
        self.U16_PFData = 0

        self.U16_IEData = 0
        self.U16_INTData = 0
        self.U16_SYSSTATUSData = 0
        self.U16_SAGCYCData = 0
        self.U16_SAGLVLData = 0
        self.U16_EMUCONData = 0
        self.U16_EMUCON2Data = 0

        # float outputs
        self.F_AC_V = 0.0
        self.F_AC_I = 0.0
        self.F_AC_P = 0.0
        self.F_AC_E = 0.0
        self.F_AC_BACKUP_E = 0.0
        self.F_AC_PF = 0.0
        self.F_Angle = 0.0

        self.F_AC_I_B = 0.0
        self.F_AC_P_B = 0.0
        self.F_AC_E_B = 0.0
        self.F_AC_BACKUP_E_B = 0.0

        self.F_AC_LINE_Freq = 0.0

        # Software energy accumulator state per chip.
        self._last_energy_pa_raw = None
        self._last_energy_pb_raw = None
        self._last_energy_pa_raw_map = {}
        self._last_energy_pb_raw_map = {}
        self._cum_energy_pa_raw_map = {}
        self._cum_energy_pb_raw_map = {}

        # Per-shot diagnostics: power delta / energy delta / integrated Wh.
        self._last_pa_w = None
        self._last_pb_w = None
        self._delta_pa_w = 0.0
        self._delta_pb_w = 0.0
        self._delta_ea_raw = 0
        self._delta_eb_raw = 0
        self._delta_ea_kwh = 0.0
        self._delta_eb_kwh = 0.0
        self._cum_pa_wh = 0.0
        self._cum_pb_wh = 0.0
        self._last_measure_ms = None

    def open(self):
        """初始化 SPI 与 CS 引脚。"""
        self._spi = SPI(self._spi_port, self._spi_mode, self._spi_clk)
        self._cs_pins = [
            Pin(getattr(Pin, "GPIO{}".format(n)), Pin.OUT, Pin.PULL_DISABLE, 1)
            for n in self._cs_gpio_list
        ]
        utime.sleep_ms(200)

    def close(self):
        """关闭 SPI 资源。"""
        if self._spi is not None:
            self._spi.close()
            self._spi = None

    # ------------------------------
    # low-level bus access
    # ------------------------------
    def _select(self, chip_idx):
        for i, pin in enumerate(self._cs_pins):
            pin.write(0 if i == chip_idx else 1)
        _wait_us(20)

    def _deselect_all(self):
        for pin in self._cs_pins:
            pin.write(1)
        _wait_us(20)

    def _transfer(self, tx):
        rx = bytearray(len(tx))
        self._spi.write_read(rx, tx, len(tx))
        return rx

    def _write_reg_en(self, chip_idx):
        self._select(chip_idx)
        try:
            self._transfer(bytearray([0xEA, 0xE5]))
        finally:
            self._deselect_all()
        _wait_us(50)

    def _write_reg_dis(self, chip_idx):
        self._select(chip_idx)
        try:
            self._transfer(bytearray([0xEA, 0xDC]))
        finally:
            self._deselect_all()
        _wait_us(50)

    def _write_reg_unlocked(self, chip_idx, addr, data):
        self._select(chip_idx)
        try:
            cmd = 0x80 | (addr & 0x7F)
            self._transfer(bytearray([cmd]) + bytearray(data))
        finally:
            self._deselect_all()
        _wait_us(50)

    def write_reg(self, chip_idx, addr, data):
        """写寄存器（包含写使能与写保护流程）。"""
        self._write_reg_en(chip_idx)
        self._write_reg_unlocked(chip_idx, addr, data)
        self._write_reg_dis(chip_idx)

    def read_reg(self, chip_idx, addr, size):
        """读取寄存器原始字节（高字节在前）。"""
        cmd = addr & 0x7F
        tx = bytearray([cmd] + [0x00] * size)
        self._select(chip_idx)
        try:
            rx = self._transfer(tx)
            return bytes(rx[1:])
        finally:
            self._deselect_all()

    def _read_u16(self, chip_idx, addr):
        return int.from_bytes(self.read_reg(chip_idx, addr, 2), "big")

    def _read_u24(self, chip_idx, addr):
        return int.from_bytes(self.read_reg(chip_idx, addr, 3), "big") & 0xFFFFFF

    def _read_u32(self, chip_idx, addr):
        return int.from_bytes(self.read_reg(chip_idx, addr, 4), "big")

    # ------------------------------
    # reference-compatible commands
    # ------------------------------
    def choose_channel_a_for_pf(self, chip_idx=0):
        """选择 A 通道作为 PF/相角相关计算通道。"""
        # C: send EA 5A command
        self._select(chip_idx)
        try:
            self._transfer(bytearray([0xEA, 0x5A]))
        finally:
            self._deselect_all()

    def choose_channel_b_for_pf(self, chip_idx=0):
        """选择 B 通道作为 PF/相角相关计算通道。"""
        # C comments mention EA A5 alternative command
        self._select(chip_idx)
        try:
            self._transfer(bytearray([0xEA, 0xA5]))
        finally:
            self._deselect_all()

    def init_hlw8112(self, chip_idx=0, enable_v_zero=True, enable_under_voltage=True):
        """初始化芯片并加载系数。"""
        # match C Init_HLW8112 register sequence
        self._write_reg_en(chip_idx)
        self.choose_channel_a_for_pf(chip_idx)

        self._write_reg_unlocked(chip_idx, self.REG_SYSCON, bytearray([0x0F, 0x04]))
        self._write_reg_unlocked(chip_idx, self.REG_EMUCON, bytearray([0x10, 0x03]))
        self._write_reg_unlocked(chip_idx, self.REG_EMUCON2, bytearray([0x0F, 0xFF]))

        gain_cfg = self._GAIN_INIT_TABLE.get(chip_idx, None)
        if gain_cfg is None:
            # Keep historical default when chip has no explicit config.
            self._write_reg_unlocked(chip_idx, self.REG_PAGAIN, bytearray([0x04, 0x35]))
        else:
            pa_gain = gain_cfg.get("A")
            pb_gain = gain_cfg.get("B")
            if pa_gain is not None:
                self._write_reg_unlocked(chip_idx, self.REG_PAGAIN, bytearray([(pa_gain >> 8) & 0xFF, pa_gain & 0xFF]))
            if pb_gain is not None:
                self._write_reg_unlocked(chip_idx, self.REG_PBGAIN, bytearray([(pb_gain >> 8) & 0xFF, pb_gain & 0xFF]))

        self._write_reg_unlocked(chip_idx, self.REG_IE, bytearray([0x00, 0x00]))

        self._write_reg_dis(chip_idx)

        self.read_coefficients(chip_idx)
        self.judge_checksum_hlw8112_calfactor(chip_idx)

        if enable_v_zero:
            self.set_v_zero(chip_idx)
        if enable_under_voltage:
            self.set_under_voltage(chip_idx)

    def read_coefficients(self, chip_idx=0):
        """读取 0x70~0x77 系数与 CHECKSUM 寄存器。"""
        self.U16_RMSIAC_RegData = self._read_u16(chip_idx, self.REG_RMS_IAC)
        self.U16_RMSIBC_RegData = self._read_u16(chip_idx, self.REG_RMS_IBC)
        self.U16_RMSUC_RegData = self._read_u16(chip_idx, self.REG_RMS_UC)
        self.U16_PowerPAC_RegData = self._read_u16(chip_idx, self.REG_POWER_PAC)
        self.U16_PowerPBC_RegData = self._read_u16(chip_idx, self.REG_POWER_PBC)
        self.U16_PowerSC_RegData = self._read_u16(chip_idx, self.REG_POWER_SC)
        self.U16_EnergyAC_RegData = self._read_u16(chip_idx, self.REG_ENERGY_AC)
        self.U16_EnergyBC_RegData = self._read_u16(chip_idx, self.REG_ENERGY_BC)
        self.U16_CheckSUM_RegData = self._read_u16(chip_idx, self.REG_CHECKSUM)

    def judge_checksum_hlw8112_calfactor(self, chip_idx=0):
        """按参考公式校验系数和，返回 True/False。"""
        self.read_coefficients(chip_idx)
        a = ~(0xFFFF + self.U16_RMSIAC_RegData + self.U16_RMSIBC_RegData + self.U16_RMSUC_RegData +
              self.U16_PowerPAC_RegData + self.U16_PowerPBC_RegData + self.U16_PowerSC_RegData +
              self.U16_EnergyAC_RegData + self.U16_EnergyBC_RegData)
        self.U16_CheckSUM_Data = a & 0xFFFF
        return self.U16_CheckSUM_Data == self.U16_CheckSUM_RegData

    def check_write_reg_success(self, chip_idx=0):
        """回读关键配置寄存器用于检查写入是否生效。"""
        return {
            "SYSCON": self._read_u16(chip_idx, self.REG_SYSCON),
            "EMUCON": self._read_u16(chip_idx, self.REG_EMUCON),
            "EMUCON2": self._read_u16(chip_idx, self.REG_EMUCON2),
        }

    # ------------------------------
    # threshold and interrupt config
    # ------------------------------
    def set_i_oilvl(self, chip_idx=0, channel=D_CHANNEL_B, int_port=D_INT_2, value=0x00B1):
        """配置过流阈值并路由中断输出。"""
        addr = self.REG_OIBLVL if channel == self.D_CHANNEL_B else self.REG_OIALVL
        self._write_reg_en(chip_idx)

        self._write_reg_unlocked(chip_idx, addr, bytearray([(value >> 8) & 0xFF, value & 0xFF]))
        self._write_reg_unlocked(chip_idx, self.REG_INT, bytearray([0x32, 0xF9 if int_port == self.D_INT_2 else 0x9F]))

        ie_now = self._read_u16(chip_idx, self.REG_IE)
        # C writes only one byte on IE update path; here keep full 16-bit RMW behavior.
        ie_new = (ie_now & 0xFF00) | ((ie_now & 0x00FF) | 0x41)
        self._write_reg_unlocked(chip_idx, self.REG_IE, bytearray([(ie_new >> 8) & 0xFF, ie_new & 0xFF]))

        self._write_reg_dis(chip_idx)

    def set_ovlvl(self, chip_idx=0):
        """配置过压阈值和过压中断路由。"""
        self._write_reg_en(chip_idx)

        self._write_reg_unlocked(chip_idx, self.REG_OVLVL, bytearray([0x5A, 0x8B]))
        self._write_reg_unlocked(chip_idx, self.REG_INT, bytearray([0x32, 0xC9]))

        ie_now = self._read_u16(chip_idx, self.REG_IE)
        ie_new = ((ie_now >> 8) | 0x02) << 8 | (ie_now & 0x00FF)
        self._write_reg_unlocked(chip_idx, self.REG_IE, bytearray([(ie_new >> 8) & 0xFF, ie_new & 0xFF]))

        self._write_reg_dis(chip_idx)

    def set_under_voltage(self, chip_idx=0):
        """配置欠压参数（SAGCYC/SAGLVL）并启用中断。"""
        self._write_reg_en(chip_idx)

        self._write_reg_unlocked(chip_idx, self.REG_SAGCYC, bytearray([0x00, 0x02]))
        self._write_reg_unlocked(chip_idx, self.REG_SAGLVL, bytearray([0x4E, 0x1C]))
        self._write_reg_unlocked(chip_idx, self.REG_INT, bytearray([0x32, 0xD9]))

        ie_now = self._read_u16(chip_idx, self.REG_IE)
        ie_new = ((ie_now >> 8) | 0x08) << 8 | (ie_now & 0x00FF)
        self._write_reg_unlocked(chip_idx, self.REG_IE, bytearray([(ie_new >> 8) & 0xFF, ie_new & 0xFF]))

        self._write_reg_dis(chip_idx)

    def set_v_zero(self, chip_idx=0):
        """配置电压过零检测并输出到中断引脚。"""
        self._write_reg_en(chip_idx)

        emucon = self._read_u16(chip_idx, self.REG_EMUCON)
        emucon_new = ((emucon >> 8) | 0x01) << 8 | ((emucon & 0x00FF) | 0x80)
        self._write_reg_unlocked(chip_idx, self.REG_EMUCON, bytearray([(emucon_new >> 8) & 0xFF, emucon_new & 0xFF]))

        emucon2 = self._read_u16(chip_idx, self.REG_EMUCON2)
        emucon2_new = (emucon2 & 0xFF00) | ((emucon2 & 0x00FF) | 0x24)
        self._write_reg_unlocked(chip_idx, self.REG_EMUCON2, bytearray([(emucon2_new >> 8) & 0xFF, emucon2_new & 0xFF]))

        ie_now = self._read_u16(chip_idx, self.REG_IE)
        ie_new = ((ie_now >> 8) | 0x40) << 8 | (ie_now & 0x00FF)
        self._write_reg_unlocked(chip_idx, self.REG_IE, bytearray([(ie_new >> 8) & 0xFF, ie_new & 0xFF]))

        self._write_reg_unlocked(chip_idx, self.REG_INT, bytearray([0x32, 0x19]))

        self._write_reg_dis(chip_idx)

    def set_leakage(self, chip_idx=0):
        """切换到漏电比较器检测模式。"""
        self._write_reg_en(chip_idx)

        self._write_reg_unlocked(chip_idx, self.REG_SYSCON, bytearray([0x0A, 0x04]))

        emucon = self._read_u16(chip_idx, self.REG_EMUCON)
        emucon_h = (emucon >> 8) & 0xCF
        emucon_l = emucon & 0xFD
        self._write_reg_unlocked(chip_idx, self.REG_EMUCON, bytearray([emucon_h, emucon_l]))

        int_now = self._read_u16(chip_idx, self.REG_INT)
        self._write_reg_unlocked(chip_idx, self.REG_INT, bytearray([(int_now >> 8) & 0xFF, 0x29]))

        self._write_reg_dis(chip_idx)

    # ------------------------------
    # measurement
    # ------------------------------
    @staticmethod
    def _u32_to_signed_like_c(raw_u32):
        # match reference C behavior: if negative, use bitwise-not value
        if raw_u32 > 0x80000000:
            return float((~raw_u32) & 0xFFFFFFFF)
        return float(raw_u32)

    @staticmethod
    def _energy_delta_24(cur_raw, last_raw):
        if last_raw is None:
            return 0
        if cur_raw >= last_raw:
            return cur_raw - last_raw
        return (0x1000000 - last_raw) + cur_raw

    def read_hlw8112_pa_i(self, chip_idx=0):
        """读取并计算 A 通道电流（A）。"""
        self.U32_RMSIA_RegData = self._read_u24(chip_idx, self.REG_RMSIA)
        if (self.U32_RMSIA_RegData & 0x800000) == 0x800000:
            self.F_AC_I = 0.0
        else:
            a = float(self.U32_RMSIA_RegData)
            a = a * self.U16_RMSIAC_RegData
            a = a / 0x800000
            a = a / self.D_K1
            a = a / 1000
            a = a * self.D_CAL_A_I
            self.F_AC_I = a
        return self.F_AC_I

    def read_hlw8112_pb_i(self, chip_idx=0):
        """读取并计算 B 通道电流（A）。"""
        self.U32_RMSIB_RegData = self._read_u24(chip_idx, self.REG_RMSIB)
        if (self.U32_RMSIB_RegData & 0x800000) == 0x800000:
            self.F_AC_I_B = 0.0
        else:
            a = float(self.U32_RMSIB_RegData)
            a = a * self.U16_RMSIBC_RegData
            a = a / 0x800000
            a = a / self.D_K1
            a = a / 1000
            a = a * self.D_CAL_B_I
            self.F_AC_I_B = a
        return self.F_AC_I_B

    def read_hlw8112_u(self, chip_idx=0):
        """读取并计算电压（V）。"""
        self.U32_RMSU_RegData = self._read_u24(chip_idx, self.REG_RMSU)
        if (self.U32_RMSU_RegData & 0x800000) == 0x800000:
            self.F_AC_V = 0.0
        else:
            a = float(self.U32_RMSU_RegData)
            a = a * self.U16_RMSUC_RegData
            a = a / 0x400000
            a = a / self.D_K2
            a = a / 100
            a = a * self.D_CAL_U
            self.F_AC_V = a
        return self.F_AC_V

    def read_hlw8112_pa(self, chip_idx=0):
        """读取并计算 A 通道有功功率（W）。"""
        self.U32_POWERPA_RegData = self._read_u32(chip_idx, self.REG_POWER_PA)
        a = self._u32_to_signed_like_c(self.U32_POWERPA_RegData)
        a = a * self.U16_PowerPAC_RegData
        a = a / 0x80000000
        a = a / self.D_K1
        a = a / self.D_K2
        a = a * self.D_CAL_A_P
        self.F_AC_P = a
        self._delta_pa_w = 0.0 if self._last_pa_w is None else (self.F_AC_P - self._last_pa_w)
        self._last_pa_w = self.F_AC_P
        return self.F_AC_P

    def read_hlw8112_pb(self, chip_idx=0):
        """读取并计算 B 通道有功功率（W）。"""
        self.U32_POWERPB_RegData = self._read_u32(chip_idx, self.REG_POWER_PB)
        a = self._u32_to_signed_like_c(self.U32_POWERPB_RegData)
        a = a * self.U16_PowerPBC_RegData
        a = a / 0x80000000
        a = a / self.D_K1
        a = a / self.D_K2
        a = a * self.D_CAL_B_P
        self.F_AC_P_B = a
        self._delta_pb_w = 0.0 if self._last_pb_w is None else (self.F_AC_P_B - self._last_pb_w)
        self._last_pb_w = self.F_AC_P_B
        return self.F_AC_P_B

    def read_hlw8112_ea(self, chip_idx=0):
        """读取 A 通道电能并按反向方向累计（kWh）。"""
        self.U32_ENERGY_PA_RegData = self._read_u24(chip_idx, self.REG_ENERGY_PA)
        last_raw = self._last_energy_pa_raw_map.get(chip_idx)
        delta_raw = self._energy_delta_24(self.U32_ENERGY_PA_RegData, last_raw)
        self._last_energy_pa_raw_map[chip_idx] = self.U32_ENERGY_PA_RegData
        # 兼容历史单值缓存字段。
        self._last_energy_pa_raw = self.U32_ENERGY_PA_RegData
        self._delta_ea_raw = delta_raw
        self._delta_ea_kwh = 0.0

        # Keep same direction convention as power conversion:
        # raw > 0x80000000 means reverse direction.
        is_reverse = self.U32_POWERPA_RegData > 0x80000000
        if is_reverse and delta_raw > 0:
            a = float(delta_raw)
            a = a * self.U16_EnergyAC_RegData
            a = a / 0x20000000
            a = a / self.D_K1
            a = a / self.D_K2
            a = a * self.D_CAL_A_E
            self.F_AC_BACKUP_E += a
            self._delta_ea_kwh = a

        # Expose cumulative reverse energy only.
        self.F_AC_E = self.F_AC_BACKUP_E

        return self.F_AC_E

    def read_hlw8112_eb(self, chip_idx=0):
        """读取 B 通道电能并按反向方向累计（kWh）。"""
        self.U32_ENERGY_PB_RegData = self._read_u24(chip_idx, self.REG_ENERGY_PB)
        last_raw = self._last_energy_pb_raw_map.get(chip_idx)
        delta_raw = self._energy_delta_24(self.U32_ENERGY_PB_RegData, last_raw)
        self._last_energy_pb_raw_map[chip_idx] = self.U32_ENERGY_PB_RegData
        # 兼容历史单值缓存字段。
        self._last_energy_pb_raw = self.U32_ENERGY_PB_RegData
        self._delta_eb_raw = delta_raw
        self._delta_eb_kwh = 0.0

        # Keep same direction convention as power conversion:
        # raw > 0x80000000 means reverse direction.
        is_reverse = self.U32_POWERPB_RegData > 0x80000000
        if is_reverse and delta_raw > 0:
            a = float(delta_raw)
            a = a * self.U16_EnergyBC_RegData
            a = a / 0x20000000
            a = a / self.D_K1
            a = a / self.D_K2
            a = a * self.D_CAL_B_E
            self.F_AC_BACKUP_E_B += a
            self._delta_eb_kwh = a

        # Expose cumulative reverse energy only.
        self.F_AC_E_B = self.F_AC_BACKUP_E_B

        return self.F_AC_E_B

    def read_hlw8112_linefreq(self, chip_idx=0):
        """读取并计算市电线频（Hz）。"""
        b = self._read_u16(chip_idx, self.REG_UFREQ)
        self.U16_LineFData = b
        if b == 0:
            self.F_AC_LINE_Freq = 0.0
        else:
            self.F_AC_LINE_Freq = 3579545.0 / (8.0 * float(b))
        return self.F_AC_LINE_Freq

    def read_hlw8112_pf(self, chip_idx=0):
        """读取并计算功率因数 PF。"""
        b = self._read_u24(chip_idx, self.REG_PF)
        self.U16_PFData = b

        if b > 0x800000:
            a = float(0xFFFFFF - b + 1) / 0x7FFFFF
        else:
            a = float(b) / 0x7FFFFF

        if self.F_AC_P < 0.3:
            a = 0.0

        self.F_AC_PF = a
        return self.F_AC_PF

    def read_hlw8112_angle(self, chip_idx=0):
        """读取并计算相角（度）。"""
        b = self._read_u16(chip_idx, self.REG_ANGLE)
        self.U16_AngleData = b

        if self.F_AC_LINE_Freq < 55:
            a = float(b) * 0.0805
        else:
            a = float(b) * 0.0965

        if self.F_AC_P < 0.5:
            a = 0.0

        self.F_Angle = a
        return self.F_Angle

    def read_hlw8112_state(self, chip_idx=0):
        """读取中断与状态相关寄存器快照。"""
        self.U16_IEData = self._read_u16(chip_idx, self.REG_IE)
        self.U16_INTData = self._read_u16(chip_idx, self.REG_INT)
        self.U16_SYSSTATUSData = self._read_u16(chip_idx, self.REG_SYSSTATUS)
        self.U16_SAGCYCData = self._read_u16(chip_idx, self.REG_SAGCYC)
        self.U16_SAGLVLData = self._read_u16(chip_idx, self.REG_SAGLVL)
        self.U16_EMUCONData = self._read_u16(chip_idx, self.REG_EMUCON)
        self.U16_EMUCON2Data = self._read_u16(chip_idx, self.REG_EMUCON2)
        return {
            "IE": self.U16_IEData,
            "INT": self.U16_INTData,
            "SYSSTATUS": self.U16_SYSSTATUSData,
            "SAGCYC": self.U16_SAGCYCData,
            "SAGLVL": self.U16_SAGLVLData,
            "EMUCON": self.U16_EMUCONData,
            "EMUCON2": self.U16_EMUCON2Data,
        }

    def hlw8112_measure(self, chip_idx=0):
        """执行一拍全量采样并返回结构化结果。"""
        now_ms = utime.ticks_ms()
        if self._last_measure_ms is None:
            dt_s = 0.0
        else:
            dt_s = utime.ticks_diff(now_ms, self._last_measure_ms) / 1000.0
            if dt_s < 0:
                dt_s = 0.0
        self._last_measure_ms = now_ms

        self.read_hlw8112_pa_i(chip_idx)
        self.read_hlw8112_u(chip_idx)
        self.read_hlw8112_pa(chip_idx)
        self.read_hlw8112_ea(chip_idx)
        self.read_hlw8112_linefreq(chip_idx)
        self.read_hlw8112_angle(chip_idx)
        state = self.read_hlw8112_state(chip_idx)
        self.read_hlw8112_pf(chip_idx)
        self.read_hlw8112_pb_i(chip_idx)
        self.read_hlw8112_pb(chip_idx)
        self.read_hlw8112_eb(chip_idx)

        # Integrate power per shot to Wh for cumulative power-energy diagnostics.
        if dt_s > 0:
            self._cum_pa_wh += self.F_AC_P * dt_s / 3600.0
            self._cum_pb_wh += self.F_AC_P_B * dt_s / 3600.0

        checksum_ok = self.judge_checksum_hlw8112_calfactor(chip_idx)

        return {
            "a": {
                "voltage_v": self.F_AC_V,
                "current_a": self.F_AC_I,
                "power_w": self.F_AC_P,
                "delta_power_w": self._delta_pa_w,
                "energy_kwh": self.F_AC_E,
                "energy_backup_kwh": self.F_AC_BACKUP_E,
                "delta_energy_kwh": self._delta_ea_kwh,
                "delta_energy_raw": self._delta_ea_raw,
                "reverse_only_accum": (self.U32_POWERPA_RegData > 0x80000000),
                "cum_power_wh": self._cum_pa_wh,
            },
            "b": {
                "current_a": self.F_AC_I_B,
                "power_w": self.F_AC_P_B,
                "delta_power_w": self._delta_pb_w,
                "energy_kwh": self.F_AC_E_B,
                "energy_backup_kwh": self.F_AC_BACKUP_E_B,
                "delta_energy_kwh": self._delta_eb_kwh,
                "delta_energy_raw": self._delta_eb_raw,
                "reverse_only_accum": (self.U32_POWERPB_RegData > 0x80000000),
                "cum_power_wh": self._cum_pb_wh,
            },
            "pf": self.F_AC_PF,
            "line_freq_hz": self.F_AC_LINE_Freq,
            "angle_deg": self.F_Angle,
            "shot_dt_s": dt_s,
            "state": state,
            "coeff": {
                "RMSIAC": self.U16_RMSIAC_RegData,
                "RMSIBC": self.U16_RMSIBC_RegData,
                "RMSUC": self.U16_RMSUC_RegData,
                "PowerPAC": self.U16_PowerPAC_RegData,
                "PowerPBC": self.U16_PowerPBC_RegData,
                "PowerSC": self.U16_PowerSC_RegData,
                "EnergyAC": self.U16_EnergyAC_RegData,
                "EnergyBC": self.U16_EnergyBC_RegData,
                "CheckSUM_Reg": self.U16_CheckSUM_RegData,
                "CheckSUM_Data": self.U16_CheckSUM_Data,
                "checksum_ok": checksum_ok,
            },
            "raw": {
                "RMSIA": self.U32_RMSIA_RegData,
                "RMSIB": self.U32_RMSIB_RegData,
                "RMSU": self.U32_RMSU_RegData,
                "POWERPA": self.U32_POWERPA_RegData,
                "POWERPB": self.U32_POWERPB_RegData,
                "ENERGY_PA": self.U32_ENERGY_PA_RegData,
                "ENERGY_PB": self.U32_ENERGY_PB_RegData,
                "UFREQ": self.U16_LineFData,
                "PF": self.U16_PFData,
                "ANGLE": self.U16_AngleData,
            },
        }

    def measure_b_core_raw(self, chip_idx=0):
        """仅读取 B 通道核心原始量：U/IB/PB/EPB 与 EPB 累计原始增量。"""
        self.read_coefficients(chip_idx)
        rms_u_raw = self._read_u24(chip_idx, self.REG_RMSU)
        rms_ib_raw = self._read_u24(chip_idx, self.REG_RMSIB)
        power_pb_raw = self._read_u32(chip_idx, self.REG_POWER_PB)
        energy_pb_raw = self._read_u24(chip_idx, self.REG_ENERGY_PB)

        last_pb_raw = self._last_energy_pb_raw_map.get(chip_idx)
        delta_e_raw = self._energy_delta_24(energy_pb_raw, last_pb_raw)
        self._last_energy_pb_raw_map[chip_idx] = energy_pb_raw
        self._cum_energy_pb_raw_map[chip_idx] = self._cum_energy_pb_raw_map.get(chip_idx, 0) + delta_e_raw

        # Convert raw values to physical values using current B-channel coefficients.
        voltage_v = (float(rms_u_raw) * self.U16_RMSUC_RegData) / 0x400000 / self.D_K2 / 100.0 * self.D_CAL_U
        current_a = (float(rms_ib_raw) * self.U16_RMSIBC_RegData) / 0x800000 / self.D_K1 / 1000.0 * self.D_CAL_B_I
        power_pb_for_calc = self._u32_to_signed_like_c(power_pb_raw)
        power_w = (power_pb_for_calc * self.U16_PowerPBC_RegData) / 0x80000000 / self.D_K1 / self.D_K2 * self.D_CAL_B_P
        delta_energy_kwh = (float(delta_e_raw) * self.U16_EnergyBC_RegData) / 0x20000000 / self.D_K1 / self.D_K2 * self.D_CAL_B_E
        total_energy_kwh = (float(self._cum_energy_pb_raw_map[chip_idx]) * self.U16_EnergyBC_RegData) / 0x20000000 / self.D_K1 / self.D_K2 * self.D_CAL_B_E
        power_pb_signed_dec = power_pb_raw - 0x100000000 if (power_pb_raw & 0x80000000) else power_pb_raw

        return {
            "RMSU_RAW": rms_u_raw,
            "RMSUC_RAW": self.U16_RMSUC_RegData,
            "RMSIB_RAW": rms_ib_raw,
            "POWERPB_RAW": power_pb_raw,
            "POWERPB_RAW_SIGNED_DEC": power_pb_signed_dec,
            "ENERGYPB_RAW": energy_pb_raw,
            "ENERGYPB_DELTA_RAW": delta_e_raw,
            "ENERGYPB_TOTAL_RAW": self._cum_energy_pb_raw_map[chip_idx],
            "CAL_U": self.D_CAL_U,
            "VOLTAGE_V": voltage_v,
            "CURRENT_A": current_a,
            "POWER_W": power_w,
            "ENERGY_DELTA_KWH": delta_energy_kwh,
            "ENERGY_TOTAL_KWH": total_energy_kwh,
        }

    def measure_a_core_raw(self, chip_idx=0):
        """仅读取 A 通道核心原始量：U/IA/PA/EPA 与 EPA 累计原始增量。"""
        self.read_coefficients(chip_idx)
        rms_u_raw = self._read_u24(chip_idx, self.REG_RMSU)
        rms_ia_raw = self._read_u24(chip_idx, self.REG_RMSIA)
        power_pa_raw = self._read_u32(chip_idx, self.REG_POWER_PA)
        energy_pa_raw = self._read_u24(chip_idx, self.REG_ENERGY_PA)

        last_pa_raw = self._last_energy_pa_raw_map.get(chip_idx)
        delta_e_raw = self._energy_delta_24(energy_pa_raw, last_pa_raw)
        self._last_energy_pa_raw_map[chip_idx] = energy_pa_raw
        self._cum_energy_pa_raw_map[chip_idx] = self._cum_energy_pa_raw_map.get(chip_idx, 0) + delta_e_raw

        voltage_v = (float(rms_u_raw) * self.U16_RMSUC_RegData) / 0x400000 / self.D_K2 / 100.0 * self.D_CAL_U
        current_a = (float(rms_ia_raw) * self.U16_RMSIAC_RegData) / 0x800000 / self.D_K1 / 1000.0 * self.D_CAL_A_I
        power_pa_for_calc = self._u32_to_signed_like_c(power_pa_raw)
        power_w = (power_pa_for_calc * self.U16_PowerPAC_RegData) / 0x80000000 / self.D_K1 / self.D_K2 * self.D_CAL_A_P
        delta_energy_kwh = (float(delta_e_raw) * self.U16_EnergyAC_RegData) / 0x20000000 / self.D_K1 / self.D_K2 * self.D_CAL_A_E
        total_energy_kwh = (float(self._cum_energy_pa_raw_map[chip_idx]) * self.U16_EnergyAC_RegData) / 0x20000000 / self.D_K1 / self.D_K2 * self.D_CAL_A_E
        power_pa_signed_dec = power_pa_raw - 0x100000000 if (power_pa_raw & 0x80000000) else power_pa_raw

        return {
            "RMSU_RAW": rms_u_raw,
            "RMSUC_RAW": self.U16_RMSUC_RegData,
            "RMSIA_RAW": rms_ia_raw,
            "POWERPA_RAW": power_pa_raw,
            "POWERPA_RAW_SIGNED_DEC": power_pa_signed_dec,
            "ENERGYPA_RAW": energy_pa_raw,
            "ENERGYPA_DELTA_RAW": delta_e_raw,
            "ENERGYPA_TOTAL_RAW": self._cum_energy_pa_raw_map[chip_idx],
            "CAL_U": self.D_CAL_U,
            "VOLTAGE_V": voltage_v,
            "CURRENT_A": current_a,
            "POWER_W": power_w,
            "ENERGY_DELTA_KWH": delta_energy_kwh,
            "ENERGY_TOTAL_KWH": total_energy_kwh,
        }

    @staticmethod
    def format_a_core_data(raw):
        """格式化 A 通道一拍物理值输出文本。"""
        return (
            "A: V={:.3f}V I={:.6f}A P={:.6f}W dE={:.9f}kWh E_TOTAL={:.9f}kWh"
        ).format(
            raw["VOLTAGE_V"],
            raw["CURRENT_A"],
            raw["POWER_W"],
            raw["ENERGY_DELTA_KWH"],
            raw["ENERGY_TOTAL_KWH"],
        )

    @staticmethod
    def format_b_core_data(raw):
        """格式化 B 通道一拍物理值输出文本。"""
        return (
            "B: V={:.3f}V I={:.6f}A P={:.6f}W dE={:.9f}kWh E_TOTAL={:.9f}kWh"
        ).format(
            raw["VOLTAGE_V"],
            raw["CURRENT_A"],
            raw["POWER_W"],
            raw["ENERGY_DELTA_KWH"],
            raw["ENERGY_TOTAL_KWH"],
        )

    def format_ab_core_data(self, chip_idx=0):
        """格式化 A/B 通道一拍物理值输出文本。"""
        raw_a = self.measure_a_core_raw(chip_idx=chip_idx)
        raw_b = self.measure_b_core_raw(chip_idx=chip_idx)
        return "{} | {}".format(
            self.format_a_core_data(raw_a),
            self.format_b_core_data(raw_b),
        )

    def print_a_core_data(self, chip_idx=0):
        """打印一拍 A 通道核心数据。"""
        print(self.format_a_core_data(self.measure_a_core_raw(chip_idx=chip_idx)))

    def print_b_core_data(self, chip_idx=0):
        """打印一拍 B 通道核心数据。"""
        print(self.format_b_core_data(self.measure_b_core_raw(chip_idx=chip_idx)))

    def print_ab_core_data(self, chip_idx=0):
        """打印一拍 A/B 通道物理值数据。"""
        print(self.format_ab_core_data(chip_idx=chip_idx))


def main(interval_ms=1000):
    """脚本入口：打印全部芯片的 A/B 通道 V/A/P/耗电量与单拍增量。"""
    drv = Hlw8112SpiRef()
    drv.open()
    try:
        chip_count = len(drv._cs_gpio_list)
        for idx in range(chip_count):
            drv.init_hlw8112(chip_idx=idx)
        print("[HLW8112_REF] start polling {} chips on CS GPIO{}".format(chip_count, drv._cs_gpio_list))
        print("[HLW8112_REF] press Ctrl+C to stop")
        while True:
            for idx in range(chip_count):
                print("chip{} {}".format(idx, drv.hlw8112_measure(chip_idx=idx)))
            # utime.sleep_ms(interval_ms)
    except KeyboardInterrupt:
        print("[HLW8112_REF] stopped by keyboard interrupt")
    finally:
        drv.close()


if __name__ == "__main__":
    main()
