"""
CH423S 驱动测试 Demo

测试项目：
  1. 基本通信测试       - 写系统参数，验证 I2C 无异常
  2. OC 单引脚控制测试  - 逐个拨动 OC0-OC15，每步间隔 0.5s
  3. OC 批量控制测试    - 全开 / 全关 / 交替闪烁
  4. IO 读取测试        - 连续读取 IO0-IO7 输入状态
  5. IO 输出测试        - 将 IO0-IO7 切换为输出并逐位翻转
  6. 刷新接口测试       - 调用 refresh() 不抛异常即为通过
  7. 错误参数测试       - 验证越界参数能正确抛出 ValueError

使用方法（QPY REPL 或下载到设备执行）：
  import ch423s_demo
  ch423s_demo.run_all()           # 运行全部测试
  ch423s_demo.test_oc_blink()     # 单独跑 OC 闪烁测试
"""

import utime
from machine import I2C_simulation
from usr.ch423s_driver import CH423S


# ── 配置区（按实际硬件修改） ──────────────────────────────────────────
SCL_GPIO = I2C_simulation.GPIO2   # CH423S SCL
SDA_GPIO = I2C_simulation.GPIO1   # CH423S SDA
CLK_FREQ = 400000                  # 模拟 I2C 时钟频率（Hz）
DELAY_MS = 300                     # 每步间隔（ms）
# ─────────────────────────────────────────────────────────────────────


def _log(tag, msg):
    print('[CH423S-DEMO][{}] {}'.format(tag, msg))


def _pass(tag):
    print('[CH423S-DEMO][{}] ✓ PASS'.format(tag))


def _fail(tag, reason):
    print('[CH423S-DEMO][{}] ✗ FAIL: {}'.format(tag, reason))


# ── 测试 1：基本通信 ──────────────────────────────────────────────────
def test_basic_comm():
    tag = 'BASIC_COMM'
    _log(tag, '初始化 CH423S（推挽输出，IO 输入模式）...')
    try:
        ch = CH423S(scl_gpio=SCL_GPIO, sda_gpio=SDA_GPIO, clk_freq=CLK_FREQ)
        _log(tag, '写系统参数 OK')
        _log(tag, '写 OC_LOW=0xFF OK')
        _log(tag, '写 OC_HIGH=0xFF OK')
        _pass(tag)
        return ch
    except Exception as e:
        _fail(tag, str(e))
        return None


# ── 测试 2：OC 单引脚逐位控制 ─────────────────────────────────────────
def test_oc_pin(ch,pin,level):
    tag = 'OC_PIN'
    _log(tag, '逐个拉低再拉高 OC0-OC15（每步 {}ms）...'.format(DELAY_MS))
    try:
        ch.set_oc_pin(pin, level)           # 拉低
        _log(tag, '  OC{} → 低电平'.format(pin))
        utime.sleep_ms(DELAY_MS)
        ch.set_oc_pin(pin, level)           # 恢复高
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 测试 3：OC 批量控制 ───────────────────────────────────────────────
def test_oc_batch(ch):
    tag = 'OC_BATCH'
    _log(tag, '批量控制 OC0-OC15 全开/全关/交替闪烁...')
    try:
        # 全部拉低（全导通）
        ch.set_oc_all(0x0000)
        _log(tag, '  全部 OC 拉低')
        utime.sleep(30)

        # 全部拉高（全关断）
        ch.set_oc_all(0xFFFF)
        _log(tag, '  全部 OC 拉高')


        # # 交替闪烁 3 次（奇偶位轮流低电平）
        # for i in range(3):
        #     ch.set_oc_all(0xAAAA)           # OC1/OC3/OC5... 拉低
        #     utime.sleep_ms(DELAY_MS)
        #     ch.set_oc_all(0x5555)           # OC0/OC2/OC4... 拉低
        #     utime.sleep_ms(DELAY_MS)

        # ch.set_oc_all(0xFFFF)               # 恢复全高
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 测试 4：IO 读取（输入模式）───────────────────────────────────────
def test_io_read(ch):
    tag = 'IO_READ'
    _log(tag, '读取 IO0-IO7 输入电平（连续 5 次，间隔 {}ms）...'.format(DELAY_MS))
    try:
        for i in range(5):
            val = ch.read_io()
            bits = ''.join([str((val >> b) & 1) for b in range(7, -1, -1)])
            _log(tag, '  #{} IO[7:0] = 0b{} (0x{:02X})'.format(i + 1, bits, val))
            utime.sleep_ms(DELAY_MS)
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 测试 5：IO 输出模式 ───────────────────────────────────────────────
def test_io_output():
    tag = 'IO_OUTPUT'
    _log(tag, '切换 IO0-IO7 为输出模式并逐位翻转...')
    try:
        ch_io = CH423S(scl_gpio=SCL_GPIO, sda_gpio=SDA_GPIO, clk_freq=CLK_FREQ, io_output=True)
        # for pin in range(8):
        #     ch_io.set_io_pin(pin, 1)
        #     _log(tag, '  IO{} → 高电平'.format(pin))
        #     utime.sleep_ms(DELAY_MS)
        #     ch_io.set_io_pin(pin, 0)
        ch_io.set_io_all(0x00)
        _log(tag, '  IO0-IO7 全部置低')
        utime.sleep(30)
        ch_io.set_io_all(0xFF)
        _log(tag, '  IO0-IO7 全部置高')
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 测试 6：refresh() ────────────────────────────────────────────────
def test_refresh(ch):
    tag = 'REFRESH'
    _log(tag, '调用 refresh() 重写全部输出寄存器...')
    try:
        ch.refresh()
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 测试 7：错误参数校验 ──────────────────────────────────────────────
def test_invalid_args(ch):
    tag = 'INVALID_ARGS'
    _log(tag, '验证越界参数是否正确抛出 ValueError...')
    errors = []

    # OC 引脚越界
    try:
        ch.set_oc_pin(16, 0)
        errors.append('set_oc_pin(16) 未抛出 ValueError')
    except ValueError:
        _log(tag, '  set_oc_pin(16) → ValueError ✓')

    # OC 引脚负数
    try:
        ch.set_oc_pin(-1, 0)
        errors.append('set_oc_pin(-1) 未抛出 ValueError')
    except ValueError:
        _log(tag, '  set_oc_pin(-1) → ValueError ✓')

    # IO 引脚越界
    try:
        ch.set_io_pin(8, 1)
        errors.append('set_io_pin(8) 未抛出 ValueError')
    except ValueError:
        _log(tag, '  set_io_pin(8) → ValueError ✓')
    except RuntimeError:
        # IO 处于输入模式时 RuntimeError 先触发，也属于正常保护
        _log(tag, '  set_io_pin(8) → RuntimeError(输入模式保护) ✓')

    # IO 输入模式下写操作
    try:
        ch_in = CH423S(scl_gpio=SCL_GPIO, sda_gpio=SDA_GPIO, clk_freq=CLK_FREQ, io_output=False)
        ch_in.set_io_all(0xFF)
        errors.append('set_io_all 在输入模式未抛出 RuntimeError')
    except RuntimeError:
        _log(tag, '  set_io_all（输入模式）→ RuntimeError ✓')

    # set_brightness 越界
    try:
        ch.set_brightness(4)
        errors.append('set_brightness(4) 未抛出 ValueError')
    except ValueError:
        _log(tag, '  set_brightness(4) → ValueError ✓')

    if errors:
        _fail(tag, '; '.join(errors))
    else:
        _pass(tag)


# ── OC 流水灯（独立可调用）──────────────────────────────────────────
def test_oc_blink(repeat=3, delay_ms=200):
    """OC0-OC15 流水灯效果，可单独调用观察硬件。"""
    tag = 'OC_BLINK'
    _log(tag, '流水灯：OC0-OC15，循环 {} 次，间隔 {}ms'.format(repeat, delay_ms))
    try:
        ch = CH423S(scl_gpio=SCL_GPIO, sda_gpio=SDA_GPIO, clk_freq=CLK_FREQ)
        ch.set_oc_all(0xFFFF)           # 初始全灭
        for _ in range(repeat):
            for pin in range(16):
                ch.set_oc_pin(pin, 0)   # 点亮当前位
                utime.sleep_ms(delay_ms)
                ch.set_oc_pin(pin, 1)   # 熄灭
        ch.set_oc_all(0xFFFF)
        _pass(tag)
    except Exception as e:
        _fail(tag, str(e))


# ── 运行全部测试 ──────────────────────────────────────────────────────
def run_all():
    print('=' * 48)
    print('  CH423S 驱动测试 Demo  开始')
    print('  SCL=GPIO{} SDA=GPIO{} CLK={}Hz'.format(
        SCL_GPIO, SDA_GPIO, CLK_FREQ))
    print('=' * 48)

    ch = test_basic_comm()
    if ch is None:
        print('[CH423S-DEMO] 基本通信失败，终止后续测试。请检查 I2C 接线和总线编号。')
        return
    utime.sleep(5)
    # test_io_read(ch)
    test_oc_batch(ch)
    # utime.sleep(5)
    # print('=' * 48)
    # print('开始测试 IO 输出模式')
    # test_io_output()
    # test_refresh(ch)
    # test_invalid_args(ch)

    # print('=' * 48)
    # print('  CH423S 驱动测试 Demo  结束')
    # print('=' * 48)

if __name__ == '__main__':
    run_all()

