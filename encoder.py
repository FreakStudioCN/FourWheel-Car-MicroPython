# Python env   : MicroPython v1.29.0 / ESP32-C3, ESP32-S3
# -*- coding: utf-8 -*-
# @Time    : 2026/11/06
# @Author  : 赵岩松
# @File    : encoder.py
# @Description : AB 编码器单边沿计数与 RPM 换算
# @License : MIT

__version__ = "1.1.0"
__author__ = "赵岩松"
__license__ = "MIT"
__platform__ = "MicroPython v1.29.0 / ESP32-C3, ESP32-S3"

# MG310P20 AB霍尔编码器；ESP32-C3参考接线为A相GPIO5、B相GPIO6。
# 7.4V电机、13脉冲/电机轴圈、减速比20，A相上升沿对应260计数/输出轴圈。

# ======================================== 导入相关模块 ========================================

import math

from machine import Pin, disable_irq, enable_irq
from micropython import alloc_emergency_exception_buf

try:
    from esp32 import PCNT
except ImportError:
    PCNT = None

# 为中断异常诊断预留空间；不改变软 IRQ 的计数和相位采样顺序。
alloc_emergency_exception_buf(100)

# ======================================== 全局变量 ========================================

# ======================================== 功能函数 ========================================

# ======================================== 自定义类 ========================================


class Encoder:
    """AB编码器A相上升沿计数器。
    Attributes:
        count、direction、count_per_rev：累计计数、末次方向、每圈计数。
    Methods:
        get_count、get_direction、reset、get_rpm、deinit。
    Notes:
        默认13×20=260计数/输出轴圈；S3 用 PCNT 在 A 相上升沿采样 B 相，C3 用 GPIO 中断。
    ==================
    AB encoder counter using A rising edges.
    Attributes:
        count, direction, count_per_rev: signed count, last direction and counts per output revolution.
    Methods:
        get_count, get_direction, reset, get_rpm, deinit.
    Notes:
        Default resolution is 260; use PCNT on S3 and GPIO interrupts on C3.
    """

    def __init__(self, pin_a: int, pin_b: int, ppr: int = 13, gear_ratio: float = 20, unit: int = None) -> None:
        """校验配置并创建实例。

        ==================
        Validate configuration and initialize the instance.

        Args:
            pin_a: 编码器 A 相 GPIO 编号 / Encoder A GPIO number.
            pin_b: 编码器 B 相 GPIO 编号 / Encoder B GPIO number.
            ppr: A 相上升沿计数时电机轴每圈脉冲数 / A-rising counts per motor revolution.
            unit: 硬件计数单元编号，省略时用 GPIO 中断 / Optional PCNT unit ID.
            gear_ratio: 电机轴到输出轴减速比 / Motor-to-output reduction ratio.

        Returns:
            None：无返回值 / No return value.

        Raises:
            ValueError/TypeError：参数类型、范围或结构无效 / Invalid argument type, range or structure.
            OSError：底层硬件操作失败，保持原异常 / Hardware operation failed; the original exception is retained.

        Notes:
            配置 A 相上升沿计数 / Configure A-rising counting.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """
        if type(pin_a) is not int or type(pin_b) is not int or min(pin_a, pin_b) < 0 or pin_a == pin_b:
            raise ValueError("Encoder GPIO numbers must be distinct nonnegative integers")
        if type(ppr) is not int or type(gear_ratio) not in (int, float) or not math.isfinite(gear_ratio):
            raise ValueError("Encoder resolution must be integer and gear ratio finite")
        if ppr <= 0 or gear_ratio <= 0:
            raise ValueError("Encoder resolution and gear ratio must be positive")
        self.pin_a = Pin(pin_a, Pin.IN, Pin.PULL_UP)

        self.pin_b = Pin(pin_b, Pin.IN, Pin.PULL_UP)

        self.count = 0

        self.direction = 0

        self.count_per_rev = ppr * gear_ratio

        self._pcnt = None
        if PCNT is not None and unit is not None:
            self._pcnt = PCNT(unit, min=-32000, max=32000)
            self._pcnt.init(channel=0, pin=self.pin_a, rising=PCNT.INCREMENT, falling=PCNT.IGNORE,
                            mode_pin=self.pin_b, mode_low=PCNT.NORMAL, mode_high=PCNT.REVERSE)
            self._pcnt.init(filter=400)  # 80 MHz, 5 us
            self._pcnt.value(0)
            self._previous = 0
            self._pcnt.start()
        else:
            self.pin_a.irq(trigger=Pin.IRQ_RISING, handler=self._irq)

    def get_count(self) -> int:
        """读取累计有符号计数。

        ==================
        Read the accumulated signed count.

        Args:
            无 / None.

        Returns:
            int：累计的有符号编码器计数 / Accumulated signed encoder count.

        Raises:
            无主动抛出；不访问 I/O / No explicit exceptions; no I/O.

        Notes:
            仅读取状态；不写硬件 / Read state only; no hardware writes.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """

        if self._pcnt is not None:
            raw = self._pcnt.value()
            # 达到正负限值后硬件清零，两次读取间的净增量须小于 16000。
            delta = raw - self._previous
            self._previous = raw
            if delta > 16000:
                delta -= 32000
            elif delta < -16000:
                delta += 32000
            if delta:
                self.count += delta
                self.direction = 1 if delta > 0 else -1
            return self.count
        state = disable_irq()
        try:
            return self.count
        finally:
            enable_irq(state)

    def get_direction(self) -> int:
        """读取最近非零方向，PCNT 按两次读取间的净增量判向。

        ==================
        Read the last nonzero direction, using net increments for PCNT.

        Args:
            无 / None.

        Returns:
            int：末次计数方向，−1/0/1 / Last count direction: -1, 0 or 1.

        Raises:
            无主动抛出；不访问 I/O / No explicit exceptions; no I/O.

        Notes:
            仅读取状态；不写硬件 / Read state only; no hardware writes.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """

        if self._pcnt is not None:
            self.get_count()
            return self.direction
        state = disable_irq()
        try:
            return self.direction
        finally:
            enable_irq(state)

    def reset(self) -> None:
        """清零累计计数及方向。

        ==================
        Clear count and direction.

        Args:
            无 / None.

        Returns:
            None：无返回值 / No return value.

        Raises:
            无主动抛出 / No explicit exceptions.

        Notes:
            保护并修改计数状态；不写电机输出 / Protect and modify count state.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """

        if self._pcnt is not None:
            self._previous = self._pcnt.value()
            self.count = 0
            self.direction = 0
            return
        state = disable_irq()
        try:
            self.count = 0
            self.direction = 0
        finally:
            enable_irq(state)

    def get_rpm(self, delta_count: int, dt: float) -> float:
        """按 A 相上升沿分辨率与实测周期换算 RPM。

        ==================
        Convert the count difference and elapsed seconds to signed RPM.

        Args:
            delta_count: 采样周期内有符号脉冲增量 / Signed count difference over the interval.
            dt: 采样周期秒数；<=0 返回零 / Elapsed seconds; nonpositive returns zero.

        Returns:
            float：有符号输出轴 RPM；dt<=0 返回 0 / Signed output RPM; zero for dt<=0.

        Raises:
            ValueError：计数增量不是整数或dt不是有限数 / Count delta is not an integer or dt is not finite.

        Notes:
            仅读取状态；不写硬件 / Read state only; no hardware writes.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """
        if type(delta_count) is not int:
            raise ValueError("delta_count must be an integer")
        if type(dt) not in (int, float) or not math.isfinite(dt):
            raise ValueError("dt must be finite")

        if dt <= 0:

            return 0

        rpm = delta_count / self.count_per_rev * 60 / dt

        return rpm

    def _irq(self, pin: object) -> None:
        """A相上升沿触发

        根据B相判断方向

        注意：
        这里保持之前Phase1验证通过的方向
        """

        if self.pin_b.value():

            self.count -= 1

            self.direction = -1

        else:

            self.count += 1

            self.direction = 1

    def deinit(self) -> None:
        """释放 PCNT 或注销编码器 IRQ。

        ==================
        Release PCNT or detach the encoder IRQ.

        Args:
            无 / None.

        Returns:
            None：无返回值 / No return value.

        Raises:
            OSError：底层IRQ注销失败 / The underlying IRQ detach operation failed.

        Notes:
            注销 A 相 IRQ；不改变 PWM 输出 / Detach A IRQ without changing PWM.
            仅供主循环调用，不可在中断中调用 / Not ISR-safe.
        """
        if self._pcnt is not None:
            self._pcnt.stop()
            self._pcnt.deinit()
            self._pcnt = None
        else:
            self.pin_a.irq(handler=None)


# ======================================== 初始化配置 ========================================

# ======================================== 主程序 ========================================
